// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9820 DSIM (MIPI DSI master) as a DRM bridge and DSI host.
 *
 * The DPU20 DSIM differs from the older Exynos DSIM in drivers/gpu/drm/bridge
 * (register map, separate DCPHY block), only the FIFO protocol is the same.
 *
 * Two ways in:
 *
 * - Takeover (the default): the bootloader left DSIM0, its D-PHY and the
 *   panel running (CLK_CTRL.CLOCK_SEL set, PLL locked). Nothing in the link,
 *   PHY or PLL configuration is touched; the driver only uses the packet
 *   FIFOs to send the panel's DCS commands (brightness, display off/on,
 *   sleep) in HS mode between frames, as the vendor driver does. DECON_F
 *   keeps pushing frames on the TE.
 *
 * - Cold start: when the link is found stopped (after a full panel power
 *   down), the vendor's dsim_reg_init() sequence brings PHY, PLL and the
 *   link up for command mode. Reconstructed from cal_9820/dsim_reg.c, not
 *   yet exercised on hardware; DSC parameters come from the attached panel.
 *
 * Register layout and sequences: s10/hdmi-notes/dsim-panel.md.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <video/mipi_display.h>

#include "exynos9820_dsim_regs.h"

#define DSIM_FIFO_TIMEOUT_US	50000	/* vendor MIPI_WR_TIMEOUT 50 ms */
#define DSIM_RX_TIMEOUT_US	100000	/* vendor MIPI_RD_TIMEOUT 100 ms */
#define DSIM_PLL_TIMEOUT_US	10000

/*
 * takeover=1: adopt a link the bootloader left running (default). takeover=0
 * forces the cold start even then: that tears the bootloader's panel stream
 * down and is only for the stage that owns the whole panel path.
 */
static bool takeover = true;
module_param(takeover, bool, 0444);
MODULE_PARM_DESC(takeover, "adopt a link the bootloader left running (default 1)");

/* full_off=1: stop the link and isolate the PHY when the panel path is disabled */
static bool full_off;
module_param(full_off, bool, 0444);
MODULE_PARM_DESC(full_off, "stop the link and power the PHY down on disable (default 0: keep the link up)");

struct exynos9820_dsim {
	struct device *dev;
	struct drm_bridge bridge;
	struct mipi_dsi_host host;
	struct drm_bridge *panel_bridge;
	struct mipi_dsi_device *device;
	void __iomem *regs;
	void __iomem *phy_regs;		/* DCPHY module: PLL, clock lane, data lanes */
	void __iomem *phy_top_regs;	/* DCPHY top: bias */
	struct regmap *pmu;
	struct regmap *sysreg;
	struct clk_bulk_data *clks;
	int nclks;
	struct mutex lock;		/* one transfer at a time, and the link state */
	bool link_up;
	bool adopted;
	unsigned int lanes;
	u32 hs_clk_khz;
	u32 esc_clk_khz;
	u32 pll_p, pll_m, pll_s, pll_k;
	u32 underrun_lp_ref;
	u32 hdisplay, vdisplay;
	unsigned int tx_count, tx_errors;
};

static inline struct exynos9820_dsim *bridge_to_dsim(struct drm_bridge *b)
{
	return container_of(b, struct exynos9820_dsim, bridge);
}

static inline struct exynos9820_dsim *host_to_dsim(struct mipi_dsi_host *h)
{
	return container_of(h, struct exynos9820_dsim, host);
}

static inline u32 dsim_read(struct exynos9820_dsim *d, u32 off)
{
	return readl(d->regs + off);
}

static inline void dsim_write(struct exynos9820_dsim *d, u32 off, u32 val)
{
	writel(val, d->regs + off);
}

static inline void dsim_update(struct exynos9820_dsim *d, u32 off, u32 mask, u32 val)
{
	writel((readl(d->regs + off) & ~mask) | (val & mask), d->regs + off);
}

static inline void phy_write(struct exynos9820_dsim *d, u32 off, u32 val)
{
	writel(val, d->phy_regs + off);
}

static inline u32 phy_read(struct exynos9820_dsim *d, u32 off)
{
	return readl(d->phy_regs + off);
}

static bool dsim_hw_link_running(struct exynos9820_dsim *d)
{
	return (dsim_read(d, DSIM_CLK_CTRL) & DSIM_CLK_CTRL_CLOCK_SEL) &&
	       (phy_read(d, DCPHY_PLL_STAT0) & DCPHY_PLL_STAT0_PLL_LOCK);
}

/* ---------------------------------------------------------------------------
 * Packet FIFO (dsim_write_data / dsim_read_data)
 */

static int dsim_wait_ph_empty(struct exynos9820_dsim *d)
{
	u32 val;

	return readl_poll_timeout(d->regs + DSIM_FIFOCTRL, val, val & DSIM_FIFOCTRL_EMPTY_PH_SFR,
				  10, DSIM_FIFO_TIMEOUT_US);
}

static int dsim_wait_pl_not_full(struct exynos9820_dsim *d)
{
	u32 val;

	return readl_poll_timeout(d->regs + DSIM_FIFOCTRL, val, !(val & DSIM_FIFOCTRL_FULL_PL_SFR),
				  10, DSIM_FIFO_TIMEOUT_US);
}

static void dsim_send_packet(struct exynos9820_dsim *d, const struct mipi_dsi_packet *pkt, bool bta)
{
	size_t i;

	/* payload first (little-endian words, zero padded), then the header */
	for (i = 0; i < pkt->payload_length; i += 4) {
		u32 word = 0;
		size_t n = min_t(size_t, 4, pkt->payload_length - i);

		memcpy(&word, pkt->payload + i, n);
		if (dsim_wait_pl_not_full(d))
			dev_warn_ratelimited(d->dev, "payload FIFO full\n");
		dsim_write(d, DSIM_PAYLOAD, le32_to_cpu((__force __le32)word));
	}
	dsim_write(d, DSIM_PKTHDR, (bta ? DSIM_PKTHDR_BTA : 0) | DSIM_PKTHDR_DATA1(pkt->header[2]) |
		   DSIM_PKTHDR_DATA0(pkt->header[1]) | DSIM_PKTHDR_ID(pkt->header[0]));
}

/* RX FIFO -> buffer; returns bytes received or -errno (vendor dsim_read_data) */
static ssize_t dsim_read_rx(struct exynos9820_dsim *d, u8 *buf, size_t len)
{
	ssize_t got = 0;
	unsigned int words = 0;
	u32 rx;

	while (!(dsim_read(d, DSIM_FIFOCTRL) & DSIM_FIFOCTRL_EMPTY_RX) && words < DSIM_RXFIFO_DEPTH) {
		rx = dsim_read(d, DSIM_RXFIFO);
		words++;
		switch (rx & 0x3f) {
		case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
			dev_warn(d->dev, "ack/error report %#06x\n", (rx >> 8) & 0xffff);
			return -EIO;
		case MIPI_DSI_RX_END_OF_TRANSMISSION:
			continue;
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
			if (got < len)
				buf[got++] = (rx >> 8) & 0xff;
			return got;
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
			if (got < len)
				buf[got++] = (rx >> 8) & 0xff;
			if (got < len)
				buf[got++] = (rx >> 16) & 0xff;
			return got;
		case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
		case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE: {
			size_t size = (rx >> 8) & 0xffff, i;

			for (i = 0; i < size; i += 4) {
				u32 w;

				if (dsim_read(d, DSIM_FIFOCTRL) & DSIM_FIFOCTRL_EMPTY_RX)
					break;
				w = dsim_read(d, DSIM_RXFIFO);
				words++;
				for (unsigned int b = 0; b < 4 && i + b < size && got < len; b++)
					buf[got++] = (w >> (8 * b)) & 0xff;
			}
			return got;
		}
		default:
			dev_warn(d->dev, "unexpected RX word %#010x\n", rx);
			return -EIO;
		}
	}
	return got ? got : -ETIMEDOUT;
}

static ssize_t dsim_host_transfer(struct mipi_dsi_host *host, const struct mipi_dsi_msg *msg)
{
	struct exynos9820_dsim *d = host_to_dsim(host);
	struct mipi_dsi_packet pkt;
	bool lpm = msg->flags & MIPI_DSI_MSG_USE_LPM;
	u32 err;
	int ret;

	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;

	guard(mutex)(&d->lock);
	if (!d->link_up)
		return -ENODEV;

	/* the previous command must have left the header FIFO */
	ret = dsim_wait_ph_empty(d);
	if (ret) {
		dev_err(d->dev, "header FIFO busy (FIFOCTRL %#x, INTSRC %#x)\n",
			dsim_read(d, DSIM_FIFOCTRL), dsim_read(d, DSIM_INTSRC));
		return ret;
	}
	dsim_write(d, DSIM_INTSRC, DSIM_INT_SFR_PH_FIFO_EMPTY | DSIM_INT_RX_DATA_DONE |
		   DSIM_INT_ABNORMAL_CMD_ST | DSIM_INT_LPRX_TOUT | DSIM_INT_BTA_TOUT |
		   DSIM_INT_ERR_RX_ECC | DSIM_INT_RX_CRC | DSIM_INT_RX_ACK);
	/* the vendor sends everything in HS; honour LPM only when a panel asks for it */
	dsim_update(d, DSIM_ESCMODE, DSIM_ESCMODE_CMD_LPDT, lpm ? DSIM_ESCMODE_CMD_LPDT : 0);

	if (msg->rx_len) {
		struct mipi_dsi_msg max = {
			.channel = msg->channel,
			.type = MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE,
			.tx_len = 2,
			.tx_buf = (u8[]){ msg->rx_len & 0xff, msg->rx_len >> 8 },
		};
		struct mipi_dsi_packet maxpkt;

		ret = mipi_dsi_create_packet(&maxpkt, &max);
		if (ret)
			goto out;
		dsim_send_packet(d, &maxpkt, false);
		ret = dsim_wait_ph_empty(d);
		if (ret)
			goto out;
	}

	dsim_send_packet(d, &pkt, msg->rx_len > 0);
	d->tx_count++;
	ret = dsim_wait_ph_empty(d);
	if (ret) {
		dev_err(d->dev, "header FIFO did not drain (type %#x, FIFOCTRL %#x, INTSRC %#x, CMD_STATUS %#x)\n",
			msg->type, dsim_read(d, DSIM_FIFOCTRL), dsim_read(d, DSIM_INTSRC),
			dsim_read(d, DSIM_CMD_STATUS));
		goto out;
	}

	if (msg->rx_len) {
		u32 val;

		ret = readl_poll_timeout(d->regs + DSIM_INTSRC, val, val & DSIM_INT_RX_DATA_DONE,
					 10, DSIM_RX_TIMEOUT_US);
		if (ret) {
			dev_err(d->dev, "no RX data (INTSRC %#x)\n", dsim_read(d, DSIM_INTSRC));
			goto out;
		}
		ret = dsim_read_rx(d, msg->rx_buf, msg->rx_len);
	} else {
		ret = msg->tx_len;
	}

out:
	err = dsim_read(d, DSIM_INTSRC) & (DSIM_INT_ABNORMAL_CMD_ST | DSIM_INT_LPRX_TOUT |
					    DSIM_INT_BTA_TOUT | DSIM_INT_ERR_RX_ECC | DSIM_INT_RX_CRC);
	/*
	 * S-Boot's BTA timeout (TIMEOUT.BTA_TOUT) is shorter than the panel's
	 * turnaround: every read latches BTA_TOUT although the response arrives
	 * complete (seen on the S10: RDDISBV/RDDPM read back fine, bit 20 set).
	 * Once the data is in, the bit is noise.
	 */
	if (msg->rx_len && ret >= 0 && (err & DSIM_INT_BTA_TOUT)) {
		dsim_write(d, DSIM_INTSRC, DSIM_INT_BTA_TOUT);
		err &= ~DSIM_INT_BTA_TOUT;
	}
	if (err) {
		d->tx_errors++;
		dev_warn_ratelimited(d->dev, "transfer type %#x: INTSRC errors %#x (CMD_STATUS %#x)\n",
				     msg->type, err, dsim_read(d, DSIM_CMD_STATUS));
		dsim_write(d, DSIM_INTSRC, err);
	}
	if (lpm)
		dsim_update(d, DSIM_ESCMODE, DSIM_ESCMODE_CMD_LPDT, 0);
	return ret;
}

/* ---------------------------------------------------------------------------
 * Cold start: PHY, PLL and link (vendor dsim_reg_init + dsim_reg_start)
 */

/*
 * dphy_timing[] row for 900 Mbps and b_dphyctl for a 20 MHz escape clock
 * (dsim_reg.c:95-306). Only valid up to 900 Mbps: the hs clock of this
 * board is 898 MHz.
 */
#define DPHY_CLK_PREPARE	35
#define DPHY_CLK_ZERO		14
#define DPHY_CLK_POST		3
#define DPHY_CLK_TRAIL		56
#define DPHY_HS_PREPARE		36
#define DPHY_HS_ZERO		5
#define DPHY_HS_TRAIL		50
#define DPHY_LPX		26
#define DPHY_HS_EXIT		5
#define DPHY_ULPS_EXIT_20MHZ	0x1f4

static void dsim_phy_power(struct exynos9820_dsim *d, bool on)
{
	if (!d->pmu)
		return;
	regmap_update_bits(d->pmu, PMU_MIPI_PHY_M4S4_TOP_CONTROL, PMU_MIPI_PHY_ISO_BYPASS,
			   on ? PMU_MIPI_PHY_ISO_BYPASS : 0);
	regmap_update_bits(d->pmu, PMU_MIPI_PHY_M4S0_CONTROL, PMU_MIPI_PHY_ISO_BYPASS,
			   on ? PMU_MIPI_PHY_ISO_BYPASS : 0);
}

/* SYSREG_DPU MIPI_PHY_CON: DSIM0's PHY is the "module" reset, selected by bit 5 = 0 */
static void dsim_phy_reset(struct exynos9820_dsim *d, bool assert)
{
	if (!d->sysreg)
		return;
	regmap_update_bits(d->sysreg, SYSREG_DPU_MIPI_PHY_CON, SYSREG_DPU_MIPI_PHY_SEL_RESET_DPHY(1), 0);
	regmap_update_bits(d->sysreg, SYSREG_DPU_MIPI_PHY_CON, SYSREG_DPU_MIPI_PHY_M_RESETN_M4S4_MODULE,
			   assert ? 0 : SYSREG_DPU_MIPI_PHY_M_RESETN_M4S4_MODULE);
}

static int dsim_sw_reset(struct exynos9820_dsim *d)
{
	u32 val;

	dsim_write(d, DSIM_SWRST, DSIM_SWRST_RESET);
	return readl_poll_timeout(d->regs + DSIM_SWRST, val, !(val & DSIM_SWRST_RESET), 10, 10000);
}

static int dsim_set_clocks(struct exynos9820_dsim *d)
{
	u32 word_clk_khz = d->hs_clk_khz / 16;
	u32 esc_div = DIV_ROUND_UP(word_clk_khz, d->esc_clk_khz);
	u32 lanes_mask = DSIM_LANE_CLOCK | (BIT(d->lanes) - 1) << 1;
	u32 val;
	unsigned int i;

	if (phy_read(d, DCPHY_PLL_STAT0) & DCPHY_PLL_STAT0_PLL_LOCK)
		return -EBUSY;

	writel(0x10, d->phy_top_regs + DCPHY_BIAS_CON0);
	writel(0x110, d->phy_top_regs + DCPHY_BIAS_CON1);
	writel(0x3223, d->phy_top_regs + DCPHY_BIAS_CON2);
	writel(0, d->phy_top_regs + DCPHY_BIAS_CON3);
	writel(0, d->phy_top_regs + DCPHY_BIAS_CON4);

	phy_write(d, DCPHY_PLL_CON5, 0x500);
	phy_write(d, DCPHY_PLL_CON6, 0x8e | DCPHY_PLL_CON6_WCLK_BUF_SFT_CNT(3));
	phy_write(d, DCPHY_PLL_CON7, 500 * d->pll_p);
	phy_write(d, DCPHY_PLL_CON8, 0xa28);

	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_ESC_PRESCALER_MASK, esc_div);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_LANE_ESCCLK_EN_MASK,
		    DSIM_CLK_CTRL_LANE_ESCCLK_EN(lanes_mask));
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_ESCCLK_EN, DSIM_CLK_CTRL_ESCCLK_EN);

	/* clock lane */
	phy_write(d, DCPHY_MC_GNR_CON1, 0x1450);
	phy_write(d, DCPHY_MC_ANA_CON0, 0x7033);
	phy_write(d, DCPHY_MC_ANA_CON1, 0);
	phy_write(d, DCPHY_MC_ANA_CON2, 0x2);
	phy_write(d, DCPHY_MC_TIME_CON0, (d->hs_clk_khz < 1500000 ? DCPHY_MC_TIME_CON0_HSTX_CLK_SEL : 0) |
		  DCPHY_TIME_CON0_TLPX(DPHY_LPX));
	phy_write(d, DCPHY_MC_TIME_CON1, DPHY_CLK_ZERO << 8 | DPHY_CLK_PREPARE);
	phy_write(d, DCPHY_MC_TIME_CON2, DPHY_HS_EXIT << 8 | DPHY_CLK_TRAIL);
	phy_write(d, DCPHY_MC_TIME_CON3, DPHY_CLK_POST);
	phy_write(d, DCPHY_MC_TIME_CON4, DPHY_ULPS_EXIT_20MHZ);
	phy_write(d, DCPHY_MC_DATA_CON0, 0);
	phy_write(d, DCPHY_MC_DESKEW_CON0, 0);
	/* data lanes (analogue values as the clock lane: unverified, see the notes) */
	for (i = 0; i < d->lanes; i++) {
		phy_write(d, DCPHY_MD_GNR_CON1(i), 0x1450);
		phy_write(d, DCPHY_MD_ANA_CON0(i), 0x7033);
		phy_write(d, DCPHY_MD_ANA_CON1(i), 0);
		phy_write(d, DCPHY_MD_ANA_CON2(i), 0x2);
		phy_write(d, DCPHY_MD_TIME_CON0(i), DCPHY_TIME_CON0_TLPX(DPHY_LPX));
		phy_write(d, DCPHY_MD_TIME_CON1(i), DPHY_HS_ZERO << 8 | DPHY_HS_PREPARE);
		phy_write(d, DCPHY_MD_TIME_CON2(i), DPHY_HS_EXIT << 8 | DPHY_HS_TRAIL);
		phy_write(d, DCPHY_MD_TIME_CON3(i), 3 << 4);
		phy_write(d, DCPHY_MD_TIME_CON4(i), DPHY_ULPS_EXIT_20MHZ);
		phy_write(d, DCPHY_MD_DATA_CON0(i), 0);
	}

	/* PLL: K, P, M, S, then enable and wait for the lock */
	phy_write(d, DCPHY_PLL_CON1, d->pll_k);
	phy_write(d, DCPHY_PLL_CON0, DCPHY_PLL_CON0_P(d->pll_p) | DCPHY_PLL_CON0_S(d->pll_s));
	phy_write(d, DCPHY_PLL_CON2, d->pll_m);
	dsim_write(d, DSIM_INTSRC, DSIM_INT_PLL_STABLE);
	phy_write(d, DCPHY_PLL_CON0, phy_read(d, DCPHY_PLL_CON0) | DCPHY_PLL_CON0_PLL_EN);
	return readl_poll_timeout(d->phy_regs + DCPHY_PLL_STAT0, val, val & DCPHY_PLL_STAT0_PLL_LOCK,
				  10, DSIM_PLL_TIMEOUT_US);
}

static int dsim_enable_lanes_phy(struct exynos9820_dsim *d)
{
	unsigned int i;
	u32 val;
	int ret;

	phy_write(d, DCPHY_MC_GNR_CON0, DCPHY_GNR_CON0_PHY_ENABLE);
	for (i = 0; i < d->lanes; i++)
		phy_write(d, DCPHY_MD_GNR_CON0(i), DCPHY_GNR_CON0_PHY_ENABLE);
	ret = readl_poll_timeout(d->phy_regs + DCPHY_MC_GNR_CON0, val, val & DCPHY_GNR_CON0_PHY_READY,
				 10, 10000);
	for (i = 0; !ret && i < d->lanes; i++)
		ret = readl_poll_timeout(d->phy_regs + DCPHY_MD_GNR_CON0(i), val,
					 val & DCPHY_GNR_CON0_PHY_READY, 10, 10000);
	return ret;
}

/* dsim_reg_set_config() for command mode */
static void dsim_set_config(struct exynos9820_dsim *d)
{
	const struct drm_dsc_config *dsc = d->device ? d->device->dsc : NULL;
	u32 hres = d->hdisplay, threshold = d->hdisplay, hs_mhz = d->hs_clk_khz / 1000;

	if (dsc) {
		/* compressed width per slice (bpp/24) times the slice count */
		u32 enc_sw = DIV_ROUND_UP(dsc->slice_width * (dsc->bits_per_pixel >> 4), 24);

		hres = enc_sw * dsc->slice_count;
		threshold = hres;
		dev_warn(d->dev, "cold start with DSC: DSIM slice setup is unverified\n");
	}

	dsim_update(d, DSIM_SFR_CTRL, DSIM_SFR_CTRL_SHADOW_REG_READ_EN, DSIM_SFR_CTRL_SHADOW_REG_READ_EN);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_NONCONT_CLOCK_LANE, DSIM_CLK_CTRL_NONCONT_CLOCK_LANE);
	dsim_write(d, DSIM_DESKEW_CTRL, 0);
	dsim_write(d, DSIM_TIMEOUT, DSIM_TIMEOUT_BTA_TOUT(0xff) | DSIM_TIMEOUT_LPDR_TOUT(0xffff));
	dsim_update(d, DSIM_ESCMODE, DSIM_ESCMODE_CMD_LPDT | DSIM_ESCMODE_STOP_STATE_CNT_MASK,
		    DSIM_ESCMODE_STOP_STATE_CNT(0xa));
	dsim_write(d, DSIM_UNDERRUN_CTRL, d->underrun_lp_ref);
	dsim_write(d, DSIM_THRESHOLD, threshold);
	dsim_write(d, DSIM_RESOL, DSIM_RESOL_VRESOL(d->vdisplay) | DSIM_RESOL_HRESOL(hres));
	dsim_write(d, DSIM_NUM_OF_TRANSFER, d->vdisplay);
	dsim_update(d, DSIM_CONFIG,
		    DSIM_CONFIG_NUM_OF_DATA_LANE_MASK | DSIM_CONFIG_EOTP_EN |
		    DSIM_CONFIG_PER_FRAME_READ_EN | DSIM_CONFIG_PIXEL_FORMAT_MASK | DSIM_CONFIG_VC_ID_MASK |
		    DSIM_CONFIG_BURST_MODE | DSIM_CONFIG_SYNC_INFORM | DSIM_CONFIG_PHY_SELECTION,
		    DSIM_CONFIG_NUM_OF_DATA_LANE(d->lanes - 1) | DSIM_CONFIG_EOTP_EN |
		    DSIM_CONFIG_PIXEL_FORMAT(DSIM_PIXEL_FORMAT_RGB24));
	dsim_update(d, DSIM_SFR_CTRL, DSIM_SFR_CTRL_SHADOW_EN, DSIM_SFR_CTRL_SHADOW_EN);
	dsim_update(d, DSIM_CONFIG, DSIM_CONFIG_VIDEO_MODE | DSIM_CONFIG_CPRS_EN,
		    dsc ? DSIM_CONFIG_CPRS_EN : 0);
	dsim_update(d, DSIM_SFR_CTRL, DSIM_SFR_CTRL_SHADOW_EN, 0);
	if (dsc) {
		dsim_update(d, DSIM_CPRS_CTRL,
			    DSIM_CPRS_CTRL_MULTI_SLICE_PACKET | DSIM_CPRS_CTRL_NUM_OF_SLICE_MASK,
			    (dsc->slice_count > 1 ? DSIM_CPRS_CTRL_MULTI_SLICE_PACKET : 0) | dsc->slice_count);
		dsim_write(d, DSIM_SLICE01, DSIM_SLICE01_SIZE_OF_SLICE1(dsc->slice_count > 1 ? dsc->slice_width : 0) |
			   DSIM_SLICE01_SIZE_OF_SLICE0(dsc->slice_width));
	}
	dsim_update(d, DSIM_CMD_CONFIG, DSIM_CMD_CONFIG_PKT_GO_EN | DSIM_CMD_CONFIG_MULTI_CMD_PKT_EN, 0);
	/* command arbitration against the TE: vendor dsim_reg_set_cmd_ctrl() */
	dsim_write(d, DSIM_CMD_TE_CTRL0, d->hdisplay * 2 * 3 / 100);
	dsim_write(d, DSIM_CMD_TE_CTRL1, (hs_mhz * 158 / 16) << 16 | (hs_mhz * 180 / 16));
}

static int dsim_cold_start(struct exynos9820_dsim *d)
{
	u32 lanes_mask = DSIM_LANE_CLOCK | (BIT(d->lanes) - 1) << 1;
	u32 val;
	int ret;

	if (!d->phy_top_regs || !d->pmu || !d->sysreg)
		return dev_err_probe(d->dev, -ENODEV, "cold start needs the PHY top, PMU and sysreg\n");
	if (!d->hs_clk_khz || !d->pll_m)
		return dev_err_probe(d->dev, -EINVAL, "cold start needs samsung,hs-clock-khz and samsung,pll-pmsk\n");

	dev_info(d->dev, "cold start: %u lanes, hs %u kHz, esc %u kHz, PLL p%u m%u s%u k%u\n", d->lanes,
		 d->hs_clk_khz, d->esc_clk_khz, d->pll_p, d->pll_m, d->pll_s, d->pll_k);
	dsim_phy_power(d, true);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_CLOCK_SEL, 0);
	ret = dsim_sw_reset(d);
	if (ret)
		return dev_err_probe(d->dev, ret, "software reset\n");
	dsim_update(d, DSIM_CONFIG, DSIM_CONFIG_LANES_EN_MASK, DSIM_CONFIG_LANES_EN(lanes_mask));
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_LANE_ESCCLK_EN_MASK,
		    DSIM_CLK_CTRL_LANE_ESCCLK_EN(lanes_mask));
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_WORDCLK_EN, DSIM_CLK_CTRL_WORDCLK_EN);
	dsim_phy_reset(d, true);
	ret = dsim_set_clocks(d);
	if (ret)
		return dev_err_probe(d->dev, ret, "PLL did not lock (STAT0 %#x)\n",
				     phy_read(d, DCPHY_PLL_STAT0));
	ret = dsim_enable_lanes_phy(d);
	if (ret)
		return dev_err_probe(d->dev, ret, "PHY lanes not ready\n");
	dsim_phy_reset(d, false);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_CLOCK_SEL, DSIM_CLK_CTRL_CLOCK_SEL);
	dsim_set_config(d);
	dsim_update(d, DSIM_CONFIG, DSIM_CONFIG_PLL_CLOCK_GATING | DSIM_CONFIG_PLL_SLEEP, 0);

	/* dsim_reg_start(): HS clock request (non-continuous: no TX_READY wait), interrupts stay masked */
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_TX_REQUEST_HSCLK, DSIM_CLK_CTRL_TX_REQUEST_HSCLK);
	ret = readl_poll_timeout(d->regs + DSIM_DPHY_STATUS, val,
				 (val & DSIM_DPHY_STATUS_STOP_STATE_DAT_MASK) == (BIT(d->lanes) - 1), 10, 10000);
	if (ret)
		dev_warn(d->dev, "data lanes not in stop state (%#x)\n", dsim_read(d, DSIM_DPHY_STATUS));
	return 0;
}

/* dsim_reg_stop(): the reverse, down to an isolated PHY */
static void dsim_stop(struct exynos9820_dsim *d)
{
	unsigned int i;
	u32 val;

	dsim_write(d, DSIM_INTSRC, ~0u);
	dsim_write(d, DSIM_INTMSK, ~0u);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_TX_REQUEST_HSCLK, 0);
	readl_poll_timeout(d->regs + DSIM_DPHY_STATUS, val, val & DSIM_DPHY_STATUS_STOP_STATE_CLK, 10, 10000);
	readl_poll_timeout(d->regs + DSIM_LINK_STATUS1, val, !(val & DSIM_LINK_STATUS1_CMD_MODE_ACTIVE),
			   10, 10000);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_CLOCK_SEL, 0);
	dsim_phy_reset(d, true);
	phy_write(d, DCPHY_MC_GNR_CON0, 0);
	for (i = 0; i < d->lanes; i++)
		phy_write(d, DCPHY_MD_GNR_CON0(i), 0);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_ESCCLK_EN | DSIM_CLK_CTRL_LANE_ESCCLK_EN_MASK, 0);
	dsim_update(d, DSIM_CLK_CTRL, DSIM_CLK_CTRL_ESC_PRESCALER_MASK, 0xff);
	phy_write(d, DCPHY_PLL_CON0, phy_read(d, DCPHY_PLL_CON0) & ~DCPHY_PLL_CON0_PLL_EN);
	readl_poll_timeout(d->phy_regs + DCPHY_PLL_STAT0, val, !(val & DCPHY_PLL_STAT0_PLL_LOCK), 10, 10000);
	dsim_sw_reset(d);
	dsim_phy_power(d, false);
}

/* ---------------------------------------------------------------------------
 * DSI host
 */

static int dsim_host_attach(struct mipi_dsi_host *host, struct mipi_dsi_device *device)
{
	struct exynos9820_dsim *d = host_to_dsim(host);
	struct drm_bridge *panel_bridge;

	panel_bridge = devm_drm_of_get_bridge(d->dev, d->dev->of_node, 1, 0);
	if (IS_ERR(panel_bridge))
		return dev_err_probe(d->dev, PTR_ERR(panel_bridge), "panel bridge\n");
	d->panel_bridge = panel_bridge;
	d->device = device;
	d->lanes = device->lanes ?: 4;
	dev_info(d->dev, "%s attached: %u lanes, format %u, mode flags %#lx%s\n",
		 dev_name(&device->dev), d->lanes, device->format, device->mode_flags,
		 device->dsc ? ", DSC" : "");
	return 0;
}

static int dsim_host_detach(struct mipi_dsi_host *host, struct mipi_dsi_device *device)
{
	struct exynos9820_dsim *d = host_to_dsim(host);

	d->device = NULL;
	d->panel_bridge = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops dsim_host_ops = {
	.attach = dsim_host_attach,
	.detach = dsim_host_detach,
	.transfer = dsim_host_transfer,
};

/* ---------------------------------------------------------------------------
 * Bridge
 */

static int dsim_bridge_attach(struct drm_bridge *bridge, struct drm_encoder *encoder,
			      enum drm_bridge_attach_flags flags)
{
	struct exynos9820_dsim *d = bridge_to_dsim(bridge);

	if (!d->panel_bridge)
		return -EPROBE_DEFER;
	return drm_bridge_attach(encoder, d->panel_bridge, bridge, flags);
}

static void dsim_bridge_mode_set(struct drm_bridge *bridge, const struct drm_display_mode *mode,
				 const struct drm_display_mode *adjusted)
{
	struct exynos9820_dsim *d = bridge_to_dsim(bridge);

	d->hdisplay = adjusted->hdisplay;
	d->vdisplay = adjusted->vdisplay;
}

/* runs before the panel's prepare (prepare_prev_first): the link must be up for its commands */
static void dsim_bridge_atomic_pre_enable(struct drm_bridge *bridge, struct drm_atomic_commit *state)
{
	struct exynos9820_dsim *d = bridge_to_dsim(bridge);
	int ret;

	guard(mutex)(&d->lock);
	if (d->link_up)
		return;
	if (takeover && dsim_hw_link_running(d)) {
		d->adopted = true;
		d->link_up = true;
		dev_info(d->dev, "adopted the running link: CLK_CTRL %#x CONFIG %#x ESCMODE %#x FIFOCTRL %#x INTMSK %#x TE_CTRL %#x/%#x\n",
			 dsim_read(d, DSIM_CLK_CTRL), dsim_read(d, DSIM_CONFIG), dsim_read(d, DSIM_ESCMODE),
			 dsim_read(d, DSIM_FIFOCTRL), dsim_read(d, DSIM_INTMSK),
			 dsim_read(d, DSIM_CMD_TE_CTRL0), dsim_read(d, DSIM_CMD_TE_CTRL1));
		return;
	}
	ret = dsim_cold_start(d);
	if (ret)
		return;
	d->adopted = false;
	d->link_up = true;
}

static void dsim_bridge_atomic_post_disable(struct drm_bridge *bridge, struct drm_atomic_commit *state)
{
	struct exynos9820_dsim *d = bridge_to_dsim(bridge);

	guard(mutex)(&d->lock);
	if (!d->link_up)
		return;
	if (!full_off) {
		/* the panel sleeps; the link idles in LP until the next enable */
		dev_info(d->dev, "panel path disabled, link kept up\n");
		return;
	}
	dsim_stop(d);
	d->link_up = false;
	d->adopted = false;
	dev_info(d->dev, "link stopped, PHY isolated\n");
}

static const struct drm_bridge_funcs dsim_bridge_funcs = {
	.attach = dsim_bridge_attach,
	.mode_set = dsim_bridge_mode_set,
	.atomic_pre_enable = dsim_bridge_atomic_pre_enable,
	.atomic_post_disable = dsim_bridge_atomic_post_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
};

/* ---------------------------------------------------------------------------
 * sysfs: the "read these first" registers for the hardware phase
 */

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct exynos9820_dsim *d = dev_get_drvdata(dev);
	ssize_t n = 0;

	n += sysfs_emit_at(buf, n, "link_up %d adopted %d tx %u errors %u\n", d->link_up, d->adopted,
			   d->tx_count, d->tx_errors);
	n += sysfs_emit_at(buf, n, "VERSION %#010x SWRST %#x LINK_STATUS0 %#x LINK_STATUS1 %#x LINK_STATUS3 %#x\n",
			   dsim_read(d, DSIM_VERSION), dsim_read(d, DSIM_SWRST),
			   dsim_read(d, DSIM_LINK_STATUS0), dsim_read(d, DSIM_LINK_STATUS1),
			   dsim_read(d, DSIM_LINK_STATUS3));
	n += sysfs_emit_at(buf, n, "MIPI_STATUS %#x DPHY_STATUS %#x CLK_CTRL %#x ESCMODE %#x CONFIG %#x\n",
			   dsim_read(d, DSIM_MIPI_STATUS), dsim_read(d, DSIM_DPHY_STATUS),
			   dsim_read(d, DSIM_CLK_CTRL), dsim_read(d, DSIM_ESCMODE), dsim_read(d, DSIM_CONFIG));
	n += sysfs_emit_at(buf, n, "INTSRC %#x INTMSK %#x FIFOCTRL %#x SFR_CTRL %#x CMD_CONFIG %#x CMD_STATUS %#x\n",
			   dsim_read(d, DSIM_INTSRC), dsim_read(d, DSIM_INTMSK), dsim_read(d, DSIM_FIFOCTRL),
			   dsim_read(d, DSIM_SFR_CTRL), dsim_read(d, DSIM_CMD_CONFIG),
			   dsim_read(d, DSIM_CMD_STATUS));
	n += sysfs_emit_at(buf, n, "RESOL %#x THRESHOLD %#x NUM_OF_TRANSFER %#x UNDERRUN %#x CPRS_CTRL %#x SLICE01 %#x\n",
			   dsim_read(d, DSIM_RESOL), dsim_read(d, DSIM_THRESHOLD),
			   dsim_read(d, DSIM_NUM_OF_TRANSFER), dsim_read(d, DSIM_UNDERRUN_CTRL),
			   dsim_read(d, DSIM_CPRS_CTRL), dsim_read(d, DSIM_SLICE01));
	n += sysfs_emit_at(buf, n, "CMD_TE_CTRL0 %#x CMD_TE_CTRL1 %#x PLL_CON0 %#x PLL_CON2 %#x PLL_STAT0 %#x MC_GNR_CON0 %#x\n",
			   dsim_read(d, DSIM_CMD_TE_CTRL0), dsim_read(d, DSIM_CMD_TE_CTRL1),
			   phy_read(d, DCPHY_PLL_CON0), phy_read(d, DCPHY_PLL_CON2),
			   phy_read(d, DCPHY_PLL_STAT0), phy_read(d, DCPHY_MC_GNR_CON0));
	return n;
}
static DEVICE_ATTR_RO(status);

static struct attribute *dsim_attrs[] = {
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(dsim);

/* ---------------------------------------------------------------------------
 * Platform driver
 */

static int exynos9820_dsim_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9820_dsim *d;
	struct resource *res;
	u32 pmsk[4];
	int ret;

	d = devm_drm_bridge_alloc(dev, struct exynos9820_dsim, bridge, &dsim_bridge_funcs);
	if (IS_ERR(d))
		return PTR_ERR(d);
	d->dev = dev;
	d->lanes = 4;
	platform_set_drvdata(pdev, d);
	ret = devm_mutex_init(dev, &d->lock);
	if (ret)
		return ret;

	d->regs = devm_platform_ioremap_resource_byname(pdev, "dsim");
	if (IS_ERR(d->regs))
		return PTR_ERR(d->regs);
	d->phy_regs = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(d->phy_regs))
		return PTR_ERR(d->phy_regs);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy_top");
	if (res) {
		d->phy_top_regs = devm_ioremap_resource(dev, res);
		if (IS_ERR(d->phy_top_regs))
			return PTR_ERR(d->phy_top_regs);
	}

	d->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(d->pmu)) {
		if (PTR_ERR(d->pmu) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		d->pmu = NULL;
	}
	d->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,sysreg");
	if (IS_ERR(d->sysreg)) {
		if (PTR_ERR(d->sysreg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		d->sysreg = NULL;
	}

	ret = devm_clk_bulk_get_all_enabled(dev, &d->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	d->nclks = ret;

	of_property_read_u32(dev->of_node, "samsung,hs-clock-khz", &d->hs_clk_khz);
	d->esc_clk_khz = 20000;
	of_property_read_u32(dev->of_node, "samsung,esc-clock-khz", &d->esc_clk_khz);
	if (!of_property_read_u32_array(dev->of_node, "samsung,pll-pmsk", pmsk, 4)) {
		d->pll_p = pmsk[0];
		d->pll_m = pmsk[1];
		d->pll_s = pmsk[2];
		d->pll_k = pmsk[3];
	}
	d->underrun_lp_ref = 0xb3d;
	of_property_read_u32(dev->of_node, "samsung,cmd-underrun-lp-ref", &d->underrun_lp_ref);

	dev_info(dev, "DSIM version %#010x, link %s (CLK_CTRL %#x, PLL_STAT0 %#x)\n",
		 dsim_read(d, DSIM_VERSION), dsim_hw_link_running(d) ? "running" : "stopped",
		 dsim_read(d, DSIM_CLK_CTRL), phy_read(d, DCPHY_PLL_STAT0));
	/*
	 * A running link is usable for commands right away, CRTC or not: the
	 * panel's backlight works with DECON_F still owned by the bootloader
	 * (exynos9820_drm.decons without bit 0).
	 */
	if (takeover && dsim_hw_link_running(d)) {
		d->adopted = true;
		d->link_up = true;
	}

	d->bridge.type = DRM_MODE_CONNECTOR_DSI;
	d->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &d->bridge);
	if (ret)
		return ret;

	d->host.dev = dev;
	d->host.ops = &dsim_host_ops;
	ret = mipi_dsi_host_register(&d->host);
	if (ret)
		return dev_err_probe(dev, ret, "DSI host\n");
	return 0;
}

static void exynos9820_dsim_remove(struct platform_device *pdev)
{
	struct exynos9820_dsim *d = platform_get_drvdata(pdev);

	mipi_dsi_host_unregister(&d->host);
}

static const struct of_device_id exynos9820_dsim_of_match[] = {
	{ .compatible = "samsung,exynos9820-dsim" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos9820_dsim_of_match);

static struct platform_driver exynos9820_dsim_driver = {
	.probe = exynos9820_dsim_probe,
	.remove = exynos9820_dsim_remove,
	.driver = {
		.name = "exynos9820-dsim",
		.of_match_table = exynos9820_dsim_of_match,
		.dev_groups = dsim_groups,
	},
};
module_platform_driver(exynos9820_dsim_driver);

MODULE_DESCRIPTION("Samsung Exynos 9820 MIPI DSI master");
MODULE_LICENSE("GPL");
