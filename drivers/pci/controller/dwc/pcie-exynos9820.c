// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for the Samsung Exynos 9820 SoC
 *
 * Copyright (C) 2013-2019 Samsung Electronics Co., Ltd.
 * Copyright (C) 2026 Nikolai Orlov
 *
 * The Exynos 9820 "PCIe GEN2" channel (FSYS1, used for the Wi-Fi combo chip
 * on the Galaxy S10 family) is a Synopsys DesignWare PCIe root complex
 * wrapped in Samsung's ELBI glue, together with a Samsung PMA/PCS PHY.
 * The PHY's reset lines (PCS global reset, PCS/PMA reset, MAC reset) are
 * ELBI registers of the controller and have to be pulsed in lockstep with
 * the PHY register programming, so the PHY is handled by this driver
 * instead of a separate generic PHY driver.
 *
 * Register sequences are derived from the vendor kernel
 * (drivers/pci/dwc/pcie-exynos-host-v0.c and pci-exynos9820_cal.c).
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include "pcie-designware.h"

#define to_exynos9820_pcie(x)	dev_get_drvdata((x)->dev)

/* ELBI (Samsung glue) registers */
#define PCIE_IRQ_PULSE			0x000
#define IRQ_INTA_ASSERT			BIT(0)
#define IRQ_INTB_ASSERT			BIT(2)
#define IRQ_INTC_ASSERT			BIT(4)
#define IRQ_INTD_ASSERT			BIT(6)
#define IRQ_RADM_PM_TO_ACK		BIT(18)
#define IRQ_L1_EXIT			BIT(24)
#define IRQ_LINK_DOWN			BIT(30)
#define PCIE_IRQ_LEVEL			0x004
#define PCIE_IRQ_SPECIAL		0x008
#define PCIE_IRQ_EN_PULSE		0x00c
#define PCIE_IRQ_EN_LEVEL		0x010
#define PCIE_IRQ_EN_SPECIAL		0x014
#define PCIE_SW_WAKE			0x018
#define PCIE_BUS_NUM_DISABLE		BIT(1)
#define PCIE_APP_LTSSM_ENABLE		0x02c
#define PCIE_IRQ_TOE_EN_PULSE		0x030
#define PCIE_IRQ_TOE_EN_PULSE2		0x034
#define PCIE_IRQ_TOE_EN_LEVEL		0x038
#define PCIE_ELBI_RDLH_LINKUP		0x074
#define PCIE_ELBI_LTSSM_MASK		GENMASK(4, 0)
#define PCIE_PM_DSTATE			0x088
#define PCIE_APP_REQ_EXIT_L1_MODE	0x0f4
#define APP_REQ_EXIT_L1_MODE_HW		BIT(0)
#define L1_REQ_NAK_CONTROL_MASTER	BIT(4)
#define PCIE_LINKDOWN_RST_CTRL_SEL	0x1b8
#define PCIE_LINKDOWN_RST_MANUAL	BIT(1)
#define PCIE_SOFT_CORE_RESET		0x1d0
#define PCIE_PCS_G_RST			0x288
#define PCIE_PCS_PMA_RST		0x28c
#define PCIE_MAC_RST			0x290
#define PCIE_QCH_SEL			0x2c8
#define CLOCK_GATING_PMU_MASK		GENMASK(11, 8)
#define CLOCK_GATING_APB_MASK		GENMASK(7, 4)
#define CLOCK_GATING_AXI_MASK		GENMASK(3, 0)

/* PHY PCS registers */
#define PCS_L1SS_TIMEOUT		0x00c
#define PCS_CDR_CTRL			0x0d0
#define PCS_CDR_RESET_MASK		GENMASK(7, 6)
#define PCS_RX_ELECIDLE			0x0ec
#define PCS_RX_ELECIDLE_IGNORE		BIT(3)
#define PCS_TX_LATENCY			0x0f8
#define PCS_REFCLK_OUT_CTRL0		0x100
#define PCS_REFCLK_OUT_PD0		BIT(6)
#define PCS_REFCLK_OUT_CTRL1		0x104
#define PCS_REFCLK_OUT_PD1		BIT(7)

/* PHY PMA registers (byte-wide values at word offsets) */
#define PMA_CMN_BASE			0x000
#define PMA_TRSV_BASE			0x0c0
#define PMA_CMN_PWRDN			(0x20 * 4)
#define PMA_TRSV_PWRDN			(0x57 * 4)

/* PMU */
#define PMU_PCIE_PHY_CONTROL		0x071c
#define PMU_PCIE_PHY_ISOLATION_OFF	BIT(0)

/* FSYS1 SYSREG */
#define SYSREG_PCIE_SHARABILITY		0x700
#define SYSREG_PCIE_SHARABLE_MASK	GENMASK(9, 8)
#define SYSREG_PCIE_PHY_CTRL0		0x1044
#define SYSREG_PCS_HIGH_SPEED		BIT(1)
#define SYSREG_PCIE_PHY_CTRL1		0x1050
#define SYSREG_PCS_LANE0_ENABLE		BIT(12)

/* Extra DBI (port logic) registers */
#define PCIE_AUX_CLK_FREQ_OFF		0xb40
#define PCIE_AUX_CLK_FREQ_26MHZ		0x1a
#define PCIE_L1_SUBSTATES_OFF		0xb44
#define PCIE_L1_SUB_VAL			0xea

#define LINK_WAIT_MAX_RETRIES		10

struct exynos9820_pcie {
	struct dw_pcie			pci;
	void __iomem			*pma_base;
	void __iomem			*pcs_base;
	struct regmap			*pmu;
	struct regmap			*sysreg;
	struct clk_bulk_data		*clks;
	int				num_clks;
	struct regulator		*supply;
	struct gpio_desc		*perst;
};

/*
 * PHY tables for channel 0 (x1, Gen2, 26 MHz reference), from the vendor
 * kernel's pci-exynos9820_cal.c.
 */
static const u8 exynos9820_pcie_pma_cmn[48] = {
	0x01, 0xE1, 0x05, 0x00, 0x88, 0x88, 0x88, 0x0C,
	0x61, 0x45, 0x65, 0x24, 0x33, 0x18, 0xE3, 0xFC,
	0xD8, 0x05, 0xE6, 0x80, 0x00, 0x00, 0x00, 0x00,
	0x60, 0x11, 0x00, 0xA0, 0x05, 0x04, 0x18, 0x88,
	0xC0, 0xFF, 0x9B, 0x52, 0x22, 0x30, 0x4F, 0xDC,
	0x40, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x80,
};

static const u8 exynos9820_pcie_pma_trsv[80] = {
	0x31, 0x40, 0x37, 0x99, 0x85, 0x00, 0xC0, 0xFF,
	0xFF, 0x3F, 0x8C, 0xC8, 0x02, 0x01, 0x88, 0x80,
	0x06, 0x90, 0x6C, 0x66, 0x09, 0x61, 0x42, 0x44,
	0xC6, 0x50, 0x0A, 0x33, 0x58, 0xE7, 0x20, 0x22,
	0x80, 0x38, 0x05, 0x85, 0x00, 0x00, 0x00, 0x7E,
	0x00, 0x00, 0x55, 0x15, 0xAC, 0xAA, 0x3E, 0x00,
	0x00, 0x00, 0x20, 0x3F, 0x00, 0x03, 0x01, 0x00,
	0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40,
	0x05, 0x85, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static inline void elbi_writel(struct exynos9820_pcie *ep, u32 val, u32 reg)
{
	writel(val, ep->pci.elbi_base + reg);
}

static inline u32 elbi_readl(struct exynos9820_pcie *ep, u32 reg)
{
	return readl(ep->pci.elbi_base + reg);
}

static inline void elbi_update(struct exynos9820_pcie *ep, u32 reg, u32 mask,
			       u32 val)
{
	elbi_writel(ep, (elbi_readl(ep, reg) & ~mask) | val, reg);
}

static inline void pcs_update(struct exynos9820_pcie *ep, u32 reg, u32 mask,
			      u32 val)
{
	u32 v = readl(ep->pcs_base + reg);

	writel((v & ~mask) | val, ep->pcs_base + reg);
}

/* Pulse an ELBI reset line: 1 -> 0 -> 1, 10 us per step, as the vendor does. */
static void exynos9820_pcie_pulse_reset(struct exynos9820_pcie *ep, u32 reg,
					unsigned int tail_us)
{
	elbi_writel(ep, 1, reg);
	udelay(10);
	elbi_writel(ep, 0, reg);
	udelay(10);
	elbi_writel(ep, 1, reg);
	udelay(tail_us);
}

/*
 * The vendor driver stops the PCS from looking at RX electrical idle while
 * the DBI is accessed before the link is up, and re-enables the check right
 * before LTSSM is started.
 */
static void exynos9820_pcie_rx_elecidle(struct exynos9820_pcie *ep,
					bool ignore)
{
	pcs_update(ep, PCS_RX_ELECIDLE, PCS_RX_ELECIDLE_IGNORE,
		   ignore ? PCS_RX_ELECIDLE_IGNORE : 0);
}

static void exynos9820_pcie_phy_power_on(struct exynos9820_pcie *ep)
{
	/* Release PHY isolation in the PMU */
	regmap_update_bits(ep->pmu, PMU_PCIE_PHY_CONTROL,
			   PMU_PCIE_PHY_ISOLATION_OFF, PMU_PCIE_PHY_ISOLATION_OFF);

	/* "phy all power down clear" */
	pcs_update(ep, PCS_REFCLK_OUT_CTRL0, PCS_REFCLK_OUT_PD0, 0);
	pcs_update(ep, PCS_REFCLK_OUT_CTRL1, PCS_REFCLK_OUT_PD1, 0);
	writel(0xc0, ep->pma_base + PMA_CMN_PWRDN);
	writel(0x7e, ep->pma_base + PMA_TRSV_PWRDN);
}

static void exynos9820_pcie_phy_power_off(struct exynos9820_pcie *ep)
{
	/* "phy all power down" */
	writel(0xfe, ep->pma_base + PMA_TRSV_PWRDN);
	writel(0xc1, ep->pma_base + PMA_CMN_PWRDN);
	pcs_update(ep, PCS_REFCLK_OUT_CTRL0, PCS_REFCLK_OUT_PD0,
		   PCS_REFCLK_OUT_PD0);
	pcs_update(ep, PCS_REFCLK_OUT_CTRL1, PCS_REFCLK_OUT_PD1,
		   PCS_REFCLK_OUT_PD1);
}

static void exynos9820_pcie_phy_config(struct exynos9820_pcie *ep)
{
	unsigned int val;
	int i;

	/* SYSREG: PCS high speed, link 0 / lane 0 enable */
	regmap_update_bits(ep->sysreg, SYSREG_PCIE_PHY_CTRL0,
			   SYSREG_PCS_HIGH_SPEED, SYSREG_PCS_HIGH_SPEED);
	regmap_read(ep->sysreg, SYSREG_PCIE_PHY_CTRL1, &val);
	val &= ~(0xf << 4);
	val &= ~(0xf << 2);
	val |= 0x3 << 2;
	val &= ~BIT(1);
	regmap_write(ep->sysreg, SYSREG_PCIE_PHY_CTRL1, val);
	regmap_update_bits(ep->sysreg, SYSREG_PCIE_PHY_CTRL1,
			   SYSREG_PCS_LANE0_ENABLE, SYSREG_PCS_LANE0_ENABLE);

	/* PCS global reset */
	exynos9820_pcie_pulse_reset(ep, PCIE_PCS_G_RST, 10);

	/* PMA common and transceiver blocks */
	for (i = 0; i < ARRAY_SIZE(exynos9820_pcie_pma_cmn); i++)
		writel(exynos9820_pcie_pma_cmn[i],
		       ep->pma_base + PMA_CMN_BASE + i * 4);
	for (i = 0; i < ARRAY_SIZE(exynos9820_pcie_pma_trsv); i++)
		writel(exynos9820_pcie_pma_trsv[i],
		       ep->pma_base + PMA_TRSV_BASE + i * 4);

	/* PCS: tx latency, refclk out control, L1SS timeout */
	writel(0x70, ep->pcs_base + PCS_TX_LATENCY);
	writel(0x87, ep->pcs_base + PCS_REFCLK_OUT_CTRL0);
	writel(0x50, ep->pcs_base + PCS_REFCLK_OUT_CTRL1);
	pcs_update(ep, PCS_L1SS_TIMEOUT, BIT(1) | BIT(4), BIT(4));

	/* MAC reset, then PCS and PMA (CMN) reset */
	exynos9820_pcie_pulse_reset(ep, PCIE_MAC_RST, 10);
	exynos9820_pcie_pulse_reset(ep, PCIE_PCS_PMA_RST, 100);

	/* CDR reset */
	pcs_update(ep, PCS_CDR_CTRL, PCS_CDR_RESET_MASK, PCS_CDR_RESET_MASK);
	udelay(20);
	pcs_update(ep, PCS_CDR_CTRL, PCS_CDR_RESET_MASK,
		   FIELD_PREP(PCS_CDR_RESET_MASK, 0x2));
	pcs_update(ep, PCS_CDR_CTRL, PCS_CDR_RESET_MASK, 0);
}

static void exynos9820_pcie_enable_irqs(struct exynos9820_pcie *ep)
{
	/* INTx (and later link-down) as pulse interrupts; nothing else */
	elbi_writel(ep, IRQ_INTA_ASSERT | IRQ_INTB_ASSERT | IRQ_INTC_ASSERT |
		    IRQ_INTD_ASSERT, PCIE_IRQ_EN_PULSE);
	elbi_writel(ep, 0, PCIE_IRQ_TOE_EN_PULSE2);
	elbi_writel(ep, 0, PCIE_IRQ_TOE_EN_LEVEL);
	elbi_writel(ep, 0, PCIE_IRQ_EN_LEVEL);
	elbi_writel(ep, 0, PCIE_IRQ_EN_SPECIAL);
}

static irqreturn_t exynos9820_pcie_irq_handler(int irq, void *arg)
{
	struct exynos9820_pcie *ep = arg;
	u32 val;

	val = elbi_readl(ep, PCIE_IRQ_PULSE);
	elbi_writel(ep, val, PCIE_IRQ_PULSE);

	if (val & IRQ_LINK_DOWN)
		dev_err(ep->pci.dev, "link down (pulse status 0x%08x)\n", val);

	/* INTx is shared with the endpoint driver's handler on the same line */
	return IRQ_HANDLED;
}

static int exynos9820_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos9820_pcie *ep = to_exynos9820_pcie(pci);
	u8 pcie_cap;
	u32 val;

	/*
	 * Mark the controller's AXI masters as shareable so that DMA is
	 * coherent with the CPU caches, but only when the DT node carries
	 * dma-coherent; otherwise keep the transactions non-shareable and let
	 * the DMA API maintain the caches.
	 */
	regmap_update_bits(ep->sysreg, SYSREG_PCIE_SHARABILITY,
			   SYSREG_PCIE_SHARABLE_MASK,
			   dev_is_dma_coherent(pci->dev) ?
			   SYSREG_PCIE_SHARABLE_MASK : 0);

	exynos9820_pcie_phy_power_on(ep);
	exynos9820_pcie_rx_elecidle(ep, true);

	/* Soft core reset */
	elbi_writel(ep, 0, PCIE_SOFT_CORE_RESET);
	udelay(20);
	elbi_writel(ep, 1, PCIE_SOFT_CORE_RESET);

	/* Release PERST# and give the endpoint time to come out of reset */
	gpiod_set_value_cansleep(ep->perst, 0);
	usleep_range(18000, 20000);

	/* L1 exit request in hardware mode, NAK control, manual linkdown reset */
	elbi_update(ep, PCIE_APP_REQ_EXIT_L1_MODE, 0,
		    APP_REQ_EXIT_L1_MODE_HW | L1_REQ_NAK_CONTROL_MASTER);
	elbi_writel(ep, PCIE_LINKDOWN_RST_MANUAL, PCIE_LINKDOWN_RST_CTRL_SEL);

	/* No Q-channel clock gating in any link state */
	elbi_update(ep, PCIE_QCH_SEL, CLOCK_GATING_PMU_MASK |
		    CLOCK_GATING_APB_MASK | CLOCK_GATING_AXI_MASK, 0);

	exynos9820_pcie_phy_config(ep);

	/* Enable bus numbering */
	elbi_update(ep, PCIE_SW_WAKE, PCIE_BUS_NUM_DISABLE, 0);

	/*
	 * Root complex extras not covered by dw_pcie_setup_rc(): the auxiliary
	 * clock frequency (26 MHz oscclk) and the L1 substate timing.
	 */
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, PCIE_AUX_CLK_FREQ_OFF, PCIE_AUX_CLK_FREQ_26MHZ);
	dw_pcie_writel_dbi(pci, PCIE_L1_SUBSTATES_OFF, PCIE_L1_SUB_VAL);
	pcie_cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	val = dw_pcie_readl_dbi(pci, pcie_cap + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_L1EL;
	val |= FIELD_PREP(PCI_EXP_LNKCAP_L1EL, 0x7);	/* > 64 us */
	dw_pcie_writel_dbi(pci, pcie_cap + PCI_EXP_LNKCAP, val);
	dw_pcie_dbi_ro_wr_dis(pci);

	exynos9820_pcie_enable_irqs(ep);

	return 0;
}

static void exynos9820_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos9820_pcie *ep = to_exynos9820_pcie(pci);

	elbi_writel(ep, 0, PCIE_IRQ_EN_PULSE);
	gpiod_set_value_cansleep(ep->perst, 1);
	exynos9820_pcie_phy_power_off(ep);
}

/*
 * INTx only for now: the ELBI routes MSI to the same interrupt line, which
 * would need a shared handler calling dw_handle_msi_irq(). Providing a
 * msi_init callback keeps the DesignWare core from installing its own MSI
 * controller on our interrupt.
 */
static int exynos9820_pcie_msi_init(struct dw_pcie_rp *pp)
{
	return 0;
}

static const struct dw_pcie_host_ops exynos9820_pcie_host_ops = {
	.init = exynos9820_pcie_host_init,
	.deinit = exynos9820_pcie_host_deinit,
	.msi_init = exynos9820_pcie_msi_init,
};

static int exynos9820_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos9820_pcie *ep = to_exynos9820_pcie(pci);

	exynos9820_pcie_rx_elecidle(ep, false);
	elbi_writel(ep, 1, PCIE_APP_LTSSM_ENABLE);

	return 0;
}

static void exynos9820_pcie_stop_link(struct dw_pcie *pci)
{
	struct exynos9820_pcie *ep = to_exynos9820_pcie(pci);

	elbi_writel(ep, 0, PCIE_APP_LTSSM_ENABLE);
}

static enum dw_pcie_ltssm exynos9820_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct exynos9820_pcie *ep = to_exynos9820_pcie(pci);

	return FIELD_GET(PCIE_ELBI_LTSSM_MASK,
			 elbi_readl(ep, PCIE_ELBI_RDLH_LINKUP));
}

static bool exynos9820_pcie_link_up(struct dw_pcie *pci)
{
	enum dw_pcie_ltssm state = exynos9820_pcie_get_ltssm(pci);

	/* Recovery, L0, L0s, L1 and L2 all count as "link established" */
	return state >= DW_PCIE_LTSSM_RCVRY_LOCK &&
	       state <= DW_PCIE_LTSSM_L2_IDLE;
}

static const struct dw_pcie_ops dw_pcie_ops = {
	.link_up = exynos9820_pcie_link_up,
	.get_ltssm = exynos9820_pcie_get_ltssm,
	.start_link = exynos9820_pcie_start_link,
	.stop_link = exynos9820_pcie_stop_link,
};

static int exynos9820_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct exynos9820_pcie *ep;
	struct dw_pcie_rp *pp;
	int irq, ret;

	ep = devm_kzalloc(dev, sizeof(*ep), GFP_KERNEL);
	if (!ep)
		return -ENOMEM;

	ep->pci.dev = dev;
	ep->pci.ops = &dw_pcie_ops;
	pp = &ep->pci.pp;

	ep->pma_base = devm_platform_ioremap_resource_byname(pdev, "pma");
	if (IS_ERR(ep->pma_base))
		return PTR_ERR(ep->pma_base);

	ep->pcs_base = devm_platform_ioremap_resource_byname(pdev, "pcs");
	if (IS_ERR(ep->pcs_base))
		return PTR_ERR(ep->pcs_base);

	ep->pmu = syscon_regmap_lookup_by_phandle(np, "samsung,pmu-syscon");
	if (IS_ERR(ep->pmu))
		return dev_err_probe(dev, PTR_ERR(ep->pmu),
				     "failed to get PMU regmap\n");

	ep->sysreg = syscon_regmap_lookup_by_phandle(np, "samsung,sysreg");
	if (IS_ERR(ep->sysreg))
		return dev_err_probe(dev, PTR_ERR(ep->sysreg),
				     "failed to get SYSREG regmap\n");

	/* PERST#: asserted (low) until the host init sequence releases it */
	ep->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ep->perst))
		return dev_err_probe(dev, PTR_ERR(ep->perst),
				     "failed to get reset GPIO\n");

	/* Endpoint power (WL_REG_ON on the Wi-Fi module), optional */
	ep->supply = devm_regulator_get_optional(dev, "vpcie3v3");
	if (IS_ERR(ep->supply)) {
		if (PTR_ERR(ep->supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ep->supply),
					     "failed to get vpcie3v3 supply\n");
		ep->supply = NULL;
	}

	ret = devm_clk_bulk_get_all_enabled(dev, &ep->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	ep->num_clks = ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, exynos9820_pcie_irq_handler,
			       IRQF_SHARED, "exynos9820-pcie", ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	platform_set_drvdata(pdev, ep);

	if (ep->supply) {
		ret = regulator_enable(ep->supply);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable vpcie3v3\n");
	}

	pp->ops = &exynos9820_pcie_host_ops;
	pp->irq = irq;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "failed to initialize host: %d\n", ret);
		goto err_supply;
	}

	return 0;

err_supply:
	if (ep->supply)
		regulator_disable(ep->supply);
	return ret;
}

static void exynos9820_pcie_remove(struct platform_device *pdev)
{
	struct exynos9820_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	if (ep->supply)
		regulator_disable(ep->supply);
}

static const struct of_device_id exynos9820_pcie_of_match[] = {
	{ .compatible = "samsung,exynos9820-pcie", },
	{ },
};
MODULE_DEVICE_TABLE(of, exynos9820_pcie_of_match);

static struct platform_driver exynos9820_pcie_driver = {
	.probe		= exynos9820_pcie_probe,
	.remove		= exynos9820_pcie_remove,
	.driver = {
		.name	= "exynos9820-pcie",
		.of_match_table = exynos9820_pcie_of_match,
	},
};
module_platform_driver(exynos9820_pcie_driver);

MODULE_DESCRIPTION("Samsung Exynos 9820 PCIe host controller driver");
MODULE_LICENSE("GPL");
