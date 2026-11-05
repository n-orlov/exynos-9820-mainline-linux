// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9820 DisplayPort link controller (SST1, AUX, PCS) as a DRM
 * bridge: software link training through drm_dp_aux, a video stream from
 * DECON_T through the long-hop channel, and the controller's built-in
 * colour-bar generator for bring-up.
 *
 * The PHY is the DP half of the USB/DP combo PHY (phy-exynos5-usbdrd.c,
 * cell 1 of the exynos9820 variant). HPD, orientation and the pin assignment
 * come from the Type-C side: the bridge is a Type-C orientation switch and
 * mode switch ("mux") of the USB-C connector, fed by the port driver and the
 * DisplayPort alternate mode driver (typec_displayport). The sysfs knobs stay
 * for bring-up without a port driver.
 *
 * Register sequences follow the vendor driver (dpu20/cal_9820/displayport_reg.c,
 * LineageOS android_kernel_samsung_exynos9820) and Google's GPL exynos_drm_dp.c
 * + cal_9865/dp_reg.c, which drive the same IP.
 */

#include <linux/clk.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-dp.h>
#include <linux/platform_device.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_print.h>

#include "exynos9820_dp_regs.h"

static unsigned int max_rate_khz = 270000;
module_param(max_rate_khz, uint, 0444);
MODULE_PARM_DESC(max_rate_khz, "highest link rate to train (162000, 270000, 540000)");

static unsigned int max_lanes = 4;
module_param(max_lanes, uint, 0444);
MODULE_PARM_DESC(max_lanes, "highest lane count to train (the pin assignment caps it)");

static bool cea_range;
module_param(cea_range, bool, 0644);
MODULE_PARM_DESC(cea_range, "send CEA (limited) instead of VESA (full) range");

/*
 * A stream that is switched off and on again keeps the SST1 block's state:
 * after DECON_T was stopped while the link still pulled (or the other way
 * round) the mapper FIFO underflows for good and the picture stays black or
 * shifted until the controller is reset. The vendor driver never re-enables
 * a stream without its reg_init (software reset) in between.
 */
static unsigned int stream_reset = 2;
module_param(stream_reset, uint, 0644);
MODULE_PARM_DESC(stream_reset, "before a stream is re-enabled: 0 nothing, 1 cycle SST1_VIDEO_FUNC_EN, 2 link software reset + retrain, 3 full power cycle");

/* bring-up and recovery tests: make the next N trainings fail as clock recovery would */
static unsigned int fail_training;
module_param(fail_training, uint, 0644);
MODULE_PARM_DESC(fail_training, "debug: fail the next N link trainings");

struct exynos9820_dp_link {
	unsigned int rate_khz;
	unsigned int lanes;
	bool enhanced;
	bool trained;
	u8 swing[4];
	u8 pre[4];
};

/*
 * Retrains after a failed training, with a modeset of the CRTC from the
 * kernel each time: after 1, 2, 4, 8 and 16 s. Then the connector's link
 * status goes BAD with a hotplug event, and only a new HPD, an IRQ_HPD that
 * reports a lost link, a replug or a modeset from userspace tries again.
 */
#define DP_RETRAIN_MAX		5

struct exynos9820_dp {
	struct device *dev;
	void __iomem *regs;
	struct clk_bulk_data clks[2];
	struct phy *phy;
	struct gpio_desc *aux_oe_gpio;
	struct gpio_desc *sbu_sel_gpio;
	struct gpio_desc *orient_gpio;

	struct drm_bridge bridge;
	struct drm_dp_aux aux;
	struct typec_switch_dev *typec_sw;
	struct typec_mux_dev *typec_mux;

	struct mutex lock;		/* hardware and the state below */
	struct work_struct hpd_work;
	struct work_struct notify_work;	/* hotplug to DRM, never from the Type-C path */
	struct delayed_work retrain_work;

	/* requested through the Type-C switches or sysfs */
	bool hpd_req;
	int orientation_override;	/* -1 auto (switch, then GPIO), 0 normal, 1 reverse */
	enum typec_orientation typec_orientation;	/* from the orientation switch */
	char pin;			/* 'A'..'F' */

	/* current state */
	bool powered;
	enum typec_orientation orientation;
	enum drm_connector_status status;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	struct exynos9820_dp_link link;
	bool video_on;
	bool stream_used;	/* a stream ran since the last reset: reset before the next one */
	bool bist_on;
	unsigned int train_failures;	/* in a row; a fresh HPD clears them */
	bool link_failed;	/* the last enable did not train: the stream is a placeholder */
	bool link_bad_sent;	/* link status BAD and a hotplug sent for this run of failures */
	struct drm_crtc *crtc;	/* of the last enable, for the retrain modeset */
	struct drm_connector *connector;
	struct drm_display_mode mode;
};

static const struct drm_display_mode bist_modes[] = {
	{ DRM_MODE("1280x720", DRM_MODE_TYPE_DRIVER, 74250, 1280, 1390, 1430,
		   1650, 0, 720, 725, 730, 750, 0,
		   DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC) },
	{ DRM_MODE("1920x1080", DRM_MODE_TYPE_DRIVER, 148500, 1920, 2008, 2052,
		   2200, 0, 1080, 1084, 1089, 1125, 0,
		   DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC) },
};

static inline struct exynos9820_dp *bridge_to_dp(struct drm_bridge *bridge)
{
	return container_of(bridge, struct exynos9820_dp, bridge);
}

static inline struct exynos9820_dp *aux_to_dp(struct drm_dp_aux *aux)
{
	return container_of(aux, struct exynos9820_dp, aux);
}

static inline u32 dp_read(struct exynos9820_dp *dp, u32 off)
{
	return readl(dp->regs + off);
}

static inline void dp_write(struct exynos9820_dp *dp, u32 off, u32 val)
{
	writel(val, dp->regs + off);
}

static inline void dp_update(struct exynos9820_dp *dp, u32 off, u32 mask, u32 val)
{
	writel((readl(dp->regs + off) & ~mask) | (val & mask), dp->regs + off);
}

static unsigned int dp_pin_lanes(char pin)
{
	switch (pin) {
	case 'A':
	case 'C':
	case 'E':
		return 4;
	default:
		return 2;
	}
}

/* ---------------------------------------------------------------------------
 * Power, PHY, SBU switch
 */

static enum typec_orientation dp_get_orientation(struct exynos9820_dp *dp)
{
	if (dp->orientation_override >= 0)
		return dp->orientation_override ? TYPEC_ORIENTATION_REVERSE :
						  TYPEC_ORIENTATION_NORMAL;
	/*
	 * "Normal" in this driver (lane map, SBU switch polarity) is the
	 * vendor's dp_sw_sel = 1, which the CCIC asserts for CC2, i.e. the
	 * Type-C "reverse" orientation. Verified on the S10: CC2 active, the
	 * usb_con_sel GPIO high, DP trained with the "normal" lane map.
	 */
	if (dp->typec_orientation != TYPEC_ORIENTATION_NONE)
		return dp->typec_orientation == TYPEC_ORIENTATION_REVERSE ?
		       TYPEC_ORIENTATION_NORMAL : TYPEC_ORIENTATION_REVERSE;
	/*
	 * The CCIC drives this line with the CC orientation. The vendor's
	 * dp_sw_sel = !gpio: 1 means DP on PHY lanes 0-1 ("normal" here).
	 */
	if (dp->orient_gpio)
		return gpiod_get_value_cansleep(dp->orient_gpio) ?
			TYPEC_ORIENTATION_NORMAL : TYPEC_ORIENTATION_REVERSE;
	return TYPEC_ORIENTATION_NORMAL;
}

static void dp_sbu_switch(struct exynos9820_dp *dp, bool on)
{
	if (!on) {
		if (dp->aux_oe_gpio)
			gpiod_set_value_cansleep(dp->aux_oe_gpio, 0);
		return;
	}
	/* sbu_sw_sel = !dp_sw_sel: 1 for the "normal" orientation */
	if (dp->sbu_sel_gpio)
		gpiod_set_value_cansleep(dp->sbu_sel_gpio,
					 dp->orientation == TYPEC_ORIENTATION_NORMAL);
	if (dp->aux_oe_gpio)
		gpiod_set_value_cansleep(dp->aux_oe_gpio, 1);
	msleep(100);
}

static void dp_link_sw_reset(struct exynos9820_dp *dp)
{
	u32 val;

	dp_write(dp, SYSTEM_SW_RESET_CONTROL, SW_RESET);
	readl_poll_timeout_atomic(dp->regs + SYSTEM_SW_RESET_CONTROL, val,
				  !(val & SW_RESET), 1, 100);
}

static void dp_set_lane_map(struct exynos9820_dp *dp)
{
	/* logical lane n -> PHY lane: (0,1,3,2) normal, (3,2,0,1) reversed */
	u32 map = dp->orientation == TYPEC_ORIENTATION_NORMAL ? 0x2310 : 0x1023;

	dp_write(dp, PCS_LANE_CONTROL, map);
}

static int dp_wait_pll_lock(struct exynos9820_dp *dp)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(dp->regs + SYSTEM_PLL_LOCK_CONTROL, val,
				 val & PLL_LOCK_STATUS, 10, 5000);
	if (ret)
		dev_err(dp->dev, "link PLL did not lock (%#x)\n", val);
	return ret;
}

static int dp_phy_set_link(struct exynos9820_dp *dp, unsigned int rate_khz,
			   unsigned int lanes)
{
	union phy_configure_opts opts = {
		.dp = {
			.link_rate = rate_khz / 100,
			.lanes = lanes,
			.ssc = 0,
			.set_rate = 1,
			.set_lanes = 1,
		},
	};
	int ret;

	ret = phy_configure(dp->phy, &opts);
	if (ret) {
		dev_err(dp->dev, "phy_configure(rate %u, lanes %u): %d\n",
			rate_khz, lanes, ret);
		return ret;
	}
	return dp_wait_pll_lock(dp);
}

static int dp_phy_set_voltages(struct exynos9820_dp *dp)
{
	union phy_configure_opts opts = {
		.dp = {
			.lanes = dp->link.lanes,
			.set_voltages = 1,
		},
	};
	unsigned int i;

	for (i = 0; i < 4; i++) {
		opts.dp.voltage[i] = dp->link.swing[i];
		opts.dp.pre[i] = dp->link.pre[i];
	}
	return phy_configure(dp->phy, &opts);
}

static void dp_link_functions_on(struct exynos9820_dp *dp)
{
	dp_update(dp, SYSTEM_COMMON_FUNCTION_ENABLE, PCS_FUNC_EN | AUX_FUNC_EN,
		  PCS_FUNC_EN | AUX_FUNC_EN);
	dp_update(dp, SYSTEM_SST1_FUNCTION_ENABLE, SST1_VIDEO_FUNC_EN,
		  SST1_VIDEO_FUNC_EN);
	dp_update(dp, SYSTEM_SW_FUNCTION_ENABLE, SW_FUNC_EN, SW_FUNC_EN);
	dp_write(dp, SYSTEM_IRQ_COMMON_STATUS, ~0u);
	dp_write(dp, SST1_INTERRUPT_STATUS_SET0, ~0u);
	dp_write(dp, SST1_INTERRUPT_STATUS_SET1, ~0u);
	dp_set_lane_map(dp);
}

/* Bring the PHY and the link block up so that AUX works (vendor: reg_init). */
static int dp_power_on(struct exynos9820_dp *dp)
{
	unsigned int lanes = min(dp_pin_lanes(dp->pin), max_lanes);
	int ret;

	if (dp->powered)
		return 0;

	dp->orientation = dp_get_orientation(dp);
	dp_sbu_switch(dp, true);

	ret = phy_set_mode_ext(dp->phy, PHY_MODE_DP, dp->orientation);
	if (ret)
		goto err_sbu;
	ret = phy_init(dp->phy);
	if (ret)
		goto err_sbu;
	ret = phy_power_on(dp->phy);
	if (ret)
		goto err_init;

	dp_link_sw_reset(dp);
	dp_write(dp, SYSTEM_MAIN_LINK_LANE_COUNT, lanes);
	/* the first configure releases the DP resets and locks the link PLL */
	ret = dp_phy_set_link(dp, min(max_rate_khz, 270000U), lanes);
	if (ret)
		goto err_power;
	dp_link_functions_on(dp);

	dp->powered = true;
	dp->stream_used = false;
	dev_info(dp->dev, "powered on: pin %c, %s orientation, %u lanes\n",
		 dp->pin, dp->orientation == TYPEC_ORIENTATION_NORMAL ? "normal" : "reversed",
		 lanes);
	return 0;

err_power:
	phy_power_off(dp->phy);
err_init:
	phy_exit(dp->phy);
err_sbu:
	dp_sbu_switch(dp, false);
	return ret;
}

static void dp_video_stop(struct exynos9820_dp *dp);

static void dp_power_off(struct exynos9820_dp *dp)
{
	if (!dp->powered)
		return;
	dp_video_stop(dp);
	dp_update(dp, SYSTEM_SW_FUNCTION_ENABLE, SW_FUNC_EN, 0);
	phy_power_off(dp->phy);
	phy_exit(dp->phy);
	dp_sbu_switch(dp, false);
	dp->powered = false;
	dp->link.trained = false;
	dev_info(dp->dev, "powered off\n");
}

/* ---------------------------------------------------------------------------
 * AUX channel
 */

static int dp_aux_do_transfer(struct exynos9820_dp *dp, struct drm_dp_aux_msg *msg)
{
	u8 *buf = msg->buffer;
	u32 val;
	int ret;
	unsigned int i;

	dp_update(dp, AUX_REQUEST_CONTROL, REQ_COMM_MASK, REQ_COMM(msg->request & 0xf));
	dp_update(dp, AUX_REQUEST_CONTROL, REQ_ADDR_MASK, REQ_ADDR(msg->address));
	if (msg->size)
		dp_update(dp, AUX_REQUEST_CONTROL, REQ_LENGTH_MASK, msg->size - 1);
	dp_write(dp, AUX_ADDR_ONLY_COMMAND, msg->size ? 0 : ADDR_ONLY_CMD);
	dp_write(dp, AUX_BUFFER_CLEAR, AUX_BUF_CLR);
	dp_update(dp, AUX_COMMAND_CONTROL, DEFER_CTRL_EN, DEFER_CTRL_EN);
	dp_update(dp, AUX_CONTROL, AUX_REPLY_TIMER_MODE_MASK, AUX_REPLY_TIMER_MODE_1800US);

	if (!(msg->request & DP_AUX_I2C_READ) && msg->size)
		for (i = 0; i < msg->size; i++)
			dp_update(dp, AUX_TX_DATA_SET(i), 0xff << (8 * (i % 4)),
				  buf[i] << (8 * (i % 4)));

	dp_write(dp, AUX_TRANSACTION_START, AUX_TRAN_START);
	ret = readl_poll_timeout(dp->regs + AUX_TRANSACTION_START, val,
				 !(val & AUX_TRAN_START), 10, 50000);
	if (ret)
		return -ETIMEDOUT;

	val = dp_read(dp, AUX_MONITOR_1);
	if ((val & AUX_CMD_STATUS_MASK) || dp_read(dp, AUX_MONITOR_2)) {
		dev_dbg(dp->dev, "aux req %#x addr %#x len %zu: monitor %#x/%#x\n",
			msg->request, msg->address, msg->size, val,
			dp_read(dp, AUX_MONITOR_2));
		usleep_range(400, 500);
		return -EIO;
	}

	if ((msg->request & DP_AUX_I2C_READ) && msg->size)
		for (i = 0; i < msg->size; i++)
			buf[i] = dp_read(dp, AUX_RX_DATA_SET(i)) >> (8 * (i % 4));
	return 0;
}

static ssize_t dp_aux_transfer(struct drm_dp_aux *aux, struct drm_dp_aux_msg *msg)
{
	struct exynos9820_dp *dp = aux_to_dp(aux);
	bool native = msg->request & DP_AUX_NATIVE_WRITE;
	int ret = -EIO;
	unsigned int attempt;

	if (msg->size > AUX_DATA_MAX)
		return -E2BIG;

	/*
	 * No dp->lock here: the link training and the HPD work call the DRM DP
	 * helpers with it held. drm_dp_aux serialises transfers itself.
	 */
	if (!READ_ONCE(dp->powered))
		return -ENODEV;

	for (attempt = 0; attempt < 3 && ret; attempt++)
		ret = dp_aux_do_transfer(dp, msg);

	if (ret == -ETIMEDOUT)
		return ret;
	/* the controller reports no reply type: a failed transaction is a NAK */
	if (ret) {
		msg->reply = native ? DP_AUX_NATIVE_REPLY_NACK : DP_AUX_I2C_REPLY_NACK;
		return 0;
	}
	msg->reply = native ? DP_AUX_NATIVE_REPLY_ACK : DP_AUX_I2C_REPLY_ACK;
	return msg->size;
}

/* ---------------------------------------------------------------------------
 * Link training (software, mandatory on this IP)
 */

static void dp_set_training_pattern(struct exynos9820_dp *dp, unsigned int pattern)
{
	dp_update(dp, PCS_TEST_PATTERN_CONTROL, LINK_QUALITY_PATTERN_MASK, 0);
	dp_update(dp, PCS_CONTROL, LINK_TRAINING_PATTERN_MASK,
		  LINK_TRAINING_PATTERN(pattern));
	dp_update(dp, PCS_CONTROL, SCRAMBLE_BYPASS, pattern ? SCRAMBLE_BYPASS : 0);
}

static int dp_write_lane_set(struct exynos9820_dp *dp)
{
	u8 set[4];
	unsigned int i;
	int ret;

	ret = dp_phy_set_voltages(dp);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++) {
		set[i] = (dp->link.pre[i] << DP_TRAIN_PRE_EMPHASIS_SHIFT) |
			 (dp->link.swing[i] << DP_TRAIN_VOLTAGE_SWING_SHIFT);
		if (dp->link.swing[i] == 3)
			set[i] |= DP_TRAIN_MAX_SWING_REACHED;
		if (dp->link.pre[i] == 3)
			set[i] |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;
	}
	ret = drm_dp_dpcd_write(&dp->aux, DP_TRAINING_LANE0_SET, set, dp->link.lanes);
	return ret < 0 ? ret : 0;
}

static void dp_take_adjust(struct exynos9820_dp *dp, const u8 status[DP_LINK_STATUS_SIZE])
{
	unsigned int i;

	for (i = 0; i < dp->link.lanes; i++) {
		dp->link.swing[i] = drm_dp_get_adjust_request_voltage(status, i) >>
				    DP_TRAIN_VOLTAGE_SWING_SHIFT;
		dp->link.pre[i] = drm_dp_get_adjust_request_pre_emphasis(status, i) >>
				  DP_TRAIN_PRE_EMPHASIS_SHIFT;
	}
}

static int dp_train_clock_recovery(struct exynos9820_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];
	u8 last_swing[4];
	unsigned int same = 0, changes = 0, i;
	int ret;

	memset(dp->link.swing, 0, sizeof(dp->link.swing));
	memset(dp->link.pre, 0, sizeof(dp->link.pre));
	dp_set_training_pattern(dp, 1);
	ret = drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
				 DP_TRAINING_PATTERN_1 | DP_LINK_SCRAMBLING_DISABLE);
	if (ret < 0)
		return ret;

	for (;;) {
		ret = dp_write_lane_set(dp);
		if (ret)
			return ret;
		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret < 0)
			return ret;
		if (drm_dp_clock_recovery_ok(status, dp->link.lanes))
			return 0;

		for (i = 0; i < dp->link.lanes; i++)
			if (dp->link.swing[i] != 3)
				break;
		if (i == dp->link.lanes) {
			dev_err(dp->dev, "clock recovery failed at maximum swing: lane status %02x %02x, adjust %02x %02x\n",
				status[0], status[1], status[4], status[5]);
			return -EIO;
		}
		memcpy(last_swing, dp->link.swing, sizeof(last_swing));
		dp_take_adjust(dp, status);
		if (!memcmp(last_swing, dp->link.swing, dp->link.lanes)) {
			if (++same > 4) {
				dev_err(dp->dev, "clock recovery: same swing requested 5 times\n");
				return -EIO;
			}
		} else {
			same = 0;
			if (++changes > 16) {
				dev_err(dp->dev, "clock recovery: too many swing changes\n");
				return -EIO;
			}
		}
	}
}

static int dp_train_channel_eq(struct exynos9820_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];
	unsigned int pattern = drm_dp_tps3_supported(dp->dpcd) ? 3 : 2;
	unsigned int retry;
	int ret;

	dp_set_training_pattern(dp, pattern);
	ret = drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET,
				 pattern | DP_LINK_SCRAMBLING_DISABLE);
	if (ret < 0)
		return ret;

	for (retry = 0; retry < 6; retry++) {
		ret = dp_write_lane_set(dp);
		if (ret)
			return ret;
		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret < 0)
			return ret;
		if (!drm_dp_clock_recovery_ok(status, dp->link.lanes)) {
			dev_err(dp->dev, "channel equalisation: clock recovery lost\n");
			return -EIO;
		}
		if (drm_dp_channel_eq_ok(status, dp->link.lanes))
			return 0;
		dp_take_adjust(dp, status);
	}
	dev_err(dp->dev, "channel equalisation failed\n");
	return -EIO;
}

static int dp_train_at(struct exynos9820_dp *dp, unsigned int rate_khz, unsigned int lanes)
{
	u8 link_cfg[2];
	int ret;

	dp->link.rate_khz = rate_khz;
	dp->link.lanes = lanes;
	dp->link.enhanced = drm_dp_enhanced_frame_cap(dp->dpcd);
	dp->link.trained = false;

	dp_write(dp, SYSTEM_MAIN_LINK_LANE_COUNT, lanes);
	dp_update(dp, SST1_MAIN_CONTROL, ENHANCED_MODE, dp->link.enhanced ? ENHANCED_MODE : 0);
	udelay(60);
	ret = dp_phy_set_link(dp, rate_khz, lanes);
	if (ret)
		return ret;
	dp_set_lane_map(dp);

	link_cfg[0] = drm_dp_link_rate_to_bw_code(rate_khz);
	link_cfg[1] = lanes | (dp->link.enhanced ? DP_LANE_COUNT_ENHANCED_FRAME_EN : 0);
	ret = drm_dp_dpcd_write(&dp->aux, DP_LINK_BW_SET, link_cfg, sizeof(link_cfg));
	if (ret < 0)
		return ret;

	ret = dp_train_clock_recovery(dp);
	if (!ret)
		ret = dp_train_channel_eq(dp);

	dp_set_training_pattern(dp, 0);
	drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET, DP_TRAINING_PATTERN_DISABLE);
	if (ret)
		return ret;

	dp->link.trained = true;
	dev_info(dp->dev, "link trained: %u kHz x%u, swing %u/%u pre %u/%u%s\n",
		 rate_khz, lanes, dp->link.swing[0], dp->link.swing[1],
		 dp->link.pre[0], dp->link.pre[1],
		 dp->link.enhanced ? ", enhanced framing" : "");
	return 0;
}

static int dp_link_up(struct exynos9820_dp *dp)
{
	static const unsigned int rates[] = { 540000, 270000, 162000 };
	unsigned int lanes, i;
	int ret;

	if (dp->link.trained)
		return 0;
	if (!dp->powered)
		return -ENODEV;

	ret = drm_dp_dpcd_writeb(&dp->aux, DP_SET_POWER, DP_SET_POWER_D0);
	if (ret < 0)
		return ret;
	usleep_range(2000, 3000);

	if (fail_training) {
		fail_training--;
		dev_warn(dp->dev, "training failed on purpose (fail_training, %u more)\n",
			 fail_training);
		return -EIO;
	}

	lanes = min3(dp_pin_lanes(dp->pin), max_lanes,
		     (unsigned int)drm_dp_max_lane_count(dp->dpcd));
	if (lanes == 3)
		lanes = 2;
	for (i = 0; i < ARRAY_SIZE(rates); i++) {
		if (rates[i] > max_rate_khz || rates[i] > drm_dp_max_link_rate(dp->dpcd))
			continue;
		ret = dp_train_at(dp, rates[i], lanes);
		if (!ret)
			return 0;
		dev_warn(dp->dev, "training at %u kHz x%u failed (%d)\n", rates[i], lanes, ret);
	}
	return ret ? ret : -EINVAL;
}

/* ---------------------------------------------------------------------------
 * Video stream
 */

static void dp_set_video_config(struct exynos9820_dp *dp, const struct drm_display_mode *mode)
{
	unsigned int pclk = mode->clock, ls = dp->link.rate_khz, lanes = dp->link.lanes;
	u64 num, den, tu;
	u32 integer, frac, thr;
	unsigned int fec;

	dp_update(dp, SST1_VIDEO_CONTROL, DYNAMIC_RANGE_CEA, cea_range ? DYNAMIC_RANGE_CEA : 0);
	dp_update(dp, SST1_VIDEO_CONTROL, BPC_MASK, BPC_8);
	dp_update(dp, SST1_VIDEO_CONTROL, COLOR_FORMAT_MASK, COLOR_FORMAT_RGB);
	dp_update(dp, SST1_VIDEO_CONTROL, HSYNC_POLARITY_NEG | VSYNC_POLARITY_NEG,
		  (mode->flags & DRM_MODE_FLAG_NHSYNC ? HSYNC_POLARITY_NEG : 0) |
		  (mode->flags & DRM_MODE_FLAG_NVSYNC ? VSYNC_POLARITY_NEG : 0));

	dp_write(dp, SST1_VIDEO_HORIZONTAL_TOTAL_PIXELS, mode->htotal);
	dp_write(dp, SST1_VIDEO_VERTICAL_TOTAL_PIXELS, mode->vtotal);
	dp_write(dp, SST1_VIDEO_HORIZONTAL_FRONT_PORCH, mode->hsync_start - mode->hdisplay);
	dp_write(dp, SST1_VIDEO_HORIZONTAL_BACK_PORCH, mode->htotal - mode->hsync_end);
	dp_write(dp, SST1_VIDEO_HORIZONTAL_ACTIVE, mode->hdisplay);
	dp_write(dp, SST1_VIDEO_VERTICAL_FRONT_PORCH, mode->vsync_start - mode->vdisplay);
	dp_write(dp, SST1_VIDEO_VERTICAL_BACK_PORCH, mode->vtotal - mode->vsync_end);
	dp_write(dp, SST1_VIDEO_VERTICAL_ACTIVE, mode->vdisplay);

	/* M/N: the controller is the timing master, pclk derives from the link clock */
	dp_write(dp, SST1_MVID_MASTER_MODE, pclk >> 1);
	dp_write(dp, SST1_NVID_MASTER_MODE, ls);
	dp_update(dp, SST1_MAIN_CONTROL, MVID_MODE_MASTER, MVID_MODE_MASTER);
	dp_write(dp, SST1_MVID_SFR_CONFIGURE, pclk);
	dp_write(dp, SST1_NVID_SFR_CONFIGURE, ls);

	/* transfer unit: active symbols per TU (vendor set_active_symbol, 24 bpp) */
	dp_update(dp, SST1_ACTIVE_SYMBOL_MODE_CONTROL, BIT(0), BIT(0));
	dp_update(dp, SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_OFF, BIT(0), BIT(0));
	dp_update(dp, SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_ON, BIT(0), BIT(0));
	for (fec = 0; fec < 2; fec++) {
		num = (u64)pclk * 24 * 32 * (fec ? 1000 : 1);
		den = (u64)lanes * ls * 8 * (fec ? 976 : 1);
		integer = div64_u64(num, den);
		tu = num - (u64)integer * den;
		frac = div64_u64(tu * 1000000000ULL, den);
		thr = integer <= 2 ? 7 : (integer <= 5 ? 8 : 9);
		if (fec) {
			dp_update(dp, SST1_ACTIVE_SYMBOL_INTEGER_FEC_ON, 0x3f, integer);
			dp_update(dp, SST1_ACTIVE_SYMBOL_FRACTION_FEC_ON, 0x3fffffff, frac);
			dp_update(dp, SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_ON, 0xf, thr);
		} else {
			dp_update(dp, SST1_ACTIVE_SYMBOL_INTEGER_FEC_OFF, 0x3f, integer);
			dp_update(dp, SST1_ACTIVE_SYMBOL_FRACTION_FEC_OFF, 0x3fffffff, frac);
			dp_update(dp, SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_OFF, 0xf, thr);
		}
	}

	dp_update(dp, SST1_VIDEO_MASTER_TIMING_GEN, VIDEO_MASTER_TIME_GEN, VIDEO_MASTER_TIME_GEN);
	dp_update(dp, SST1_MAIN_CONTROL, VIDEO_MODE_MASTER, 0);
	drm_mode_copy(&dp->mode, mode);
}

static int dp_lh_power(struct exynos9820_dp *dp, bool on)
{
	u32 val;
	int ret = 0;

	dp_update(dp, SYSTEM_SST1_FUNCTION_ENABLE, SST1_LH_PWR_ON, on ? SST1_LH_PWR_ON : 0);
	if (on) {
		ret = readl_poll_timeout(dp->regs + SYSTEM_SST1_FUNCTION_ENABLE, val,
					 val & SST1_LH_PWR_ON_STATUS, 10, 10000);
		if (ret)
			dev_warn(dp->dev, "long-hop channel power status not set (%#x)\n", val);
	}
	return ret;
}

/*
 * Start the stream. With @bist the controller's colour-bar generator is the
 * source; otherwise DECON_T's output through the long-hop channel.
 */
static void dp_video_start(struct exynos9820_dp *dp, bool bist)
{
	dp_update(dp, SST1_VIDEO_ENABLE, VIDEO_EN, 0);
	if (bist) {
		dp_update(dp, SST1_VIDEO_BIST_CONTROL, BIST_USER_DATA_EN | CTS_BIST_EN |
			  BIST_TYPE_MASK, BIST_TYPE_COLOR_BAR);
		dp_update(dp, SST1_VIDEO_CONTROL, STRM_VALID_FORCE | STRM_VALID_CTRL,
			  STRM_VALID_FORCE | STRM_VALID_CTRL);
		dp_update(dp, SST1_VIDEO_BIST_CONTROL, BIST_EN, BIST_EN);
	} else {
		dp_update(dp, SST1_VIDEO_BIST_CONTROL, BIST_EN, 0);
		dp_update(dp, SST1_VIDEO_CONTROL, STRM_VALID_FORCE | STRM_VALID_CTRL, 0);
		dp_lh_power(dp, true);
	}
	dp_write(dp, SST1_INTERRUPT_STATUS_SET0, ~0u);
	dp_update(dp, SST1_VIDEO_ENABLE, VIDEO_EN, VIDEO_EN);
	dp->video_on = true;
	dp->bist_on = bist;
	dp->stream_used = true;
}

/* Before a re-enable: the reset that the vendor's reg_init does (see stream_reset). */
static void dp_stream_reset(struct exynos9820_dp *dp)
{
	unsigned int lanes = min(dp_pin_lanes(dp->pin), max_lanes);

	switch (stream_reset) {
	case 1:
		dp_update(dp, SYSTEM_SST1_FUNCTION_ENABLE, SST1_VIDEO_FUNC_EN, 0);
		udelay(10);
		dp_update(dp, SYSTEM_SST1_FUNCTION_ENABLE, SST1_VIDEO_FUNC_EN, SST1_VIDEO_FUNC_EN);
		dp_write(dp, SST1_INTERRUPT_STATUS_SET0, ~0u);
		break;
	case 2:
		dp_link_sw_reset(dp);
		dp_write(dp, SYSTEM_MAIN_LINK_LANE_COUNT, lanes);
		if (dp_phy_set_link(dp, min(max_rate_khz, 270000U), lanes))
			dev_err(dp->dev, "link PLL after the reset\n");
		dp_link_functions_on(dp);
		dp->link.trained = false;
		break;
	case 3:
		dp_power_off(dp);
		if (dp_power_on(dp))
			dev_err(dp->dev, "power on after the stream reset failed\n");
		break;
	default:
		return;
	}
	dev_dbg(dp->dev, "stream reset %u\n", stream_reset);
	dp->stream_used = false;
}

static void dp_video_stop(struct exynos9820_dp *dp)
{
	if (!dp->video_on)
		return;
	dp_update(dp, SST1_VIDEO_ENABLE, VIDEO_EN, 0);
	dp_update(dp, SST1_VIDEO_BIST_CONTROL, BIST_EN, 0);
	dp_update(dp, SST1_VIDEO_CONTROL, STRM_VALID_FORCE | STRM_VALID_CTRL, 0);
	dp_lh_power(dp, false);
	dp->video_on = false;
	dp->bist_on = false;
}

/*
 * After a failed training: run the stream on the untrained link anyway. The
 * controller is the timing master and clocks from its own link PLL, so it
 * keeps pulling DECON_T's pixels; without a puller DECON_T neither starts a
 * frame nor reaches idle when it is stopped, and stays wedged in RUN through
 * every later disable and enable. The sink sees no valid link and stays
 * black until the retrain.
 */
static void dp_placeholder_stream(struct exynos9820_dp *dp, const struct drm_display_mode *mode)
{
	unsigned int lanes = min3(dp_pin_lanes(dp->pin), max_lanes,
				  (unsigned int)drm_dp_max_lane_count(dp->dpcd) ?: 1U);
	unsigned int rate = min(max_rate_khz, 270000U);

	if (lanes == 3)
		lanes = 2;
	dp->link.rate_khz = rate;
	dp->link.lanes = lanes;
	dp->link.trained = false;
	dp_write(dp, SYSTEM_MAIN_LINK_LANE_COUNT, lanes);
	if (dp_phy_set_link(dp, rate, lanes))
		dev_err(dp->dev, "link PLL for the placeholder stream\n");
	dp_set_lane_map(dp);
	dp_set_training_pattern(dp, 0);
	dp_set_video_config(dp, mode);
	dp_video_start(dp, false);
	dev_warn(dp->dev, "placeholder stream on the untrained link: %ux%u, %u kHz x%u\n",
		 mode->hdisplay, mode->vdisplay, rate, lanes);
}

/* ---------------------------------------------------------------------------
 * Hot plug: from the Type-C mode switch (the DisplayPort alternate mode
 * driver), or from sysfs for bring-up
 */

/*
 * A sink IRQ_HPD (or a repeated HPD) while a trained stream runs: if the sink
 * lost clock recovery or equalisation, retrain through a modeset now instead
 * of leaving the screen black. Not while a failed link is being retried: the
 * dock sends an IRQ_HPD after every PHY power cycle, and restarting the count
 * on it would retrain every second for ever instead of backing off.
 */
static void dp_check_link(struct exynos9820_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];

	lockdep_assert_held(&dp->lock);
	if (!dp->video_on || dp->bist_on || dp->link_failed || !dp->link.trained)
		return;
	if (drm_dp_dpcd_read_link_status(&dp->aux, status) < 0)
		return;
	if (drm_dp_channel_eq_ok(status, dp->link.lanes))
		return;
	dev_warn(dp->dev, "sink lost the link (lane status %02x %02x %02x): retrain\n",
		 status[0], status[1], status[2]);
	dp->link_failed = true;
	dp->train_failures = 0;
	dp->link_bad_sent = false;
	mod_delayed_work(system_dfl_wq, &dp->retrain_work, msecs_to_jiffies(100));
}

static void dp_hpd_update(struct exynos9820_dp *dp)
{
	int ret;

	scoped_guard(mutex, &dp->lock) {
		if (dp->hpd_req) {
			ret = dp_power_on(dp);
			if (!ret)
				ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
			if (ret) {
				dev_err(dp->dev, "no sink on HPD: %d\n", ret);
				dp_power_off(dp);
				dp->status = connector_status_disconnected;
			} else {
				dev_info(dp->dev, "sink: DPCD %x.%x, max %u kHz x%u%s\n",
					 dp->dpcd[0] >> 4, dp->dpcd[0] & 0xf,
					 drm_dp_max_link_rate(dp->dpcd),
					 drm_dp_max_lane_count(dp->dpcd),
					 drm_dp_tps3_supported(dp->dpcd) ? ", TPS3" : "");
				dp->status = connector_status_connected;
				dp_check_link(dp);
			}
		} else {
			dp_power_off(dp);
			dp->status = connector_status_disconnected;
			dp->link_failed = false;
		}
	}
	schedule_work(&dp->notify_work);
}

/*
 * drm_bridge_hpd_notify() ends in a probe and, through the fbdev client, a
 * modeset that can wait for flip_done. Called from the Type-C mux it held the
 * max77705 event queue (detach, role and partner updates) for as long as
 * that took: 42 s with a starved DECON. Always from here instead.
 */
static void dp_notify_work(struct work_struct *work)
{
	struct exynos9820_dp *dp = container_of(work, struct exynos9820_dp, notify_work);
	enum drm_connector_status status;

	struct drm_fb_helper *fbh = dp->bridge.dev ? dp->bridge.dev->fb_helper : NULL;
	bool deferred = fbh && fbh->deferred_setup;

	scoped_guard(mutex, &dp->lock)
		status = dp->status;
	drm_bridge_hpd_notify(&dp->bridge, status);

	/*
	 * Nothing is connected at boot, so fbdev defers its setup, and the first
	 * hotplug only creates fb1: fbcon stays on simpledrm's fb0, so nothing
	 * sets a mode on it and the DP stream starts only on the next hotplug
	 * (a sink IRQ_HPD, 10 s later with the dock, or never). Send that
	 * second hotplug now; it probes and modesets fb1.
	 */
	if (deferred && status == connector_status_connected && !fbh->deferred_setup)
		drm_bridge_hpd_notify(&dp->bridge, status);
}

static void dp_hpd_work(struct work_struct *work)
{
	struct exynos9820_dp *dp = container_of(work, struct exynos9820_dp, hpd_work);

	dp_hpd_update(dp);
}

/*
 * Retrain after a failed (or lost) link: a full modeset of the CRTC, so that
 * DECON_T is stopped while the placeholder stream still pulls and the
 * bridge enable trains from a fresh PHY. When the retrains run out, mark the
 * link BAD and send a hotplug: userspace (X, a compositor) sets the mode
 * again, which is one more try, and the link status goes GOOD with it.
 */
static void dp_retrain_work(struct work_struct *work)
{
	struct exynos9820_dp *dp = container_of(to_delayed_work(work), struct exynos9820_dp,
						retrain_work);
	struct drm_device *drm = dp->bridge.dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_connector *connector;
	struct drm_crtc *crtc;
	bool give_up, failed;
	int ret;

	if (!drm)
		return;
	scoped_guard(mutex, &dp->lock) {
		if (!dp->hpd_req || !dp->link_failed || !dp->powered)
			return;
		crtc = dp->crtc;
		connector = dp->connector;
		give_up = dp->train_failures > DP_RETRAIN_MAX;
		if (give_up) {
			if (dp->link_bad_sent)
				return;
			dp->link_bad_sent = true;
		}
	}
	if (!crtc || !connector)
		return;

	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	if (give_up) {
		drm_connector_set_link_status_property(connector, DRM_MODE_LINK_STATUS_BAD);
	} else if (crtc->state->active && connector->state->crtc == crtc) {
		dev_info(dp->dev, "retrain %u of %u\n", max(dp->train_failures, 1U),
			 DP_RETRAIN_MAX);
		ret = drm_atomic_helper_reset_crtc(crtc, &ctx);
	}
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	if (ret)
		dev_err(dp->dev, "retrain modeset: %d\n", ret);

	if (give_up) {
		dev_err(dp->dev, "link down after %u retrains: link status BAD, waiting for a new HPD or modeset\n",
			DP_RETRAIN_MAX);
		drm_kms_helper_hotplug_event(drm);
		return;
	}
	scoped_guard(mutex, &dp->lock)
		failed = dp->link_failed;
	if (!failed)
		dev_info(dp->dev, "link recovered by the retrain\n");
}

/* ---------------------------------------------------------------------------
 * Type-C: orientation switch and mode switch of the USB-C connector
 */

static int dp_typec_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	struct exynos9820_dp *dp = typec_switch_get_drvdata(sw);

	guard(mutex)(&dp->lock);
	dp->typec_orientation = orientation;
	return 0;
}

/*
 * The DisplayPort alternate mode driver reports the negotiated pin assignment
 * as the mux state, with the Status Update / Attention VDO (HPD) as its data,
 * and the safe/USB state when the mode is left. The link is up (or down) when
 * this returns, so detect() is current; DRM hears of it from notify_work,
 * outside the Type-C event path.
 */
static int dp_typec_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct exynos9820_dp *dp = typec_mux_get_drvdata(mux);
	struct typec_displayport_data *data = state->data;
	bool hpd = false;
	char pin = 0;

	if (state->alt && state->alt->svid == USB_TYPEC_DP_SID &&
	    state->mode >= TYPEC_DP_STATE_A && state->mode <= TYPEC_DP_STATE_F) {
		pin = 'A' + (state->mode - TYPEC_DP_STATE_A);
		hpd = data && (data->status & DP_STATUS_HPD_STATE);
	}

	scoped_guard(mutex, &dp->lock) {
		if (pin && pin != dp->pin && dp->powered) {
			/* a new lane configuration needs a fresh PHY bring-up */
			dp_power_off(dp);
			dp->status = connector_status_disconnected;
		}
		if (pin)
			dp->pin = pin;
		if (hpd != dp->hpd_req) {
			dp->train_failures = 0;
			dp->link_bad_sent = false;
		}
		dp->hpd_req = hpd;
		dev_dbg(dp->dev, "typec mux: mode %lu pin %c hpd %d\n", state->mode,
			pin ?: '-', hpd);
	}
	dp_hpd_update(dp);
	return 0;
}

static void dp_typec_unregister(void *data)
{
	struct exynos9820_dp *dp = data;

	typec_mux_unregister(dp->typec_mux);
	typec_switch_unregister(dp->typec_sw);
}

static int dp_typec_register(struct exynos9820_dp *dp)
{
	struct typec_switch_desc sw_desc = {
		.fwnode = dev_fwnode(dp->dev),
		.drvdata = dp,
		.set = dp_typec_sw_set,
	};
	struct typec_mux_desc mux_desc = {
		.fwnode = dev_fwnode(dp->dev),
		.drvdata = dp,
		.set = dp_typec_mux_set,
	};

	if (!IS_ENABLED(CONFIG_TYPEC))
		return 0;

	if (device_property_present(dp->dev, "orientation-switch")) {
		dp->typec_sw = typec_switch_register(dp->dev, &sw_desc);
		if (IS_ERR(dp->typec_sw))
			return dev_err_probe(dp->dev, PTR_ERR(dp->typec_sw),
					     "orientation switch\n");
	}
	if (device_property_present(dp->dev, "mode-switch")) {
		dp->typec_mux = typec_mux_register(dp->dev, &mux_desc);
		if (IS_ERR(dp->typec_mux)) {
			typec_switch_unregister(dp->typec_sw);
			return dev_err_probe(dp->dev, PTR_ERR(dp->typec_mux), "mode switch\n");
		}
	}
	return devm_add_action_or_reset(dp->dev, dp_typec_unregister, dp);
}

/* ---------------------------------------------------------------------------
 * DRM bridge
 */

static int dp_bridge_attach(struct drm_bridge *bridge, struct drm_encoder *encoder,
			    enum drm_bridge_attach_flags flags)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR)) {
		dev_err(dp->dev, "a connector is required\n");
		return -EINVAL;
	}
	dp->aux.drm_dev = bridge->dev;
	return drm_dp_aux_register(&dp->aux);
}

static void dp_bridge_detach(struct drm_bridge *bridge)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);

	drm_dp_aux_unregister(&dp->aux);
}

static enum drm_connector_status dp_bridge_detect(struct drm_bridge *bridge,
						  struct drm_connector *connector)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);

	guard(mutex)(&dp->lock);
	return dp->status;
}

static const struct drm_edid *dp_bridge_edid_read(struct drm_bridge *bridge,
						  struct drm_connector *connector)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);

	scoped_guard(mutex, &dp->lock)
		if (!dp->powered)
			return NULL;
	return drm_edid_read_ddc(connector, &dp->aux.ddc);
}

static enum drm_mode_status dp_bridge_mode_valid(struct drm_bridge *bridge,
						 const struct drm_display_info *info,
						 const struct drm_display_mode *mode)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);
	unsigned int rate, lanes, max_clock;

	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->hdisplay > 4096 || mode->vdisplay > 4096)
		return MODE_BAD;

	scoped_guard(mutex, &dp->lock) {
		rate = min_t(unsigned int, max_rate_khz, drm_dp_max_link_rate(dp->dpcd));
		lanes = min3(dp_pin_lanes(dp->pin), max_lanes,
			     (unsigned int)drm_dp_max_lane_count(dp->dpcd));
	}
	if (!rate || !lanes)
		return MODE_OK;
	/* 8b/10b, 24 bpp, keep a few percent for the TU overhead */
	max_clock = (u64)rate * lanes * 8 / 24 * 95 / 100;
	if ((unsigned int)mode->clock > max_clock)
		return MODE_CLOCK_HIGH;
	return MODE_OK;
}

static void dp_bridge_atomic_enable(struct drm_bridge *bridge, struct drm_atomic_commit *state)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);
	const struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;
	struct drm_crtc *crtc;
	int ret;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (!connector)
		return;
	crtc = drm_atomic_get_new_connector_state(state, connector)->crtc;
	if (!crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	guard(mutex)(&dp->lock);
	dp->crtc = crtc;
	dp->connector = connector;
	if (!dp->powered) {
		dev_err(dp->dev, "enable without a powered link\n");
		return;
	}
	dp_video_stop(dp);
	if (dp->link_failed) {
		/*
		 * The last training failed: start from a fresh PHY and sink
		 * state (the vendor driver resets the PHY before each try).
		 * DECON_T is not started yet, so nothing waits for pixels.
		 */
		dp_power_off(dp);
		msleep(20);
		ret = dp_power_on(dp);
		if (!ret)
			ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
		if (ret) {
			dev_err(dp->dev, "sink gone at the retrain: %d\n", ret);
			dp_power_off(dp);
			dp->status = connector_status_disconnected;
			dp->link_failed = false;
			schedule_work(&dp->notify_work);
			return;
		}
	} else if (dp->stream_used) {
		dp_stream_reset(dp);
	}
	ret = dp_link_up(dp);
	if (ret) {
		/*
		 * Keep the connector connected (HPD is what says whether a sink
		 * is there) and DECON_T fed by a placeholder stream, then retry
		 * with a backoff, see dp_retrain_work().
		 */
		dp->train_failures++;
		dp->link_failed = true;
		dev_err(dp->dev, "link training failed: %d (%u in a row)\n", ret,
			dp->train_failures);
		dp_placeholder_stream(dp, &crtc_state->adjusted_mode);
		if (dp->hpd_req)
			mod_delayed_work(system_dfl_wq, &dp->retrain_work,
					 dp->train_failures > DP_RETRAIN_MAX ? 0 :
					 secs_to_jiffies(1U << (dp->train_failures - 1)));
		return;
	}
	if (dp->link_failed)
		dev_info(dp->dev, "link trained after %u failed tries\n", dp->train_failures);
	dp->train_failures = 0;
	dp->link_failed = false;
	dp->link_bad_sent = false;
	dp_set_video_config(dp, &crtc_state->adjusted_mode);
	dp_video_start(dp, false);
	dev_info(dp->dev, "stream on: %ux%u@%d, pclk %d kHz\n",
		 dp->mode.hdisplay, dp->mode.vdisplay, drm_mode_vrefresh(&dp->mode),
		 dp->mode.clock);
}

static void dp_bridge_atomic_disable(struct drm_bridge *bridge, struct drm_atomic_commit *state)
{
	struct exynos9820_dp *dp = bridge_to_dp(bridge);

	guard(mutex)(&dp->lock);
	dp_video_stop(dp);
	dev_info(dp->dev, "stream off\n");
}

static const struct drm_bridge_funcs dp_bridge_funcs = {
	.attach = dp_bridge_attach,
	.detach = dp_bridge_detach,
	.detect = dp_bridge_detect,
	.edid_read = dp_bridge_edid_read,
	.mode_valid = dp_bridge_mode_valid,
	.atomic_enable = dp_bridge_atomic_enable,
	.atomic_disable = dp_bridge_atomic_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
};

/* ---------------------------------------------------------------------------
 * sysfs: the Type-C side for bring-up without a port driver, plus test knobs
 */

static ssize_t hpd_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", dp->hpd_req);
}

static ssize_t hpd_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock)
		dp->hpd_req = val;
	schedule_work(&dp->hpd_work);
	return count;
}
static DEVICE_ATTR_RW(hpd);

static ssize_t orientation_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);

	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock)
		return sysfs_emit(buf, "%s (%s)\n",
			  dp->orientation_override < 0 ? "auto" :
			  dp->orientation_override ? "reverse" : "normal",
			  dp_get_orientation(dp) == TYPEC_ORIENTATION_NORMAL ? "normal" : "reverse");
}

static ssize_t orientation_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);
	int val;

	if (sysfs_streq(buf, "auto"))
		val = -1;
	else if (sysfs_streq(buf, "normal") || sysfs_streq(buf, "0"))
		val = 0;
	else if (sysfs_streq(buf, "reverse") || sysfs_streq(buf, "1"))
		val = 1;
	else
		return -EINVAL;
	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock)
		dp->orientation_override = val;
	return count;
}
static DEVICE_ATTR_RW(orientation);

static ssize_t pin_assignment_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%c\n", dp->pin);
}

static ssize_t pin_assignment_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);
	char pin = toupper(buf[0]);

	if (pin < 'C' || pin > 'F')
		return -EINVAL;
	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock)
		dp->pin = pin;
	return count;
}
static DEVICE_ATTR_RW(pin_assignment);

static ssize_t link_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);

	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock)
		return sysfs_emit(buf,
				  "powered %d connected %d trained %d failed %d/%u rate %u lanes %u swing %u %u pre %u %u video %d bist %d mode %ux%u@%d\n",
				  dp->powered, dp->status == connector_status_connected,
				  dp->link.trained, dp->link_failed, dp->train_failures,
				  dp->link.rate_khz, dp->link.lanes,
				  dp->link.swing[0], dp->link.swing[1], dp->link.pre[0],
				  dp->link.pre[1], dp->video_on, dp->bist_on, dp->mode.hdisplay,
				  dp->mode.vdisplay,
				  dp->mode.clock ? drm_mode_vrefresh(&dp->mode) : 0);
}
static DEVICE_ATTR_RO(link_status);

/* bring-up: "720p" / "1080p" shows the controller's colour bars, "0" stops the stream */
static ssize_t bist_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct exynos9820_dp *dp = dev_get_drvdata(dev);
	const struct drm_display_mode *mode;
	int ret;

	if (sysfs_streq(buf, "720p"))
		mode = &bist_modes[0];
	else if (sysfs_streq(buf, "1080p"))
		mode = &bist_modes[1];
	else if (sysfs_streq(buf, "0") || sysfs_streq(buf, "off"))
		mode = NULL;
	else
		return -EINVAL;

	scoped_cond_guard(mutex_intr, return -ERESTARTSYS, &dp->lock) {
		if (!mode) {
			dp_video_stop(dp);
			return count;
		}
		if (!dp->powered)
			return -ENODEV;
		dp_video_stop(dp);
		ret = dp_link_up(dp);
		if (ret)
			return ret;
		dp_set_video_config(dp, mode);
		dp_video_start(dp, true);
	}
	return count;
}
static DEVICE_ATTR_WO(bist);

static struct attribute *dp_attrs[] = {
	&dev_attr_hpd.attr,
	&dev_attr_orientation.attr,
	&dev_attr_pin_assignment.attr,
	&dev_attr_link_status.attr,
	&dev_attr_bist.attr,
	NULL
};
ATTRIBUTE_GROUPS(dp);

/* ---------------------------------------------------------------------------
 * Platform driver
 */

static int exynos9820_dp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9820_dp *dp;
	int ret;

	dp = devm_drm_bridge_alloc(dev, struct exynos9820_dp, bridge, &dp_bridge_funcs);
	if (IS_ERR(dp))
		return PTR_ERR(dp);
	dp->dev = dev;
	dp->status = connector_status_disconnected;
	dp->orientation_override = -1;
	dp->typec_orientation = TYPEC_ORIENTATION_NONE;
	dp->pin = 'D';
	ret = devm_mutex_init(dev, &dp->lock);
	if (ret)
		return ret;
	INIT_WORK(&dp->hpd_work, dp_hpd_work);
	INIT_WORK(&dp->notify_work, dp_notify_work);
	INIT_DELAYED_WORK(&dp->retrain_work, dp_retrain_work);
	platform_set_drvdata(pdev, dp);

	dp->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dp->regs))
		return PTR_ERR(dp->regs);

	dp->clks[0].id = "pclk";
	dp->clks[1].id = "gtc";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(dp->clks), dp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "clocks\n");
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(dp->clks), dp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "enabling clocks\n");

	dp->phy = devm_phy_get(dev, "dp");
	if (IS_ERR(dp->phy)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->phy), "dp phy\n");
		goto err_clk;
	}

	dp->aux_oe_gpio = devm_gpiod_get_optional(dev, "aux-oe", GPIOD_OUT_LOW);
	if (IS_ERR(dp->aux_oe_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->aux_oe_gpio), "aux-oe gpio\n");
		goto err_clk;
	}
	dp->sbu_sel_gpio = devm_gpiod_get_optional(dev, "sbu-sel", GPIOD_OUT_LOW);
	if (IS_ERR(dp->sbu_sel_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->sbu_sel_gpio), "sbu-sel gpio\n");
		goto err_clk;
	}
	dp->orient_gpio = devm_gpiod_get_optional(dev, "orientation", GPIOD_IN);
	if (IS_ERR(dp->orient_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(dp->orient_gpio), "orientation gpio\n");
		goto err_clk;
	}

	dp->aux.name = "Exynos 9820 DP AUX";
	dp->aux.dev = dev;
	dp->aux.transfer = dp_aux_transfer;
	drm_dp_aux_init(&dp->aux);

	ret = dp_typec_register(dp);
	if (ret)
		goto err_clk;

	dp->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID | DRM_BRIDGE_OP_HPD;
	dp->bridge.type = DRM_MODE_CONNECTOR_DisplayPort;
	dp->bridge.of_node = dev->of_node;
	ret = devm_drm_bridge_add(dev, &dp->bridge);
	if (ret)
		goto err_clk;

	dev_info(dev, "DP link controller version %#x\n", dp_read(dp, SYSTEM_DEVICE_VERSION));
	return 0;

err_clk:
	clk_bulk_disable_unprepare(ARRAY_SIZE(dp->clks), dp->clks);
	return ret;
}

static void exynos9820_dp_remove(struct platform_device *pdev)
{
	struct exynos9820_dp *dp = platform_get_drvdata(pdev);

	cancel_work_sync(&dp->hpd_work);
	cancel_work_sync(&dp->notify_work);
	cancel_delayed_work_sync(&dp->retrain_work);
	scoped_guard(mutex, &dp->lock)
		dp_power_off(dp);
	clk_bulk_disable_unprepare(ARRAY_SIZE(dp->clks), dp->clks);
}

static const struct of_device_id exynos9820_dp_of_match[] = {
	{ .compatible = "samsung,exynos9820-dp" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos9820_dp_of_match);

static struct platform_driver exynos9820_dp_driver = {
	.probe = exynos9820_dp_probe,
	.remove = exynos9820_dp_remove,
	.driver = {
		.name = "exynos9820-dp",
		.of_match_table = exynos9820_dp_of_match,
		.dev_groups = dp_groups,
	},
};
module_platform_driver(exynos9820_dp_driver);

MODULE_DESCRIPTION("Samsung Exynos 9820 DisplayPort link controller");
MODULE_LICENSE("GPL");
