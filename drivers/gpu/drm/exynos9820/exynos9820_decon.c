// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9820 DECON (display controller) as a DRM CRTC.
 *
 * Only the DisplayPort instance (DECON_T, id 2, video mode, hardware trigger)
 * is handled: it blends the windows into an output FIFO that the DP link
 * controller pulls through the long-hop channel; the DP controller is the
 * timing master, DECON has no timing registers of its own.
 *
 * The six blender windows are one pool shared by the three DECONs and their
 * registers live only in DECON0's address space; DECON0 (the panel, left
 * running by the bootloader) owns window 5 and channel 0, so this driver
 * never touches those and only does read-modify-write on the few DECON0
 * registers the DP path needs.
 *
 * Register sequences from the vendor cal_9820/decon_reg.c and Google's GPL
 * exynos_drm_decon.c for the same IP.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/regmap.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_print.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#include "exynos9820_drm.h"
#include "exynos9820_dpu_regs.h"

/* window 5 belongs to the bootloader's panel path on DECON0 */
#define DECON_FIRST_FREE_WINDOW	4
/* no frame start for this long after an update: DECON has stalled */
#define DECON_STALL_MS		150

static inline u32 decon_read(struct exynos9820_decon *decon, u32 off)
{
	return readl(decon->regs + off);
}

static inline void decon_write(struct exynos9820_decon *decon, u32 off, u32 val)
{
	writel(val, decon->regs + off);
}

static inline void decon_update(struct exynos9820_decon *decon, u32 off, u32 mask, u32 val)
{
	writel((readl(decon->regs + off) & ~mask) | (val & mask), decon->regs + off);
}

static inline void decon0_update(struct exynos9820_decon *decon, u32 off, u32 mask, u32 val)
{
	writel((readl(decon->win_regs + off) & ~mask) | (val & mask), decon->win_regs + off);
}

/* ---------------------------------------------------------------------------
 * Window pool
 */

void exynos9820_decon_set_window(struct exynos9820_decon *decon, unsigned int win,
				 unsigned int channel, unsigned int x, unsigned int y,
				 unsigned int w, unsigned int h)
{
	void __iomem *wr = decon->win_regs + WIN_OFFSET(win);

	writel(WIN_ALPHA1_F(0xff) | WIN_ALPHA0_F(0xff) | WIN_FUNC_F_COPY |
	       WIN_ALPHA_MULT_SRC_SEL_AF, wr + WIN_CONTROL_0);
	writel(WIN_POS(x, y), wr + WIN_START_POSITION);
	writel(WIN_POS(x + w - 1, y + h - 1), wr + WIN_END_POSITION);
	writel(0, wr + WIN_START_TIME_CONTROL);
	writel(0, wr + WIN_COLORMAP_0);
	writel(0, wr + WIN_COLORMAP_1);

	decon_update(decon, DATA_PATH_CONTROL_0, WIN_MAPCOLOR_EN_F(win), 0);
	decon_update(decon, DATA_PATH_CONTROL_1, WIN_CHMAP_MASK(win), WIN_CHMAP(win, channel));
	decon_update(decon, DATA_PATH_CONTROL_0, WIN_EN_F(win), WIN_EN_F(win));
}

void exynos9820_decon_clear_window(struct exynos9820_decon *decon, unsigned int win)
{
	decon_update(decon, DATA_PATH_CONTROL_0, WIN_EN_F(win) | WIN_MAPCOLOR_EN_F(win), 0);
	decon_update(decon, DATA_PATH_CONTROL_1, WIN_CHMAP_MASK(win), 0);
}

/*
 * A DECON in video mode must always have a window: with none it stops
 * producing frames and no later update is latched. Mirror Google's fallback
 * and show the (black) background colour through a colour-map window.
 */
static void decon_set_colormap_window(struct exynos9820_decon *decon, unsigned int win)
{
	void __iomem *wr = decon->win_regs + WIN_OFFSET(win);

	writel(WIN_ALPHA1_F(0xff) | WIN_ALPHA0_F(0xff) | WIN_FUNC_F_COPY |
	       WIN_ALPHA_MULT_SRC_SEL_AF, wr + WIN_CONTROL_0);
	writel(WIN_POS(0, 0), wr + WIN_START_POSITION);
	writel(WIN_POS(decon->width - 1, decon->height - 1), wr + WIN_END_POSITION);
	writel(0, wr + WIN_START_TIME_CONTROL);
	writel(0, wr + WIN_COLORMAP_0);
	writel(0, wr + WIN_COLORMAP_1);

	decon_update(decon, DATA_PATH_CONTROL_1, WIN_CHMAP_MASK(win), 0);
	decon_update(decon, DATA_PATH_CONTROL_0, WIN_MAPCOLOR_EN_F(win) | WIN_EN_F(win),
		     WIN_MAPCOLOR_EN_F(win) | WIN_EN_F(win));
	decon->colormap_on = true;
}

static bool decon_any_plane_enabled(struct exynos9820_decon *decon)
{
	unsigned int i;

	for (i = 0; i < decon->num_planes; i++)
		if (decon->planes[i]->enabled)
			return true;
	return false;
}

/* ---------------------------------------------------------------------------
 * DECON control
 */

static int decon_wait_update_done(struct exynos9820_decon *decon, unsigned int timeout_us)
{
	u32 val;

	return readl_poll_timeout_atomic(decon->regs + SHADOW_REG_UPDATE_REQ, val, !val,
					 10, timeout_us);
}

static int decon_wait_run(struct exynos9820_decon *decon, bool run, unsigned int timeout_us)
{
	u32 val;

	return readl_poll_timeout_atomic(decon->regs + GLOBAL_CONTROL, val,
					 !!(val & GLOBAL_CONTROL_RUN_STATUS) == run, 10, timeout_us);
}

/* decon_reg_init() for the DP output: everything but the start */
static void decon_hw_init(struct exynos9820_decon *decon)
{
	u32 size = SIZE_VALUE(decon->width, decon->height);

	if (decon->sysreg)
		regmap_set_bits(decon->sysreg, DISP_DPU_TE_QACTIVE_PLL_EN, BIT(0));
	decon_update(decon, CLOCK_CONTROL_0, CLOCK_CONTROL_0_CG_MASK, 0);
	decon0_update(decon, CLOCK_CONTROL_0, CLOCK_CONTROL_0_TE_QACTIVE_PLL_ON,
		      CLOCK_CONTROL_0_TE_QACTIVE_PLL_ON);

	/* Google's 8K share for DECON2; DECON0 keeps SRAM0 */
	decon_write(decon, SRAM_SHARE_ENABLE, SRAM2_SHARE | SRAM3_SHARE);
	decon_update(decon, GLOBAL_CONTROL,
		     GLOBAL_CONTROL_OPERATION_MODE_CMD | GLOBAL_CONTROL_TEN_BPC_MODE, 0);
	decon_write(decon, BLENDER_BG_IMAGE_SIZE_0, size);
	decon_write(decon, SCALED_SIZE_CONTROL_0, size);
	decon_update(decon, HW_SW_TRIG_CONTROL, HW_TRIG_EN | HW_TRIG_MASK_DECON,
		     HW_TRIG_EN | HW_TRIG_MASK_DECON);
	decon_update(decon, OUTFIFO_DATA_ORDER_CONTROL, OUTFIFO_PIXEL_ORDER_MASK, 0);
	decon_update(decon, DATA_PATH_CONTROL_2, COMP_OUTIF_PATH_MASK, COMP_OUTIF_PATH_DPIF);
	decon0_update(decon, DP_CONNECTION_CONTROL, DP_CONNECTION_SEL_DP0_MASK, decon->id);
	decon_write(decon, OUTFIFO_SIZE_CONTROL_0, size);
	decon_update(decon, OUTFIFO_TH_CONTROL_0, OUTFIFO_TH_MASK, OUTFIFO_TH_1H);
	decon_update(decon, GLOBAL_CONTROL, GLOBAL_CONTROL_DECON_EN_F, 0);

	decon_write(decon, INTERRUPT_PENDING, INT_PEND_FRAME_DONE | INT_PEND_FRAME_START);
	decon_write(decon, EXTRA_INTERRUPT_PENDING, INT_PEND_RESOURCE_CONFLICT | INT_PEND_TIME_OUT);
	decon_write(decon, EXTRA_INTERRUPT_ENABLE, INT_EN_RESOURCE_CONFLICT | INT_EN_TIME_OUT);
	decon_write(decon, INTERRUPT_ENABLE, INT_EN_FRAME_START | INT_EN_EXTRA | INT_EN);
}

/*
 * Latch a frame: decon_reg_all_win_shadow_update_req() + decon_reg_start().
 * Every frame goes through the global update with DECON_EN(_F) set, as the
 * vendor and Google drivers do. The stall watchdog is armed here and
 * disarmed by the next frame start.
 */
static void decon_hw_commit(struct exynos9820_decon *decon)
{
	int ret;

	decon_update(decon, SHADOW_REG_UPDATE_REQ, SHADOW_REG_UPDATE_REQ_FOR_DECON,
		     SHADOW_REG_UPDATE_REQ_FOR_DECON);
	decon_update(decon, GLOBAL_CONTROL, GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F,
		     GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F);
	decon_update(decon, SHADOW_REG_UPDATE_REQ, SHADOW_REG_UPDATE_REQ_GLOBAL,
		     SHADOW_REG_UPDATE_REQ_GLOBAL);
	if (!decon->running) {
		ret = decon_wait_run(decon, true, 20000);
		if (ret)
			dev_warn(decon->dev, "not running after start (%#x)\n",
				 decon_read(decon, GLOBAL_CONTROL));
		decon->running = true;
	}
	mod_delayed_work(system_dfl_wq, &decon->stall_work, msecs_to_jiffies(DECON_STALL_MS));
}

/* decon_reg_stop(): per-frame stop, instant stop as the fallback */
static void decon_hw_stop(struct exynos9820_decon *decon)
{
	unsigned int i;
	int ret;

	decon_update(decon, GLOBAL_CONTROL, GLOBAL_CONTROL_DECON_EN_F, 0);
	decon_update(decon, SHADOW_REG_UPDATE_REQ, SHADOW_REG_UPDATE_REQ_GLOBAL,
		     SHADOW_REG_UPDATE_REQ_GLOBAL);
	ret = decon_wait_run(decon, false, 40000);
	if (ret) {
		dev_dbg(decon->dev, "per-frame stop timed out, instant stop\n");
		decon_update(decon, GLOBAL_CONTROL,
			     GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F, 0);
		decon_update(decon, SHADOW_REG_UPDATE_REQ, SHADOW_REG_UPDATE_REQ_GLOBAL,
			     SHADOW_REG_UPDATE_REQ_GLOBAL);
		ret = decon_wait_run(decon, false, 40000);
		if (ret)
			dev_err(decon->dev, "still running after instant stop (%#x)\n",
				decon_read(decon, GLOBAL_CONTROL));
	}
	decon_update(decon, GLOBAL_CONTROL, GLOBAL_CONTROL_DECON_EN, 0);

	for (i = 0; i < decon->num_planes; i++)
		exynos9820_decon_clear_window(decon, decon->planes[i]->win);
	decon->colormap_on = false;
	decon_update(decon, SHADOW_REG_UPDATE_REQ,
		     SHADOW_REG_UPDATE_REQ_GLOBAL | SHADOW_REG_UPDATE_REQ_FOR_DECON,
		     SHADOW_REG_UPDATE_REQ_GLOBAL | SHADOW_REG_UPDATE_REQ_FOR_DECON);
	decon_wait_update_done(decon, 20000);

	for (i = 0; i < decon->num_planes; i++)
		exynos9820_dpp_reset(decon->planes[i]);

	decon_write(decon, INTERRUPT_ENABLE, 0);
	decon_write(decon, INTERRUPT_PENDING, INT_PEND_FRAME_DONE | INT_PEND_FRAME_START |
		    INT_PEND_EXTRA);
	decon->running = false;
}

/* Bring a stalled DECON back with the planes' last configuration. */
static void decon_hw_restart(struct exynos9820_decon *decon)
{
	unsigned int i;
	bool any = false;

	decon->restarts++;
	dev_warn(decon->dev, "no frame start after the update (SHADOW %#x, GC %#x, EXTRA %#x): restart %u\n",
		 decon_read(decon, SHADOW_REG_UPDATE_REQ), decon_read(decon, GLOBAL_CONTROL),
		 decon_read(decon, EXTRA_INTERRUPT_PENDING), decon->restarts);
	decon_hw_stop(decon);
	decon_hw_init(decon);
	for (i = 0; i < decon->num_planes; i++) {
		struct exynos9820_dpp *dpp = decon->planes[i];

		if (!dpp->cfg.w)
			continue;
		exynos9820_dpp_program(dpp);
		any = true;
	}
	if (!any)
		decon_set_colormap_window(decon, decon->planes[0]->win);
	decon_hw_commit(decon);
}

static void decon_stall_work(struct work_struct *work)
{
	struct exynos9820_decon *decon = container_of(work, struct exynos9820_decon,
						      stall_work.work);

	/*
	 * Not the modeset locks: a blocking commit holds them while it waits
	 * for the flip event that the stalled DECON will never deliver.
	 */
	guard(mutex)(&decon->hw_lock);
	if (decon->running &&
	    time_after(jiffies, decon->last_frame_start + msecs_to_jiffies(DECON_STALL_MS)))
		decon_hw_restart(decon);
}

static irqreturn_t decon_irq_handler(int irq, void *data)
{
	struct exynos9820_decon *decon = data;
	u32 val = decon_read(decon, INTERRUPT_PENDING), ext;

	if (!val)
		return IRQ_NONE;

	if (val & INT_PEND_FRAME_START) {
		decon_write(decon, INTERRUPT_PENDING, INT_PEND_FRAME_START);
		decon->last_frame_start = jiffies;
		if (decon->crtc)
			drm_crtc_handle_vblank(&decon->crtc->base);
	}
	if (val & INT_PEND_FRAME_DONE)
		decon_write(decon, INTERRUPT_PENDING, INT_PEND_FRAME_DONE);
	if (val & INT_PEND_EXTRA) {
		decon_write(decon, INTERRUPT_PENDING, INT_PEND_EXTRA);
		ext = decon_read(decon, EXTRA_INTERRUPT_PENDING);
		decon_write(decon, EXTRA_INTERRUPT_PENDING, ext);
		if (ext & INT_PEND_RESOURCE_CONFLICT)
			dev_warn_ratelimited(decon->dev, "resource conflict: occupancy %#x %#x %#x\n",
					     decon_read(decon, RESOURCE_OCCUPANCY_INFO_0),
					     decon_read(decon, RESOURCE_OCCUPANCY_INFO_1),
					     decon_read(decon, RESOURCE_OCCUPANCY_INFO_2));
		if (ext & INT_PEND_TIME_OUT)
			dev_warn_ratelimited(decon->dev, "frame time-out\n");
	}
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------------
 * CRTC
 */

static int decon_crtc_enable_vblank(struct drm_crtc *crtc)
{
	/* FRAME_START stays on while DECON runs: it feeds the stall watchdog too */
	return 0;
}

static void decon_crtc_disable_vblank(struct drm_crtc *crtc)
{
}

static const struct drm_crtc_funcs decon_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = decon_crtc_enable_vblank,
	.disable_vblank = decon_crtc_disable_vblank,
};

static enum drm_mode_status decon_crtc_mode_valid(struct drm_crtc *crtc,
						  const struct drm_display_mode *mode)
{
	if (mode->hdisplay > 4096 || mode->vdisplay > 4096)
		return MODE_BAD;
	if (mode->hdisplay & 1)
		return MODE_BAD_HVALUE;
	return MODE_OK;
}

static void decon_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9820_decon *decon = crtc_to_decon(crtc);
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;

	guard(mutex)(&decon->hw_lock);
	if (decon_read(decon, GLOBAL_CONTROL) & GLOBAL_CONTROL_RUN_STATUS) {
		dev_warn(decon->dev, "already running at enable, stopping first\n");
		decon->running = true;
		decon_hw_stop(decon);
	}
	decon->width = mode->hdisplay;
	decon->height = mode->vdisplay;
	decon_hw_init(decon);
	decon->last_frame_start = jiffies;
	dev_info(decon->dev, "enabled for %ux%u\n", decon->width, decon->height);
	drm_crtc_vblank_on(crtc);
}

static void decon_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9820_decon *decon = crtc_to_decon(crtc);
	unsigned int i;

	cancel_delayed_work(&decon->stall_work);
	drm_crtc_vblank_off(crtc);
	scoped_guard(mutex, &decon->hw_lock) {
		if (decon->running)
			decon_hw_stop(decon);
		for (i = 0; i < decon->num_planes; i++)
			decon->planes[i]->enabled = false;
	}

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
	dev_info(decon->dev, "disabled\n");
}

static void decon_crtc_atomic_begin(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9820_decon *decon = crtc_to_decon(crtc);

	/* held until atomic_flush: the planes program the hardware in between */
	mutex_lock(&decon->hw_lock);
	/* the previous frame's registers must have been latched before we touch them */
	if (decon->running && decon_wait_update_done(decon, 40000))
		decon_hw_restart(decon);
}

static void decon_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9820_decon *decon = crtc_to_decon(crtc);

	if (!decon_any_plane_enabled(decon)) {
		if (!decon->colormap_on)
			decon_set_colormap_window(decon, decon->planes[0]->win);
	} else if (decon->colormap_on) {
		/* a plane took the window back and wrote its own enable/chmap */
		decon->colormap_on = false;
	}

	decon_hw_commit(decon);
	mutex_unlock(&decon->hw_lock);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, crtc->state->event);
		else
			drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs decon_crtc_helper_funcs = {
	.mode_valid = decon_crtc_mode_valid,
	.atomic_begin = decon_crtc_atomic_begin,
	.atomic_flush = decon_crtc_atomic_flush,
	.atomic_enable = decon_crtc_atomic_enable,
	.atomic_disable = decon_crtc_atomic_disable,
};

/* ---------------------------------------------------------------------------
 * Component
 */

static int decon_bind(struct device *dev, struct device *master, void *data)
{
	struct exynos9820_decon *decon = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	struct exynos9820_drm *priv = to_exynos9820_drm(drm);
	struct drm_connector *connector;
	struct exynos9820_crtc *crtc;
	unsigned int i;
	int ret;

	if (priv->decon) {
		dev_err(dev, "only one DECON is supported\n");
		return -EBUSY;
	}
	if (!priv->num_dpps) {
		dev_err(dev, "no DPP channel bound\n");
		return -ENODEV;
	}

	decon->num_planes = 0;
	for (i = 0; i < priv->num_dpps && i <= DECON_FIRST_FREE_WINDOW; i++) {
		struct exynos9820_dpp *dpp = priv->dpps[i];

		dpp->win = DECON_FIRST_FREE_WINDOW - i;
		dpp->decon = decon;
		decon->planes[decon->num_planes++] = dpp;
	}

	crtc = drmm_crtc_alloc_with_planes(drm, struct exynos9820_crtc, base,
					   &decon->planes[0]->plane->base, NULL,
					   &decon_crtc_funcs, "decon%u", decon->id);
	if (IS_ERR(crtc))
		return PTR_ERR(crtc);
	crtc->decon = decon;
	decon->crtc = crtc;
	drm_crtc_helper_add(&crtc->base, &decon_crtc_helper_funcs);
	for (i = 0; i < decon->num_planes; i++)
		decon->planes[i]->plane->base.possible_crtcs = drm_crtc_mask(&crtc->base);

	decon->encoder = &crtc->encoder;
	ret = drm_simple_encoder_init(drm, decon->encoder, DRM_MODE_ENCODER_TMDS);
	if (ret)
		return ret;
	decon->encoder->possible_crtcs = drm_crtc_mask(&crtc->base);

	ret = drm_bridge_attach(decon->encoder, decon->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return dev_err_probe(dev, ret, "attaching the DP bridge\n");

	connector = drm_bridge_connector_init(drm, decon->encoder);
	if (IS_ERR(connector))
		return dev_err_probe(dev, PTR_ERR(connector), "bridge connector\n");
	ret = drm_connector_attach_encoder(connector, decon->encoder);
	if (ret)
		return ret;

	priv->decon = decon;
	dev_info(dev, "DECON%u: %u plane(s), window %u first\n", decon->id,
		 decon->num_planes, DECON_FIRST_FREE_WINDOW);
	return 0;
}

static void decon_unbind(struct device *dev, struct device *master, void *data)
{
	struct exynos9820_decon *decon = dev_get_drvdata(dev);
	struct exynos9820_drm *priv = to_exynos9820_drm((struct drm_device *)data);

	cancel_delayed_work_sync(&decon->stall_work);
	scoped_guard(mutex, &decon->hw_lock)
		if (decon->running)
			decon_hw_stop(decon);
	decon->crtc = NULL;
	decon->encoder = NULL;
	priv->decon = NULL;
}

static const struct component_ops decon_component_ops = {
	.bind = decon_bind,
	.unbind = decon_unbind,
};

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9820_decon *decon;
	struct resource *res;
	unsigned int i;
	int ret;

	decon = devm_kzalloc(dev, sizeof(*decon), GFP_KERNEL);
	if (!decon)
		return -ENOMEM;
	decon->dev = dev;
	dev_set_drvdata(dev, decon);
	ret = devm_mutex_init(dev, &decon->hw_lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&decon->stall_work, decon_stall_work);

	ret = of_property_read_u32(dev->of_node, "samsung,decon-id", &decon->id);
	if (ret || decon->id > 2)
		return dev_err_probe(dev, -EINVAL, "samsung,decon-id\n");

	decon->regs = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(decon->regs))
		return PTR_ERR(decon->regs);
	/*
	 * The window pool and the DP connection register are in DECON0's space,
	 * which the panel's bootloader-configured path still uses: map without
	 * claiming the region.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "shared");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no shared register region\n");
	decon->win_regs = devm_ioremap(dev, res->start, resource_size(res));
	if (!decon->win_regs)
		return -ENOMEM;

	decon->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,sysreg");
	if (IS_ERR(decon->sysreg)) {
		if (PTR_ERR(decon->sysreg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "no sysreg: %ld\n", PTR_ERR(decon->sysreg));
		decon->sysreg = NULL;
	}

	decon->aclk = devm_clk_get_optional_enabled(dev, "aclk");
	if (IS_ERR(decon->aclk))
		return dev_err_probe(dev, PTR_ERR(decon->aclk), "aclk\n");

	for (i = 0; i < 3; i++) {
		int irq = platform_get_irq(pdev, i);

		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, decon_irq_handler, 0, dev_name(dev), decon);
		if (ret)
			return dev_err_probe(dev, ret, "irq %u\n", i);
	}

	decon->bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(decon->bridge))
		return dev_err_probe(dev, PTR_ERR(decon->bridge), "output bridge\n");

	if (decon_read(decon, GLOBAL_CONTROL) & GLOBAL_CONTROL_RUN_STATUS)
		dev_warn(dev, "DECON%u is running at probe (%#x)\n", decon->id,
			 decon_read(decon, GLOBAL_CONTROL));

	return component_add(dev, &decon_component_ops);
}

static void decon_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &decon_component_ops);
}

static const struct of_device_id decon_of_match[] = {
	{ .compatible = "samsung,exynos9820-decon" },
	{ }
};
MODULE_DEVICE_TABLE(of, decon_of_match);

struct platform_driver exynos9820_decon_driver = {
	.probe = decon_probe,
	.remove = decon_remove,
	.driver = {
		.name = "exynos9820-decon",
		.of_match_table = decon_of_match,
	},
};
