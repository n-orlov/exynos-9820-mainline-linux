// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9820 DPP + IDMA channel as a DRM plane.
 *
 * A channel is a DPU_DMA reader (IDMA, fetches the framebuffer) feeding a DPP
 * (format conversion, on this channel type only RGB). DECON maps the channel
 * to one of its windows (WIN_CHMAP); the channel runs when that window is
 * enabled and DECON latches the shadow registers.
 *
 * Register sequences from the vendor cal_9820/dpp_reg.c and Google's GPL
 * exynos_drm_dpp.c for the same IP.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>

#include "exynos9820_drm.h"
#include "exynos9820_dpu_regs.h"

static const u32 dpp_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static inline u32 dma_read(struct exynos9820_dpp *dpp, u32 off)
{
	return readl(dpp->dma_regs + off);
}

static inline void dma_write(struct exynos9820_dpp *dpp, u32 off, u32 val)
{
	writel(val, dpp->dma_regs + off);
}

static inline void dma_update(struct exynos9820_dpp *dpp, u32 off, u32 mask, u32 val)
{
	writel((readl(dpp->dma_regs + off) & ~mask) | (val & mask), dpp->dma_regs + off);
}

static inline u32 dpp_read(struct exynos9820_dpp *dpp, u32 off)
{
	return readl(dpp->regs + off);
}

static inline void dpp_write(struct exynos9820_dpp *dpp, u32 off, u32 val)
{
	writel(val, dpp->regs + off);
}

static inline void dpp_update(struct exynos9820_dpp *dpp, u32 off, u32 mask, u32 val)
{
	writel((readl(dpp->regs + off) & ~mask) | (val & mask), dpp->regs + off);
}

/*
 * DECON channel index -> IDMA/DPP instance (DPU_CH2DMA): GF0, VGRFS, GF1, VGF,
 * VG, VGS. The IDMA register blocks sit at 0x19071000 + (n << 12) in a
 * different order, so the channel follows from the block address.
 */
static int dpp_channel_from_addr(resource_size_t dma_base)
{
	switch ((dma_base >> 12) & 0xf) {
	case 1: return 0;	/* GF0   0x19071000 */
	case 6: return 1;	/* VGRFS 0x19076000 */
	case 2: return 2;	/* GF1   0x19072000 */
	case 5: return 3;	/* VGF   0x19075000 */
	case 3: return 4;	/* VG    0x19073000 */
	case 4: return 5;	/* VGS   0x19074000 */
	default: return -EINVAL;
	}
}

/* ---------------------------------------------------------------------------
 * Channel control
 */

void exynos9820_dpp_reset(struct exynos9820_dpp *dpp)
{
	u32 val;

	dma_update(dpp, IDMA_IRQ, IDMA_IRQ_MASK_ALL | IDMA_IRQ_ENABLE, IDMA_IRQ_MASK_ALL);
	dpp_update(dpp, DPP_IRQ, DPP_IRQ_MASK_ALL | DPP_IRQ_ENABLE, DPP_IRQ_MASK_ALL);
	dma_write(dpp, IDMA_IRQ, dma_read(dpp, IDMA_IRQ) | IDMA_IRQ_PEND_MASK);
	dpp_write(dpp, DPP_IRQ, dpp_read(dpp, DPP_IRQ) | DPP_IRQ_PEND_MASK);
	dma_update(dpp, IDMA_IN_REQ_DEST, 0x3, 0);

	dma_update(dpp, IDMA_ENABLE, IDMA_SRESET, IDMA_SRESET);
	dpp_update(dpp, DPP_ENABLE, DPP_SRSET, DPP_SRSET);
	if (readl_poll_timeout_atomic(dpp->dma_regs + IDMA_ENABLE, val, !(val & IDMA_SRESET), 10, 2000) ||
	    readl_poll_timeout_atomic(dpp->regs + DPP_ENABLE, val, !(val & DPP_SRSET), 10, 2000))
		dev_warn(dpp->dev, "channel reset did not complete (IDMA %#x DPP %#x)\n",
			 dma_read(dpp, IDMA_ENABLE), dpp_read(dpp, DPP_ENABLE));
	dpp->enabled = false;
}

/* dpp_reg_init(): after a reset, before the first frame's parameters */
static void dpp_hw_init(struct exynos9820_dpp *dpp)
{
	/* interrupt lines are not used yet: mask everything, leave the pending bits readable */
	dma_update(dpp, IDMA_IRQ, IDMA_IRQ_MASK_ALL | IDMA_IRQ_ENABLE, IDMA_IRQ_MASK_ALL);
	dma_update(dpp, IDMA_ENABLE, IDMA_SRAM_CLOCK_GATE_EN, 0);
	dma_write(dpp, IDMA_DYNAMIC_GATING_EN, 0);
	dma_update(dpp, IDMA_OUT_CON, IDMA_OUT_FRAME_ALPHA_MASK, IDMA_OUT_FRAME_ALPHA_MASK);
	dma_update(dpp, IDMA_IN_REQ_DEST, 0x3, 0);

	dpp_update(dpp, DPP_IRQ, DPP_IRQ_MASK_ALL | DPP_IRQ_ENABLE, DPP_IRQ_MASK_ALL);
	dpp_update(dpp, DPP_ENABLE, DPP_CLOCK_GATE_MASK, 0);
	dpp_write(dpp, DPP_DYNAMIC_GATING_EN, 0);
	dpp_write(dpp, DPP_LINECNT_CON, DPP_LC_ENABLE);
}

static u32 dpp_idma_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:
		return IDMA_IMG_FORMAT_ARGB8888;
	case DRM_FORMAT_XRGB8888:
	default:
		return IDMA_IMG_FORMAT_XRGB8888;
	}
}

/* ---------------------------------------------------------------------------
 * Plane
 */

static int dpp_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_state->crtc)
		return 0;
	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;
	return drm_atomic_helper_check_plane_state(new_state, crtc_state,
						   DRM_PLANE_NO_SCALING, DRM_PLANE_NO_SCALING,
						   false, true);
}

/*
 * dpp_reg_configure_params(): the whole channel configuration, then the
 * window. A channel that is off is reset and initialised first (Google's
 * dpp_reg_init on enable); a running channel is only reconfigured: its
 * registers are shadowed and DECON latches them at the next frame, while a
 * software reset in the middle of a frame would cut the transfer DECON is
 * waiting for.
 */
void exynos9820_dpp_program(struct exynos9820_dpp *dpp)
{
	const struct exynos9820_dpp_cfg *c = &dpp->cfg;

	if (!dpp->enabled) {
		exynos9820_dpp_reset(dpp);
		dpp_hw_init(dpp);
	}
	dma_write(dpp, IDMA_SRC_OFFSET, WIN_POS(c->src_x, c->src_y));
	dma_write(dpp, IDMA_SRC_SIZE, SIZE_VALUE(c->stride_px, c->lines));
	dma_write(dpp, IDMA_IMG_SIZE, SIZE_VALUE(c->w, c->h));
	dpp_write(dpp, DPP_IMG_SIZE, SIZE_VALUE(c->w, c->h));
	dma_update(dpp, IDMA_IN_CON, IDMA_ROT_MASK | IDMA_AFBC_EN | IDMA_BLOCK_EN, 0);
	dma_write(dpp, IDMA_IN_BASE_ADDR_Y8, lower_32_bits(c->addr));
	dma_write(dpp, IDMA_IN_BASE_ADDR_C8, 0);
	dma_update(dpp, IDMA_IN_CON, IDMA_IMG_FORMAT_MASK,
		   IDMA_IMG_FORMAT(dpp_idma_format(c->fourcc)));
	dpp_update(dpp, DPP_IN_CON, DPP_IN_CON_MASK, 0);
	exynos9820_decon_set_window(dpp->decon, dpp->win, dpp->channel,
				    c->dst_x, c->dst_y, c->w, c->h);
	dpp->enabled = true;
}

static void dpp_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct exynos9820_dpp *dpp = plane_to_dpp(plane);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct exynos9820_dpp_cfg cfg;
	dma_addr_t addr;

	if (!dpp->decon || !fb || !new_state->visible)
		return;

	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	if (WARN_ON_ONCE(upper_32_bits(addr)))
		return;
	cfg = (struct exynos9820_dpp_cfg){
		.addr = addr,
		.fourcc = fb->format->format,
		.src_x = new_state->src.x1 >> 16,
		.src_y = new_state->src.y1 >> 16,
		.stride_px = fb->pitches[0] / fb->format->cpp[0],
		.w = drm_rect_width(&new_state->dst),
		.h = drm_rect_height(&new_state->dst),
		.dst_x = new_state->dst.x1,
		.dst_y = new_state->dst.y1,
	};
	cfg.lines = cfg.src_y + cfg.h;

	/*
	 * A page flip only moves the base address: touch nothing else while
	 * the channel is running. Anything else reprograms the channel.
	 */
	if (dpp->enabled && !memcmp(&cfg.fourcc, &dpp->cfg.fourcc,
				    sizeof(cfg) - offsetof(struct exynos9820_dpp_cfg, fourcc))) {
		if (cfg.addr != dpp->cfg.addr)
			dma_write(dpp, IDMA_IN_BASE_ADDR_Y8, lower_32_bits(cfg.addr));
		dpp->cfg = cfg;
		return;
	}
	dpp->cfg = cfg;
	exynos9820_dpp_program(dpp);
}

static void dpp_plane_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct exynos9820_dpp *dpp = plane_to_dpp(plane);

	if (!dpp->decon)
		return;
	exynos9820_decon_clear_window(dpp->decon, dpp->win);
	/* the channel is reset before its next use, once the window is gone */
	dpp->enabled = false;
}

static const struct drm_plane_helper_funcs dpp_plane_helper_funcs = {
	.atomic_check = dpp_plane_atomic_check,
	.atomic_update = dpp_plane_atomic_update,
	.atomic_disable = dpp_plane_atomic_disable,
};

static const struct drm_plane_funcs dpp_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/* ---------------------------------------------------------------------------
 * Component
 */

/* The DECON that picked this channel creates its plane: primary for its first one. */
int exynos9820_dpp_create_plane(struct exynos9820_dpp *dpp, struct drm_device *drm,
				enum drm_plane_type type)
{
	struct exynos9820_plane *plane;

	plane = drmm_universal_plane_alloc(drm, struct exynos9820_plane, base, 0,
					   &dpp_plane_funcs, dpp_formats, ARRAY_SIZE(dpp_formats),
					   NULL, type, "dpp%u", dpp->channel);
	if (IS_ERR(plane))
		return PTR_ERR(plane);
	plane->dpp = dpp;
	dpp->plane = plane;
	drm_plane_helper_add(&plane->base, &dpp_plane_helper_funcs);
	return 0;
}

static int dpp_bind(struct device *dev, struct device *master, void *data)
{
	struct exynos9820_dpp *dpp = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	struct exynos9820_drm *priv = to_exynos9820_drm(drm);

	if (priv->num_dpps >= EXYNOS9820_MAX_DPPS)
		return -ENOSPC;

	priv->dpps[priv->num_dpps++] = dpp;
	return 0;
}

static void dpp_unbind(struct device *dev, struct device *master, void *data)
{
	struct exynos9820_dpp *dpp = dev_get_drvdata(dev);
	struct exynos9820_drm *priv = to_exynos9820_drm((struct drm_device *)data);
	unsigned int i;

	for (i = 0; i < priv->num_dpps; i++)
		if (priv->dpps[i] == dpp) {
			memmove(&priv->dpps[i], &priv->dpps[i + 1],
				(priv->num_dpps - i - 1) * sizeof(priv->dpps[0]));
			priv->num_dpps--;
			break;
		}
	dpp->plane = NULL;
	dpp->decon = NULL;
}

static const struct component_ops dpp_component_ops = {
	.bind = dpp_bind,
	.unbind = dpp_unbind,
};

static int dpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9820_dpp *dpp;
	struct resource *res;
	int ret;

	dpp = devm_kzalloc(dev, sizeof(*dpp), GFP_KERNEL);
	if (!dpp)
		return -ENOMEM;
	dpp->dev = dev;
	dev_set_drvdata(dev, dpp);

	dpp->regs = devm_platform_ioremap_resource_byname(pdev, "dpp");
	if (IS_ERR(dpp->regs))
		return PTR_ERR(dpp->regs);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no dma register region\n");
	dpp->dma_regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(dpp->dma_regs))
		return PTR_ERR(dpp->dma_regs);
	ret = dpp_channel_from_addr(res->start);
	if (ret < 0)
		return dev_err_probe(dev, ret, "unknown IDMA block %pR\n", res);
	dpp->channel = ret;

	ret = devm_clk_bulk_get_all_enabled(dev, &dpp->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	dpp->nclks = ret;

	dev_info(dev, "DPP channel %u (IDMA %pR)\n", dpp->channel, res);
	return component_add(dev, &dpp_component_ops);
}

static void dpp_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &dpp_component_ops);
}

static const struct of_device_id dpp_of_match[] = {
	{ .compatible = "samsung,exynos9820-dpp" },
	{ }
};
MODULE_DEVICE_TABLE(of, dpp_of_match);

struct platform_driver exynos9820_dpp_driver = {
	.probe = dpp_probe,
	.remove = dpp_remove,
	.driver = {
		.name = "exynos9820-dpp",
		.of_match_table = dpp_of_match,
	},
};
