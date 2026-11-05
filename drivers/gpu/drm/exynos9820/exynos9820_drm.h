/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Exynos 9820 DPU DRM driver: DECON CRTCs + DPP/IDMA planes feeding
 * the DisplayPort bridge (DECON_T) or the DSIM bridge and the panel (DECON_F).
 */
#ifndef __EXYNOS9820_DRM_H__
#define __EXYNOS9820_DRM_H__

#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_plane.h>

#define EXYNOS9820_MAX_DPPS	6
#define EXYNOS9820_MAX_DECONS	3
#define EXYNOS9820_NUM_WINDOWS	6

struct device;
struct drm_bridge;
struct regmap;
struct clk;
struct clk_bulk_data;
struct platform_driver;

struct exynos9820_decon;
struct exynos9820_dpp;

/* DRM objects are allocated by the DRM device; they point back to the hardware */
struct exynos9820_crtc {
	struct drm_crtc base;
	struct drm_encoder encoder;
	struct exynos9820_decon *decon;
};

struct exynos9820_plane {
	struct drm_plane base;
	struct exynos9820_dpp *dpp;
};

/* what the channel currently scans out; replayed after a channel reset */
struct exynos9820_dpp_cfg {
	dma_addr_t addr;
	u32 fourcc;
	unsigned int src_x, src_y, stride_px, lines;
	unsigned int dst_x, dst_y, w, h;
};

struct exynos9820_dpp {
	struct device *dev;
	void __iomem *regs;		/* DPP */
	void __iomem *dma_regs;		/* IDMA */
	unsigned int channel;		/* DECON channel index (WIN_CHMAP) */
	unsigned int win;		/* DECON window, assigned by the CRTC */
	struct clk_bulk_data *clks;
	int nclks;
	struct exynos9820_plane *plane;
	struct exynos9820_decon *decon;
	bool enabled;			/* window enabled, channel programmed */
	struct exynos9820_dpp_cfg cfg;
};

struct exynos9820_decon {
	struct device *dev;
	void __iomem *regs;		/* this instance */
	void __iomem *win_regs;		/* DECON0: the shared window pool + DP connection */
	struct regmap *sysreg;
	struct clk *aclk;
	unsigned int id;
	/*
	 * DECON_F (id 0) drives the DSI panel in command mode: frames go out on
	 * the panel's TE through the hardware trigger, and the bootloader left
	 * it running. It is adopted as it is (DSC, data path, SRAM untouched)
	 * and blanked by masking the trigger, never stopped or re-initialised.
	 */
	bool cmd_mode;
	bool adopted;			/* running at enable: configuration taken over */
	unsigned int first_win;		/* highest window this DECON uses */
	struct exynos9820_crtc *crtc;
	struct drm_encoder *encoder;
	struct drm_bridge *bridge;
	bool running;
	bool colormap_on;
	bool vblank_active;		/* the IRQ may report vblanks to the CRTC */
	unsigned int width, height;
	struct mutex hw_lock;		/* commit (begin..flush, enable, disable) vs the stall work */
	struct delayed_work stall_work;
	unsigned long last_frame_start;	/* jiffies */
	unsigned int restarts;
	unsigned int stall_restarts;	/* restarts since the last frame start */
	/*
	 * Restarts did not bring frames back (video mode, usually no DP pixel
	 * clock after the link went away): the DECON is stopped, commits only
	 * program registers, and flip events complete at once. Cleared by the
	 * next enable.
	 */
	bool starved;
	unsigned int instant_stops;	/* per-frame stops that timed out */
	struct exynos9820_dpp *planes[EXYNOS9820_MAX_DPPS];
	unsigned int num_planes;
	struct device_node *fb_region;	/* the bootloader framebuffer (simpledrm) it takes over */
};

struct exynos9820_drm {
	struct drm_device *drm;
	struct exynos9820_dpp *dpps[EXYNOS9820_MAX_DPPS];
	unsigned int num_dpps;
	struct exynos9820_decon *decons[EXYNOS9820_MAX_DECONS];
	unsigned int num_decons;
};

static inline struct exynos9820_drm *to_exynos9820_drm(struct drm_device *drm)
{
	return drm->dev_private;
}

static inline struct exynos9820_decon *crtc_to_decon(struct drm_crtc *crtc)
{
	return container_of(crtc, struct exynos9820_crtc, base)->decon;
}

static inline struct exynos9820_dpp *plane_to_dpp(struct drm_plane *plane)
{
	return container_of(plane, struct exynos9820_plane, base)->dpp;
}

/* DECON window pool helpers for the planes */
void exynos9820_decon_set_window(struct exynos9820_decon *decon, unsigned int win,
				 unsigned int channel, unsigned int x, unsigned int y,
				 unsigned int w, unsigned int h);
void exynos9820_decon_clear_window(struct exynos9820_decon *decon, unsigned int win);

/* DPP channel control for the CRTC */
int exynos9820_dpp_create_plane(struct exynos9820_dpp *dpp, struct drm_device *drm,
				enum drm_plane_type type);
void exynos9820_dpp_reset(struct exynos9820_dpp *dpp);
void exynos9820_dpp_program(struct exynos9820_dpp *dpp);

/* which DECON instances the driver binds (bit n = DECON n); set from the module parameter */
extern unsigned int exynos9820_drm_decon_mask;
extern unsigned int exynos9820_drm_stab;
#define EXYNOS9820_STAB_CRTC_FIRST	BIT(0)
#define EXYNOS9820_STAB_STOP_RESET	BIT(1)
#define EXYNOS9820_STAB_ENABLE_RESET	BIT(2)
#define EXYNOS9820_STAB_FORCE_RESET	BIT(3)

extern struct platform_driver exynos9820_decon_driver;
extern struct platform_driver exynos9820_dpp_driver;

#endif /* __EXYNOS9820_DRM_H__ */
