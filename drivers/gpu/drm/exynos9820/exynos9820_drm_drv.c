// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9820 DPU DRM driver: the component master.
 *
 * DECON_T (CRTC) and the DPP/IDMA channels (planes) are separate devices in
 * the device tree; a virtual platform device collects them (same scheme as
 * drivers/gpu/drm/exynos). The DisplayPort link controller is a drm_bridge
 * found through the DECON's OF graph.
 */

#include <linux/aperture.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "exynos9820_drm.h"

#define DRIVER_NAME "exynos9820-drm"

/*
 * Which DECONs to drive. The default is the DisplayPort one only; bit 0 adds
 * DECON_F, the panel: the driver then takes over the bootloader's scanout
 * (simpledrm is removed) and the panel is a second CRTC of the same device.
 * With DECON_F left alone, simpledrm keeps the panel as before.
 */
unsigned int exynos9820_drm_decon_mask = BIT(2);
module_param_named(decons, exynos9820_drm_decon_mask, uint, 0444);
MODULE_PARM_DESC(decons, "bitmask of DECON instances to drive (default 0x4 = DECON_T/DP; 0x5 adds DECON_F/panel)");

/* bring-up switches for the DP stop/start sequence (see exynos9820_decon.c) */
unsigned int exynos9820_drm_stab = 0xf;
module_param_named(stab, exynos9820_drm_stab, uint, 0644);
MODULE_PARM_DESC(stab, "bit 0: CRTC off before the bridge, bit 1: DECON_T reset after a stop, bit 2: DECON_T reset before an enable, bit 3: DECON_T reset even if it did not stop (default 0xf)");

DEFINE_DRM_GEM_DMA_FOPS(exynos9820_drm_fops);

static const struct drm_driver exynos9820_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &exynos9820_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "exynos9820",
	.desc = "Samsung Exynos 9820 DPU",
	.major = 1,
	.minor = 0,
};

static const struct drm_mode_config_funcs exynos9820_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Enable the CRTC and the bridge before the planes are committed: the DP
 * controller is the timing master, so the stream (link trained, VIDEO_EN)
 * must run before DECON starts pushing frames into the long-hop channel.
 * A blocking commit returns only once its flip event went out, so the next
 * non-blocking commit (a page flip) does not see it pending and fail with
 * EBUSY.
 */
static void exynos9820_drm_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;

	/*
	 * The CRTC goes off before its bridge (Google's DP stop order): DECON's
	 * per-frame stop needs the DP link to keep pulling the frame through
	 * the long-hop channel. With the stream already off the stop times out,
	 * the instant stop leaves DECON_T's output path half drained, and the
	 * next enable shows a shifted or black picture.
	 */
	if (exynos9820_drm_stab & EXYNOS9820_STAB_CRTC_FIRST) {
		drm_atomic_helper_commit_crtc_disable(dev, state);
		drm_atomic_helper_commit_encoder_bridge_disable(dev, state);
		drm_atomic_helper_commit_encoder_bridge_post_disable(dev, state);
	} else {
		drm_atomic_helper_commit_encoder_bridge_disable(dev, state);
		drm_atomic_helper_commit_encoder_bridge_post_disable(dev, state);
		drm_atomic_helper_commit_crtc_disable(dev, state);
	}
	drm_atomic_helper_update_legacy_modeset_state(dev, state);
	drm_atomic_helper_calc_timestamping_constants(state);
	drm_atomic_helper_commit_crtc_set_mode(dev, state);
	drm_atomic_helper_commit_modeset_enables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(dev, state);
	drm_atomic_helper_cleanup_planes(dev, state);
}

static const struct drm_mode_config_helper_funcs exynos9820_mode_config_helpers = {
	.atomic_commit_tail = exynos9820_drm_commit_tail,
};

static int exynos9820_drm_bind(struct device *dev)
{
	struct exynos9820_drm *priv;
	struct drm_device *drm;
	unsigned int i;
	int ret;

	drm = drm_dev_alloc(&exynos9820_drm_driver, dev);
	if (IS_ERR(drm))
		return PTR_ERR(drm);

	priv = kzalloc_obj(*priv);
	if (!priv) {
		ret = -ENOMEM;
		goto err_put;
	}
	priv->drm = drm;
	drm->dev_private = priv;
	dev_set_drvdata(dev, drm);

	ret = drmm_mode_config_init(drm);
	if (ret)
		goto err_free;
	drm->mode_config.min_width = 16;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.funcs = &exynos9820_mode_config_funcs;
	drm->mode_config.helper_private = &exynos9820_mode_config_helpers;

	ret = component_bind_all(dev, drm);
	if (ret)
		goto err_free;

	ret = drm_vblank_init(drm, drm->mode_config.num_crtc);
	if (ret)
		goto err_unbind;

	/*
	 * A DECON that scans out the bootloader's framebuffer takes it over
	 * from simpledrm: remove that device before registering ours, so the
	 * console moves across. Its buffer is left untouched (and reserved);
	 * the panel keeps showing it until our first frame.
	 */
	for (i = 0; i < priv->num_decons; i++) {
		struct exynos9820_decon *decon = priv->decons[i];
		struct resource r;

		if (!decon->cmd_mode || !decon->fb_region ||
		    of_address_to_resource(decon->fb_region, 0, &r))
			continue;
		ret = aperture_remove_conflicting_devices(r.start, resource_size(&r), DRIVER_NAME);
		if (ret)
			dev_warn(dev, "removing the firmware framebuffer at %pR: %d\n", &r, ret);
		else
			dev_info(dev, "took over the firmware framebuffer at %pR\n", &r);
	}

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll;

	drm_client_setup(drm, NULL);
	return 0;

err_poll:
	drm_kms_helper_poll_fini(drm);
err_unbind:
	component_unbind_all(dev, drm);
err_free:
	kfree(priv);
	dev_set_drvdata(dev, NULL);
err_put:
	drm_dev_put(drm);
	return ret;
}

static void exynos9820_drm_unbind(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	drm_dev_unregister(drm);
	drm_kms_helper_poll_fini(drm);
	drm_atomic_helper_shutdown(drm);
	component_unbind_all(dev, drm);
	kfree(drm->dev_private);
	drm->dev_private = NULL;
	dev_set_drvdata(dev, NULL);
	drm_dev_put(drm);
}

static const struct component_master_ops exynos9820_drm_master_ops = {
	.bind = exynos9820_drm_bind,
	.unbind = exynos9820_drm_unbind,
};

static struct platform_driver *const exynos9820_component_drivers[] = {
	&exynos9820_dpp_driver,		/* planes first: the CRTC takes its primary from them */
	&exynos9820_decon_driver,
};

static struct component_match *exynos9820_drm_match_add(struct device *dev)
{
	struct component_match *match = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(exynos9820_component_drivers); i++) {
		struct device_driver *drv = &exynos9820_component_drivers[i]->driver;
		struct device *p = NULL, *d;

		while ((d = platform_find_device_by_driver(p, drv))) {
			u32 id;

			put_device(p);
			/*
			 * platform_find_device_by_driver() matches by compatible,
			 * not by binding: a DECON that the decons mask leaves to
			 * the bootloader never registers a component, and listing
			 * it here would keep the master waiting for ever.
			 */
			if (!of_property_read_u32(d->of_node, "samsung,decon-id", &id) &&
			    !(exynos9820_drm_decon_mask & BIT(id)))
				dev_info(dev, "%s left out (decons=%#x)\n", dev_name(d),
					 exynos9820_drm_decon_mask);
			else
				component_match_add(dev, &match, component_compare_dev, d);
			p = d;
		}
		put_device(p);
	}
	return match ?: ERR_PTR(-ENODEV);
}

static int exynos9820_drm_platform_probe(struct platform_device *pdev)
{
	struct component_match *match;
	int ret;

	/* IDMA base addresses are 32 bit: keep the buffers below 4 GiB */
	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	match = exynos9820_drm_match_add(&pdev->dev);
	if (IS_ERR(match))
		return PTR_ERR(match);

	return component_master_add_with_match(&pdev->dev, &exynos9820_drm_master_ops, match);
}

static void exynos9820_drm_platform_remove(struct platform_device *pdev)
{
	component_master_del(&pdev->dev, &exynos9820_drm_master_ops);
}

static void exynos9820_drm_platform_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	if (drm)
		drm_atomic_helper_shutdown(drm);
}

static struct platform_driver exynos9820_drm_platform_driver = {
	.probe = exynos9820_drm_platform_probe,
	.remove = exynos9820_drm_platform_remove,
	.shutdown = exynos9820_drm_platform_shutdown,
	.driver = {
		.name = DRIVER_NAME,
	},
};

static struct platform_device *exynos9820_drm_pdev;

static int __init exynos9820_drm_init(void)
{
	int ret;

	if (drm_firmware_drivers_only())
		return -ENODEV;

	ret = platform_register_drivers(exynos9820_component_drivers,
					ARRAY_SIZE(exynos9820_component_drivers));
	if (ret)
		return ret;

	ret = platform_driver_register(&exynos9820_drm_platform_driver);
	if (ret)
		goto err_components;

	exynos9820_drm_pdev = platform_device_register_simple(DRIVER_NAME, -1, NULL, 0);
	if (IS_ERR(exynos9820_drm_pdev)) {
		ret = PTR_ERR(exynos9820_drm_pdev);
		goto err_master;
	}
	return 0;

err_master:
	platform_driver_unregister(&exynos9820_drm_platform_driver);
err_components:
	platform_unregister_drivers(exynos9820_component_drivers,
				    ARRAY_SIZE(exynos9820_component_drivers));
	return ret;
}
module_init(exynos9820_drm_init);

static void __exit exynos9820_drm_exit(void)
{
	platform_device_unregister(exynos9820_drm_pdev);
	platform_driver_unregister(&exynos9820_drm_platform_driver);
	platform_unregister_drivers(exynos9820_component_drivers,
				    ARRAY_SIZE(exynos9820_component_drivers));
}
module_exit(exynos9820_drm_exit);

MODULE_DESCRIPTION("Samsung Exynos 9820 DPU DRM driver");
MODULE_LICENSE("GPL");
