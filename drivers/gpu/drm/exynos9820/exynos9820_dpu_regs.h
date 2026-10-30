/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Exynos 9820 DPU registers: DECON (blender + output FIFO) and the
 * DPP/IDMA channels. Names follow the vendor cal_9820/regs-decon.h and
 * regs-dpp.h (also in Google's GPL display module), only what this driver uses.
 */
#ifndef __EXYNOS9820_DPU_REGS_H__
#define __EXYNOS9820_DPU_REGS_H__

#include <linux/bits.h>

/* DECON (per instance; the window registers live in DECON0's space) */
#define GLOBAL_CONTROL				0x0000
#define  GLOBAL_CONTROL_SRESET			BIT(28)
#define  GLOBAL_CONTROL_TEN_BPC_MODE		BIT(20)
#define  GLOBAL_CONTROL_OPERATION_MODE_CMD	BIT(8)
#define  GLOBAL_CONTROL_IDLE_STATUS		BIT(5)
#define  GLOBAL_CONTROL_RUN_STATUS		BIT(4)
#define  GLOBAL_CONTROL_DECON_EN		BIT(1)
#define  GLOBAL_CONTROL_DECON_EN_F		BIT(0)
#define RESOURCE_OCCUPANCY_INFO_0		0x0010
#define RESOURCE_OCCUPANCY_INFO_1		0x0014
#define RESOURCE_OCCUPANCY_INFO_2		0x0018
#define SRAM_SHARE_ENABLE			0x0030
#define  SRAM0_SHARE				BIT(12)
#define  SRAM1_SHARE				BIT(16)
#define  SRAM2_SHARE				BIT(20)
#define  SRAM3_SHARE				BIT(24)
#define INTERRUPT_ENABLE			0x0040
#define  INT_EN_FRAME_DONE			BIT(13)
#define  INT_EN_FRAME_START			BIT(12)
#define  INT_EN_EXTRA				BIT(4)
#define  INT_EN					BIT(0)
#define EXTRA_INTERRUPT_ENABLE			0x0044
#define  INT_EN_RESOURCE_CONFLICT		BIT(8)
#define  INT_EN_TIME_OUT			BIT(4)
#define INTERRUPT_PENDING			0x004c
#define  INT_PEND_FRAME_DONE			BIT(13)
#define  INT_PEND_FRAME_START			BIT(12)
#define  INT_PEND_EXTRA				BIT(4)
#define EXTRA_INTERRUPT_PENDING			0x0050
#define  INT_PEND_RESOURCE_CONFLICT		BIT(8)
#define  INT_PEND_TIME_OUT			BIT(4)
#define SHADOW_REG_UPDATE_REQ			0x0060
#define  SHADOW_REG_UPDATE_REQ_GLOBAL		BIT(31)
#define  SHADOW_REG_UPDATE_REQ_WIN(w)		BIT(w)
#define  SHADOW_REG_UPDATE_REQ_FOR_DECON	GENMASK(5, 0)
#define HW_SW_TRIG_CONTROL			0x0070
#define  HW_TRIG_SEL_MASK			GENMASK(25, 24)	/* 0: TE from DSIM0 */
#define  HW_TRIG_SKIP_MASK			GENMASK(23, 16)
#define  SW_TRIG_EN				BIT(8)
#define  HW_TRIG_MASK_DECON			BIT(4)
#define  HW_TRIG_EN				BIT(0)
#define SCALED_SIZE_CONTROL_0			0x00a0
#define CLOCK_CONTROL_0				0x00f0
#define  CLOCK_CONTROL_0_TE_QACTIVE_PLL_ON	BIT(28)
#define  CLOCK_CONTROL_0_CG_MASK		(0x11111 | BIT(24) | BIT(28))
#define OUTFIFO_SIZE_CONTROL_0			0x0120
#define OUTFIFO_TH_CONTROL_0			0x012c
#define  OUTFIFO_TH_MASK			GENMASK(2, 0)
#define  OUTFIFO_TH_1H				5
#define OUTFIFO_DATA_ORDER_CONTROL		0x0130
#define  OUTFIFO_PIXEL_ORDER_MASK		GENMASK(6, 4)
#define BLENDER_BG_IMAGE_SIZE_0			0x0200
#define DATA_PATH_CONTROL_0			0x0214
#define  WIN_EN_F(w)				BIT((w) * 4)
#define  WIN_MAPCOLOR_EN_F(w)			BIT((w) * 4 + 1)
#define DATA_PATH_CONTROL_1			0x0218
#define  WIN_CHMAP_MASK(w)			GENMASK((w) * 4 + 2, (w) * 4)
#define  WIN_CHMAP(w, ch)			((ch) << ((w) * 4))
#define DATA_PATH_CONTROL_2			0x0230
#define  COMP_OUTIF_PATH_MASK			GENMASK(7, 0)
#define  COMP_OUTIF_PATH_DSIMIF0		BIT(0)
#define  COMP_OUTIF_PATH_DPIF			BIT(3)
#define  COMP_OUTIF_PATH_DSC0			BIT(4)
#define  COMP_OUTIF_PATH_DSC1			BIT(5)
#define  COMP_OUTIF_PATH_DSCC			BIT(7)
#define DSIM_CONNECTION_CONTROL			0x0250	/* DECON0 space: which DECON feeds DSIM0 */
#define  DSIM_CONNECTION_SEL_DSIM0_MASK		GENMASK(2, 0)
#define DP_CONNECTION_CONTROL			0x0270
#define  DP_CONNECTION_SEL_DP0_MASK		GENMASK(2, 0)
#define  SIZE_VALUE(w, h)			(((h) << 16) | (w))

/* windows: in DECON0's register space, one 0x30 block per window */
#define WIN_OFFSET(w)				(0x1000 + (w) * 0x30)
#define WIN_CONTROL_0				0x00
#define  WIN_ALPHA1_F(a)			((a) << 24)
#define  WIN_ALPHA0_F(a)			((a) << 16)
#define  WIN_FUNC_F_COPY			(1 << 8)
#define  WIN_SRESET				BIT(4)
#define  WIN_ALPHA_MULT_SRC_SEL_AF		2
#define WIN_CONTROL_1				0x04
#define WIN_START_POSITION			0x08
#define WIN_END_POSITION			0x0c
#define WIN_COLORMAP_0				0x10
#define WIN_COLORMAP_1				0x14
#define WIN_START_TIME_CONTROL			0x18
#define  WIN_POS(x, y)				(((y) << 16) | (x))

/* SYSREG_DPU (syscon) */
#define DISP_DPU_TE_QACTIVE_PLL_EN		0x1010

/* IDMA (DPU_DMA channel) */
#define IDMA_ENABLE				0x0000
#define  IDMA_SRESET				BIT(24)
#define  IDMA_SRAM_CLOCK_GATE_EN		BIT(9)
#define  IDMA_OP_STATUS				BIT(2)
#define IDMA_IRQ				0x0004
#define  IDMA_IRQ_PEND_MASK			GENMASK(25, 16)
#define  IDMA_RECOVERY_START_IRQ		BIT(22)
#define  IDMA_CONFIG_ERROR			BIT(21)
#define  IDMA_READ_SLAVE_ERROR			BIT(19)
#define  IDMA_DEADLOCK_IRQ			BIT(17)
#define  IDMA_FRAME_DONE_IRQ			BIT(16)
#define  IDMA_IRQ_MASK_ALL			GENMASK(10, 1)
#define  IDMA_FRAME_DONE_MASK			BIT(1)
#define  IDMA_IRQ_ENABLE			BIT(0)
#define IDMA_IN_CON				0x0008
#define  IDMA_IMG_FORMAT_MASK			GENMASK(16, 11)
#define  IDMA_IMG_FORMAT(f)			((f) << 11)
#define  IDMA_IMG_FORMAT_ARGB8888		0	/* bytes B, G, R, A: DRM ARGB8888 */
#define  IDMA_IMG_FORMAT_XRGB8888		4	/* bytes B, G, R, X: DRM XRGB8888 */
#define  IDMA_ROT_MASK				GENMASK(10, 8)
#define  IDMA_AFBC_EN				BIT(7)
#define  IDMA_BLOCK_EN				BIT(3)
#define IDMA_OUT_CON				0x000c
#define  IDMA_OUT_FRAME_ALPHA_MASK		GENMASK(31, 24)
#define IDMA_SRC_SIZE				0x0010
#define IDMA_SRC_OFFSET				0x0014
#define IDMA_IMG_SIZE				0x0018
#define IDMA_IN_BASE_ADDR_Y8			0x0040
#define IDMA_IN_BASE_ADDR_C8			0x0044
#define IDMA_DYNAMIC_GATING_EN			0x0058
#define IDMA_IN_REQ_DEST			0x0068
#define IDMA_CFG_ERR_STATE			0x0870

/* DPP (per channel) */
#define DPP_ENABLE				0x0000
#define  DPP_SRSET				BIT(24)
#define  DPP_CLOCK_GATE_MASK			GENMASK(10, 8)
#define  DPP_OP_STATUS				BIT(2)
#define DPP_IRQ					0x0004
#define  DPP_IRQ_PEND_MASK			(BIT(21) | BIT(16))
#define  DPP_CONFIG_ERROR			BIT(21)
#define  DPP_FRAME_DONE_IRQ			BIT(16)
#define  DPP_IRQ_MASK_ALL			(BIT(6) | BIT(1))
#define  DPP_FRAME_DONE_MASK			BIT(1)
#define  DPP_IRQ_ENABLE				BIT(0)
#define DPP_IN_CON				0x0008
#define  DPP_IN_CON_MASK			GENMASK(3, 0)
#define DPP_IMG_SIZE				0x0018
#define DPP_DYNAMIC_GATING_EN			0x0a54
#define DPP_LINECNT_CON				0x0d00
#define  DPP_LC_ENABLE				BIT(0)
#define DPP_CFG_ERR_STATE			0x0d08

#endif /* __EXYNOS9820_DPU_REGS_H__ */
