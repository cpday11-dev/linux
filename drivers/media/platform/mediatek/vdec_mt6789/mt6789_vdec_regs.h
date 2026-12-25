/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 (Helio G99) VDEC hardware register bank definitions.
 *
 * Single-core direct-MMIO VDEC layout (base 0x16020000, size 0xa000),
 * plus VDEC_SOC_GCON (0x1600f000) and VDEC_GCON (vdecsys 0x1602f000).
 */
#ifndef _MT6789_VDEC_REGS_H_
#define _MT6789_VDEC_REGS_H_

#include <linux/io.h>
#include <linux/regmap.h>

/* Sub-block byte offsets within dev->core (0x16020000) */
#define VDEC_VLD_OFF		0x0000
#define VDEC_VLD_TOP_OFF	0x0800
#define VDEC_MC_OFF		0x1000
#define VDEC_AVC_VLD_OFF	0x2000
#define VDEC_MV_OFF		0x3000
#define VDEC_PP_OFF		0x4000
#define VDEC_MISC_OFF		0x5000
#define VDEC_VP8_VLD2_OFF	0x6800
#define VDEC_VP8_VLD_OFF	0x7800
#define VDEC_HEVC_VLD_OFF	0x8000
#define VDEC_VP9_VLD_OFF	0x8400
#define VDEC_UFO_OFF		0x9800

/* VDEC_SOC_GCON (0x1600f000) */
#define VDEC_SOC_GCON_CKEN	0x000
#define VDEC_SOC_GCON_CTRL	0x0f0

/* VDEC_GCON / vdecsys (0x1602f000) */
#define VDEC_GCON_CKEN		0x000
#define VDEC_GCON_SRAM_CFG	0x018

/* VDEC_MISC (0x16025000) */
#define VDEC_MISC_CTRL		0x004
#define VDEC_MISC_SRAM_EN	0x084
#define VDEC_MISC_IRQ_STATUS	0x0a4
#define VDEC_MISC_IRQ_BIT_DONE	BIT(16)
#define VDEC_MISC_IRQ_CLR_SET	0x11
#define VDEC_MISC_IRQ_CLR_BIT	0x10
#define VDEC_MISC_CRC_CFG	0x0c8
#define VDEC_MISC_BUS_CFG	0x0cc
#define VDEC_MISC_LAT_CFG	0x0ec
#define VDEC_MISC_PP_EN		0x0f0
#define VDEC_MISC_RESET_CTRL	0x0f4
#define VDEC_MISC_DCM_CFG	0x160
#define VDEC_MISC_ERR_MASK	0x178
#define VDEC_MISC_ERR_STATUS	0x19c

/* Common VLD / VLD2 registers (0x16020000 and 0x16026800) */
#define VDEC_VLD_BARREL_CTRL	0x08c
#define VDEC_VLD_RPTR		0x0b0
#define VDEC_VLD_VSTART		0x0b4
#define VDEC_VLD_VEND		0x0b8
#define VDEC_VLD_FETCH_STATUS	0x0e8
#define VDEC_VLD_INPUT_STATUS	0x0f4
#define VDEC_VLD_SOFT_RESET	0x108
#define VDEC_VLD_WPTR		0x110
#define VDEC_VLD_Q_SRAM_ADDR	0x260
#define VDEC_VLD_Q_SRAM_DATA	0x264

/* VDEC_VLD_TOP (0x16020800) */
#define VDEC_VLDTOP_SEG_ID_ADDR	0x03c
#define VDEC_VLDTOP_PIC_CFG	0x05c
#define VDEC_VLDTOP_PIC_MB_SIZE	0x068

/* VDEC_MC (0x16021000) */
#define VDEC_MC_PIC_WIDTH	0x208
#define VDEC_MC_PIC_HEIGHT	0x20c
#define VDEC_MC_PP_ENABLE	0x220
#define VDEC_MC_PP_Y_ADDR	0x224
#define VDEC_MC_PP_C_ADDR	0x228
#define VDEC_MC_PP_MB_WIDTH	0x22c
#define VDEC_MC_PP_FILTER_MODE	0x238
#define VDEC_MC_PP_OUT_ENABLE	0x250
#define VDEC_MC_PP_X_END	0x260
#define VDEC_MC_PP_Y_END	0x264
#define VDEC_MC_REF_LAST_Y	0x3e0
#define VDEC_MC_REF_GOLDEN_Y	0x3e4
#define VDEC_MC_REF_ALTREF_Y	0x3e8
#define VDEC_MC_UFO_EN		0x57c
#define VDEC_MC_DDR_END		0x850
#define VDEC_MC_DDR_START	0x854
#define VDEC_MC_DDR_PROT_EN	0x858
#define VDEC_MC_ARB_CTRL	0x920
#define VDEC_MC_Y_C_OFFSET	0x934
#define VDEC_MC_SRAM_ADDR	0x93c
#define VDEC_MC_SRAM_DATA	0x940
#define VDEC_MC_VP8_VER_CFG	0x97c
#define VDEC_MC_VP8_MB_WIDTH	0x980
#define VDEC_MC_MV_PRED_ADDR	0xa20
#define VDEC_MC_PP_WRAP_ADDR	0xa24

/* VDEC_PP (0x16024000) */
#define VDEC_PP_VP8_CTRL	0x020
#define VDEC_PP_VP8_SEG_LF	0x024
#define VDEC_PP_VP8_REF_DELTA	0x028
#define VDEC_PP_VP8_MODE_DELTA	0x02c

/* VDEC_MV (0x16023000) */
#define VDEC_MV_VP8_SIGN_BIAS	0x2d4

/* VDEC_VP8_VLD (0x16027800) */
#define VDEC_VP8VLD_SHIFT_CH0	0x000
#define VDEC_VP8VLD_LIT_BASE	0x080
#define VDEC_VP8VLD_ENABLE	0x0a4
#define VDEC_VP8VLD_FRAME_CFG	0x0a8
#define VDEC_VP8VLD_MODE_CFG	0x0ac
#define VDEC_VP8VLD_PROBS_CFG	0x0b0
#define VDEC_VP8VLD_TRIG	0x0b8
#define VDEC_VP8VLD_PART_ADDR(i) (0x0c0 + ((i) * 4))
#define VDEC_VP8VLD_PART_SIZE(i) (0x0e0 + ((i) * 4))
#define VDEC_VP8VLD_COEF_ADDR	0x100
#define VDEC_VP8VLD_COEF_DATA	0x104
#define VDEC_VP8VLD_CTX_ADDR	0x108
#define VDEC_VP8VLD_CTX_DATA	0x10c
#define VDEC_VP8VLD_BOOL_INIT0	0x110
#define VDEC_VP8VLD_BOOL_INIT1	0x114
#define VDEC_VP8VLD_MV_HEAD	0x120
#define VDEC_VP8VLD_BS_PULSE	0x144
#define VDEC_VP8VLD_ACC_COEF	0x148
#define VDEC_VP8VLD_ACC_MV	0x14c
#define VDEC_VP8VLD_STATUS0	0x170
#define VDEC_VP8VLD_STATUS1	0x174
#define VDEC_VP8VLD_SHIFT_CH1	0x200

struct mt6789_vdec_dev;

static inline u32 vdec_core_r(void __iomem *core, u32 bank, u32 reg)
{
	return readl(core + bank + reg);
}

static inline void vdec_core_w(void __iomem *core, u32 bank, u32 reg, u32 val)
{
	writel(val, core + bank + reg);
}

#define DEFINE_VDEC_BANK_IO(name, off)					\
static inline u32 vdec_##name##_r(void __iomem *core, u32 reg)		\
{									\
	return vdec_core_r(core, (off), reg);				\
}									\
static inline void vdec_##name##_w(void __iomem *core, u32 reg, u32 v)	\
{									\
	vdec_core_w(core, (off), reg, v);				\
}

DEFINE_VDEC_BANK_IO(vld, VDEC_VLD_OFF)
DEFINE_VDEC_BANK_IO(vldtop, VDEC_VLD_TOP_OFF)
DEFINE_VDEC_BANK_IO(mc, VDEC_MC_OFF)
DEFINE_VDEC_BANK_IO(avcvld, VDEC_AVC_VLD_OFF)
DEFINE_VDEC_BANK_IO(mv, VDEC_MV_OFF)
DEFINE_VDEC_BANK_IO(pp, VDEC_PP_OFF)
DEFINE_VDEC_BANK_IO(misc, VDEC_MISC_OFF)
DEFINE_VDEC_BANK_IO(vp8vld2, VDEC_VP8_VLD2_OFF)
DEFINE_VDEC_BANK_IO(vp8vld, VDEC_VP8_VLD_OFF)
DEFINE_VDEC_BANK_IO(hevcvld, VDEC_HEVC_VLD_OFF)
DEFINE_VDEC_BANK_IO(vp9vld, VDEC_VP9_VLD_OFF)
DEFINE_VDEC_BANK_IO(ufo, VDEC_UFO_OFF)

#endif /* _MT6789_VDEC_REGS_H_ */
