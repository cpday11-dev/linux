// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) VP8 hardware decoder backend.
 *
 * Implements RFC 6386 VP8 decoding directly against the MT6789 VDEC VLD /
 * VP8_VLD / VP8_VLD2 / MC / MV / PP / MISC hardware registers (UFO=0,
 * native MM21 output). Uses the hardware boolean decoder and hardware-
 * accelerated coefficient/MV probability update engines.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mt6789_vdec.h"
#include "mt6789_vdec_regs.h"

#define VP8_SEG_ID_SIZE		0x40000U
#define VP8_MV_PRED_SIZE	0x0f000U
#define VP8_PP_WRAP_SIZE	0x1e000U
#define VP8_DPB_SLOTS		6U

#define VP8_REF_LAST		BIT(0)
#define VP8_REF_GOLDEN		BIT(1)
#define VP8_REF_ALTREF		BIT(2)

/* RFC 6386 Section 14.1 dequantization tables */
static const s16 vp8_dc_qlookup[128] = {
	4,   5,   6,   7,   8,   9,  10,  10,  11,  12,  13,  14,  15,  16,  17,  17,
	18,  19,  20,  20,  21,  21,  22,  22,  23,  23,  24,  25,  25,  26,  27,  28,
	29,  30,  31,  32,  33,  34,  35,  36,  37,  37,  38,  39,  40,  41,  42,  43,
	44,  45,  46,  46,  47,  48,  49,  50,  51,  52,  53,  54,  55,  56,  57,  58,
	59,  60,  61,  62,  63,  64,  65,  66,  67,  68,  69,  70,  71,  72,  73,  74,
	75,  76,  76,  77,  78,  79,  80,  81,  82,  83,  84,  85,  86,  87,  88,  89,
	91,  93,  95,  96,  98, 100, 101, 102, 104, 106, 108, 110, 112, 114, 116, 118,
	122, 124, 126, 128, 130, 132, 134, 136, 138, 140, 143, 145, 148, 151, 154, 157,
};

static const s16 vp8_ac_qlookup[128] = {
	4,   5,   6,   7,   8,   9,  10,  11,  12,  13,  14,  15,  16,  17,  18,  19,
	20,  21,  22,  23,  24,  25,  26,  27,  28,  29,  30,  31,  32,  33,  34,  35,
	36,  37,  38,  39,  40,  41,  42,  43,  44,  45,  46,  47,  48,  49,  50,  51,
	52,  53,  54,  55,  56,  57,  58,  60,  62,  64,  66,  68,  70,  72,  74,  76,
	78,  80,  82,  84,  86,  88,  90,  92,  94,  96,  98, 100, 102, 104, 106, 108,
	110, 112, 114, 116, 119, 122, 125, 128, 131, 134, 137, 140, 143, 146, 149, 152,
	155, 158, 161, 164, 167, 170, 173, 177, 181, 185, 189, 193, 197, 201, 205, 209,
	213, 217, 221, 225, 229, 234, 239, 245, 249, 254, 259, 264, 269, 274, 279, 284,
};

/* RFC 6386 default entropy probabilities */
static const u8 vp8_def_y_mode_probs[4] = { 112, 86, 140, 37 };
static const u8 vp8_def_uv_mode_probs[3] = { 162, 101, 204 };

static const u8 vp8_def_mv_probs[2][19] = {
	{
		162, 128, 225, 146, 172, 147, 214,  39, 156,
		128, 129, 132,  75, 145, 178, 206, 239, 254, 254,
	},
	{
		164, 128, 204, 170, 119, 235, 140, 230, 228,
		128, 130, 130,  74, 148, 180, 203, 236, 254, 254,
	},
};

static const u8 vp8_def_coef_probs[4][8][3][11] = {
	{ /* block type 0 */
		{
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
		{
			{ 253, 136, 254, 255, 228, 219, 128, 128, 128, 128, 128 },
			{ 189, 129, 242, 255, 227, 213, 255, 219, 128, 128, 128 },
			{ 106, 126, 227, 252, 214, 209, 255, 255, 128, 128, 128 },
		},
		{
			{   1,  98, 248, 255, 236, 226, 255, 255, 128, 128, 128 },
			{ 181, 133, 238, 254, 221, 234, 255, 154, 128, 128, 128 },
			{  78, 134, 202, 247, 198, 180, 255, 219, 128, 128, 128 },
		},
		{
			{   1, 185, 249, 255, 243, 255, 128, 128, 128, 128, 128 },
			{ 184, 150, 247, 255, 236, 224, 128, 128, 128, 128, 128 },
			{  77, 110, 216, 255, 236, 230, 128, 128, 128, 128, 128 },
		},
		{
			{   1, 101, 251, 255, 241, 255, 128, 128, 128, 128, 128 },
			{ 170, 139, 241, 252, 236, 209, 255, 255, 128, 128, 128 },
			{  37, 116, 196, 243, 228, 255, 255, 255, 128, 128, 128 },
		},
		{
			{   1, 204, 254, 255, 245, 255, 128, 128, 128, 128, 128 },
			{ 207, 160, 250, 255, 238, 128, 128, 128, 128, 128, 128 },
			{ 102, 103, 231, 255, 211, 171, 128, 128, 128, 128, 128 },
		},
		{
			{   1, 152, 252, 255, 240, 255, 128, 128, 128, 128, 128 },
			{ 177, 135, 243, 255, 234, 225, 128, 128, 128, 128, 128 },
			{  80, 129, 211, 255, 194, 224, 128, 128, 128, 128, 128 },
		},
		{
			{   1,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 246,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 255, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
	},
	{ /* block type 1 */
		{
			{ 198,  35, 237, 223, 193, 187, 162, 160, 145, 155,  62 },
			{ 131,  45, 198, 221, 172, 176, 220, 157, 252, 221,   1 },
			{  68,  47, 146, 208, 149, 167, 221, 162, 255, 223, 128 },
		},
		{
			{   1, 149, 241, 255, 221, 224, 255, 255, 128, 128, 128 },
			{ 184, 141, 234, 253, 222, 220, 255, 199, 128, 128, 128 },
			{  81,  99, 181, 242, 176, 190, 249, 202, 255, 255, 128 },
		},
		{
			{   1, 129, 232, 253, 214, 197, 242, 196, 255, 255, 128 },
			{  99, 121, 210, 250, 201, 198, 255, 202, 128, 128, 128 },
			{  23,  91, 163, 242, 170, 187, 247, 210, 255, 255, 128 },
		},
		{
			{   1, 200, 246, 255, 234, 255, 128, 128, 128, 128, 128 },
			{ 109, 178, 241, 255, 231, 245, 255, 255, 128, 128, 128 },
			{  44, 130, 201, 253, 205, 192, 255, 255, 128, 128, 128 },
		},
		{
			{   1, 132, 239, 251, 219, 209, 255, 165, 128, 128, 128 },
			{  94, 136, 225, 251, 218, 190, 255, 255, 128, 128, 128 },
			{  22, 100, 174, 245, 186, 161, 255, 199, 128, 128, 128 },
		},
		{
			{   1, 182, 249, 255, 232, 235, 128, 128, 128, 128, 128 },
			{ 124, 143, 241, 255, 227, 234, 128, 128, 128, 128, 128 },
			{  35,  77, 181, 251, 193, 211, 255, 205, 128, 128, 128 },
		},
		{
			{   1, 157, 247, 255, 236, 231, 255, 255, 128, 128, 128 },
			{ 121, 141, 235, 255, 225, 227, 255, 255, 128, 128, 128 },
			{  45,  99, 188, 251, 195, 217, 255, 224, 128, 128, 128 },
		},
		{
			{   1,   1, 251, 255, 213, 255, 128, 128, 128, 128, 128 },
			{ 203,   1, 248, 255, 255, 128, 128, 128, 128, 128, 128 },
			{ 137,   1, 177, 255, 224, 255, 128, 128, 128, 128, 128 },
		},
	},
	{ /* block type 2 */
		{
			{ 253,   9, 248, 251, 207, 208, 255, 192, 128, 128, 128 },
			{ 175,  13, 224, 243, 193, 185, 249, 198, 255, 255, 128 },
			{  73,  17, 171, 221, 161, 179, 236, 167, 255, 234, 128 },
		},
		{
			{   1,  95, 247, 253, 212, 183, 255, 255, 128, 128, 128 },
			{ 239,  90, 244, 250, 211, 209, 255, 255, 128, 128, 128 },
			{ 155,  77, 195, 248, 188, 195, 255, 255, 128, 128, 128 },
		},
		{
			{   1,  24, 239, 251, 218, 219, 255, 205, 128, 128, 128 },
			{ 201,  51, 219, 255, 196, 186, 128, 128, 128, 128, 128 },
			{  69,  46, 190, 239, 201, 218, 255, 228, 128, 128, 128 },
		},
		{
			{   1, 191, 251, 255, 255, 128, 128, 128, 128, 128, 128 },
			{ 223, 165, 249, 255, 213, 255, 128, 128, 128, 128, 128 },
			{ 141, 124, 248, 255, 255, 128, 128, 128, 128, 128, 128 },
		},
		{
			{   1,  16, 248, 255, 255, 128, 128, 128, 128, 128, 128 },
			{ 190,  36, 230, 255, 236, 255, 128, 128, 128, 128, 128 },
			{ 149,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
		{
			{   1, 226, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 247, 192, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 240, 128, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
		{
			{   1, 134, 252, 255, 255, 128, 128, 128, 128, 128, 128 },
			{ 213,  62, 250, 255, 255, 128, 128, 128, 128, 128, 128 },
			{  55,  93, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
		{
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
	},
	{ /* block type 3 */
		{
			{ 202,  24, 213, 235, 186, 191, 220, 160, 240, 175, 255 },
			{ 126,  38, 182, 232, 169, 184, 228, 174, 255, 187, 128 },
			{  61,  46, 138, 219, 151, 178, 240, 170, 255, 216, 128 },
		},
		{
			{   1, 112, 230, 250, 199, 191, 247, 159, 255, 255, 128 },
			{ 166, 109, 228, 252, 211, 215, 255, 174, 128, 128, 128 },
			{  39,  77, 162, 232, 172, 180, 245, 178, 255, 255, 128 },
		},
		{
			{   1,  52, 220, 246, 198, 199, 249, 220, 255, 255, 128 },
			{ 124,  74, 191, 243, 183, 193, 250, 221, 255, 255, 128 },
			{  24,  71, 130, 219, 154, 170, 243, 182, 255, 255, 128 },
		},
		{
			{   1, 182, 225, 249, 219, 240, 255, 224, 128, 128, 128 },
			{ 149, 150, 226, 252, 216, 205, 255, 171, 128, 128, 128 },
			{  28, 108, 170, 242, 183, 194, 254, 223, 255, 255, 128 },
		},
		{
			{   1,  81, 230, 252, 204, 203, 255, 192, 128, 128, 128 },
			{ 123, 102, 209, 247, 188, 196, 255, 233, 128, 128, 128 },
			{  20,  95, 153, 243, 164, 173, 255, 203, 128, 128, 128 },
		},
		{
			{   1, 222, 248, 255, 216, 213, 128, 128, 128, 128, 128 },
			{ 168, 175, 246, 252, 235, 205, 255, 255, 128, 128, 128 },
			{  47, 116, 215, 255, 211, 212, 255, 255, 128, 128, 128 },
		},
		{
			{   1, 121, 236, 253, 212, 214, 255, 255, 128, 128, 128 },
			{ 141,  84, 213, 252, 201, 202, 255, 219, 128, 128, 128 },
			{  42,  80, 160, 240, 162, 185, 255, 205, 128, 128, 128 },
		},
		{
			{   1,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 244,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
			{ 238,   1, 255, 128, 128, 128, 128, 128, 128, 128, 128 },
		},
	},
};

struct mt6789_vp8_probs {
	u8 y_mode[4];
	u8 uv_mode[3];
	u8 coef[4][8][3][11];
	u8 mv[2][19];
};

struct mt6789_vp8_ctx {
	struct mt6789_vdec_dma_buf seg_id;
	struct mt6789_vdec_dma_buf mv_pred;
	struct mt6789_vdec_dma_buf pp_wrap;

	u32 width;
	u32 height;
	u8 clamp_type;

	/* Persistent segmentation state */
	bool seg_enabled;
	bool seg_abs;
	s8 seg_q[4];
	s8 seg_lf[4];
	u8 seg_tree_probs[3];

	/* Persistent loop-filter delta state */
	bool lf_delta_enabled;
	s8 lf_ref_deltas[4];
	s8 lf_mode_deltas[4];

	/* Persistent entropy probabilities */
	struct mt6789_vp8_probs probs;
	struct mt6789_vp8_probs saved_probs;

	/* DPB reference slot indices (-1 = unset) */
	int ref_last;
	int ref_golden;
	int ref_altref;

	bool have_keyframe;
};

/* ---- Low-level VP8 VDEC HW register helpers ---- */

static void vp8_reset_vld(struct mt6789_vdec_dev *dev, int ch)
{
	void __iomem *core = dev->core;
	u32 reg;

	mt6789_vdec_socgcon_write(dev, VDEC_SOC_GCON_CKEN, 1);
	mt6789_vdec_socgcon_write(dev, VDEC_SOC_GCON_CTRL, 0x40000004);
	mt6789_vdec_gcon_write(dev, VDEC_GCON_CKEN, 1);

	reg = vdec_misc_r(core, VDEC_MISC_RESET_CTRL);
	vdec_misc_w(core, VDEC_MISC_RESET_CTRL, reg & ~1U);

	mt6789_vdec_gcon_write(dev, VDEC_GCON_CKEN, 1);

	if (ch)
		vdec_vp8vld2_w(core, VDEC_VLD_SOFT_RESET, 0x101);
	else
		vdec_vld_w(core, VDEC_VLD_SOFT_RESET, 0x101);

	vdec_misc_w(core, VDEC_MISC_SRAM_EN, 1);
	vdec_misc_w(core, VDEC_MISC_CRC_CFG, 0xff7f);
	vdec_misc_w(core, VDEC_MISC_BUS_CFG, 0x71201102);
	vdec_misc_w(core, VDEC_MISC_ERR_MASK, 0xfffffffb);

	reg = vdec_mc_r(core, VDEC_MC_ARB_CTRL);
	vdec_mc_w(core, VDEC_MC_ARB_CTRL, reg | BIT(24));

	if (ch)
		vdec_vp8vld2_w(core, VDEC_VLD_SOFT_RESET, 0);
	else
		vdec_vld_w(core, VDEC_VLD_SOFT_RESET, 0);

	mt6789_vdec_gcon_write(dev, VDEC_GCON_SRAM_CFG, 1);
	vdec_misc_w(core, VDEC_MISC_LAT_CFG, 1);
	vdec_vp8vld_w(core, VDEC_VP8VLD_ENABLE, 1);
	vdec_misc_w(core, VDEC_MISC_DCM_CFG, 0x0065ff10);
}

static u32 vp8_vld_get_bits(struct mt6789_vdec_dev *dev, int ch, u32 n)
{
	void __iomem *core = dev->core;
	u32 base = ch ? VDEC_VP8VLD_SHIFT_CH1 : VDEC_VP8VLD_SHIFT_CH0;
	u32 val;

	if (n == 0)
		return 0;

	val = vdec_vp8vld_r(core, base) >> (32 - n);
	(void)vdec_vp8vld_r(core, base + ((n & 31) << 2));
	return val;
}

static u32 vp8_read_lit(struct mt6789_vdec_dev *dev, u32 n)
{
	return vdec_vp8vld_r(dev->core, VDEC_VP8VLD_LIT_BASE + (n << 2));
}

static s32 vp8_read_signed_lit(struct mt6789_vdec_dev *dev, u32 n)
{
	s32 v = (s32)vp8_read_lit(dev, n);

	if (vp8_read_lit(dev, 1))
		v = -v;
	return v;
}

static s32 vp8_read_delta4(struct mt6789_vdec_dev *dev)
{
	if (!vp8_read_lit(dev, 1))
		return 0;
	return vp8_read_signed_lit(dev, 4);
}

static int vp8_wait_vld_fetch_ok(struct mt6789_vdec_dev *dev, int ch)
{
	void __iomem *core = dev->core;
	u32 v, i;

	for (i = 0; i < 4096; i++) {
		v = ch ? vdec_vp8vld2_r(core, VDEC_VLD_FETCH_STATUS) :
			 vdec_vld_r(core, VDEC_VLD_FETCH_STATUS);
		if (v & BIT(0))
			break;
		cpu_relax();
	}
	if (!(v & BIT(0)))
		return -ETIMEDOUT;

	v = vdec_vld_r(core, VDEC_VLD_INPUT_STATUS);
	if (v & BIT(15)) {
		for (i = 0; i < 50000; i++) {
			v = vdec_vld_r(core, VDEC_VLD_INPUT_STATUS);
			if (v & BIT(0))
				return 0;
			cpu_relax();
		}
		return -ETIMEDOUT;
	}
	return 0;
}

static int vp8_init_barrel_shifter(struct mt6789_vdec_dev *dev, int ch,
				   dma_addr_t start, dma_addr_t end,
				   dma_addr_t cur, dma_addr_t wptr)
{
	void __iomem *core = dev->core;
	u32 v, i, align_bytes = (u32)(cur & 0xf);
	int tries;

	v = vdec_vld_r(core, VDEC_VLD_INPUT_STATUS);
	if (v & BIT(15)) {
		for (i = 0; i < 4096; i++) {
			if (vdec_vld_r(core, VDEC_VLD_INPUT_STATUS) & BIT(0))
				break;
			cpu_relax();
		}
	}

	if (ch) {
		vdec_vp8vld2_w(core, VDEC_VLD_VSTART, (u32)(start >> 6));
		vdec_vp8vld2_w(core, VDEC_VLD_VEND, (u32)(end >> 6));
	} else {
		vdec_vld_w(core, VDEC_VLD_VSTART, (u32)(start >> 6));
		vdec_vld_w(core, VDEC_VLD_VEND, (u32)(end >> 6));
	}

	for (tries = 0; tries < 5; tries++) {
		if (ch) {
			vdec_vp8vld2_w(core, VDEC_VLD_RPTR, (u32)cur);
			vdec_vp8vld2_w(core, VDEC_VLD_WPTR, (u32)wptr);
			vdec_vp8vld2_w(core, VDEC_VLD_SOFT_RESET, 0x100);
			vdec_vp8vld2_w(core, VDEC_VLD_SOFT_RESET, 0);
			vdec_vp8vld2_w(core, VDEC_VLD_BARREL_CTRL, 0x100000);
		} else {
			vdec_vld_w(core, VDEC_VLD_RPTR, (u32)cur);
			vdec_vld_w(core, VDEC_VLD_WPTR, (u32)wptr);
			vdec_vld_w(core, VDEC_VLD_SOFT_RESET, 0x100);
			vdec_vld_w(core, VDEC_VLD_SOFT_RESET, 0);
			vdec_vld_w(core, VDEC_VLD_BARREL_CTRL, 0x100000);
		}

		if (vp8_wait_vld_fetch_ok(dev, ch) == 0) {
			if (ch)
				vdec_vp8vld2_w(core, VDEC_VLD_BARREL_CTRL,
					       0x800000);
			else
				vdec_vld_w(core, VDEC_VLD_BARREL_CTRL,
					   0x800000);

			for (i = 0; i < align_bytes; i++)
				vp8_vld_get_bits(dev, ch, 8);
			return 0;
		}
	}

	return -ETIMEDOUT;
}

static int vp8_dec_reset(struct mt6789_vdec_dev *dev, dma_addr_t start,
			 dma_addr_t end, dma_addr_t wptr)
{
	void __iomem *core = dev->core;
	int ret, tries;

	for (tries = 0; tries < 5; tries++) {
		vp8_reset_vld(dev, 0);
		ret = vp8_init_barrel_shifter(dev, 0, start, end, start, wptr);
		if (!ret)
			break;
	}
	if (ret)
		return ret;

	vdec_vp8vld_w(core, VDEC_VP8VLD_BS_PULSE, 1);
	vdec_vp8vld_w(core, VDEC_VP8VLD_BS_PULSE, 0);

	vp8_reset_vld(dev, 1);
	vdec_vp8vld2_w(core, VDEC_VLD_VSTART, (u32)(start >> 6));
	vdec_vp8vld2_w(core, VDEC_VLD_VEND, (u32)(end >> 6));
	vdec_misc_w(core, VDEC_MISC_CTRL, 1);
	return 0;
}

/* ---- SRAM probability upload / download ---- */

static inline u32 pack_le4(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline u32 pack_le3(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16);
}

static inline u32 pack_le2(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8);
}

static void vp8_flush_coef_probs(struct mt6789_vdec_dev *dev,
				 const struct mt6789_vp8_probs *p)
{
	void __iomem *core = dev->core;
	u32 addr = 0;
	int i, j, k;

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 8; j++) {
			for (k = 0; k < 3; k++) {
				const u8 *c = p->coef[i][j][k];

				vdec_vp8vld_w(core, VDEC_VP8VLD_COEF_ADDR, addr);
				vdec_vp8vld_w(core, VDEC_VP8VLD_COEF_DATA,
					      pack_le4(&c[0]));
				vdec_vp8vld_w(core, VDEC_VP8VLD_COEF_DATA,
					      pack_le4(&c[4]));
				vdec_vp8vld_w(core, VDEC_VP8VLD_COEF_DATA,
					      pack_le3(&c[8]));
				addr += 4;
			}
		}
	}
}

static void vp8_load_coef_probs(struct mt6789_vdec_dev *dev,
				struct mt6789_vp8_probs *p)
{
	void __iomem *core = dev->core;
	u32 addr = 0, w;
	int i, j, k;

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 8; j++) {
			for (k = 0; k < 3; k++) {
				u8 *c = p->coef[i][j][k];

				vdec_vp8vld_w(core, VDEC_VP8VLD_COEF_ADDR, addr);
				w = vdec_vp8vld_r(core, VDEC_VP8VLD_COEF_DATA);
				c[0] = w & 0xff;
				c[1] = (w >> 8) & 0xff;
				c[2] = (w >> 16) & 0xff;
				c[3] = (w >> 24) & 0xff;

				w = vdec_vp8vld_r(core, VDEC_VP8VLD_COEF_DATA);
				c[4] = w & 0xff;
				c[5] = (w >> 8) & 0xff;
				c[6] = (w >> 16) & 0xff;
				c[7] = (w >> 24) & 0xff;

				w = vdec_vp8vld_r(core, VDEC_VP8VLD_COEF_DATA);
				c[8] = w & 0xff;
				c[9] = (w >> 8) & 0xff;
				c[10] = (w >> 16) & 0xff;

				addr += 4;
			}
		}
	}
}

static void vp8_flush_ctx_probs(struct mt6789_vdec_dev *dev,
				const struct mt6789_vp8_probs *p,
				bool is_inter)
{
	void __iomem *core = dev->core;

	if (!is_inter) {
		/* Keyframe default MV probabilities */
		vdec_vp8vld_w(core, VDEC_VP8VLD_MV_HEAD, 0x8080a2a4);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x0c);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x93ac92e1);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x009c27d6);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x10);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x4b848180);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0xefceb291);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x0000fefe);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x14);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0xeb77aacc);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x00e4e68c);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x18);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x4a828280);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0xeccbb494);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, 0x0000fefe);
		return;
	}

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x04);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(p->y_mode));

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x08);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le3(p->uv_mode));

	vdec_vp8vld_w(core, VDEC_VP8VLD_MV_HEAD,
		      (u32)p->mv[1][0] | ((u32)p->mv[0][0] << 8) |
		      ((u32)p->mv[1][1] << 16) | ((u32)p->mv[0][1] << 24));

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x0c);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[0][2]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le3(&p->mv[0][6]));

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x10);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[0][9]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[0][13]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le2(&p->mv[0][17]));

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x14);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[1][2]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le3(&p->mv[1][6]));

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x18);
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[1][9]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le4(&p->mv[1][13]));
	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA, pack_le2(&p->mv[1][17]));
}

static void vp8_load_ctx_probs(struct mt6789_vdec_dev *dev,
			       struct mt6789_vp8_probs *p)
{
	void __iomem *core = dev->core;
	u32 w;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x04);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->y_mode[0] = w & 0xff;
	p->y_mode[1] = (w >> 8) & 0xff;
	p->y_mode[2] = (w >> 16) & 0xff;
	p->y_mode[3] = (w >> 24) & 0xff;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x08);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->uv_mode[0] = w & 0xff;
	p->uv_mode[1] = (w >> 8) & 0xff;
	p->uv_mode[2] = (w >> 16) & 0xff;

	w = vdec_vp8vld_r(core, VDEC_VP8VLD_MV_HEAD);
	p->mv[1][0] = w & 0xff;
	p->mv[0][0] = (w >> 8) & 0xff;
	p->mv[1][1] = (w >> 16) & 0xff;
	p->mv[0][1] = (w >> 24) & 0xff;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x0c);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[0][2] = w & 0xff;
	p->mv[0][3] = (w >> 8) & 0xff;
	p->mv[0][4] = (w >> 16) & 0xff;
	p->mv[0][5] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[0][6] = w & 0xff;
	p->mv[0][7] = (w >> 8) & 0xff;
	p->mv[0][8] = (w >> 16) & 0xff;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x10);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[0][9] = w & 0xff;
	p->mv[0][10] = (w >> 8) & 0xff;
	p->mv[0][11] = (w >> 16) & 0xff;
	p->mv[0][12] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[0][13] = w & 0xff;
	p->mv[0][14] = (w >> 8) & 0xff;
	p->mv[0][15] = (w >> 16) & 0xff;
	p->mv[0][16] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[0][17] = w & 0xff;
	p->mv[0][18] = (w >> 8) & 0xff;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x14);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[1][2] = w & 0xff;
	p->mv[1][3] = (w >> 8) & 0xff;
	p->mv[1][4] = (w >> 16) & 0xff;
	p->mv[1][5] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[1][6] = w & 0xff;
	p->mv[1][7] = (w >> 8) & 0xff;
	p->mv[1][8] = (w >> 16) & 0xff;

	vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0x18);
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[1][9] = w & 0xff;
	p->mv[1][10] = (w >> 8) & 0xff;
	p->mv[1][11] = (w >> 16) & 0xff;
	p->mv[1][12] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[1][13] = w & 0xff;
	p->mv[1][14] = (w >> 8) & 0xff;
	p->mv[1][15] = (w >> 16) & 0xff;
	p->mv[1][16] = (w >> 24) & 0xff;
	w = vdec_vp8vld_r(core, VDEC_VP8VLD_CTX_DATA);
	p->mv[1][17] = w & 0xff;
	p->mv[1][18] = (w >> 8) & 0xff;
}

static int vp8_hw_acc_wait(struct mt6789_vdec_dev *dev, u32 reg)
{
	void __iomem *core = dev->core;
	u32 val;

	vdec_vp8vld_w(core, reg, 1);
	return readl_poll_timeout_atomic(core + VDEC_VP8_VLD_OFF + reg,
					 val, val == 0, 1, 50000);
}

static void vp8_write_dequant_sram(struct mt6789_vdec_dev *dev,
				   struct mt6789_vp8_ctx *vp8,
				   s32 base_q, s32 y1_dc_d, s32 y2_dc_d,
				   s32 y2_ac_d, s32 uv_dc_d, s32 uv_ac_d)
{
	void __iomem *core = dev->core;
	int seg;

	for (seg = 0; seg < 4; seg++) {
		s32 q = base_q;
		u16 y1_dc, y1_ac, y2_dc, y2_ac, uv_dc, uv_ac;
		u32 base_addr = seg * 16;

		if (vp8->seg_enabled) {
			if (vp8->seg_abs)
				q = vp8->seg_q[seg];
			else
				q = base_q + vp8->seg_q[seg];
		}
		q = clamp_t(s32, q, 0, 127);

		y1_dc = vp8_dc_qlookup[clamp_t(s32, q + y1_dc_d, 0, 127)];
		y1_ac = vp8_ac_qlookup[q];
		y2_dc = vp8_dc_qlookup[clamp_t(s32, q + y2_dc_d, 0, 127)] * 2;
		y2_ac = max_t(s32,
			      (vp8_ac_qlookup[clamp_t(s32, q + y2_ac_d, 0, 127)] * 155) / 100,
			      8);
		uv_dc = min_t(s32,
			      vp8_dc_qlookup[clamp_t(s32, q + uv_dc_d, 0, 127)],
			      132);
		uv_ac = vp8_ac_qlookup[clamp_t(s32, q + uv_ac_d, 0, 127)];

		/* Slot 0: Y2, Slot 4: Y1, Slot 8: UV — (DC << 16) | AC */
		vdec_vld_w(core, VDEC_VLD_Q_SRAM_ADDR, base_addr + 0);
		vdec_vld_w(core, VDEC_VLD_Q_SRAM_DATA,
			   ((u32)y2_dc << 16) | y2_ac);

		vdec_vld_w(core, VDEC_VLD_Q_SRAM_ADDR, base_addr + 4);
		vdec_vld_w(core, VDEC_VLD_Q_SRAM_DATA,
			   ((u32)y1_dc << 16) | y1_ac);

		vdec_vld_w(core, VDEC_VLD_Q_SRAM_ADDR, base_addr + 8);
		vdec_vld_w(core, VDEC_VLD_Q_SRAM_DATA,
			   ((u32)uv_dc << 16) | uv_ac);
	}
}

static void vp8_reset_state(struct mt6789_vp8_ctx *vp8,
			    struct mt6789_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++)
		ctx->dpb[i].ref_mask = 0;

	vp8->ref_last = -1;
	vp8->ref_golden = -1;
	vp8->ref_altref = -1;
	vp8->have_keyframe = false;
	vp8->seg_enabled = false;
	vp8->seg_abs = false;
	memset(vp8->seg_q, 0, sizeof(vp8->seg_q));
	memset(vp8->seg_lf, 0, sizeof(vp8->seg_lf));
	memset(vp8->seg_tree_probs, 255, sizeof(vp8->seg_tree_probs));
	vp8->lf_delta_enabled = false;
	memset(vp8->lf_ref_deltas, 0, sizeof(vp8->lf_ref_deltas));
	memset(vp8->lf_mode_deltas, 0, sizeof(vp8->lf_mode_deltas));

	memcpy(vp8->probs.y_mode, vp8_def_y_mode_probs, sizeof(vp8->probs.y_mode));
	memcpy(vp8->probs.uv_mode, vp8_def_uv_mode_probs, sizeof(vp8->probs.uv_mode));
	memcpy(vp8->probs.coef, vp8_def_coef_probs, sizeof(vp8->probs.coef));
	memcpy(vp8->probs.mv, vp8_def_mv_probs, sizeof(vp8->probs.mv));
}

static void vp8_set_ref_slot(struct mt6789_vdec_ctx *ctx, int *slot,
			     int new_idx, u32 ref_bit)
{
	if (*slot >= 0 && *slot < (int)ctx->dpb_count)
		ctx->dpb[*slot].ref_mask &= ~ref_bit;

	*slot = new_idx;
	if (new_idx >= 0 && new_idx < (int)ctx->dpb_count)
		ctx->dpb[new_idx].ref_mask |= ref_bit;
}

/* ---- Codec Ops ---- */

static int mt6789_vp8_init(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	struct mt6789_vp8_ctx *vp8;
	int ret;

	vp8 = kzalloc(sizeof(*vp8), GFP_KERNEL);
	if (!vp8)
		return -ENOMEM;

	ret = mt6789_vdec_alloc_dma(dev, &vp8->seg_id, VP8_SEG_ID_SIZE, false);
	if (ret)
		goto err;
	ret = mt6789_vdec_alloc_dma(dev, &vp8->mv_pred, VP8_MV_PRED_SIZE, false);
	if (ret)
		goto err;
	ret = mt6789_vdec_alloc_dma(dev, &vp8->pp_wrap, VP8_PP_WRAP_SIZE, false);
	if (ret)
		goto err;

	vp8_reset_state(vp8, ctx);
	ctx->codec_priv = vp8;
	return 0;

err:
	mt6789_vdec_free_dma(dev, &vp8->pp_wrap);
	mt6789_vdec_free_dma(dev, &vp8->mv_pred);
	mt6789_vdec_free_dma(dev, &vp8->seg_id);
	kfree(vp8);
	return ret;
}

static void mt6789_vp8_deinit(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vp8_ctx *vp8 = ctx->codec_priv;
	struct mt6789_vdec_dev *dev = ctx->dev;

	if (!vp8)
		return;

	mt6789_vdec_free_dma(dev, &vp8->pp_wrap);
	mt6789_vdec_free_dma(dev, &vp8->mv_pred);
	mt6789_vdec_free_dma(dev, &vp8->seg_id);
	kfree(vp8);
	ctx->codec_priv = NULL;
}

static void mt6789_vp8_reset(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vp8_ctx *vp8 = ctx->codec_priv;

	if (vp8)
		vp8_reset_state(vp8, ctx);
}

static int mt6789_vp8_probe_header(struct mt6789_vdec_ctx *ctx, const u8 *data,
				   size_t size, u32 *width, u32 *height,
				   u32 *min_dpb)
{
	u32 tag;

	if (size < 10)
		return -ENODATA;

	tag = (u32)data[0] | ((u32)data[1] << 8) | ((u32)data[2] << 16);
	if (tag & 1U)
		return -EAGAIN; /* Inter-frame; wait for keyframe */

	if (data[3] != 0x9d || data[4] != 0x01 || data[5] != 0x2a)
		return -EINVAL;

	*width = ((u32)data[6] | ((u32)data[7] << 8)) & 0x3fffU;
	*height = ((u32)data[8] | ((u32)data[9] << 8)) & 0x3fffU;
	*min_dpb = 4;

	if (*width < MT6789_VDEC_MIN_W || *height < MT6789_VDEC_MIN_H)
		return -EINVAL;

	return 0;
}

static int mt6789_vp8_decode(struct mt6789_vdec_ctx *ctx, const u8 *data,
			     size_t size, u64 timestamp)
{
	static const u32 ver_flags[4] = { 0, 6, 5, 15 };
	struct mt6789_vdec_dev *dev = ctx->dev;
	struct mt6789_vp8_ctx *vp8 = ctx->codec_priv;
	void __iomem *core = dev->core;
	u32 tag, frame_type, version, show_frame, first_part_size, hdr_bytes;
	u32 w, h, mb_w, mb_h;
	dma_addr_t bs_start, bs_end, bs_wptr, part1_dma, part_addr;
	u32 seg_en, update_map = 0, update_data = 0;
	u32 filter_type, filter_level, sharpness;
	u32 log2_parts, num_parts, size_tbl_bytes, rem_bytes;
	s32 base_q, y1_dc_d, y2_dc_d, y2_ac_d, uv_dc_d, uv_ac_d;
	u32 refresh_golden = 0, refresh_altref = 0, refresh_last = 0;
	u32 copy_golden = 0, copy_altref = 0;
	u32 sign_bias_golden = 0, sign_bias_altref = 0;
	u32 refresh_entropy, mb_no_skip, skip_prob;
	int cur_idx, ret, i;
	struct mt6789_vdec_dpb_buf *cur;
	dma_addr_t cur_y, cur_c, ref_last_y, ref_gold_y, ref_alt_y;

	if (size < 3)
		return -EINVAL;

	/* Quick CPU pre-check on uncompressed frame tag */
	tag = (u32)data[0] | ((u32)data[1] << 8) | ((u32)data[2] << 16);
	frame_type = tag & 1U;
	version = (tag >> 1) & 7U;
	show_frame = (tag >> 4) & 1U;
	first_part_size = tag >> 5;
	hdr_bytes = frame_type ? 3 : 10;

	if (frame_type == 0) {
		if (size < 10 || data[3] != 0x9d || data[4] != 0x01 ||
		    data[5] != 0x2a)
			return -EINVAL;
		w = ((u32)data[6] | ((u32)data[7] << 8)) & 0x3fffU;
		h = ((u32)data[8] | ((u32)data[9] << 8)) & 0x3fffU;
		if (w < MT6789_VDEC_MIN_W || h < MT6789_VDEC_MIN_H ||
		    w > 2048 || h > 1088)
			return -EINVAL;
		vp8->width = w;
		vp8->height = h;
		vp8->have_keyframe = true;
	} else {
		if (!vp8->have_keyframe)
			return 0; /* Drop leading inter-frames until keyframe */
		w = vp8->width;
		h = vp8->height;
	}

	if (hdr_bytes + first_part_size >= size)
		return -EINVAL;

	ret = mt6789_vdec_ensure_dpb(ctx, VP8_DPB_SLOTS, w, h);
	if (ret)
		return ret;

	cur_idx = mt6789_vdec_get_free_dpb(ctx);
	if (cur_idx < 0)
		return cur_idx;

	ret = mt6789_vdec_ensure_bs_buf(ctx, size);
	if (ret)
		return ret;

	memcpy(ctx->bs_buf.va, data, size);
	memset((u8 *)ctx->bs_buf.va + size, 0, 2048);
	dma_wmb();

	bs_start = ctx->bs_buf.dma;
	bs_wptr = bs_start + size + 1024;
	bs_end = bs_start + ALIGN(size + 1024, 64);

	/* 1. Reset VDEC & init channel 0 barrel shifter */
	ret = vp8_dec_reset(dev, bs_start, bs_end, bs_wptr);
	if (ret) {
		dev_err(dev->dev, "VP8 dec_reset failed: %d\n", ret);
		return ret;
	}

	/* 2. Consume uncompressed header via HW barrel shifter 0 */
	(void)vp8_vld_get_bits(dev, 0, 24);
	if (frame_type == 0) {
		(void)vp8_vld_get_bits(dev, 0, 24); /* sync code */
		(void)vp8_vld_get_bits(dev, 0, 16); /* width */
		(void)vp8_vld_get_bits(dev, 0, 16); /* height */
	}

	mb_w = DIV_ROUND_UP(w, 16);
	mb_h = DIV_ROUND_UP(h, 16);

	vdec_vldtop_w(core, VDEC_VLDTOP_PIC_MB_SIZE,
		      ((mb_w - 1) & 0x3ffU) | (((mb_h - 1) & 0x3ffU) << 16));
	vdec_vp8vld_w(core, VDEC_VP8VLD_FRAME_CFG,
		      (frame_type & 1U) | ((version & 7U) << 1) |
		      (((first_part_size + hdr_bytes) & 0x7ffffU) << 8));

	if (frame_type == 0) {
		/* Keyframe resets entropy probs, seg/lf deltas, and HW MV SRAM */
		vp8->seg_enabled = false;
		vp8->seg_abs = false;
		memset(vp8->seg_q, 0, sizeof(vp8->seg_q));
		memset(vp8->seg_lf, 0, sizeof(vp8->seg_lf));
		memset(vp8->seg_tree_probs, 255, sizeof(vp8->seg_tree_probs));
		vp8->lf_delta_enabled = false;
		memset(vp8->lf_ref_deltas, 0, sizeof(vp8->lf_ref_deltas));
		memset(vp8->lf_mode_deltas, 0, sizeof(vp8->lf_mode_deltas));

		memcpy(vp8->probs.y_mode, vp8_def_y_mode_probs,
		       sizeof(vp8->probs.y_mode));
		memcpy(vp8->probs.uv_mode, vp8_def_uv_mode_probs,
		       sizeof(vp8->probs.uv_mode));
		memcpy(vp8->probs.coef, vp8_def_coef_probs,
		       sizeof(vp8->probs.coef));
		memcpy(vp8->probs.mv, vp8_def_mv_probs, sizeof(vp8->probs.mv));

		vp8_flush_ctx_probs(dev, NULL, false);
		vdec_mv_w(core, VDEC_MV_VP8_SIGN_BIAS, 0);
	}

	/* 3. Init hardware BoolCoder 0 and parse compressed header */
	(void)vdec_vp8vld_r(core, VDEC_VP8VLD_BOOL_INIT0);

	if (frame_type == 0) {
		(void)vp8_read_lit(dev, 1); /* color_space */
		vp8->clamp_type = vp8_read_lit(dev, 1) & 1U;
	}

	/* Segmentation header */
	seg_en = vp8_read_lit(dev, 1);
	vp8->seg_enabled = !!seg_en;
	if (seg_en) {
		update_map = vp8_read_lit(dev, 1);
		update_data = vp8_read_lit(dev, 1);
		if (update_data) {
			vp8->seg_abs = !!vp8_read_lit(dev, 1);
			for (i = 0; i < 4; i++)
				vp8->seg_q[i] = vp8_read_lit(dev, 1) ?
					(s8)vp8_read_signed_lit(dev, 7) : 0;
			for (i = 0; i < 4; i++)
				vp8->seg_lf[i] = vp8_read_lit(dev, 1) ?
					(s8)vp8_read_signed_lit(dev, 6) : 0;
		}
		if (update_map) {
			for (i = 0; i < 3; i++)
				vp8->seg_tree_probs[i] = vp8_read_lit(dev, 1) ?
					(u8)vp8_read_lit(dev, 8) : 255;
		}
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_ADDR, 0);
		vdec_vp8vld_w(core, VDEC_VP8VLD_CTX_DATA,
			      pack_le3(vp8->seg_tree_probs));
	}

	/* Loop filter header */
	filter_type = vp8_read_lit(dev, 1);
	filter_level = vp8_read_lit(dev, 6);
	sharpness = vp8_read_lit(dev, 3);
	vp8->lf_delta_enabled = !!vp8_read_lit(dev, 1);
	if (vp8->lf_delta_enabled && vp8_read_lit(dev, 1)) {
		for (i = 0; i < 4; i++) {
			if (vp8_read_lit(dev, 1))
				vp8->lf_ref_deltas[i] =
					(s8)vp8_read_signed_lit(dev, 6);
		}
		for (i = 0; i < 4; i++) {
			if (vp8_read_lit(dev, 1))
				vp8->lf_mode_deltas[i] =
					(s8)vp8_read_signed_lit(dev, 6);
		}
	}

	/* 4. Init channel 1 barrel shifter at start of DCT partition info */
	part1_dma = bs_start + hdr_bytes + first_part_size;
	for (i = 0; i < 8; i++) {
		if (i > 0)
			vp8_reset_vld(dev, 1);
		ret = vp8_init_barrel_shifter(dev, 1, bs_start, bs_end,
					      part1_dma, bs_wptr);
		if (!ret)
			break;
	}
	if (ret) {
		dev_err(dev->dev, "VP8 ch1 barrel shifter init failed: %d\n", ret);
		return ret;
	}

	log2_parts = vp8_read_lit(dev, 2);
	num_parts = 1U << log2_parts;
	size_tbl_bytes = 3U * (num_parts - 1U);
	if (hdr_bytes + first_part_size + size_tbl_bytes > size)
		return -EINVAL;

	part_addr = part1_dma + size_tbl_bytes;
	rem_bytes = (u32)(size - hdr_bytes - first_part_size - size_tbl_bytes);
	vdec_vp8vld_w(core, VDEC_VP8VLD_PART_ADDR(0), (u32)part_addr);

	for (i = 0; i < (int)num_parts; i++) {
		if (i == (int)num_parts - 1) {
			vdec_vp8vld_w(core, VDEC_VP8VLD_PART_SIZE(i), rem_bytes);
		} else {
			u32 raw24 = vp8_vld_get_bits(dev, 1, 24);
			u32 psz = ((raw24 & 0xffU) << 16) |
				  (raw24 & 0xff00U) |
				  ((raw24 >> 16) & 0xffU);

			if (psz > rem_bytes)
				return -EINVAL;
			vdec_vp8vld_w(core, VDEC_VP8VLD_PART_SIZE(i), psz);
			part_addr += psz;
			vdec_vp8vld_w(core, VDEC_VP8VLD_PART_ADDR(i + 1),
				      (u32)part_addr);
			rem_bytes -= psz;
		}
	}

	vdec_vp8vld_w(core, VDEC_VP8VLD_BS_PULSE, 0x100);
	vdec_vp8vld_w(core, VDEC_VP8VLD_BS_PULSE, 0);
	(void)vdec_vp8vld_r(core, VDEC_VP8VLD_BS_PULSE);
	(void)vdec_vp8vld_r(core, VDEC_VP8VLD_BS_PULSE);
	(void)vdec_vp8vld_r(core, VDEC_VP8VLD_BS_PULSE);

	/* Init hardware BoolCoder 1 for DCT token partitions */
	(void)vdec_vp8vld_r(core, VDEC_VP8VLD_BOOL_INIT1);

	/* 5. Quantization indices -> VLD quant SRAM */
	base_q = (s32)vp8_read_lit(dev, 7);
	y1_dc_d = vp8_read_delta4(dev);
	y2_dc_d = vp8_read_delta4(dev);
	y2_ac_d = vp8_read_delta4(dev);
	uv_dc_d = vp8_read_delta4(dev);
	uv_ac_d = vp8_read_delta4(dev);

	vp8_write_dequant_sram(dev, vp8, base_q, y1_dc_d, y2_dc_d, y2_ac_d,
			       uv_dc_d, uv_ac_d);

	/* 6. Reference buffer update flags */
	if (frame_type == 0) {
		refresh_golden = 1;
		refresh_altref = 1;
		refresh_last = 1;
		refresh_entropy = vp8_read_lit(dev, 1);
	} else {
		refresh_golden = vp8_read_lit(dev, 1);
		refresh_altref = vp8_read_lit(dev, 1);
		if (!refresh_golden)
			copy_golden = vp8_read_lit(dev, 2);
		if (!refresh_altref)
			copy_altref = vp8_read_lit(dev, 2);
		sign_bias_golden = vp8_read_lit(dev, 1);
		sign_bias_altref = vp8_read_lit(dev, 1);
		vdec_mv_w(core, VDEC_MV_VP8_SIGN_BIAS,
			  sign_bias_golden + (sign_bias_altref << 1));
		refresh_entropy = vp8_read_lit(dev, 1);
		refresh_last = vp8_read_lit(dev, 1);
	}

	if (!refresh_entropy)
		vp8->saved_probs = vp8->probs;

	/* 7. Upload coef probs & run HW-accelerated coef probability update */
	vp8_flush_coef_probs(dev, &vp8->probs);
	ret = vp8_hw_acc_wait(dev, VDEC_VP8VLD_ACC_COEF);
	if (ret) {
		dev_err(dev->dev, "VP8 HW coef prob update timeout\n");
		return ret;
	}

	/* 8. MB skip, intra/inter mode probs & HW-accelerated MV prob update */
	mb_no_skip = vp8_read_lit(dev, 1);
	vdec_vp8vld_w(core, VDEC_VP8VLD_MODE_CFG,
		      (vp8->clamp_type & 1U) |
		      ((seg_en & 1U) << 4) |
		      (((seg_en & update_map) & 1U) << 8) |
		      ((log2_parts & 3U) << 12) |
		      ((mb_no_skip & 1U) << 16));

	skip_prob = mb_no_skip ? vp8_read_lit(dev, 8) : 0;

	if (frame_type == 0) {
		vdec_vp8vld_w(core, VDEC_VP8VLD_PROBS_CFG, skip_prob & 0xffU);
	} else {
		u32 prob_intra = vp8_read_lit(dev, 8);
		u32 prob_last = vp8_read_lit(dev, 8);
		u32 prob_golden = vp8_read_lit(dev, 8);

		vdec_vp8vld_w(core, VDEC_VP8VLD_PROBS_CFG,
			      (skip_prob & 0xffU) |
			      ((prob_intra & 0xffU) << 8) |
			      ((prob_last & 0xffU) << 16) |
			      ((prob_golden & 0xffU) << 24));

		if (vp8_read_lit(dev, 1)) {
			for (i = 0; i < 4; i++)
				vp8->probs.y_mode[i] = vp8_read_lit(dev, 8);
		}
		if (vp8_read_lit(dev, 1)) {
			for (i = 0; i < 3; i++)
				vp8->probs.uv_mode[i] = vp8_read_lit(dev, 8);
		}

		vp8_flush_ctx_probs(dev, &vp8->probs, true);
		ret = vp8_hw_acc_wait(dev, VDEC_VP8VLD_ACC_MV);
		if (ret) {
			dev_err(dev->dev, "VP8 HW MV prob update timeout\n");
			return ret;
		}
	}

	/* 9. Program MC / PP / VLD_TOP for frame decode (MM21, UFO=0) */
	cur = &ctx->dpb[cur_idx];
	cur->width = w;
	cur->height = h;
	if (cur->yuv.noncoherent)
		dma_sync_single_for_device(dev->dev, cur->yuv.dma,
					   cur->yuv.size, DMA_FROM_DEVICE);

	cur_y = cur->yuv.dma;
	cur_c = cur->yuv.dma + cur->c_offset;
	ref_last_y = (vp8->ref_last >= 0) ?
		ctx->dpb[vp8->ref_last].yuv.dma : cur_y;
	ref_gold_y = (vp8->ref_golden >= 0) ?
		ctx->dpb[vp8->ref_golden].yuv.dma : cur_y;
	ref_alt_y = (vp8->ref_altref >= 0) ?
		ctx->dpb[vp8->ref_altref].yuv.dma : cur_y;

	vdec_mc_w(core, VDEC_MC_PIC_WIDTH, ALIGN(w, 16));
	vdec_mc_w(core, VDEC_MC_PIC_HEIGHT, ALIGN(h, 16));
	(void)vdec_vld_r(core, 0x120);
	vdec_mc_w(core, VDEC_MC_VP8_MB_WIDTH, mb_w & 0x3ffU);

	{
		u32 vf = ver_flags[version & 3U];
		u32 old = vdec_mc_r(core, VDEC_MC_VP8_VER_CFG);
		u32 val = ((vf << 5) & 0x100U) | (((vf >> 2) & 1U) << 4) |
			  (old & 1U);

		vdec_mc_w(core, VDEC_MC_VP8_VER_CFG, val ^ 0x10U);
	}

	vdec_mc_w(core, VDEC_MC_Y_C_OFFSET, cur->y_size);
	vdec_mc_w(core, VDEC_MC_REF_LAST_Y, (u32)ref_last_y);
	vdec_mc_w(core, VDEC_MC_REF_GOLDEN_Y, (u32)ref_gold_y);
	vdec_mc_w(core, VDEC_MC_REF_ALTREF_Y, (u32)ref_alt_y);

	vdec_mc_w(core, VDEC_MC_PP_ENABLE, 1);
	vdec_mc_w(core, VDEC_MC_PP_OUT_ENABLE, 1);
	vdec_mc_w(core, VDEC_MC_PP_Y_ADDR, (u32)(cur_y >> 9));
	vdec_mc_w(core, VDEC_MC_PP_C_ADDR, (u32)(cur_c >> 8));
	vdec_mc_w(core, VDEC_MC_PP_MB_WIDTH, mb_w);
	vdec_mc_w(core, VDEC_MC_PP_X_END, mb_w - 1);
	vdec_mc_w(core, VDEC_MC_PP_Y_END, mb_h - 1);
	vdec_mc_w(core, VDEC_MC_UFO_EN, 0);

	vdec_vldtop_w(core, VDEC_VLDTOP_SEG_ID_ADDR, (u32)vp8->seg_id.dma);
	vdec_mc_w(core, VDEC_MC_MV_PRED_ADDR, (u32)vp8->mv_pred.dma);
	vdec_mc_w(core, VDEC_MC_PP_WRAP_ADDR, (u32)vp8->pp_wrap.dma);

	vdec_misc_w(core, VDEC_MISC_PP_EN,
		    vdec_misc_r(core, VDEC_MISC_PP_EN) | 1U);

	if (filter_level > 0) {
		u32 seg_lf_packed = 0;

		vdec_mc_w(core, VDEC_MC_PP_FILTER_MODE, filter_type ? 2 : 3);
		vdec_pp_w(core, VDEC_PP_VP8_CTRL,
			  1U |
			  ((filter_type & 1U) << 4) |
			  ((vp8->lf_delta_enabled ? 1U : 0U) << 8) |
			  ((frame_type & 1U) << 12) |
			  ((sharpness & 7U) << 16));

		for (i = 0; i < 4; i++) {
			s32 lv = (s32)filter_level;

			if (vp8->seg_enabled) {
				if (vp8->seg_abs)
					lv = vp8->seg_lf[i];
				else
					lv = clamp_t(s32, lv + vp8->seg_lf[i],
						     0, 63);
			}
			seg_lf_packed |= ((u32)(lv & 0xff) << (i * 8));
		}
		vdec_pp_w(core, VDEC_PP_VP8_SEG_LF, seg_lf_packed);
		vdec_pp_w(core, VDEC_PP_VP8_REF_DELTA,
			  pack_le4((const u8 *)vp8->lf_ref_deltas));
		vdec_pp_w(core, VDEC_PP_VP8_MODE_DELTA,
			  pack_le4((const u8 *)vp8->lf_mode_deltas));
	} else {
		vdec_mc_w(core, VDEC_MC_PP_FILTER_MODE, 0);
		vdec_pp_w(core, VDEC_PP_VP8_CTRL, 0);
	}

	vdec_mc_w(core, VDEC_MC_DDR_END,
		  (u32)((cur_y + (size_t)cur->y_size * 3 / 2) >> 4));
	vdec_mc_w(core, VDEC_MC_DDR_START, (u32)(cur_y >> 4));
	vdec_mc_w(core, VDEC_MC_DDR_PROT_EN, 1);

	vdec_vldtop_w(core, VDEC_VLDTOP_PIC_CFG,
		      (vdec_vldtop_r(core, VDEC_VLDTOP_PIC_CFG) & 0x9fffffffU) |
		      0x20000000U);

	vdec_misc_w(core, VDEC_MISC_CTRL,
		    1U | ((vdec_mc_r(core, VDEC_MC_PP_ENABLE) & 1U) << 1));

	/* 10. Arm IRQ, trigger decode, wait for completion */
	mt6789_vdec_arm_irq(dev);
	vdec_vp8vld_w(core, VDEC_VP8VLD_TRIG, 1);
	vdec_vp8vld_w(core, VDEC_VP8VLD_TRIG, 0);

	ret = mt6789_vdec_wait_irq(dev, MT6789_VDEC_IRQ_TIMEOUT_MS);

	/* 11. Read back or restore entropy probabilities */
	if (refresh_entropy) {
		vp8_load_coef_probs(dev, &vp8->probs);
		if (frame_type == 1)
			vp8_load_ctx_probs(dev, &vp8->probs);
	} else {
		vp8->probs = vp8->saved_probs;
	}

	/* 12. Update DPB reference slots (RFC 6386 exact copy-before-refresh order) */
	if (frame_type == 0) {
		vp8_set_ref_slot(ctx, &vp8->ref_last, cur_idx, VP8_REF_LAST);
		vp8_set_ref_slot(ctx, &vp8->ref_golden, cur_idx, VP8_REF_GOLDEN);
		vp8_set_ref_slot(ctx, &vp8->ref_altref, cur_idx, VP8_REF_ALTREF);
	} else {
		int orig_last = vp8->ref_last;
		int orig_gold = vp8->ref_golden;
		int orig_alt = vp8->ref_altref;

		if (refresh_altref) {
			vp8_set_ref_slot(ctx, &vp8->ref_altref, cur_idx,
					 VP8_REF_ALTREF);
		} else if (copy_altref == 1) {
			vp8_set_ref_slot(ctx, &vp8->ref_altref, orig_last,
					 VP8_REF_ALTREF);
		} else if (copy_altref == 2) {
			vp8_set_ref_slot(ctx, &vp8->ref_altref, orig_gold,
					 VP8_REF_ALTREF);
		}

		if (refresh_golden) {
			vp8_set_ref_slot(ctx, &vp8->ref_golden, cur_idx,
					 VP8_REF_GOLDEN);
		} else if (copy_golden == 1) {
			vp8_set_ref_slot(ctx, &vp8->ref_golden, orig_last,
					 VP8_REF_GOLDEN);
		} else if (copy_golden == 2) {
			vp8_set_ref_slot(ctx, &vp8->ref_golden, orig_alt,
					 VP8_REF_GOLDEN);
		}

		if (refresh_last)
			vp8_set_ref_slot(ctx, &vp8->ref_last, cur_idx,
					 VP8_REF_LAST);
	}

	/* 13. Queue visible frames for CAPTURE delivery (skip show_frame==0 altrefs) */
	if (show_frame)
		mt6789_vdec_queue_display(ctx, cur_idx, timestamp, ret != 0);

	return ret;
}

const struct mt6789_vdec_ops mt6789_vdec_vp8_ops = {
	.init = mt6789_vp8_init,
	.deinit = mt6789_vp8_deinit,
	.probe_header = mt6789_vp8_probe_header,
	.decode = mt6789_vp8_decode,
	.reset = mt6789_vp8_reset,
};
