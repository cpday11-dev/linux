// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 VENC H.265/HEVC encoder backend.
 */

#include <linux/align.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "mt6789_venc.h"
#include "mt6789_venc_regs.h"

static u32 hevc_level_code(u32 v4l2_level, u32 w, u32 h, u32 fps)
{
	static const u8 tbl[] = {
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_1]   = 10,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_2]   = 20,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1] = 21,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_3]   = 30,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1] = 31,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_4]   = 40,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1] = 41,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_5]   = 50,
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1] = 51,
	};
	u32 pixels = ALIGN(w, 16) * ALIGN(h, 16);
	u32 pps = pixels * max(fps, 1U);
	u32 lvl = (v4l2_level < ARRAY_SIZE(tbl) && tbl[v4l2_level]) ?
		  tbl[v4l2_level] : 41;
	u32 min_lvl = 31;

	if (pixels > 2228224 || pps > 133693440)
		min_lvl = 50;
	else if (pixels > 983040 || pps > 66846720)
		min_lvl = 41;
	else if (pixels > 983040 || pps > 33423360)
		min_lvl = 40;

	return max(lvl, min_lvl);
}

static u32 hevc_throughput_cfg(u32 w, u32 h, u32 fps, bool cbr)
{
	u32 pixels = ALIGN(w, 16) * ALIGN(h, 16);

	if (cbr || pixels <= 1280U * 736U)
		return 0;
	if (pixels <= 1920U * 1088U && fps <= 30)
		return 2;
	return 7;
}

static u32 hevc_hw_mode_sel(const struct mt6789_venc_ctx *ctx,
			    u32 mode, bool first_cfg, bool rc_en)
{
	u32 val = 0x02000004U | BIT(15) | BIT(14) | (0x1ffU << 5) | 1U;

	if (first_cfg)
		val |= BIT(19);
	if (rc_en)
		val |= BIT(4);

	if (mode == 3 && rc_en) {
		val |= BIT(27) | BIT(26) | BIT(24) | BIT(21);
		val |= (ctx->frame_idx == 0) ? BIT(22) : BIT(23);
	}
	return val;
}

static void hevc_write_seq_regs(struct mt6789_venc_ctx *ctx, bool rc_en,
				bool cbr, bool cq, u32 qp_i, u32 qp_p,
				u32 min_qp, u32 max_qp, u32 ifrm_q_lim,
				u32 ifrm_q_off)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 buf_w = ALIGN(w, 16);
	u32 buf_h = ALIGN(h, 16);
	u32 mb16_w = buf_w >> 4;
	u32 mb16_h = buf_h >> 4;
	/* HEVC 0x2c counts 32x32 CTUs (verified in stock HEVC_SetEncParam) */
	u32 num_ctu32 = DIV_ROUND_UP(buf_w, 32) * DIV_ROUND_UP(buf_h, 32);
	u32 w_pad = buf_w - w;
	u32 h_pad = buf_h - h;
	u32 y_pitch_mb = ctx->out_pix.plane_fmt[0].bytesperline >> 4;
	u32 uv_pitch_mb = mt6789_venc_calc_uv_pitch_mb(ctx);
	u32 fps = mt6789_venc_get_fps(ctx);
	u32 level = hevc_level_code(ctx->params.hevc_level, w, h, fps);
	u32 bitrate_kbps = clamp_t(u32, ctx->params.bitrate / 1000, 64, 40000);
	u32 gop = min_t(u32, ctx->params.gop_size, 1023U);
	u32 psh = 80;
	u32 psv = (buf_w * buf_h <= 1920U * 1088U) ? 48 : 32;
	u32 reg_04, reg_08, reg_20, reg_28, reg_2c, reg_30;
	u32 reg_48, reg_4c, reg_50;

	reg_04 = (qp_i << 26) | (gop << 14) | gop;
	reg_08 = (qp_p << 10) | ((psv << 4) & 0x300U) | (((psh >> 4) & 7U) << 5);
	reg_20 = 0x20000000U | BIT(16) | (cbr ? 30U : 0xffU);
	reg_28 = ((u32)ctx->out_fmt->scan_type << 29) |
		 ((uv_pitch_mb & 0x1ffU) << 20) |
		 ((y_pitch_mb & 0x1ffU) << 11) |
		 ((w_pad & 0x3fU) << 5) |
		 (h_pad & 0x1fU);
	reg_2c = BIT(31) |
		 ((w_pad & 0xfU) << 26) |
		 (((h_pad >> 1) & 0xfU) << 22) |
		 ((h_pad & 0xfU) << 17) |
		 (num_ctu32 & 0x1ffffU);
	/* HEVC Main profile = 1 (general_profile_idc = 1) */
	reg_30 = (1U << 29) | (level << 22);

	if (rc_en) {
		reg_48 = bitrate_kbps | (cbr ? 0x40000U : 0x1040000U);
		reg_4c = (fps << 16) | 0x0500U | (cbr ? 12U : 3U);
	} else {
		reg_48 = 0x20000U;
		reg_4c = (fps << 16) | 0x386aU;
	}
	reg_50 = (ifrm_q_lim << 24) | (ifrm_q_off << 16) |
		 (max_qp << 8) | min_qp;

	venc_write(dev, VENC_RGB_FMT_CFG, 0);
	venc_write(dev, VENC_RGB_STRIDE, 0);
	venc_write(dev, VENC_RGB_CSC_CFG, 0);

	venc_write(dev, VENC_CORE_NUM_CFG, 0);
	venc_write(dev, VENC_MULTI_CORE_ID, 0);
	venc_write(dev, VENC_ENC_CFG0, reg_04);
	venc_write(dev, VENC_ENC_CFG1, reg_08);
	venc_write(dev, VENC_ENC_CFG2, 0);
	venc_write(dev, VENC_RC_CFG3, reg_20);
	venc_write(dev, VENC_PIC_MB_SIZE, (mb16_h << 16) | mb16_w);
	venc_write(dev, VENC_SRC_CFG, reg_28);
	venc_write(dev, VENC_HEVC_PITCH, (uv_pitch_mb << 16) | y_pitch_mb);
	venc_write(dev, VENC_PIC_MB_NUM, reg_2c);
	venc_write(dev, VENC_HEVC_PIC_SIZE, (buf_h << 16) | buf_w);
	venc_write(dev, VENC_HEVC_PIC_CROP, 0);
	venc_write(dev, VENC_HEVC_MB_DIM, (mb16_h << 12) | mb16_w);
	venc_write(dev, VENC_PROFILE_LEVEL, reg_30);

	venc_write(dev, VENC_H264_LTR_CTRL1, 0);
	venc_write(dev, VENC_RC_BITRATE, reg_48);
	venc_write(dev, VENC_RC_FPS_MODE, reg_4c);
	venc_write(dev, VENC_RC_QP_LIMIT, reg_50);
	venc_write(dev, VENC_RC_MISC, 0x808);
	venc_write(dev, VENC_RC_EXT, 0);
	venc_write(dev, VENC_AXI_BURST_CFG, 8);
	venc_write(dev, VENC_SMI_ULTRA_CTRL, 0x10);
	venc_write(dev, VENC_HEVC_ME_CFG, 0x1ff);
	venc_write(dev, VENC_MISC_CFG, 0x600);
	venc_write(dev, VENC_SMI_PERF1, 0x21);
	venc_write(dev, VENC_SMI_PERF2, 0x21);
	venc_write(dev, VENC_HEVC_RDO_CFG0, 0x80000040U);
	venc_write(dev, VENC_HEVC_RDO_CFG1, 1);
	venc_write(dev, VENC_HEVC_FPS_NUM, fps);
	venc_write(dev, VENC_HEVC_FPS_DEN, 1);
	venc_write(dev, VENC_HEVC_CQ_MODE, cq ? 1 : 0);
}

static int hevc_gen_hw_header(struct mt6789_venc_ctx *ctx, u32 mode,
			      u32 trig, u32 wait_bit, bool first_cfg,
			      bool rc_en, size_t *pos)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 status = 0, nbytes;
	int ret;

	venc_write(dev, VENC_BS_ADDR, (u32)(ctx->hdr_dma.dma >> 4));
	venc_write(dev, VENC_BS_SIZE, (u32)(ctx->hdr_dma.size >> 7));

	ret = mt6789_venc_hw_trigger_wait(dev, VENC_IRQ_EN_HEVC,
					  hevc_hw_mode_sel(ctx, mode, first_cfg, rc_en),
					  trig, wait_bit, &status);
	nbytes = venc_read(dev, VENC_BS_BYTE_CNT);
	venc_write(dev, VENC_CLOCK_GATE, 0);

	if (ret) {
		dev_err(dev->dev, "HEVC HW header mode %u timeout (irq=0x%x)\n",
			mode, status);
		return ret;
	}
	if (!nbytes || *pos + nbytes > sizeof(ctx->hdr_data)) {
		dev_err(dev->dev, "HEVC HW header mode %u invalid size %u\n",
			mode, nbytes);
		return -EIO;
	}

	memcpy(ctx->hdr_data + *pos, ctx->hdr_dma.va, nbytes);
	*pos += nbytes;
	return 0;
}

/*
 * Generate HEVC VPS + SPS + PPS directly via MT6789 VENC hardware so every
 * syntax element matches the hardware slice headers bit-for-bit.
 * Caller must hold dev->hw_mutex and active runtime PM reference.
 */
int mt6789_venc_hevc_build_headers(struct mt6789_venc_ctx *ctx)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	bool cq = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ);
	bool cbr = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	bool rc_en = !cq && ctx->params.frame_rc_en;
	u32 qp_i = clamp_t(u32, cq ? ctx->params.const_qp : ctx->params.hevc_i_qp, 1, 51);
	u32 qp_p = clamp_t(u32, cq ? ctx->params.const_qp : ctx->params.hevc_p_qp, 1, 51);
	u32 min_qp = clamp_t(u32, ctx->params.hevc_min_qp, 0, 51);
	u32 max_qp = clamp_t(u32, ctx->params.hevc_max_qp, min_qp, 51);
	u32 cfg = hevc_throughput_cfg(ctx->crop.width, ctx->crop.height,
				      mt6789_venc_get_fps(ctx), cbr);
	u32 reg_38 = BIT(13) | (cfg << 10) | BIT(8) | BIT(7) | BIT(5) |
		     BIT(4) | BIT(3) | 3U;
	size_t pos = 0;
	int ret;

	mt6789_venc_hw_reset(dev);
	dev->last_ctx = ctx;

	hevc_write_seq_regs(ctx, rc_en, cbr, cq, qp_i, qp_p, min_qp, max_qp,
			    cbr ? 30 : 3, cbr ? 0 : 1);
	venc_write(dev, VENC_HEVC_SLICE_CTRL, reg_38);

	ret = hevc_gen_hw_header(ctx, 0, VENC_TRIG_VPS, VENC_IRQ_VPS_DONE,
				 true, rc_en, &pos);
	if (ret)
		return ret;
	ret = hevc_gen_hw_header(ctx, 1, VENC_TRIG_SPS, VENC_IRQ_SPS_DONE,
				 false, rc_en, &pos);
	if (ret)
		return ret;
	ret = hevc_gen_hw_header(ctx, 2, VENC_TRIG_PPS, VENC_IRQ_PPS_DONE,
				 false, rc_en, &pos);
	if (ret)
		return ret;

	ctx->hdr_len = pos;
	ctx->hdr_ready = true;
	ctx->hevc_seq_configured = true;
	dev_dbg(dev->dev, "HEVC HW headers built: %zu bytes (%*ph)\n",
		pos, (int)min_t(size_t, pos, 32), ctx->hdr_data);
	return 0;
}

int mt6789_venc_hevc_init_stream(struct mt6789_venc_ctx *ctx)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 mb_w_even = ALIGN(w, 32) >> 4;
	u32 mb_h_even = ALIGN(h, 32) >> 4;
	size_t luma_sz = ALIGN((size_t)mb_w_even * mb_h_even * 256, 128);
	size_t chroma_sz = ALIGN((size_t)mb_w_even * mb_h_even * 128, 128);
	size_t mv_sz = ALIGN((size_t)((ALIGN(w, 64) >> 4) & ~3U) *
			     mb_h_even * 4 + 128, 128);
	const char *fw_name;
	int ret;

	mv_sz = max_t(size_t, mv_sz, 4096);
	fw_name = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) ?
		  MT6789_VENC_FW_HEVC_CBR : MT6789_VENC_FW_HEVC_VBR;

	ret = mt6789_venc_load_rcpu_fw(ctx, fw_name);
	if (ret)
		return ret;

	ret = mt6789_venc_alloc_dma(dev, &ctx->rcpu_info, MT6789_VENC_RCPU_INFO_SIZE);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->frrc_info, MT6789_VENC_FRRC_INFO_SIZE);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->hdr_dma, MT6789_VENC_HDR_DMA_SIZE);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->rec_luma, luma_sz);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->rec_chroma, chroma_sz);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->ref_luma, luma_sz);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->ref_chroma, chroma_sz);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->mv1, mv_sz);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->mv2, mv_sz);
	if (ret)
		goto err;

	ctx->hevc_sao_luma = 1;
	ctx->hevc_sao_chroma = 1;
	ctx->hevc_seq_configured = false;
	ctx->bufs_allocated = true;
	return 0;

err:
	mt6789_venc_hevc_deinit_stream(ctx);
	return ret;
}

void mt6789_venc_hevc_deinit_stream(struct mt6789_venc_ctx *ctx)
{
	struct mt6789_venc_dev *dev = ctx->dev;

	mt6789_venc_free_dma(dev, &ctx->mv2);
	mt6789_venc_free_dma(dev, &ctx->mv1);
	mt6789_venc_free_dma(dev, &ctx->ref_chroma);
	mt6789_venc_free_dma(dev, &ctx->ref_luma);
	mt6789_venc_free_dma(dev, &ctx->rec_chroma);
	mt6789_venc_free_dma(dev, &ctx->rec_luma);
	mt6789_venc_free_dma(dev, &ctx->hdr_dma);
	mt6789_venc_free_dma(dev, &ctx->frrc_info);
	mt6789_venc_free_dma(dev, &ctx->rcpu_info);
	mt6789_venc_free_dma(dev, &ctx->rcpu_code);
	ctx->bufs_allocated = false;
	ctx->hevc_seq_configured = false;
}

int mt6789_venc_hevc_encode_frame(struct mt6789_venc_ctx *ctx,
				  const struct mt6789_venc_frame_in *in,
				  struct mt6789_venc_bs_out *out,
				  bool prepend_hdr)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 fps = mt6789_venc_get_fps(ctx);
	bool cq = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ);
	bool cbr = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	bool rc_en = !cq && ctx->params.frame_rc_en;
	u32 gop = ctx->params.gop_size;
	u32 qp_i, qp_p, min_qp, max_qp, ifrm_q_lim, ifrm_q_off;
	u32 cfg, reg_10, reg_38, sao_stat, idr_toggle = 0;
	bool is_idr, first_p_after_idr;
	dma_addr_t rec_luma, rec_chroma, ref_luma, ref_chroma, mv_cur, mv_ref;
	dma_addr_t bs_dma;
	size_t bs_avail, hdr_offset = 0;
	u32 irq_status = 0, hw_bytes;
	int ret;

	if (!ctx->hdr_ready) {
		ret = mt6789_venc_hevc_build_headers(ctx);
		if (ret)
			return ret;
	}

	is_idr = (ctx->frame_idx == 0) || ctx->force_keyframe ||
		 (gop > 0 && ctx->gop_cnt >= gop);
	if (is_idr) {
		ctx->force_keyframe = false;
		ctx->gop_cnt = 0;
		ctx->last_idr_idx = ctx->frame_idx;
		idr_toggle = ctx->idr_id & 1U;
		ctx->idr_id = idr_toggle ^ 1U;
		ctx->hevc_sao_luma = 1;
		ctx->hevc_sao_chroma = 1;
	}
	first_p_after_idr = !is_idr && (ctx->gop_cnt == 1);

	/* BSDMA VENC_BS_ADDR requires 128-byte alignment */
	if (prepend_hdr && is_idr && ctx->hdr_len > 0) {
		hdr_offset = ALIGN(ctx->hdr_len, 128);
		if (hdr_offset + 256 >= out->size)
			return -ENOSPC;
	}
	bs_dma = out->dma + hdr_offset;
	bs_avail = out->size - hdr_offset;

	/* Reset VENC hardware before every frame (matches stock HEVC_EncodeFrame) */
	mt6789_venc_hw_reset(dev);
	dev->last_ctx = ctx;

	if (!rc_en) {
		u32 q = cq ? clamp_t(u32, ctx->params.const_qp, 1, 51) :
			     clamp_t(u32, ctx->params.hevc_i_qp, 1, 51);
		qp_i = q;
		qp_p = cq ? q : clamp_t(u32, ctx->params.hevc_p_qp, 1, 51);
		min_qp = 0;
		max_qp = 51;
		ifrm_q_lim = 3;
		ifrm_q_off = 1;
	} else if (cbr) {
		qp_i = clamp_t(u32, ctx->params.hevc_i_qp, 1, 51);
		qp_p = clamp_t(u32, ctx->params.hevc_p_qp, 1, 51);
		min_qp = clamp_t(u32, ctx->params.hevc_min_qp, 16, 51);
		max_qp = clamp_t(u32, ctx->params.hevc_max_qp, min_qp, 51);
		ifrm_q_lim = 30;
		ifrm_q_off = 0;
	} else {
		qp_i = clamp_t(u32, ctx->params.hevc_i_qp, 1, 51);
		qp_p = clamp_t(u32, ctx->params.hevc_p_qp, 1, 51);
		min_qp = clamp_t(u32, ctx->params.hevc_min_qp, 0, 51);
		max_qp = clamp_t(u32, ctx->params.hevc_max_qp, min_qp, 51);
		ifrm_q_lim = 3;
		ifrm_q_off = 1;
	}

	/* Sequence-level MMRs */
	hevc_write_seq_regs(ctx, rc_en, cbr, cq, qp_i, qp_p, min_qp, max_qp,
			    ifrm_q_lim, ifrm_q_off);

	/* Frame-level MMRs */
	cfg = hevc_throughput_cfg(w, h, fps, cbr);
	reg_38 = BIT(13) | (cfg << 10) | BIT(8) | BIT(7) | BIT(5) |
		 ((ctx->hevc_sao_luma & 1U) << 4) |
		 ((ctx->hevc_sao_chroma & 1U) << 3) | 3U;

	reg_10 = BIT(15);
	if (is_idr)
		reg_10 |= BIT(2) | (idr_toggle << 3) | BIT(1);
	else if (!first_p_after_idr)
		reg_10 |= BIT(8);

	venc_write(dev, VENC_HEVC_POC_DELTA, 0);
	venc_write(dev, VENC_PIC_CTRL, reg_10);
	venc_write(dev, VENC_ENC_IDX, ctx->frame_idx);
	venc_write(dev, VENC_FRM_IDX, ctx->frame_idx);
	venc_write(dev, VENC_LAST_IDR_IDX, ctx->last_idr_idx);
	venc_write(dev, VENC_HEVC_SLICE_CTRL, reg_38);

	/* Ping-pong reconstructed / reference and MV buffers */
	if ((ctx->frame_idx & 1) == 0) {
		rec_luma = ctx->rec_luma.dma;
		rec_chroma = ctx->rec_chroma.dma;
		ref_luma = ctx->ref_luma.dma;
		ref_chroma = ctx->ref_chroma.dma;
		mv_cur = ctx->mv1.dma;
		mv_ref = ctx->mv2.dma;
	} else {
		rec_luma = ctx->ref_luma.dma;
		rec_chroma = ctx->ref_chroma.dma;
		ref_luma = ctx->rec_luma.dma;
		ref_chroma = ctx->rec_chroma.dma;
		mv_cur = ctx->mv2.dma;
		mv_ref = ctx->mv1.dma;
	}

	venc_write(dev, VENC_BS_ADDR, (u32)(bs_dma >> 4));
	venc_write(dev, VENC_BS_SIZE, (u32)(bs_avail >> 7));
	venc_write(dev, VENC_SRC_Y_ADDR, (u32)(in->y_dma >> 4));
	venc_write(dev, VENC_SRC_U_ADDR, (u32)(in->u_dma >> 4));
	venc_write(dev, VENC_SRC_V_ADDR, (u32)(in->v_dma >> 4));
	venc_write(dev, VENC_REC_LUMA_ADDR, (u32)(rec_luma >> 4));
	venc_write(dev, VENC_REC_CHROMA_ADDR, (u32)(rec_chroma >> 4));
	venc_write(dev, VENC_REF_LUMA_ADDR, (u32)(ref_luma >> 4));
	venc_write(dev, VENC_REF_CHROMA_ADDR, (u32)(ref_chroma >> 4));
	venc_write(dev, VENC_RCPU_CODE_ADDR, (u32)(ctx->rcpu_code.dma >> 4));
	venc_write(dev, VENC_RCPU_INFO_ADDR, (u32)(ctx->rcpu_info.dma >> 4));
	venc_write(dev, VENC_MV1_ADDR, (u32)(mv_cur >> 4));
	venc_write(dev, VENC_MV2_ADDR, (u32)(mv_ref >> 4));
	venc_write(dev, VENC_FRRC_INFO_ADDR, (u32)(ctx->frrc_info.dma >> 4));

	ret = mt6789_venc_hw_trigger_wait(dev, VENC_IRQ_EN_HEVC,
					  hevc_hw_mode_sel(ctx, 3,
							   !ctx->hevc_seq_configured,
							   rc_en),
					  VENC_TRIG_FRAME,
					  VENC_IRQ_FRAME_DONE | VENC_IRQ_BS_FULL,
					  &irq_status);
	ctx->hevc_seq_configured = true;
	hw_bytes = venc_read(dev, VENC_BS_BYTE_CNT);
	sao_stat = venc_read(dev, VENC_HEVC_SAO_STAT);

	if (ret) {
		dev_err(dev->dev, "HEVC encode frame %u failed (ret=%d, irq=0x%x)\n",
			ctx->frame_idx, ret, irq_status);
		mt6789_venc_hw_dump_debug(dev, "HEVC", in, out);
		venc_write(dev, VENC_HEVC_SLICE_CTRL, 0);
		venc_write(dev, VENC_CLOCK_GATE, 0);
		mt6789_venc_hw_reset(dev);
		ctx->hevc_seq_configured = false;
		return ret;
	}
	venc_write(dev, VENC_HEVC_SLICE_CTRL, 0);
	venc_write(dev, VENC_CLOCK_GATE, 0);
	if (irq_status & VENC_IRQ_BS_FULL) {
		dev_err(dev->dev, "HEVC bitstream buffer full (%zu bytes)\n", bs_avail);
		return -ENOSPC;
	}
	if (hw_bytes > bs_avail) {
		dev_err(dev->dev, "HEVC hw_bytes %u exceeds buffer %zu\n",
			hw_bytes, bs_avail);
		return -EIO;
	}

	/* Update adaptive SAO decision for next P-frame (HEVC_SliceSAOInfo) */
	ctx->hevc_sao_luma = (sao_stat & 0xffffU) ? 1 : 0;
	ctx->hevc_sao_chroma = (sao_stat >> 16) ? 1 : 0;

	if (hdr_offset > 0) {
		if (out->va) {
			memcpy(out->va, ctx->hdr_data, ctx->hdr_len);
			if (hdr_offset != ctx->hdr_len)
				memmove((u8 *)out->va + ctx->hdr_len,
					(u8 *)out->va + hdr_offset, hw_bytes);
			out->bytesused = ctx->hdr_len + hw_bytes;
		} else {
			out->bytesused = hdr_offset + hw_bytes;
		}
	} else {
		out->bytesused = hw_bytes;
	}

	out->is_keyframe = is_idr;
	ctx->frame_idx++;
	ctx->gop_cnt++;
	return 0;
}
