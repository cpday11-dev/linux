// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 VENC H.264/AVC encoder backend.
 */

#include <linux/align.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "mt6789_venc.h"
#include "mt6789_venc_regs.h"

/* Minimal Annex-B RBSP bitwriter with 0x000003 emulation prevention */
struct h264_bitwriter {
	u8 rbsp[256];
	u32 bitpos;
};

static void bw_put_bit(struct h264_bitwriter *bw, u32 bit)
{
	u32 byte_idx = bw->bitpos >> 3;
	u32 bit_idx = 7 - (bw->bitpos & 7);

	if (byte_idx >= sizeof(bw->rbsp))
		return;
	if ((bw->bitpos & 7) == 0)
		bw->rbsp[byte_idx] = 0;
	if (bit & 1)
		bw->rbsp[byte_idx] |= BIT(bit_idx);
	bw->bitpos++;
}

static void bw_put_bits(struct h264_bitwriter *bw, u32 val, u32 nbits)
{
	while (nbits--)
		bw_put_bit(bw, (val >> nbits) & 1);
}

static void bw_put_ue(struct h264_bitwriter *bw, u32 val)
{
	u32 code = val + 1;
	u32 bits = 0;
	u32 tmp = code;

	while (tmp > 1) {
		tmp >>= 1;
		bits++;
	}
	bw_put_bits(bw, 0, bits);
	bw_put_bits(bw, code, bits + 1);
}

static void bw_put_se(struct h264_bitwriter *bw, s32 val)
{
	u32 mapped = (val <= 0) ? (u32)(-2 * val) : (u32)(2 * val - 1);

	bw_put_ue(bw, mapped);
}

static void bw_put_rbsp_trailing(struct h264_bitwriter *bw)
{
	bw_put_bit(bw, 1);
	while (bw->bitpos & 7)
		bw_put_bit(bw, 0);
}

static size_t bw_emit_nal(const struct h264_bitwriter *bw, u8 nal_hdr,
			  u8 *dst, size_t max_len)
{
	size_t rbsp_len = bw->bitpos >> 3;
	size_t out = 0;
	int zeros = 0;
	size_t i;

	if (max_len < 6)
		return 0;

	/* Annex-B 4-byte start code + NAL header */
	dst[out++] = 0x00;
	dst[out++] = 0x00;
	dst[out++] = 0x00;
	dst[out++] = 0x01;
	dst[out++] = nal_hdr;

	for (i = 0; i < rbsp_len && out + 2 < max_len; i++) {
		u8 b = bw->rbsp[i];

		if (zeros == 2 && b <= 0x03) {
			dst[out++] = 0x03;
			zeros = 0;
		}
		dst[out++] = b;
		zeros = (b == 0x00) ? (zeros + 1) : 0;
	}

	return out;
}

static u8 h264_profile_idc(u32 v4l2_profile)
{
	switch (v4l2_profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		return 66;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
	default:
		return 100;
	}
}

static u8 h264_level_idc(u32 v4l2_level, u32 w, u32 h, u32 fps)
{
	static const u8 tbl[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_0] = 10,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1B]  = 9,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = 11,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_2] = 12,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = 13,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_0] = 20,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_1] = 21,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_2] = 22,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 30,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 32,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 41,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 42,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = 50,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_1] = 51,
	};
	u32 mb_fs = (ALIGN(w, 16) >> 4) * (ALIGN(h, 16) >> 4);
	u32 mb_ps = mb_fs * max(fps, 1U);
	u8 lvl = (v4l2_level < ARRAY_SIZE(tbl) && tbl[v4l2_level]) ?
		 tbl[v4l2_level] : 41;
	u8 min_lvl = 31;

	if (mb_fs > 8704 || mb_ps > 522240)
		min_lvl = 50;
	else if (mb_fs > 8192 || mb_ps > 245760)
		min_lvl = 42;
	else if (mb_fs > 5120 || mb_ps > 216000)
		min_lvl = 40;
	else if (mb_fs > 3600 || mb_ps > 108000)
		min_lvl = 32;

	return max(lvl, min_lvl);
}

static u32 h264_config_mode(u32 w, u32 h, u32 fps)
{
	u32 pixels = ALIGN(w, 16) * ALIGN(h, 16);

	if (pixels <= 1280U * 736U && fps <= 60)
		return 1;
	if (pixels <= 1920U * 1088U && fps <= 30)
		return 2;
	return 3;
}

static bool h264_use_cabac(const struct mt6789_venc_ctx *ctx)
{
	u8 profile = h264_profile_idc(ctx->params.h264_profile);

	if (profile == 66)
		return false;
	return ctx->params.h264_entropy ==
	       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC;
}

static void h264_vui_color_params(const struct mt6789_venc_ctx *ctx,
				  u8 *primaries, u8 *transfer,
				  u8 *matrix, bool *full_range)
{
	*full_range = (ctx->out_pix.quantization == V4L2_QUANTIZATION_FULL_RANGE);

	switch (ctx->out_pix.colorspace) {
	case V4L2_COLORSPACE_SMPTE170M:
		*primaries = 6;
		*transfer = 6;
		*matrix = 6;
		break;
	case V4L2_COLORSPACE_SRGB:
	case V4L2_COLORSPACE_JPEG:
		*primaries = 1;
		*transfer = 13;
		*matrix = 6;
		if (ctx->out_pix.colorspace == V4L2_COLORSPACE_JPEG)
			*full_range = true;
		break;
	case V4L2_COLORSPACE_REC709:
	default:
		*primaries = 1;
		*transfer = 1;
		*matrix = 1;
		break;
	}

	switch (ctx->out_pix.ycbcr_enc) {
	case V4L2_YCBCR_ENC_601:
		*matrix = 6;
		break;
	case V4L2_YCBCR_ENC_709:
		*matrix = 1;
		break;
	default:
		break;
	}
}

int mt6789_venc_h264_build_headers(struct mt6789_venc_ctx *ctx)
{
	struct h264_bitwriter bw;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 mb_w = ALIGN(w, 16) >> 4;
	u32 mb_h = ALIGN(h, 16) >> 4;
	u32 crop_r = (ALIGN(w, 16) - w) >> 1;
	u32 crop_b = (ALIGN(h, 16) - h) >> 1;
	u32 fps = mt6789_venc_get_fps(ctx);
	u8 profile = h264_profile_idc(ctx->params.h264_profile);
	u8 level = h264_level_idc(ctx->params.h264_level, w, h, fps);
	u8 constraint = 0;
	bool cabac = h264_use_cabac(ctx);
	bool transform_8x8 = (profile == 100);
	u8 primaries, transfer, matrix;
	bool full_range;
	size_t pos = 0;

	if (ctx->params.h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE)
		constraint = 0xc0;
	else if (profile == 66)
		constraint = 0x80;

	/* ---- Build SPS (NAL type 7, nal_ref_idc = 3 => 0x67) ---- */
	memset(&bw, 0, sizeof(bw));
	bw_put_bits(&bw, profile, 8);
	bw_put_bits(&bw, constraint, 8);
	bw_put_bits(&bw, level, 8);
	bw_put_ue(&bw, 0); /* seq_parameter_set_id */

	if (profile == 100) {
		bw_put_ue(&bw, 1); /* chroma_format_idc = 4:2:0 */
		bw_put_ue(&bw, 0); /* bit_depth_luma_minus8 */
		bw_put_ue(&bw, 0); /* bit_depth_chroma_minus8 */
		bw_put_bit(&bw, 0); /* qpprime_y_zero_transform_bypass_flag */
		bw_put_bit(&bw, 0); /* seq_scaling_matrix_present_flag */
	}

	/*
	 * MT6789 H.264 slice header hardware emits 16-bit frame_num and
	 * 16-bit pic_order_cnt_lsb (verified against stock H264_EncodeSPS).
	 */
	bw_put_ue(&bw, 12); /* log2_max_frame_num_minus4 */
	bw_put_ue(&bw, 0);  /* pic_order_cnt_type */
	bw_put_ue(&bw, 12); /* log2_max_pic_order_cnt_lsb_minus4 */
	bw_put_ue(&bw, 1);  /* max_num_ref_frames */
	bw_put_bit(&bw, 0); /* gaps_in_frame_num_value_allowed_flag */
	bw_put_ue(&bw, mb_w - 1);
	bw_put_ue(&bw, mb_h - 1);
	bw_put_bit(&bw, 1); /* frame_mbs_only_flag */
	bw_put_bit(&bw, 1); /* direct_8x8_inference_flag */

	if (crop_r || crop_b) {
		bw_put_bit(&bw, 1); /* frame_cropping_flag */
		bw_put_ue(&bw, 0);
		bw_put_ue(&bw, crop_r);
		bw_put_ue(&bw, 0);
		bw_put_ue(&bw, crop_b);
	} else {
		bw_put_bit(&bw, 0);
	}

	/* VUI parameters: colorimetry + timing + low-latency DPB hint */
	h264_vui_color_params(ctx, &primaries, &transfer, &matrix, &full_range);
	bw_put_bit(&bw, 1); /* vui_parameters_present_flag */
	bw_put_bit(&bw, 0); /* aspect_ratio_info_present_flag */
	bw_put_bit(&bw, 0); /* overscan_info_present_flag */
	bw_put_bit(&bw, 1); /* video_signal_type_present_flag */
	bw_put_bits(&bw, 5, 3); /* video_format = unspecified */
	bw_put_bit(&bw, full_range ? 1 : 0);
	bw_put_bit(&bw, 1); /* colour_description_present_flag */
	bw_put_bits(&bw, primaries, 8);
	bw_put_bits(&bw, transfer, 8);
	bw_put_bits(&bw, matrix, 8);
	bw_put_bit(&bw, 0); /* chroma_loc_info_present_flag */
	bw_put_bit(&bw, 1); /* timing_info_present_flag */
	bw_put_bits(&bw, ctx->params.fps_den ? ctx->params.fps_den : 1, 32);
	bw_put_bits(&bw, (ctx->params.fps_num ? ctx->params.fps_num : 30) * 2, 32);
	bw_put_bit(&bw, 0); /* fixed_frame_rate_flag */
	bw_put_bit(&bw, 0); /* nal_hrd_parameters_present_flag */
	bw_put_bit(&bw, 0); /* vcl_hrd_parameters_present_flag */
	bw_put_bit(&bw, 0); /* pic_struct_present_flag */
	bw_put_bit(&bw, 1); /* bitstream_restriction_flag */
	bw_put_bit(&bw, 1); /* motion_vectors_over_pic_boundaries_flag */
	bw_put_ue(&bw, 0);  /* max_bytes_per_pic_denom */
	bw_put_ue(&bw, 0);  /* max_bits_per_mb_denom */
	bw_put_ue(&bw, 11); /* log2_max_mv_length_horizontal */
	bw_put_ue(&bw, 11); /* log2_max_mv_length_vertical */
	bw_put_ue(&bw, 0);  /* max_num_reorder_frames */
	bw_put_ue(&bw, 1);  /* max_dec_frame_buffering */
	bw_put_rbsp_trailing(&bw);

	pos += bw_emit_nal(&bw, 0x67, ctx->hdr_data + pos,
			   sizeof(ctx->hdr_data) - pos);

	/* ---- Build PPS (NAL type 8, nal_ref_idc = 3 => 0x68) ---- */
	memset(&bw, 0, sizeof(bw));
	bw_put_ue(&bw, 0);  /* pic_parameter_set_id */
	bw_put_ue(&bw, 0);  /* seq_parameter_set_id */
	bw_put_bit(&bw, cabac ? 1 : 0); /* entropy_coding_mode_flag */
	bw_put_bit(&bw, 0); /* bottom_field_pic_order_in_frame_present_flag */
	bw_put_ue(&bw, 0);  /* num_slice_groups_minus1 */
	bw_put_ue(&bw, 1);  /* num_ref_idx_l0_default_active_minus1 */
	bw_put_ue(&bw, 1);  /* num_ref_idx_l1_default_active_minus1 */
	bw_put_bit(&bw, 0); /* weighted_pred_flag */
	bw_put_bits(&bw, 0, 2); /* weighted_bipred_idc */
	bw_put_se(&bw, 0);  /* pic_init_qp_minus26 */
	bw_put_se(&bw, 0);  /* pic_init_qs_minus26 */
	bw_put_se(&bw, 0);  /* chroma_qp_index_offset */
	bw_put_bit(&bw, 1); /* deblocking_filter_control_present_flag */
	bw_put_bit(&bw, 0); /* constrained_intra_pred_flag */
	bw_put_bit(&bw, 0); /* redundant_pic_cnt_present_flag */
	if (transform_8x8) {
		bw_put_bit(&bw, 1); /* transform_8x8_mode_flag */
		bw_put_bit(&bw, 0); /* pic_scaling_matrix_present_flag */
		bw_put_se(&bw, 0);  /* second_chroma_qp_index_offset */
	}
	bw_put_rbsp_trailing(&bw);

	pos += bw_emit_nal(&bw, 0x68, ctx->hdr_data + pos,
			   sizeof(ctx->hdr_data) - pos);

	ctx->hdr_len = pos;
	ctx->hdr_ready = true;
	return 0;
}

int mt6789_venc_h264_init_stream(struct mt6789_venc_ctx *ctx)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 mb_w_even = ALIGN(w, 32) >> 4;
	u32 mb_h_even = ALIGN(h, 32) >> 4;
	size_t luma_sz = ALIGN((size_t)mb_w_even * mb_h_even * 256, 128);
	size_t chroma_sz = ALIGN((size_t)mb_w_even * mb_h_even * 128, 128);
	size_t mv_sz = ALIGN((size_t)((ALIGN(w, 128) >> 2) & ~0x1fU) *
			     mb_h_even * 2 + 128, 128);
	int ret;

	mv_sz = max_t(size_t, mv_sz, 4096);

	ret = mt6789_venc_load_rcpu_fw(ctx, MT6789_VENC_FW_H264);
	if (ret)
		return ret;

	ret = mt6789_venc_alloc_dma(dev, &ctx->rcpu_info, MT6789_VENC_RCPU_INFO_SIZE);
	if (ret)
		goto err;
	ret = mt6789_venc_alloc_dma(dev, &ctx->frrc_info, MT6789_VENC_FRRC_INFO_SIZE);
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

	mt6789_venc_h264_build_headers(ctx);
	ctx->bufs_allocated = true;
	return 0;

err:
	mt6789_venc_h264_deinit_stream(ctx);
	return ret;
}

void mt6789_venc_h264_deinit_stream(struct mt6789_venc_ctx *ctx)
{
	struct mt6789_venc_dev *dev = ctx->dev;

	mt6789_venc_free_dma(dev, &ctx->mv2);
	mt6789_venc_free_dma(dev, &ctx->mv1);
	mt6789_venc_free_dma(dev, &ctx->ref_chroma);
	mt6789_venc_free_dma(dev, &ctx->ref_luma);
	mt6789_venc_free_dma(dev, &ctx->rec_chroma);
	mt6789_venc_free_dma(dev, &ctx->rec_luma);
	mt6789_venc_free_dma(dev, &ctx->frrc_info);
	mt6789_venc_free_dma(dev, &ctx->rcpu_info);
	mt6789_venc_free_dma(dev, &ctx->rcpu_code);
	ctx->bufs_allocated = false;
}

int mt6789_venc_h264_encode_frame(struct mt6789_venc_ctx *ctx,
				  const struct mt6789_venc_frame_in *in,
				  struct mt6789_venc_bs_out *out,
				  bool prepend_hdr)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	u32 w = ctx->crop.width;
	u32 h = ctx->crop.height;
	u32 aligned_w = ALIGN(w, 16);
	u32 aligned_h = ALIGN(h, 16);
	u32 mb_w = aligned_w >> 4;
	u32 mb_h = aligned_h >> 4;
	u32 w_pad = aligned_w - w;
	u32 h_pad = aligned_h - h;
	u32 y_pitch_mb = ctx->out_pix.plane_fmt[0].bytesperline >> 4;
	u32 uv_pitch_mb = mt6789_venc_calc_uv_pitch_mb(ctx);
	u32 fps = mt6789_venc_get_fps(ctx);
	u32 cfg_mode = h264_config_mode(w, h, fps);
	u8 profile = h264_profile_idc(ctx->params.h264_profile);
	u8 level = h264_level_idc(ctx->params.h264_level, w, h, fps);
	bool cabac = h264_use_cabac(ctx);
	bool transform_8x8 = (profile == 100);
	bool cqp = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) ||
		   !ctx->params.frame_rc_en;
	bool cbr = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	bool rc_en = !cqp;
	u32 bitrate_kbps = clamp_t(u32, ctx->params.bitrate / 1000, 64, 40000);
	u32 gop = ctx->params.gop_size;
	u32 idr_period = (gop > 0 && gop < 1024) ? gop : 0;
	u32 period_of_i = (gop > 0 && gop < 31) ? gop : 0;
	u32 qp_i, qp_p, min_qp, max_qp, ifrm_q_lim, ifrm_q_off;
	u32 f1e0, f204, f208, f20c, f210;
	u32 profile_bits, mode_bits;
	u32 reg_04, reg_08, reg_0c, reg_10, reg_28, reg_30, reg_48, reg_4c, reg_50, reg_00;
	u32 idr_toggle = 0;
	bool is_idr, first_p_after_idr;
	dma_addr_t rec_luma, rec_chroma, ref_luma, ref_chroma, mv_cur, mv_ref;
	dma_addr_t bs_dma;
	size_t bs_avail, hdr_offset = 0;
	u32 irq_status = 0, hw_bytes;
	int ret;

	if (!ctx->hdr_ready)
		mt6789_venc_h264_build_headers(ctx);

	is_idr = (ctx->frame_idx == 0) || ctx->force_keyframe ||
		 (gop > 0 && ctx->gop_cnt >= gop);
	if (is_idr) {
		ctx->force_keyframe = false;
		ctx->gop_cnt = 0;
		ctx->last_idr_idx = ctx->frame_idx;
		idr_toggle = ctx->idr_id & 1U;
		ctx->idr_id = idr_toggle ^ 1U;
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

	/* Reset VENC hardware before every frame (matches stock H264_EncodeFrameStart) */
	mt6789_venc_hw_reset(dev);
	dev->last_ctx = ctx;

	/* Initial QP and RC limits */
	if (cqp) {
		u32 q = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) ?
			clamp_t(u32, ctx->params.const_qp, 1, 51) :
			clamp_t(u32, ctx->params.h264_i_qp, 1, 51);
		qp_i = q;
		qp_p = (ctx->params.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) ?
		       q : clamp_t(u32, ctx->params.h264_p_qp, 1, 51);
		min_qp = 0;
		max_qp = 51;
		ifrm_q_lim = 3;
		ifrm_q_off = 1;
	} else if (cbr) {
		qp_i = clamp_t(u32, ctx->params.h264_i_qp, 1, 51);
		qp_p = clamp_t(u32, ctx->params.h264_p_qp, 1, 51);
		min_qp = clamp_t(u32, ctx->params.h264_min_qp, 16, 51);
		max_qp = clamp_t(u32, ctx->params.h264_max_qp, min_qp, 51);
		ifrm_q_lim = 30;
		ifrm_q_off = 0;
	} else {
		qp_i = clamp_t(u32, ctx->params.h264_i_qp, 1, 51);
		qp_p = clamp_t(u32, ctx->params.h264_p_qp, 1, 51);
		min_qp = clamp_t(u32, ctx->params.h264_min_qp, 0, 51);
		max_qp = clamp_t(u32, ctx->params.h264_max_qp, min_qp, 51);
		ifrm_q_lim = 3;
		ifrm_q_off = 1;
	}

	/* Throughput / search-range settings (H264_ThroughputSetting) */
	f1e0 = (cfg_mode <= 2) ? 1 : 0;
	if (profile == 100) {
		f204 = 4;
		f208 = 4;
		f20c = (cfg_mode <= 2) ? 2 : 4;
		f210 = (cfg_mode <= 2) ? 2 : 4;
	} else {
		f204 = 0;
		f208 = 4;
		f20c = 0;
		f210 = (cfg_mode <= 2) ? 2 : 4;
	}

	if (profile == 66)
		profile_bits = 0;
	else if (profile == 77)
		profile_bits = BIT(29);
	else
		profile_bits = BIT(30);

	if (cfg_mode == 1)
		mode_bits = 0x200000;
	else if (cfg_mode == 2)
		mode_bits = 0x000000;
	else
		mode_bits = 0x400000;

	/* Sequence-level MMRs */
	reg_04 = (qp_i << 26) | (period_of_i << 14) | idr_period;
	reg_08 = (24U << 26) | (2U << 24) | (3U << 21) | BIT(19) | BIT(18) |
		 BIT(17) | (qp_p << 10) | (3U << 8) | (5U << 5) | BIT(3) |
		 BIT(2) | BIT(1) | f1e0;
	reg_0c = (f204 << 29) | (f208 << 26) | (f20c << 23) | (f210 << 20) |
		 (0xfU << 16) | BIT(15);
	reg_28 = ((u32)ctx->out_fmt->scan_type << 29) |
		 ((uv_pitch_mb & 0x1ffU) << 20) |
		 ((y_pitch_mb & 0x1ffU) << 11) |
		 ((w_pad & 0x3fU) << 5) |
		 (h_pad & 0x1fU);
	/*
	 * VENC_PROFILE_LEVEL (0x30):
	 *   bit 31:    CABAC enable (entropy_coding_mode_flag)
	 *   bit 30:29: profile (0=Baseline, 1=Main, 2=High)
	 *   bit 28:    MBAFF/interlace enable (0 for progressive)
	 *   bit 27:22: level_idc
	 *   bit 21:    transform_8x8_mode_flag
	 */
	reg_30 = ((u32)cabac << 31) | profile_bits |
		 ((u32)level << 22) | ((u32)transform_8x8 << 21);

	reg_48 = (rc_en ? (bitrate_kbps | 0x40000U) : 0) |
		 (cqp ? 0x20000U : 0);
	reg_4c = (fps << 16) | (cqp ? 0x386aU : (0x0500U | (cbr ? 12U : 3U)));
	reg_50 = (ifrm_q_lim << 24) | (ifrm_q_off << 16) |
		 (max_qp << 8) | min_qp;

	venc_write(dev, VENC_RGB_FMT_CFG, 0);
	venc_write(dev, VENC_RGB_STRIDE, 0);
	venc_write(dev, VENC_RGB_CSC_CFG, 0);

	venc_write(dev, VENC_ENC_CFG0, reg_04);
	venc_write(dev, VENC_ENC_CFG1, reg_08);
	venc_write(dev, VENC_ENC_CFG2, reg_0c);
	venc_write(dev, VENC_PIC_MB_SIZE, (mb_h << 16) | mb_w);
	venc_write(dev, VENC_SRC_CFG, reg_28);
	venc_write(dev, VENC_PIC_MB_NUM, mb_w * mb_h);
	venc_write(dev, VENC_PROFILE_LEVEL, reg_30);

	venc_write(dev, VENC_RC_BITRATE, reg_48);
	venc_write(dev, VENC_RC_FPS_MODE, reg_4c);
	venc_write(dev, VENC_RC_QP_LIMIT, reg_50);
	venc_write(dev, VENC_RC_MISC, 0x808);
	venc_write(dev, VENC_AXI_BURST_CFG, 6);
	venc_write(dev, VENC_MISC_CFG, 0x200);
	venc_write(dev, VENC_SMI_PERF1, 0x21);
	venc_write(dev, VENC_SMI_PERF2, 0x21);
	/* Keep UFO (bit 0 of 0x1c0) disabled for uncompressed rec/ref buffers */
	venc_write(dev, VENC_SMI_ULTRA_CTRL, 0);
	venc_write(dev, VENC_CORE_NUM_CFG, 0);
	venc_write(dev, VENC_H264_EXT_CFG, 0);
	venc_write(dev, VENC_MULTI_CORE_ID, 0);
	venc_write(dev, VENC_H264_EXT_CFG2, 0);

	/* Frame-level MMRs */
	reg_10 = 0x03020400U | 0x00100000U | mode_bits | 0x00008000U;
	if (is_idr)
		reg_10 |= 0x3000U | BIT(2) | (idr_toggle << 3) | BIT(1);
	else if (!first_p_after_idr)
		reg_10 |= BIT(8);

	venc_write(dev, VENC_PIC_CTRL, reg_10);
	venc_write(dev, VENC_ENC_IDX, ctx->frame_idx);
	venc_write(dev, VENC_FRM_IDX, ctx->frame_idx);
	venc_write(dev, VENC_LAST_IDR_IDX, ctx->last_idr_idx);
	venc_write(dev, VENC_RC_CFG3, 0xff);
	venc_write(dev, VENC_H264_SLICE_EXT, 0);
	venc_write(dev, VENC_H264_LTR_CTRL0, 0);
	venc_write(dev, VENC_H264_LTR_CTRL1, 0);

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
	venc_write(dev, VENC_FRRC_INFO_ADDR, (u32)(ctx->frrc_info.dma >> 4));
	venc_write(dev, VENC_MV1_ADDR, (u32)(mv_cur >> 4));
	venc_write(dev, VENC_MV2_ADDR, (u32)(mv_ref >> 4));

	if (rc_en)
		venc_write(dev, VENC_RC_EXT, 0);

	reg_00 = 0x0200bf60U;
	if (rc_en)
		reg_00 |= 0x0d200000U | BIT(4) |
			  (ctx->frame_idx == 0 ? BIT(22) : BIT(23));

	ret = mt6789_venc_hw_trigger_wait(dev, VENC_IRQ_EN_H264, reg_00,
					  VENC_TRIG_FRAME,
					  VENC_IRQ_FRAME_DONE | VENC_IRQ_BS_FULL,
					  &irq_status);
	hw_bytes = venc_read(dev, VENC_BS_BYTE_CNT);

	if (ret) {
		dev_err(dev->dev, "H.264 encode frame %u failed (ret=%d, irq=0x%x)\n",
			ctx->frame_idx, ret, irq_status);
		mt6789_venc_hw_dump_debug(dev, "H264", in, out);
		venc_write(dev, VENC_CLOCK_GATE, 0);
		mt6789_venc_hw_reset(dev);
		return ret;
	}
	venc_write(dev, VENC_CLOCK_GATE, 0);
	if (irq_status & VENC_IRQ_BS_FULL) {
		dev_err(dev->dev, "H.264 bitstream buffer full (%zu bytes)\n", bs_avail);
		return -ENOSPC;
	}
	if (hw_bytes > bs_avail) {
		dev_err(dev->dev, "H.264 hw_bytes %u exceeds buffer %zu\n",
			hw_bytes, bs_avail);
		return -EIO;
	}

	/* Join SPS+PPS seamlessly in front of IDR slice */
	if (hdr_offset > 0) {
		if (out->va) {
			memcpy(out->va, ctx->hdr_data, ctx->hdr_len);
			if (hdr_offset != ctx->hdr_len)
				memmove((u8 *)out->va + ctx->hdr_len,
					(u8 *)out->va + hdr_offset, hw_bytes);
			out->bytesused = ctx->hdr_len + hw_bytes;
		} else {
			/* Fallback if capture buffer has no kernel mapping */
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
