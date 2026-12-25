// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) H.264 / AVC stateful hardware video decoder.
 *
 * Implements Annex-B NAL splitting, RBSP SPS/PPS parsing, full ISO/IEC
 * 14496-10 DPB / POC / reference list management (short-term & long-term,
 * sliding window & MMCO, B-frame POC display reordering), and MT6789
 * direct-MMIO AVC_VLD hardware barrel-shifter slice decoding (Baseline,
 * Main, and High profiles, 8-bit 4:2:0, single- and multi-slice).
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mt6789_vdec.h"
#include "mt6789_vdec_regs.h"

#define H264_MAX_SPS		32
#define H264_MAX_PPS		256
#define H264_MAX_REFS		16
#define H264_MAX_MMCO		32
#define H264_POLL_US		20000

#define H264_NAL_SLICE		1
#define H264_NAL_IDR_SLICE	5
#define H264_NAL_SEI		6
#define H264_NAL_SPS		7
#define H264_NAL_PPS		8
#define H264_NAL_AUD		9

#define H264_SLICE_P		0
#define H264_SLICE_B		1
#define H264_SLICE_I		2

/* H.264 zig-zag scan -> raster index tables (matching MT6789 Q-SRAM layout) */
static const u8 h264_zz_scan4[16] = {
	 0,  1,  4,  8,  5,  2,  3,  6,
	 9, 12, 13, 10,  7, 11, 14, 15,
};

static const u8 h264_zz_scan8[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63,
};

/* Default H.264 scaling matrices in zig-zag scan order */
static const u8 h264_default_4x4_intra_zz[16] = {
	 6, 13, 13, 20, 20, 20, 28, 28,
	28, 28, 32, 32, 32, 37, 37, 42
};

static const u8 h264_default_4x4_inter_zz[16] = {
	10, 14, 14, 20, 20, 20, 24, 24,
	24, 24, 27, 27, 27, 30, 30, 34
};

static const u8 h264_default_8x8_intra_zz[64] = {
	 6, 10, 10, 13, 11, 13, 16, 16,
	16, 16, 18, 18, 18, 18, 18, 23,
	23, 23, 23, 23, 23, 25, 25, 25,
	25, 25, 25, 25, 27, 27, 27, 27,
	27, 27, 27, 27, 29, 29, 29, 29,
	29, 29, 29, 31, 31, 31, 31, 31,
	31, 33, 33, 33, 33, 33, 36, 36,
	36, 36, 38, 38, 38, 40, 40, 42
};

static const u8 h264_default_8x8_inter_zz[64] = {
	 9, 13, 13, 15, 13, 15, 17, 17,
	17, 17, 19, 19, 19, 19, 19, 21,
	21, 21, 21, 21, 21, 22, 22, 22,
	22, 22, 22, 22, 24, 24, 24, 24,
	24, 24, 24, 24, 25, 25, 25, 25,
	25, 25, 25, 27, 27, 27, 27, 27,
	27, 28, 28, 28, 28, 28, 30, 30,
	30, 30, 32, 32, 32, 33, 33, 35
};

static void h264_copy_zz_to_raster(u8 *dst, const u8 *src_zz, int size)
{
	const u8 *scan = (size == 16) ? h264_zz_scan4 : h264_zz_scan8;
	int j;

	for (j = 0; j < size; j++)
		dst[scan[j]] = src_zz[j];
}

static const u8 h264_flat_16[64] = {
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16,
};

struct h264_sps {
	bool valid;
	u8 profile_idc;
	u8 level_idc;
	u8 sps_id;
	u8 chroma_format_idc;
	u8 separate_colour_plane_flag;
	u8 bit_depth_luma_minus8;
	u8 bit_depth_chroma_minus8;
	u8 seq_scaling_matrix_present;
	u8 scaling_list_4x4[6][16];
	u8 scaling_list_8x8[2][64];
	u8 scaling_present[8];
	u8 log2_max_frame_num_minus4;
	u8 pic_order_cnt_type;
	u8 log2_max_pic_order_cnt_lsb_minus4;
	u8 delta_pic_order_always_zero_flag;
	s32 offset_for_non_ref_pic;
	s32 offset_for_top_to_bottom_field;
	u32 num_ref_frames_in_poc_cycle;
	s32 offset_for_ref_frame[256];
	u32 max_num_ref_frames;
	u8 gaps_in_frame_num_allowed;
	u32 pic_width_in_mbs_minus1;
	u32 pic_height_in_map_units_minus1;
	u8 frame_mbs_only_flag;
	u8 mb_adaptive_frame_field_flag;
	u8 direct_8x8_inference_flag;
	u32 crop_left;
	u32 crop_right;
	u32 crop_top;
	u32 crop_bottom;
	u32 coded_w;
	u32 coded_h;
	u32 disp_w;
	u32 disp_h;
	bool has_vui_reorder;
	u32 max_num_reorder_frames;
	u32 max_dec_frame_buffering;
};

struct h264_pps {
	bool valid;
	u8 pps_id;
	u8 sps_id;
	u8 entropy_coding_mode_flag;
	u8 bottom_field_pic_order_in_frame_present_flag;
	u32 num_slice_groups_minus1;
	u32 num_ref_idx_l0_default_active_minus1;
	u32 num_ref_idx_l1_default_active_minus1;
	u8 weighted_pred_flag;
	u8 weighted_bipred_idc;
	s32 pic_init_qp_minus26;
	s32 pic_init_qs_minus26;
	s32 chroma_qp_index_offset;
	u8 deblocking_filter_control_present_flag;
	u8 constrained_intra_pred_flag;
	u8 redundant_pic_cnt_present_flag;
	u8 transform_8x8_mode_flag;
	u8 pic_scaling_matrix_present;
	u8 scaling_list_4x4[6][16];
	u8 scaling_list_8x8[2][64];
	u8 scaling_present[8];
	s32 second_chroma_qp_index_offset;
};

struct h264_mmco {
	u8 op;
	u32 arg1;
	u32 arg2;
};

struct h264_dpb_entry {
	bool active;
	bool is_short_term;
	bool is_long_term;
	bool output_needed;
	u32 frame_num;
	s32 frame_num_wrap;
	s32 pic_num;
	u32 long_term_frame_idx;
	u32 long_term_pic_num;
	s32 poc;
	u64 timestamp;
};

struct h264_slice_hdr {
	u8 nal_ref_idc;
	u8 nal_unit_type;
	bool is_idr;
	u32 first_mb_in_slice;
	u32 slice_type; /* 0=P, 1=B, 2=I */
	u32 pps_id;
	u32 frame_num;
	u8 field_pic_flag;
	u8 bottom_field_flag;
	u32 idr_pic_id;
	u32 poc_lsb;
	s32 delta_poc_bottom;
	s32 delta_poc[2];
	u32 redundant_pic_cnt;
	u8 direct_spatial_mv_pred_flag;
	u32 num_ref_idx_l0_active_minus1;
	u32 num_ref_idx_l1_active_minus1;
	u8 no_output_of_prior_pics_flag;
	u8 long_term_reference_flag;
	u8 adaptive_ref_pic_marking_mode_flag;
	u32 mmco_cnt;
	struct h264_mmco mmco[H264_MAX_MMCO];
	u32 cabac_init_idc;
	s32 slice_qp_delta;
	u32 disable_deblocking_filter_idc;
	s32 slice_alpha_c0_offset_div2;
	s32 slice_beta_offset_div2;
};

struct mt6789_h264_ctx {
	struct h264_sps sps[H264_MAX_SPS];
	struct h264_pps pps[H264_MAX_PPS];
	struct h264_sps sps_tmp;
	struct h264_pps pps_tmp;
	struct h264_slice_hdr sh_tmp;
	struct h264_slice_hdr last_sh;
	int active_sps_id;

	struct mt6789_vdec_dma_buf pred_buf;
	struct mt6789_vdec_dma_buf mv_pred_buf;
	struct mt6789_vdec_dma_buf pp_wrap_buf;
	struct mt6789_vdec_dma_buf mv_pool;
	size_t mv_stride;

	struct h264_dpb_entry dpb[MT6789_VDEC_MAX_DPB];

	/* POC state */
	s32 prev_poc_msb;
	u32 prev_poc_lsb;
	u32 prev_frame_num;
	s32 prev_frame_num_offset;
	s32 max_long_term_frame_idx;

	/* Reordering depth */
	u32 reorder_depth;
	bool dpb_ready;
};

/* ---- Software RBSP bit reader for SPS / PPS ---- */

struct h264_rbsp_br {
	const u8 *buf;
	size_t len_bits;
	size_t pos;
};

static size_t h264_ebsp_to_rbsp(const u8 *src, size_t src_len,
				u8 *dst, size_t dst_cap)
{
	size_t i = 0, o = 0;

	while (i < src_len && o < dst_cap) {
		if (i + 2 < src_len && src[i] == 0 && src[i + 1] == 0 &&
		    src[i + 2] == 3) {
			dst[o++] = 0;
			if (o < dst_cap)
				dst[o++] = 0;
			i += 3;
		} else {
			dst[o++] = src[i++];
		}
	}
	return o;
}

static u32 rbsp_read_bits(struct h264_rbsp_br *br, int n)
{
	u32 val = 0;
	int i;

	for (i = 0; i < n; i++) {
		val <<= 1;
		if (br->pos < br->len_bits) {
			u8 b = br->buf[br->pos >> 3];
			val |= (b >> (7 - (br->pos & 7))) & 1;
			br->pos++;
		}
	}
	return val;
}

static u32 rbsp_read_bit(struct h264_rbsp_br *br)
{
	return rbsp_read_bits(br, 1);
}

static u32 rbsp_read_ue(struct h264_rbsp_br *br)
{
	int zeros = 0;

	while (br->pos < br->len_bits && !rbsp_read_bit(br)) {
		zeros++;
		if (zeros >= 31)
			return 0;
	}
	if (!zeros)
		return 0;
	return ((1U << zeros) - 1U) + rbsp_read_bits(br, zeros);
}

static s32 rbsp_read_se(struct h264_rbsp_br *br)
{
	u32 code = rbsp_read_ue(br);

	if (code & 1)
		return (s32)((code + 1) >> 1);
	return -(s32)(code >> 1);
}

static bool rbsp_more_data(const struct h264_rbsp_br *br)
{
	size_t last_bit;

	if (br->pos >= br->len_bits)
		return false;

	/* Locate trailing rbsp_stop_one_bit */
	last_bit = br->len_bits;
	while (last_bit > br->pos) {
		size_t idx = last_bit - 1;
		u8 b = br->buf[idx >> 3];

		if ((b >> (7 - (idx & 7))) & 1)
			return br->pos < idx;
		last_bit--;
	}
	return false;
}

static void h264_parse_scaling_list(struct h264_rbsp_br *br, u8 *list,
				    int size, bool *use_default)
{
	const u8 *scan = (size == 16) ? h264_zz_scan4 : h264_zz_scan8;
	int last_scale = 8, next_scale = 8;
	int j;

	*use_default = false;
	for (j = 0; j < size; j++) {
		if (next_scale != 0) {
			s32 delta = rbsp_read_se(br);
			next_scale = (last_scale + delta + 256) & 0xff;
			if (j == 0 && next_scale == 0) {
				*use_default = true;
				return;
			}
		}
		last_scale = (next_scale == 0) ? last_scale : next_scale;
		list[scan[j]] = (u8)last_scale;
	}
}

static void h264_skip_hrd(struct h264_rbsp_br *br)
{
	u32 cnt = rbsp_read_ue(br);
	u32 i;

	rbsp_read_bits(br, 8); /* bit_rate_scale, cpb_size_scale */
	if (cnt > 31)
		cnt = 31;
	for (i = 0; i <= cnt; i++) {
		rbsp_read_ue(br);
		rbsp_read_ue(br);
		rbsp_read_bit(br);
	}
	rbsp_read_bits(br, 20);
}

static int h264_parse_sps(const u8 *nal, size_t nal_len, struct h264_sps *out)
{
	struct h264_sps s;
	struct h264_rbsp_br br;
	u8 *rbsp;
	size_t rbsp_len;
	u32 id, i;

	if (nal_len < 4)
		return -EINVAL;

	rbsp = kmalloc(nal_len, GFP_KERNEL);
	if (!rbsp)
		return -ENOMEM;

	rbsp_len = h264_ebsp_to_rbsp(nal + 1, nal_len - 1, rbsp, nal_len);
	br.buf = rbsp;
	br.len_bits = rbsp_len * 8;
	br.pos = 0;

	memset(&s, 0, sizeof(s));
	s.profile_idc = rbsp_read_bits(&br, 8);
	rbsp_read_bits(&br, 8); /* constraint flags */
	s.level_idc = rbsp_read_bits(&br, 8);
	id = rbsp_read_ue(&br);
	if (id >= H264_MAX_SPS) {
		kfree(rbsp);
		return -EINVAL;
	}
	s.sps_id = id;
	s.chroma_format_idc = 1;

	/* Initialize default flat scaling lists */
	for (i = 0; i < 6; i++)
		memcpy(s.scaling_list_4x4[i], h264_flat_16, 16);
	for (i = 0; i < 2; i++)
		memcpy(s.scaling_list_8x8[i], h264_flat_16, 64);

	if (s.profile_idc == 100 || s.profile_idc == 110 ||
	    s.profile_idc == 122 || s.profile_idc == 244 ||
	    s.profile_idc == 44  || s.profile_idc == 83  ||
	    s.profile_idc == 86  || s.profile_idc == 118 ||
	    s.profile_idc == 128 || s.profile_idc == 138) {
		s.chroma_format_idc = rbsp_read_ue(&br);
		if (s.chroma_format_idc == 3)
			s.separate_colour_plane_flag = rbsp_read_bit(&br);
		s.bit_depth_luma_minus8 = rbsp_read_ue(&br);
		s.bit_depth_chroma_minus8 = rbsp_read_ue(&br);
		rbsp_read_bit(&br); /* qpprime_y_zero_transform_bypass_flag */
		s.seq_scaling_matrix_present = rbsp_read_bit(&br);
		if (s.seq_scaling_matrix_present) {
			u32 max_lists = (s.chroma_format_idc != 3) ? 8 : 12;

			for (i = 0; i < max_lists; i++) {
				u8 present = rbsp_read_bit(&br);
				bool use_def = false;

				if (i < 8)
					s.scaling_present[i] = present;
				if (!present) {
					if (i < 6) {
						if (i == 0)
							h264_copy_zz_to_raster(s.scaling_list_4x4[0], h264_default_4x4_intra_zz, 16);
						else if (i == 3)
							h264_copy_zz_to_raster(s.scaling_list_4x4[3], h264_default_4x4_inter_zz, 16);
						else
							memcpy(s.scaling_list_4x4[i], s.scaling_list_4x4[i - 1], 16);
					} else if (i < 8) {
						h264_copy_zz_to_raster(s.scaling_list_8x8[i - 6],
								       (i == 6) ? h264_default_8x8_intra_zz : h264_default_8x8_inter_zz,
								       64);
					}
					continue;
				}
				if (i < 6) {
					h264_parse_scaling_list(&br, s.scaling_list_4x4[i], 16, &use_def);
					if (use_def)
						h264_copy_zz_to_raster(s.scaling_list_4x4[i],
								       (i < 3) ? h264_default_4x4_intra_zz : h264_default_4x4_inter_zz,
								       16);
				} else if (i < 8) {
					h264_parse_scaling_list(&br, s.scaling_list_8x8[i - 6], 64, &use_def);
					if (use_def)
						h264_copy_zz_to_raster(s.scaling_list_8x8[i - 6],
								       (i == 6) ? h264_default_8x8_intra_zz : h264_default_8x8_inter_zz,
								       64);
				} else {
					u8 dummy[64];
					h264_parse_scaling_list(&br, dummy, 64, &use_def);
				}
			}
		}
	}

	s.log2_max_frame_num_minus4 = rbsp_read_ue(&br);
	s.pic_order_cnt_type = rbsp_read_ue(&br);
	if (s.pic_order_cnt_type == 0) {
		s.log2_max_pic_order_cnt_lsb_minus4 = rbsp_read_ue(&br);
	} else if (s.pic_order_cnt_type == 1) {
		s.delta_pic_order_always_zero_flag = rbsp_read_bit(&br);
		s.offset_for_non_ref_pic = rbsp_read_se(&br);
		s.offset_for_top_to_bottom_field = rbsp_read_se(&br);
		s.num_ref_frames_in_poc_cycle = rbsp_read_ue(&br);
		if (s.num_ref_frames_in_poc_cycle > 255)
			s.num_ref_frames_in_poc_cycle = 255;
		for (i = 0; i < s.num_ref_frames_in_poc_cycle; i++)
			s.offset_for_ref_frame[i] = rbsp_read_se(&br);
	}

	s.max_num_ref_frames = rbsp_read_ue(&br);
	if (s.max_num_ref_frames > H264_MAX_REFS)
		s.max_num_ref_frames = H264_MAX_REFS;
	s.gaps_in_frame_num_allowed = rbsp_read_bit(&br);
	s.pic_width_in_mbs_minus1 = rbsp_read_ue(&br);
	s.pic_height_in_map_units_minus1 = rbsp_read_ue(&br);
	s.frame_mbs_only_flag = rbsp_read_bit(&br);
	if (!s.frame_mbs_only_flag)
		s.mb_adaptive_frame_field_flag = rbsp_read_bit(&br);
	s.direct_8x8_inference_flag = rbsp_read_bit(&br);

	if (rbsp_read_bit(&br)) { /* frame_cropping_flag */
		s.crop_left = rbsp_read_ue(&br);
		s.crop_right = rbsp_read_ue(&br);
		s.crop_top = rbsp_read_ue(&br);
		s.crop_bottom = rbsp_read_ue(&br);
	}

	if (rbsp_read_bit(&br)) { /* vui_parameters_present_flag */
		if (rbsp_read_bit(&br)) { /* aspect_ratio_info */
			u32 idc = rbsp_read_bits(&br, 8);
			if (idc == 255)
				rbsp_read_bits(&br, 32);
		}
		if (rbsp_read_bit(&br)) /* overscan */
			rbsp_read_bit(&br);
		if (rbsp_read_bit(&br)) { /* video_signal_type */
			rbsp_read_bits(&br, 4);
			if (rbsp_read_bit(&br)) /* colour_description */
				rbsp_read_bits(&br, 24);
		}
		if (rbsp_read_bit(&br)) { /* chroma_loc_info */
			rbsp_read_ue(&br);
			rbsp_read_ue(&br);
		}
		if (rbsp_read_bit(&br)) { /* timing_info */
			rbsp_read_bits(&br, 32);
			rbsp_read_bits(&br, 32);
			rbsp_read_bit(&br);
		}
		{
			u8 nal_hrd = rbsp_read_bit(&br);
			u8 vcl_hrd;

			if (nal_hrd)
				h264_skip_hrd(&br);
			vcl_hrd = rbsp_read_bit(&br);
			if (vcl_hrd)
				h264_skip_hrd(&br);
			if (nal_hrd || vcl_hrd)
				rbsp_read_bit(&br);
		}
		rbsp_read_bit(&br); /* pic_struct_present_flag */
		if (rbsp_read_bit(&br)) { /* bitstream_restriction_flag */
			rbsp_read_bit(&br); /* motion_vectors_over_pic_boundaries */
			rbsp_read_ue(&br);  /* max_bytes_per_pic_denom */
			rbsp_read_ue(&br);  /* max_bits_per_mb_denom */
			rbsp_read_ue(&br);  /* log2_max_mv_length_horizontal */
			rbsp_read_ue(&br);  /* log2_max_mv_length_vertical */
			s.max_num_reorder_frames = rbsp_read_ue(&br);
			s.max_dec_frame_buffering = rbsp_read_ue(&br);
			s.has_vui_reorder = true;
		}
	}

	kfree(rbsp);

	s.coded_w = (s.pic_width_in_mbs_minus1 + 1) * 16;
	s.coded_h = (2 - s.frame_mbs_only_flag) *
		    (s.pic_height_in_map_units_minus1 + 1) * 16;
	{
		u32 crop_unit_x = (s.chroma_format_idc == 0 ||
				   s.separate_colour_plane_flag) ? 1 : 2;
		u32 crop_unit_y = (s.chroma_format_idc == 0 ||
				   s.separate_colour_plane_flag) ?
				  (2 - s.frame_mbs_only_flag) :
				  (2 * (2 - s.frame_mbs_only_flag));
		u32 dx = (s.crop_left + s.crop_right) * crop_unit_x;
		u32 dy = (s.crop_top + s.crop_bottom) * crop_unit_y;

		s.disp_w = (dx < s.coded_w) ? (s.coded_w - dx) : s.coded_w;
		s.disp_h = (dy < s.coded_h) ? (s.coded_h - dy) : s.coded_h;
	}

	if (s.coded_w < MT6789_VDEC_MIN_W || s.coded_w > MT6789_VDEC_MAX_W ||
	    s.coded_h < MT6789_VDEC_MIN_H || s.coded_h > MT6789_VDEC_MAX_H)
		return -EINVAL;

	if (s.bit_depth_luma_minus8 != 0 || s.bit_depth_chroma_minus8 != 0 ||
	    s.chroma_format_idc != 1)
		return -EINVAL;

	s.valid = true;
	*out = s;
	return 0;
}

static int h264_parse_pps(const u8 *nal, size_t nal_len,
			  const struct h264_sps *sps_tbl,
			  struct h264_pps *out)
{
	struct h264_pps p;
	struct h264_rbsp_br br;
	const struct h264_sps *sps;
	u8 *rbsp;
	size_t rbsp_len;
	u32 pps_id, sps_id, i;

	if (nal_len < 2)
		return -EINVAL;

	rbsp = kmalloc(nal_len, GFP_KERNEL);
	if (!rbsp)
		return -ENOMEM;

	rbsp_len = h264_ebsp_to_rbsp(nal + 1, nal_len - 1, rbsp, nal_len);
	br.buf = rbsp;
	br.len_bits = rbsp_len * 8;
	br.pos = 0;

	memset(&p, 0, sizeof(p));
	pps_id = rbsp_read_ue(&br);
	sps_id = rbsp_read_ue(&br);
	if (pps_id >= H264_MAX_PPS || sps_id >= H264_MAX_SPS) {
		kfree(rbsp);
		return -EINVAL;
	}
	p.pps_id = pps_id;
	p.sps_id = sps_id;

	p.entropy_coding_mode_flag = rbsp_read_bit(&br);
	p.bottom_field_pic_order_in_frame_present_flag = rbsp_read_bit(&br);
	p.num_slice_groups_minus1 = rbsp_read_ue(&br);
	if (p.num_slice_groups_minus1 > 0) {
		/* FMO not needed for standard profiles; skip gracefully */
		kfree(rbsp);
		return -EOPNOTSUPP;
	}
	p.num_ref_idx_l0_default_active_minus1 = rbsp_read_ue(&br);
	p.num_ref_idx_l1_default_active_minus1 = rbsp_read_ue(&br);
	p.weighted_pred_flag = rbsp_read_bit(&br);
	p.weighted_bipred_idc = rbsp_read_bits(&br, 2);
	p.pic_init_qp_minus26 = rbsp_read_se(&br);
	p.pic_init_qs_minus26 = rbsp_read_se(&br);
	p.chroma_qp_index_offset = rbsp_read_se(&br);
	p.deblocking_filter_control_present_flag = rbsp_read_bit(&br);
	p.constrained_intra_pred_flag = rbsp_read_bit(&br);
	p.redundant_pic_cnt_present_flag = rbsp_read_bit(&br);
	p.second_chroma_qp_index_offset = p.chroma_qp_index_offset;

	sps = &sps_tbl[sps_id];
	if (sps->valid) {
		memcpy(p.scaling_list_4x4, sps->scaling_list_4x4,
		       sizeof(p.scaling_list_4x4));
		memcpy(p.scaling_list_8x8, sps->scaling_list_8x8,
		       sizeof(p.scaling_list_8x8));
		memcpy(p.scaling_present, sps->scaling_present,
		       sizeof(p.scaling_present));
	} else {
		for (i = 0; i < 6; i++)
			memcpy(p.scaling_list_4x4[i], h264_flat_16, 16);
		for (i = 0; i < 2; i++)
			memcpy(p.scaling_list_8x8[i], h264_flat_16, 64);
	}

	if (rbsp_more_data(&br)) {
		p.transform_8x8_mode_flag = rbsp_read_bit(&br);
		p.pic_scaling_matrix_present = rbsp_read_bit(&br);
		if (p.pic_scaling_matrix_present) {
			u32 max_lists = 6 + (p.transform_8x8_mode_flag ? 2 : 0);

			for (i = 0; i < max_lists; i++) {
				u8 present = rbsp_read_bit(&br);
				bool use_def = false;

				p.scaling_present[i] = present;
				if (!present) {
					if (sps->valid && sps->seq_scaling_matrix_present) {
						if (i == 0)
							memcpy(p.scaling_list_4x4[0], sps->scaling_list_4x4[0], 16);
						else if (i == 3)
							memcpy(p.scaling_list_4x4[3], sps->scaling_list_4x4[3], 16);
						else if (i < 6)
							memcpy(p.scaling_list_4x4[i], p.scaling_list_4x4[i - 1], 16);
						else
							memcpy(p.scaling_list_8x8[i - 6], sps->scaling_list_8x8[i - 6], 64);
					} else {
						if (i == 0)
							h264_copy_zz_to_raster(p.scaling_list_4x4[0], h264_default_4x4_intra_zz, 16);
						else if (i == 3)
							h264_copy_zz_to_raster(p.scaling_list_4x4[3], h264_default_4x4_inter_zz, 16);
						else if (i < 6)
							memcpy(p.scaling_list_4x4[i], p.scaling_list_4x4[i - 1], 16);
						else
							h264_copy_zz_to_raster(p.scaling_list_8x8[i - 6],
									       (i == 6) ? h264_default_8x8_intra_zz : h264_default_8x8_inter_zz,
									       64);
					}
					continue;
				}
				if (i < 6) {
					h264_parse_scaling_list(&br, p.scaling_list_4x4[i], 16, &use_def);
					if (use_def)
						h264_copy_zz_to_raster(p.scaling_list_4x4[i],
								       (i < 3) ? h264_default_4x4_intra_zz : h264_default_4x4_inter_zz,
								       16);
				} else {
					h264_parse_scaling_list(&br, p.scaling_list_8x8[i - 6], 64, &use_def);
					if (use_def)
						h264_copy_zz_to_raster(p.scaling_list_8x8[i - 6],
								       (i == 6) ? h264_default_8x8_intra_zz : h264_default_8x8_inter_zz,
								       64);
				}
			}
		}
		p.second_chroma_qp_index_offset = rbsp_read_se(&br);
	}

	kfree(rbsp);
	p.valid = true;
	*out = p;
	return 0;
}

/* ---- Annex-B NAL iterator ---- */

static int h264_find_next_nal(const u8 *data, size_t size, size_t *pos,
			      const u8 **nal_out, size_t *nal_len_out)
{
	size_t i = *pos;
	size_t start = 0;
	bool found = false;

	while (i + 3 <= size) {
		if (data[i] == 0 && data[i + 1] == 0) {
			if (data[i + 2] == 1) {
				start = i + 3;
				found = true;
				break;
			}
			if (i + 4 <= size && data[i + 2] == 0 &&
			    data[i + 3] == 1) {
				start = i + 4;
				found = true;
				break;
			}
		}
		i++;
	}
	if (!found || start >= size)
		return 0;

	/* Find end of this NAL */
	i = start;
	while (i + 3 <= size) {
		if (data[i] == 0 && data[i + 1] == 0 &&
		    (data[i + 2] == 1 || (data[i + 2] == 0 &&
		     i + 4 <= size && data[i + 3] == 1)))
			break;
		i++;
	}
	if (i + 3 > size)
		i = size;

	/* Trim trailing zero bytes */
	{
		size_t end = i;

		while (end > start && data[end - 1] == 0)
			end--;
		*nal_out = data + start;
		*nal_len_out = end - start;
	}
	*pos = i;
	return 1;
}

/* ---- MT6789 H.264 Hardware Primitives ---- */

static void h264_hw_reset(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	mt6789_vdec_gcon_write(dev, VDEC_GCON_CKEN, 1);
	regmap_read(dev->vdecsys, VDEC_GCON_CKEN, &val);

	vdec_misc_w(c, VDEC_MISC_RESET_CTRL, 0);
	val = vdec_vld_r(c, VDEC_VLD_INPUT_STATUS);
	if (val & BIT(15))
		readl_poll_timeout_atomic(c + VDEC_VLD_OFF + VDEC_VLD_INPUT_STATUS,
					  val, val & BIT(0), 2, H264_POLL_US);

	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x101);
	vdec_misc_w(c, VDEC_MISC_SRAM_EN, 2);

	val = vdec_misc_r(c, 0x000);
	vdec_misc_w(c, 0x000, (val & 0xffc00000U) | 0x00801ff0U);
	(void)vdec_misc_r(c, 0x000);

	vdec_misc_w(c, VDEC_MISC_CRC_CFG, 0xfff7);
	vdec_misc_w(c, VDEC_MISC_BUS_CFG, 0x51e30182U); /* UFO disabled */
	vdec_misc_w(c, VDEC_MISC_ERR_MASK, 0xfffffe60U); /* UFO disabled */
	vdec_misc_w(c, VDEC_MISC_SRAM_EN, 2);

	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);
	mt6789_vdec_gcon_write(dev, VDEC_GCON_SRAM_CFG, 1);
	vdec_misc_w(c, VDEC_MISC_LAT_CFG, 1);
	vdec_misc_w(c, VDEC_MISC_CTRL, 0x10);
	vdec_misc_w(c, VDEC_MISC_DCM_CFG, 0x0065ff10U);
}

static int h264_hw_init_barrel_shifter(struct mt6789_vdec_dev *dev,
				       dma_addr_t bs_start, size_t bs_size,
				       dma_addr_t pred_dma)
{
	void __iomem *c = dev->core;
	u32 start = (u32)bs_start;
	u32 end = (u32)(bs_start + bs_size + 0x180);
	u32 val;
	int ret;

	vdec_vld_w(c, 0x0c0, 0x40000);
	vdec_avcvld_w(c, 0x084, 0x6600e007U);
	vdec_vldtop_w(c, 0x054, vdec_vldtop_r(c, 0x054) | 1U);
	vdec_mc_w(c, 0x024, 6);

	vdec_vld_w(c, VDEC_VLD_VSTART, start >> 6);
	vdec_vld_w(c, VDEC_VLD_VEND, end >> 6);
	vdec_vld_w(c, 0x0ec, vdec_vld_r(c, 0x0ec) | BIT(28));
	vdec_vldtop_w(c, 0x028, (u32)pred_dma);

	vdec_avcvld_w(c, 0x28c, 1);
	vdec_avcvld_w(c, 0x28c, 0);

	/* H264_HAL_InitH264BarrelShifterAlign */
	val = vdec_vld_r(c, VDEC_VLD_INPUT_STATUS);
	if (val & BIT(15))
		readl_poll_timeout_atomic(c + VDEC_VLD_OFF + VDEC_VLD_INPUT_STATUS,
					  val, val & BIT(0), 2, H264_POLL_US);

	vdec_vld_w(c, VDEC_VLD_WPTR, vdec_vld_r(c, VDEC_VLD_WPTR) | 1U);
	vdec_vld_w(c, VDEC_VLD_RPTR, start);
	vdec_vld_w(c, VDEC_VLD_RPTR, start);
	vdec_vld_w(c, VDEC_VLD_WPTR, end);

	vdec_avcvld_w(c, 0x28c, 1);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x100);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);

	vdec_vld_w(c, 0x0cc, 0);
	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x100000);

	ret = readl_poll_timeout_atomic(c + VDEC_VLD_OFF + VDEC_VLD_FETCH_STATUS,
					val, val & BIT(0), 2, H264_POLL_US);
	if (ret) {
		dev_err(dev->dev, "H264 VLD fetch timeout (status=0x%x)\n", val);
		return ret;
	}

	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x800000);
	vdec_avcvld_w(c, 0x28c, 0);
	(void)vdec_avcvld_r(c, 0x000);
	return 0;
}

static u32 h264_hw_get_start_code(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 word = vdec_avcvld_r(c, 0x000);
	u32 ctrl = vdec_avcvld_r(c, 0x084);
	u32 val;

	if ((word & 0xffffff00U) != 0x00000100U || (ctrl & BIT(31))) {
		vdec_avcvld_w(c, 0x2d8, 1);
		readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x2d8,
					  val, !(val & BIT(0)), 1, H264_POLL_US);
		word = vdec_avcvld_r(c, 0x000);
	}
	/* Consume 32 bits (0x00 0x00 0x01 <nal_hdr>) */
	(void)vdec_avcvld_r(c, 0x080);
	return word;
}

static inline u32 h264_hw_u(struct mt6789_vdec_dev *dev, int n)
{
	void __iomem *c = dev->core;
	u32 v;

	if (n <= 0)
		return 0;
	v = vdec_avcvld_r(c, 0x000) >> (32 - n);
	(void)vdec_avcvld_r(c, n << 2);
	return v;
}

static inline u32 h264_hw_u1(struct mt6789_vdec_dev *dev)
{
	return h264_hw_u(dev, 1);
}

static inline u32 h264_hw_ue(struct mt6789_vdec_dev *dev)
{
	return vdec_avcvld_r(dev->core, 0x23c);
}

static inline s32 h264_hw_se(struct mt6789_vdec_dev *dev)
{
	return (s32)vdec_avcvld_r(dev->core, 0x240);
}

static void h264_hw_write_scaling_list(struct mt6789_vdec_dev *dev,
				       int idx, const u8 *list)
{
	void __iomem *c = dev->core;
	u32 base, words, w;

	if (idx < 6) {
		base = (u32)idx * 16;
		words = 4;
	} else {
		base = (idx == 6) ? 0x60 : 0xa0;
		words = 16;
	}

	for (w = 0; w < words; w++) {
		u32 off = base + w * 4;
		u32 be = ((u32)list[w * 4 + 0] << 24) |
			 ((u32)list[w * 4 + 1] << 16) |
			 ((u32)list[w * 4 + 2] << 8)  |
			 ((u32)list[w * 4 + 3]);

		vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, 0x200U + off);
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA, be);
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, 0x100U + off);
	}
}

static void h264_hw_set_sps(struct mt6789_vdec_dev *dev,
			    const struct h264_sps *sps)
{
	void __iomem *c = dev->core;
	u32 reg;

	reg = (sps->chroma_format_idc & 3U) |
	      ((sps->log2_max_frame_num_minus4 & 0xfU) << 2) |
	      ((sps->pic_order_cnt_type & 3U) << 6) |
	      ((sps->log2_max_pic_order_cnt_lsb_minus4 & 0xfU) << 8) |
	      ((sps->delta_pic_order_always_zero_flag & 1U) << 12) |
	      ((sps->max_num_ref_frames & 0x1fU) << 13) |
	      ((sps->frame_mbs_only_flag & 1U) << 18) |
	      ((sps->mb_adaptive_frame_field_flag & 1U) << 19) |
	      ((sps->direct_8x8_inference_flag & 1U) << 20) |
	      BIT(21);
	vdec_avcvld_w(c, 0x088, reg);

	vdec_vldtop_w(c, VDEC_VLDTOP_PIC_MB_SIZE,
		      (sps->pic_width_in_mbs_minus1 & 0xffffU) |
		      ((sps->pic_height_in_map_units_minus1 & 0xffffU) << 16));

	vdec_vldtop_w(c, 0x100,
		      (sps->bit_depth_luma_minus8 & 0xfU) |
		      ((sps->bit_depth_chroma_minus8 & 0xfU) << 4));

	/* 8-bit non-UFO configuration */
	vdec_ufo_w(c, 0x08c, vdec_ufo_r(c, 0x08c) & ~0xf0U);
	vdec_pp_w(c, 0xb80, vdec_pp_r(c, 0xb80) & ~BIT(2));
}

static void h264_hw_set_pps(struct mt6789_vdec_dev *dev,
			    const struct h264_sps *sps,
			    const struct h264_pps *pps)
{
	void __iomem *c = dev->core;
	u32 reg90, reg94;
	bool scale_en = sps->seq_scaling_matrix_present ||
			pps->pic_scaling_matrix_present;
	int i;

	reg90 = (pps->entropy_coding_mode_flag & 1U) |
		((pps->bottom_field_pic_order_in_frame_present_flag & 1U) << 1) |
		((pps->weighted_pred_flag & 1U) << 2) |
		((pps->weighted_bipred_idc & 3U) << 3) |
		(((u32)pps->pic_init_qp_minus26 & 0x3fU) << 5) |
		(((u32)pps->chroma_qp_index_offset & 0x1fU) << 11) |
		((pps->deblocking_filter_control_present_flag & 1U) << 16) |
		((pps->constrained_intra_pred_flag & 1U) << 17) |
		((pps->transform_8x8_mode_flag & 1U) << 18) |
		(((u32)pps->second_chroma_qp_index_offset & 0x1fU) << 19);
	vdec_avcvld_w(c, 0x090, reg90);

	reg94 = (pps->num_ref_idx_l0_default_active_minus1 & 0x1fU) |
		((pps->num_ref_idx_l1_default_active_minus1 & 0x1fU) << 5);
	if (scale_en) {
		for (i = 0; i < 6; i++)
			h264_hw_write_scaling_list(dev, i, pps->scaling_list_4x4[i]);
		if (pps->transform_8x8_mode_flag) {
			h264_hw_write_scaling_list(dev, 6, pps->scaling_list_8x8[0]);
			h264_hw_write_scaling_list(dev, 7, pps->scaling_list_8x8[1]);
		}
		for (i = 0; i < 8; i++)
			reg94 |= (1U << (10 + i));
		reg94 |= BIT(18);
	}
	vdec_avcvld_w(c, 0x094, reg94);
}

static void h264_hw_set_shdr1(struct mt6789_vdec_dev *dev,
			      const struct h264_slice_hdr *sh)
{
	void __iomem *c = dev->core;
	u32 reg;

	reg = (vdec_avcvld_r(c, 0x08c) & 0xfffe0000U) |
	      (sh->first_mb_in_slice & 0x1fffU);
	vdec_avcvld_w(c, 0x08c, reg);

	reg = (vdec_avcvld_r(c, 0x098) & 0x1fffU) |
	      ((sh->slice_type & 0xfU) << 13) |
	      ((sh->field_pic_flag & 1U) << 17) |
	      ((sh->bottom_field_flag & 1U) << 18) |
	      ((sh->direct_spatial_mv_pred_flag & 1U) << 19) |
	      ((sh->num_ref_idx_l0_active_minus1 & 0x1fU) << 20) |
	      ((sh->num_ref_idx_l1_active_minus1 & 0x1fU) << 25);
	vdec_avcvld_w(c, 0x098, reg);
}

static void h264_hw_set_poc(struct mt6789_vdec_dev *dev, s32 poc)
{
	void __iomem *c = dev->core;
	u32 p = (u32)poc & 0x3ffffU;

	vdec_mv_w(c, 0x204, p);
	vdec_mv_w(c, 0x208, p);
	vdec_mv_w(c, 0x200, p);
}

static void h264_hw_reordering(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	vdec_avcvld_w(c, 0x22c, 1);
	udelay(1);
	readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x22c,
				  val, val != 0, 1, H264_POLL_US);
}

static void h264_hw_pred_weight_table(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 misc_f0 = vdec_misc_r(c, VDEC_MISC_PP_EN);
	u32 val;

	vdec_avcvld_w(c, 0x230, 1);
	udelay(1);
	readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x230,
				  val, val != 0, 1, H264_POLL_US);
	vdec_avcvld_w(c, 0x0f0, misc_f0 & ~1U);
}

/* ---- DPB & POC Management ---- */

static inline dma_addr_t h264_mv_dma(const struct mt6789_h264_ctx *h, int idx)
{
	return h->mv_pool.dma + (dma_addr_t)idx * h->mv_stride;
}

static void h264_sync_dpb_ref_masks(struct mt6789_vdec_ctx *ctx,
				    struct mt6789_h264_ctx *h)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		struct h264_dpb_entry *e = &h->dpb[i];

		ctx->dpb[i].ref_mask = (e->active &&
			(e->is_short_term || e->is_long_term ||
			 e->output_needed)) ? 1U : 0U;
	}
}

static int h264_count_output_needed(const struct mt6789_vdec_ctx *ctx,
				    const struct mt6789_h264_ctx *h)
{
	unsigned int i;
	int cnt = 0;

	for (i = 0; i < ctx->dpb_count; i++) {
		if (h->dpb[i].active && h->dpb[i].output_needed)
			cnt++;
	}
	return cnt;
}

static bool h264_bump_lowest_poc(struct mt6789_vdec_ctx *ctx,
				 struct mt6789_h264_ctx *h)
{
	unsigned int i;
	int best = -1;
	s32 best_poc = S32_MAX;

	for (i = 0; i < ctx->dpb_count; i++) {
		if (h->dpb[i].active && h->dpb[i].output_needed) {
			if (best < 0 || h->dpb[i].poc < best_poc) {
				best = (int)i;
				best_poc = h->dpb[i].poc;
			}
		}
	}
	if (best < 0)
		return false;

	h->dpb[best].output_needed = false;
	if (!h->dpb[best].is_short_term && !h->dpb[best].is_long_term)
		h->dpb[best].active = false;
	h264_sync_dpb_ref_masks(ctx, h);

	mt6789_vdec_queue_display(ctx, best, h->dpb[best].timestamp, false);
	return true;
}

static void h264_flush_all_dpb(struct mt6789_vdec_ctx *ctx,
			       struct mt6789_h264_ctx *h,
			       bool clear_refs)
{
	unsigned int i;

	while (h264_bump_lowest_poc(ctx, h))
		;

	if (clear_refs) {
		for (i = 0; i < ctx->dpb_count; i++) {
			h->dpb[i].is_short_term = false;
			h->dpb[i].is_long_term = false;
			if (!h->dpb[i].output_needed)
				h->dpb[i].active = false;
		}
		h264_sync_dpb_ref_masks(ctx, h);
	}
}

static s32 h264_calc_poc(struct mt6789_h264_ctx *h,
			 const struct h264_sps *sps,
			 const struct h264_slice_hdr *sh)
{
	u32 max_frame_num = 1U << (sps->log2_max_frame_num_minus4 + 4);
	s32 poc = 0;

	if (sps->pic_order_cnt_type == 0) {
		u32 max_lsb = 1U << (sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		s32 msb;

		if (sh->is_idr) {
			h->prev_poc_msb = 0;
			h->prev_poc_lsb = 0;
		}

		if (sh->poc_lsb < h->prev_poc_lsb &&
		    (h->prev_poc_lsb - sh->poc_lsb) >= (max_lsb >> 1))
			msb = h->prev_poc_msb + (s32)max_lsb;
		else if (sh->poc_lsb > h->prev_poc_lsb &&
			 (sh->poc_lsb - h->prev_poc_lsb) > (max_lsb >> 1))
			msb = h->prev_poc_msb - (s32)max_lsb;
		else
			msb = h->prev_poc_msb;

		poc = msb + (s32)sh->poc_lsb;
		if (sh->nal_ref_idc != 0) {
			h->prev_poc_msb = msb;
			h->prev_poc_lsb = sh->poc_lsb;
		}
	} else if (sps->pic_order_cnt_type == 1) {
		s32 frame_num_offset, abs_frame_num, expected_poc = 0;
		u32 i;

		if (sh->is_idr)
			frame_num_offset = 0;
		else if (h->prev_frame_num > sh->frame_num)
			frame_num_offset = h->prev_frame_num_offset + (s32)max_frame_num;
		else
			frame_num_offset = h->prev_frame_num_offset;

		if (sps->num_ref_frames_in_poc_cycle != 0)
			abs_frame_num = frame_num_offset + (s32)sh->frame_num;
		else
			abs_frame_num = 0;

		if (sh->nal_ref_idc == 0 && abs_frame_num > 0)
			abs_frame_num--;

		if (abs_frame_num > 0) {
			s32 cycle_cnt = (abs_frame_num - 1) /
					(s32)sps->num_ref_frames_in_poc_cycle;
			s32 in_cycle = (abs_frame_num - 1) %
				       (s32)sps->num_ref_frames_in_poc_cycle;
			s32 expected_per_cycle = 0;

			for (i = 0; i < sps->num_ref_frames_in_poc_cycle; i++)
				expected_per_cycle += sps->offset_for_ref_frame[i];
			expected_poc = cycle_cnt * expected_per_cycle;
			for (i = 0; i <= (u32)in_cycle; i++)
				expected_poc += sps->offset_for_ref_frame[i];
		}
		if (sh->nal_ref_idc == 0)
			expected_poc += sps->offset_for_non_ref_pic;

		poc = expected_poc + sh->delta_poc[0];
		h->prev_frame_num_offset = frame_num_offset;
		h->prev_frame_num = sh->frame_num;
	} else {
		/* POC type 2 */
		s32 frame_num_offset, temp_poc;

		if (sh->is_idr)
			frame_num_offset = 0;
		else if (h->prev_frame_num > sh->frame_num)
			frame_num_offset = h->prev_frame_num_offset + (s32)max_frame_num;
		else
			frame_num_offset = h->prev_frame_num_offset;

		if (sh->is_idr)
			temp_poc = 0;
		else if (sh->nal_ref_idc == 0)
			temp_poc = 2 * (frame_num_offset + (s32)sh->frame_num) - 1;
		else
			temp_poc = 2 * (frame_num_offset + (s32)sh->frame_num);

		poc = temp_poc;
		h->prev_frame_num_offset = frame_num_offset;
		h->prev_frame_num = sh->frame_num;
	}

	return poc;
}

static void h264_update_pic_nums(struct mt6789_vdec_ctx *ctx,
				 struct mt6789_h264_ctx *h,
				 const struct h264_sps *sps,
				 u32 cur_frame_num)
{
	u32 max_fn = 1U << (sps->log2_max_frame_num_minus4 + 4);
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		struct h264_dpb_entry *e = &h->dpb[i];

		if (!e->active)
			continue;
		if (e->is_short_term) {
			if (e->frame_num > cur_frame_num)
				e->frame_num_wrap = (s32)e->frame_num - (s32)max_fn;
			else
				e->frame_num_wrap = (s32)e->frame_num;
			e->pic_num = e->frame_num_wrap;
		} else if (e->is_long_term) {
			e->long_term_pic_num = e->long_term_frame_idx;
		}
	}
}

static void h264_hw_setup_p_ref_list(struct mt6789_vdec_ctx *ctx,
				     struct mt6789_h264_ctx *h,
				     const struct h264_sps *sps,
				     const struct h264_slice_hdr *sh,
				     int cur_dpb)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	void __iomem *c = dev->core;
	u32 max_fn = 1U << (sps->log2_max_frame_num_minus4 + 4);
	u32 cur_y = (u32)ctx->dpb[cur_dpb].yuv.dma;
	u32 cur_c = cur_y + ctx->dpb[cur_dpb].c_offset;
	u32 cur_mv = (u32)(h264_mv_dma(h, cur_dpb) >> 4);
	int list[H264_MAX_REFS];
	int n = 0, i, j;
	u32 val;

	h264_update_pic_nums(ctx, h, sps, sh->frame_num);

	/* Collect short-term refs sorted by descending pic_num */
	for (i = 0; i < (int)ctx->dpb_count && n < H264_MAX_REFS; i++) {
		if (i != cur_dpb && h->dpb[i].active && h->dpb[i].is_short_term)
			list[n++] = i;
	}
	for (i = 0; i < n; i++) {
		for (j = i + 1; j < n; j++) {
			if (h->dpb[list[j]].pic_num > h->dpb[list[i]].pic_num)
				swap(list[i], list[j]);
		}
	}

	/* Append long-term refs sorted by ascending long_term_pic_num */
	{
		int lt_start = n;

		for (i = 0; i < (int)ctx->dpb_count && n < H264_MAX_REFS; i++) {
			if (i != cur_dpb && h->dpb[i].active && h->dpb[i].is_long_term)
				list[n++] = i;
		}
		for (i = lt_start; i < n; i++) {
			for (j = i + 1; j < n; j++) {
				if (h->dpb[list[j]].long_term_pic_num <
				    h->dpb[list[i]].long_term_pic_num)
					swap(list[i], list[j]);
			}
		}
	}

	/* H264_HAL_InitPRefList: +0xa0 = MaxPicNum (MaxFrameNum), +0xa4 = cur frame_num */
	vdec_mc_w(c, 0x564, 0);
	vdec_avcvld_w(c, 0x228, 1);
	readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x228,
				  val, !(val & BIT(0)), 1, H264_POLL_US);
	vdec_avcvld_w(c, 0x0a0, max_fn);
	vdec_avcvld_w(c, 0x0a4, sh->frame_num);

	/* Default-fill all 32 slots safely */
	for (i = 0; i < 32; i++) {
		vdec_mc_w(c, 0x3dc + i * 4, cur_y);
		vdec_mc_w(c, 0xb60 + i * 4, cur_c);
		vdec_mv_w(c, i * 4, 0);
		vdec_mv_w(c, 0x180 + i * 4, cur_mv);
	}

	/* Program active P ref list entries */
	for (i = 0; i < n; i++) {
		int idx = list[i];
		struct h264_dpb_entry *e = &h->dpb[idx];
		u32 ref_y = (u32)ctx->dpb[idx].yuv.dma;
		u32 ref_c = ref_y + ctx->dpb[idx].c_offset;
		u32 is_lt = e->is_long_term ? 1U : 0U;
		u32 pnum = is_lt ? e->long_term_pic_num : (u32)e->pic_num;
		u32 mv_top = ((u32)idx << 23) | BIT(21) | (is_lt << 20);
		u32 mv_bot = mv_top | BIT(22);

		vdec_mc_w(c, 0x3dc + i * 4, ref_y);
		vdec_mc_w(c, 0xb60 + i * 4, ref_c);
		vdec_avcvld_w(c, 0x0a8 + i * 4, (pnum & 0x7ffffU) | (is_lt << 19));
		vdec_mv_w(c, i * 8, mv_top);
		vdec_mv_w(c, i * 8 + 4, mv_bot);
	}
}

static void h264_hw_setup_b_ref_list(struct mt6789_vdec_ctx *ctx,
				     struct mt6789_h264_ctx *h,
				     const struct h264_sps *sps,
				     const struct h264_slice_hdr *sh,
				     int cur_dpb, s32 cur_poc)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	void __iomem *c = dev->core;
	u32 max_fn = 1U << (sps->log2_max_frame_num_minus4 + 4);
	u32 cur_y = (u32)ctx->dpb[cur_dpb].yuv.dma;
	u32 cur_c = cur_y + ctx->dpb[cur_dpb].c_offset;
	u32 cur_mv = (u32)(h264_mv_dma(h, cur_dpb) >> 4);
	u32 mv_step = sps->direct_8x8_inference_flag ? 2U : 4U;
	int l0[H264_MAX_REFS], l1[H264_MAX_REFS];
	int n0 = 0, n1 = 0, i, j, cnt;
	u32 val;

	h264_update_pic_nums(ctx, h, sps, sh->frame_num);

	/* L0: short-term POC < cur (desc), then POC > cur (asc), then long-term (asc) */
	for (i = 0; i < (int)ctx->dpb_count && n0 < H264_MAX_REFS; i++) {
		if (i != cur_dpb && h->dpb[i].active &&
		    h->dpb[i].is_short_term && h->dpb[i].poc < cur_poc)
			l0[n0++] = i;
	}
	for (i = 0; i < n0; i++)
		for (j = i + 1; j < n0; j++)
			if (h->dpb[l0[j]].poc > h->dpb[l0[i]].poc)
				swap(l0[i], l0[j]);

	{
		int s = n0;
		for (i = 0; i < (int)ctx->dpb_count && n0 < H264_MAX_REFS; i++) {
			if (i != cur_dpb && h->dpb[i].active &&
			    h->dpb[i].is_short_term && h->dpb[i].poc >= cur_poc)
				l0[n0++] = i;
		}
		for (i = s; i < n0; i++)
			for (j = i + 1; j < n0; j++)
				if (h->dpb[l0[j]].poc < h->dpb[l0[i]].poc)
					swap(l0[i], l0[j]);
	}
	{
		int s = n0;
		for (i = 0; i < (int)ctx->dpb_count && n0 < H264_MAX_REFS; i++) {
			if (i != cur_dpb && h->dpb[i].active && h->dpb[i].is_long_term)
				l0[n0++] = i;
		}
		for (i = s; i < n0; i++)
			for (j = i + 1; j < n0; j++)
				if (h->dpb[l0[j]].long_term_pic_num <
				    h->dpb[l0[i]].long_term_pic_num)
					swap(l0[i], l0[j]);
	}

	/* L1: short-term POC > cur (asc), then POC < cur (desc), then long-term (asc) */
	for (i = 0; i < (int)ctx->dpb_count && n1 < H264_MAX_REFS; i++) {
		if (i != cur_dpb && h->dpb[i].active &&
		    h->dpb[i].is_short_term && h->dpb[i].poc > cur_poc)
			l1[n1++] = i;
	}
	for (i = 0; i < n1; i++)
		for (j = i + 1; j < n1; j++)
			if (h->dpb[l1[j]].poc < h->dpb[l1[i]].poc)
				swap(l1[i], l1[j]);

	{
		int s = n1;
		for (i = 0; i < (int)ctx->dpb_count && n1 < H264_MAX_REFS; i++) {
			if (i != cur_dpb && h->dpb[i].active &&
			    h->dpb[i].is_short_term && h->dpb[i].poc <= cur_poc)
				l1[n1++] = i;
		}
		for (i = s; i < n1; i++)
			for (j = i + 1; j < n1; j++)
				if (h->dpb[l1[j]].poc > h->dpb[l1[i]].poc)
					swap(l1[i], l1[j]);
	}
	{
		int s = n1;
		for (i = 0; i < (int)ctx->dpb_count && n1 < H264_MAX_REFS; i++) {
			if (i != cur_dpb && h->dpb[i].active && h->dpb[i].is_long_term)
				l1[n1++] = i;
		}
		for (i = s; i < n1; i++)
			for (j = i + 1; j < n1; j++)
				if (h->dpb[l1[j]].long_term_pic_num <
				    h->dpb[l1[i]].long_term_pic_num)
					swap(l1[i], l1[j]);
	}

	/* Standard H.264 8.2.4.2.3: if L1 == L0 and len > 1, swap L1[0], L1[1] */
	if (n1 > 1 && n0 == n1) {
		bool same = true;

		for (i = 0; i < n1; i++) {
			if (l0[i] != l1[i]) {
				same = false;
				break;
			}
		}
		if (same)
			swap(l1[0], l1[1]);
	}

	/* Reset ref table & set MaxPicNum / cur frame_num for HW reordering */
	vdec_avcvld_w(c, 0x228, 1);
	readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x228,
				  val, !(val & BIT(0)), 1, H264_POLL_US);
	vdec_avcvld_w(c, 0x0a0, max_fn);
	vdec_avcvld_w(c, 0x0a4, sh->frame_num);

	/* H264_HAL_InitBRefList */
	vdec_mc_w(c, 0x568, 0);
	vdec_mc_w(c, 0x56c, 0);
	for (i = 0; i < 32; i++) {
		vdec_mc_w(c, 0x45c + i * 4, cur_y);
		vdec_mc_w(c, 0x4dc + i * 4, cur_y);
		vdec_mc_w(c, 0xbe0 + i * 4, cur_c);
		vdec_mc_w(c, 0xc60 + i * 4, cur_c);
		vdec_mv_w(c, 0x080 + i * 4, 0);
		vdec_mv_w(c, 0x100 + i * 4, 0);
		vdec_mv_w(c, 0x180 + i * 4, cur_mv);
	}

	if (sps->direct_8x8_inference_flag)
		vdec_mv_w(c, 0x220, vdec_mv_r(c, 0x220) | 0x20U);

	cnt = max(n0, n1);
	for (i = 0; i < cnt; i++) {
		if (i < n0) {
			int idx = l0[i];
			struct h264_dpb_entry *e = &h->dpb[idx];
			u32 ref_y = (u32)ctx->dpb[idx].yuv.dma;
			u32 ref_c = ref_y + ctx->dpb[idx].c_offset;
			u32 is_lt = e->is_long_term ? 1U : 0U;
			u32 pnum = is_lt ? e->long_term_pic_num : (u32)e->pic_num;
			u32 poc18 = (u32)e->poc & 0x3ffffU;
			u32 mv_top = ((u32)idx << 23) | BIT(21) | (is_lt << 20) | poc18;
			u32 mv_bot = mv_top | BIT(22);

			vdec_mc_w(c, 0x45c + i * 4, ref_y);
			vdec_mc_w(c, 0xbe0 + i * 4, ref_c);
			vdec_avcvld_w(c, 0x128 + i * 4, (pnum & 0x7ffffU) | (is_lt << 19));
			vdec_mv_w(c, 0x080 + i * 8, mv_top);
			vdec_mv_w(c, 0x080 + i * 8 + 4, mv_bot);
		}
		if (i < n1) {
			int idx = l1[i];
			struct h264_dpb_entry *e = &h->dpb[idx];
			u32 ref_y = (u32)ctx->dpb[idx].yuv.dma;
			u32 ref_c = ref_y + ctx->dpb[idx].c_offset;
			u32 is_lt = e->is_long_term ? 1U : 0U;
			u32 pnum = is_lt ? e->long_term_pic_num : (u32)e->pic_num;
			u32 poc18 = (u32)e->poc & 0x3ffffU;
			u32 mv_top = ((u32)idx << 23) | BIT(21) | (is_lt << 20) | poc18;
			u32 mv_bot = mv_top | BIT(22);
			u32 mv_ptr = (u32)(h264_mv_dma(h, idx) >> 4);

			vdec_mc_w(c, 0x4dc + i * 4, ref_y);
			vdec_mc_w(c, 0xc60 + i * 4, ref_c);
			vdec_avcvld_w(c, 0x1a8 + i * 4, (pnum & 0x7ffffU) | (is_lt << 19));
			vdec_mv_w(c, 0x100 + i * 8, mv_top);
			vdec_mv_w(c, 0x100 + i * 8 + 4, mv_bot);
			vdec_mv_w(c, 0x180 + i * 8, mv_ptr);
			vdec_mv_w(c, 0x180 + i * 8 + 4, mv_ptr + mv_step);
		}
	}
}

static void h264_mark_reference_picture(struct mt6789_vdec_ctx *ctx,
					struct mt6789_h264_ctx *h,
					const struct h264_sps *sps,
					const struct h264_slice_hdr *sh,
					int cur_dpb, s32 cur_poc,
					u64 timestamp)
{
	struct h264_dpb_entry *cur = &h->dpb[cur_dpb];
	unsigned int i;

	cur->active = true;
	cur->is_short_term = false;
	cur->is_long_term = false;
	cur->output_needed = true;
	cur->frame_num = sh->frame_num;
	cur->pic_num = (s32)sh->frame_num;
	cur->poc = cur_poc;
	cur->timestamp = timestamp;

	if (sh->is_idr) {
		for (i = 0; i < ctx->dpb_count; i++) {
			if ((int)i == cur_dpb)
				continue;
			h->dpb[i].is_short_term = false;
			h->dpb[i].is_long_term = false;
			if (!h->dpb[i].output_needed)
				h->dpb[i].active = false;
		}
		if (sh->long_term_reference_flag) {
			cur->is_long_term = true;
			cur->long_term_frame_idx = 0;
			cur->long_term_pic_num = 0;
			h->max_long_term_frame_idx = 0;
		} else {
			cur->is_short_term = true;
			h->max_long_term_frame_idx = -1;
		}
	} else if (sh->nal_ref_idc != 0) {
		bool cur_marked_lt = false;
		bool mmco5 = false;

		if (!sh->adaptive_ref_pic_marking_mode_flag) {
			/* Sliding window marking */
			u32 max_refs = max_t(u32, 1, sps->max_num_ref_frames);
			u32 ref_cnt = 0;
			int oldest = -1;
			s32 oldest_wrap = S32_MAX;

			h264_update_pic_nums(ctx, h, sps, sh->frame_num);
			for (i = 0; i < ctx->dpb_count; i++) {
				if ((int)i == cur_dpb || !h->dpb[i].active)
					continue;
				if (h->dpb[i].is_short_term || h->dpb[i].is_long_term)
					ref_cnt++;
				if (h->dpb[i].is_short_term &&
				    (oldest < 0 || h->dpb[i].frame_num_wrap < oldest_wrap)) {
					oldest = (int)i;
					oldest_wrap = h->dpb[i].frame_num_wrap;
				}
			}
			if (ref_cnt >= max_refs && oldest >= 0) {
				h->dpb[oldest].is_short_term = false;
				if (!h->dpb[oldest].output_needed)
					h->dpb[oldest].active = false;
			}
			cur->is_short_term = true;
		} else {
			/* Adaptive MMCO */
			h264_update_pic_nums(ctx, h, sps, sh->frame_num);
			for (u32 m = 0; m < sh->mmco_cnt; m++) {
				const struct h264_mmco *op = &sh->mmco[m];

				switch (op->op) {
				case 1: {
					s32 target = (s32)sh->frame_num - (s32)(op->arg1 + 1);
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_short_term &&
						    h->dpb[i].pic_num == target) {
							h->dpb[i].is_short_term = false;
							if (!h->dpb[i].output_needed)
								h->dpb[i].active = false;
						}
					}
					break;
				}
				case 2:
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_long_term &&
						    h->dpb[i].long_term_pic_num == op->arg1) {
							h->dpb[i].is_long_term = false;
							if (!h->dpb[i].output_needed)
								h->dpb[i].active = false;
						}
					}
					break;
				case 3: {
					s32 target = (s32)sh->frame_num - (s32)(op->arg1 + 1);
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_long_term &&
						    h->dpb[i].long_term_frame_idx == op->arg2) {
							h->dpb[i].is_long_term = false;
							if (!h->dpb[i].output_needed)
								h->dpb[i].active = false;
						}
					}
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_short_term &&
						    h->dpb[i].pic_num == target) {
							h->dpb[i].is_short_term = false;
							h->dpb[i].is_long_term = true;
							h->dpb[i].long_term_frame_idx = op->arg2;
							h->dpb[i].long_term_pic_num = op->arg2;
						}
					}
					break;
				}
				case 4:
					h->max_long_term_frame_idx = (s32)op->arg1 - 1;
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_long_term &&
						    (s32)h->dpb[i].long_term_frame_idx >
						    h->max_long_term_frame_idx) {
							h->dpb[i].is_long_term = false;
							if (!h->dpb[i].output_needed)
								h->dpb[i].active = false;
						}
					}
					break;
				case 5:
					mmco5 = true;
					h->max_long_term_frame_idx = -1;
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i == cur_dpb)
							continue;
						h->dpb[i].is_short_term = false;
						h->dpb[i].is_long_term = false;
						if (!h->dpb[i].output_needed)
							h->dpb[i].active = false;
					}
					break;
				case 6:
					for (i = 0; i < ctx->dpb_count; i++) {
						if ((int)i != cur_dpb && h->dpb[i].active &&
						    h->dpb[i].is_long_term &&
						    h->dpb[i].long_term_frame_idx == op->arg1) {
							h->dpb[i].is_long_term = false;
							if (!h->dpb[i].output_needed)
								h->dpb[i].active = false;
						}
					}
					cur->is_long_term = true;
					cur->long_term_frame_idx = op->arg1;
					cur->long_term_pic_num = op->arg1;
					cur_marked_lt = true;
					break;
				default:
					break;
				}
			}
			if (!cur_marked_lt)
				cur->is_short_term = true;
			if (mmco5) {
				/* Output all prior pics before resetting POC */
				cur->output_needed = false;
				h264_flush_all_dpb(ctx, h, false);
				cur->output_needed = true;
				cur->frame_num = 0;
				cur->pic_num = 0;
				cur->poc = 0;
				h->prev_poc_msb = 0;
				h->prev_poc_lsb = 0;
				h->prev_frame_num = 0;
				h->prev_frame_num_offset = 0;
			}
		}
	}

	h264_sync_dpb_ref_masks(ctx, h);

	/* Output frames once reorder window is exceeded */
	while (h264_count_output_needed(ctx, h) > (int)h->reorder_depth) {
		if (!h264_bump_lowest_poc(ctx, h))
			break;
	}
}

static int h264_ensure_buffers(struct mt6789_vdec_ctx *ctx,
			       struct mt6789_h264_ctx *h,
			       const struct h264_sps *sps)
{
	u32 mb_w = sps->pic_width_in_mbs_minus1 + 1;
	u32 mb_h = (2 - sps->frame_mbs_only_flag) *
		   (sps->pic_height_in_map_units_minus1 + 1);
	size_t mv_stride = PAGE_ALIGN((size_t)mb_w * mb_h * 64 + 512);
	u32 need_dpb = clamp_t(u32, max_t(u32, sps->max_num_ref_frames,
					  sps->max_dec_frame_buffering) + 4,
			       6, MT6789_VDEC_MAX_DPB);
	int ret;

	if (sps->has_vui_reorder)
		h->reorder_depth = min_t(u32, sps->max_num_reorder_frames, 16);
	else if (sps->profile_idc == 66) /* Baseline: no B-frames */
		h->reorder_depth = 0;
	else
		h->reorder_depth = clamp_t(u32, sps->max_num_ref_frames, 0, 16);

	if (h->dpb_ready && ctx->dpb_count >= need_dpb &&
	    ctx->dpb[0].width == sps->disp_w &&
	    ctx->dpb[0].height == sps->disp_h &&
	    h->mv_stride == mv_stride)
		return 0;

	h264_flush_all_dpb(ctx, h, true);
	memset(h->dpb, 0, sizeof(h->dpb));

	ret = mt6789_vdec_ensure_dpb(ctx, need_dpb, sps->coded_w, sps->coded_h);
	if (ret)
		return ret;
	for (u32 i = 0; i < ctx->dpb_count; i++) {
		ctx->dpb[i].width = sps->disp_w;
		ctx->dpb[i].height = sps->disp_h;
	}

	mt6789_vdec_free_dma(ctx->dev, &h->mv_pool);
	ret = mt6789_vdec_alloc_dma(ctx->dev, &h->mv_pool,
				    mv_stride * ctx->dpb_count, false);
	if (ret)
		return ret;
	h->mv_stride = mv_stride;
	h->dpb_ready = true;
	return 0;
}

/* ---- Single Slice HW Decode ---- */

static int h264_decode_slice(struct mt6789_vdec_ctx *ctx,
			     struct mt6789_h264_ctx *h,
			     const u8 *nal, size_t nal_len,
			     int *cur_dpb_io, s32 *cur_poc_io,
			     struct h264_slice_hdr *last_sh,
			     const struct h264_sps **used_sps_out,
			     bool *pic_complete_out)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	void __iomem *c = dev->core;
	struct h264_slice_hdr *sh = &h->sh_tmp;
	const struct h264_pps *pps;
	const struct h264_sps *sps;
	u8 *bs;
	u32 sc, mb_w, mb_h, cur_y, cur_c, y_size, val, reg9c;
	int cur_dpb;
	s32 cur_poc;
	int ret;

	if (nal_len < 2)
		return -EINVAL;

	ret = mt6789_vdec_ensure_bs_buf(ctx, nal_len + 16);
	if (ret)
		return ret;

	/*
	 * Stage 00 00 01 <NAL> + trailing start code sentinel (00 00 01 0b)
	 * + 512 zero tail at 4 KB-aligned bs_buf.dma. The trailing start code
	 * ensures HW raises slice-done IRQ cleanly on non-final slices of
	 * multi-slice frames.
	 */
	bs = ctx->bs_buf.va;
	bs[0] = 0x00;
	bs[1] = 0x00;
	bs[2] = 0x01;
	memcpy(bs + 3, nal, nal_len);
	bs[3 + nal_len + 0] = 0x00;
	bs[3 + nal_len + 1] = 0x00;
	bs[3 + nal_len + 2] = 0x01;
	bs[3 + nal_len + 3] = 0x0b;
	memset(bs + 3 + nal_len + 4, 0, 512);
	wmb();

	h264_hw_reset(dev);
	ret = h264_hw_init_barrel_shifter(dev, ctx->bs_buf.dma, nal_len + 7,
					  h->pred_buf.dma);
	if (ret)
		return ret;

	sc = h264_hw_get_start_code(dev);
	if ((sc & 0xffffff00U) != 0x00000100U) {
		dev_err(dev->dev, "H264 HW start code sync failed (0x%08x)\n", sc);
		return -EIO;
	}

	memset(sh, 0, sizeof(*sh));
	sh->nal_ref_idc = (sc >> 5) & 3U;
	sh->nal_unit_type = sc & 0x1fU;
	sh->is_idr = (sh->nal_unit_type == H264_NAL_IDR_SLICE);

	/* Parse slice header Part 1 via AVC_VLD HW barrel shifter */
	sh->first_mb_in_slice = h264_hw_ue(dev);
	sh->slice_type = h264_hw_ue(dev) % 5U;
	sh->pps_id = h264_hw_ue(dev);
	if (sh->pps_id >= H264_MAX_PPS || !h->pps[sh->pps_id].valid)
		return -EINVAL;
	pps = &h->pps[sh->pps_id];
	if (pps->sps_id >= H264_MAX_SPS || !h->sps[pps->sps_id].valid)
		return -EINVAL;
	sps = &h->sps[pps->sps_id];
	h->active_sps_id = pps->sps_id;

	if (sps->separate_colour_plane_flag)
		(void)h264_hw_u(dev, 2);

	sh->frame_num = h264_hw_u(dev, sps->log2_max_frame_num_minus4 + 4);
	if (!sps->frame_mbs_only_flag) {
		sh->field_pic_flag = h264_hw_u1(dev);
		if (sh->field_pic_flag)
			sh->bottom_field_flag = h264_hw_u1(dev);
	}
	if (sh->is_idr)
		sh->idr_pic_id = h264_hw_ue(dev);

	if (sps->pic_order_cnt_type == 0) {
		sh->poc_lsb = h264_hw_u(dev, sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		if (pps->bottom_field_pic_order_in_frame_present_flag && !sh->field_pic_flag)
			sh->delta_poc_bottom = h264_hw_se(dev);
	} else if (sps->pic_order_cnt_type == 1 && !sps->delta_pic_order_always_zero_flag) {
		sh->delta_poc[0] = h264_hw_se(dev);
		if (pps->bottom_field_pic_order_in_frame_present_flag && !sh->field_pic_flag)
			sh->delta_poc[1] = h264_hw_se(dev);
	}
	if (pps->redundant_pic_cnt_present_flag)
		sh->redundant_pic_cnt = h264_hw_ue(dev);

	if (sh->slice_type == H264_SLICE_B)
		sh->direct_spatial_mv_pred_flag = h264_hw_u1(dev);

	sh->num_ref_idx_l0_active_minus1 = pps->num_ref_idx_l0_default_active_minus1;
	sh->num_ref_idx_l1_active_minus1 = pps->num_ref_idx_l1_default_active_minus1;
	if (sh->slice_type == H264_SLICE_P || sh->slice_type == H264_SLICE_B) {
		if (h264_hw_u1(dev)) { /* num_ref_idx_active_override_flag */
			sh->num_ref_idx_l0_active_minus1 = h264_hw_ue(dev);
			if (sh->slice_type == H264_SLICE_B)
				sh->num_ref_idx_l1_active_minus1 = h264_hw_ue(dev);
		}
	}

	/* Allocate DPB + compute POC on first slice of the picture */
	if (*cur_dpb_io < 0) {
		ret = h264_ensure_buffers(ctx, h, sps);
		if (ret)
			return ret;

		if (sh->is_idr)
			h264_flush_all_dpb(ctx, h, true);

		cur_dpb = mt6789_vdec_get_free_dpb(ctx);
		if (cur_dpb < 0) {
			/* Reclaim lowest-POC buffered frame if DPB is tight */
			h264_bump_lowest_poc(ctx, h);
			cur_dpb = mt6789_vdec_get_free_dpb(ctx);
		}
		if (cur_dpb < 0) {
			dev_err(dev->dev, "H264: no free DPB slot\n");
			return -EBUSY;
		}
		cur_poc = h264_calc_poc(h, sps, sh);
		*cur_dpb_io = cur_dpb;
		*cur_poc_io = cur_poc;

		if (ctx->dpb[cur_dpb].yuv.noncoherent)
			dma_sync_single_for_device(dev->dev,
						   ctx->dpb[cur_dpb].yuv.dma,
						   ctx->dpb[cur_dpb].yuv.size,
						   DMA_FROM_DEVICE);
	} else {
		cur_dpb = *cur_dpb_io;
		cur_poc = *cur_poc_io;
	}

	/* Program Reference Lists, POC, SPS, PPS, SHDR1 BEFORE HW Reordering (matches H264_HAL_SetReg) */
	h264_hw_set_poc(dev, cur_poc);
	if (sh->slice_type == H264_SLICE_P)
		h264_hw_setup_p_ref_list(ctx, h, sps, sh, cur_dpb);
	else if (sh->slice_type == H264_SLICE_B)
		h264_hw_setup_b_ref_list(ctx, h, sps, sh, cur_dpb, cur_poc);

	h264_hw_set_sps(dev, sps);
	h264_hw_set_pps(dev, sps, pps);
	h264_hw_set_shdr1(dev, sh);

	/* HW-accelerated ref_pic_list_modification() */
	if (sh->slice_type != H264_SLICE_I)
		h264_hw_reordering(dev);

	/* HW-accelerated pred_weight_table() */
	if ((pps->weighted_pred_flag && sh->slice_type == H264_SLICE_P) ||
	    (pps->weighted_bipred_idc == 1 && sh->slice_type == H264_SLICE_B))
		h264_hw_pred_weight_table(dev);

	/* Parse dec_ref_pic_marking() via HW barrel shifter */
	if (sh->nal_ref_idc != 0) {
		if (sh->is_idr) {
			sh->no_output_of_prior_pics_flag = h264_hw_u1(dev);
			sh->long_term_reference_flag = h264_hw_u1(dev);
		} else {
			sh->adaptive_ref_pic_marking_mode_flag = h264_hw_u1(dev);
			if (sh->adaptive_ref_pic_marking_mode_flag) {
				while (sh->mmco_cnt < H264_MAX_MMCO) {
					u32 op = h264_hw_ue(dev);
					struct h264_mmco *m;

					if (op == 0)
						break;
					m = &sh->mmco[sh->mmco_cnt++];
					m->op = op;
					if (op == 1 || op == 3)
						m->arg1 = h264_hw_ue(dev);
					if (op == 2)
						m->arg1 = h264_hw_ue(dev);
					if (op == 3)
						m->arg2 = h264_hw_ue(dev);
					if (op == 4 || op == 6)
						m->arg1 = h264_hw_ue(dev);
				}
			}
		}
	}

	/* Parse remaining slice header fields before slice_data() */
	if (pps->entropy_coding_mode_flag && sh->slice_type != H264_SLICE_I)
		sh->cabac_init_idc = h264_hw_ue(dev);
	sh->slice_qp_delta = h264_hw_se(dev);
	if (pps->deblocking_filter_control_present_flag) {
		sh->disable_deblocking_filter_idc = h264_hw_ue(dev);
		if (sh->disable_deblocking_filter_idc != 1) {
			sh->slice_alpha_c0_offset_div2 = h264_hw_se(dev);
			sh->slice_beta_offset_div2 = h264_hw_se(dev);
		}
	}

	/* ---- H264_HAL_DecStart (UFO=0, progressive 8-bit MM21) ---- */
	mb_w = sps->pic_width_in_mbs_minus1 + 1;
	mb_h = (2 - sps->frame_mbs_only_flag) *
	       (sps->pic_height_in_map_units_minus1 + 1);
	cur_y = (u32)ctx->dpb[cur_dpb].yuv.dma;
	cur_c = cur_y + ctx->dpb[cur_dpb].c_offset;
	y_size = ctx->dpb[cur_dpb].y_size;

	if (sps->direct_8x8_inference_flag)
		vdec_mv_w(c, 0x220, vdec_mv_r(c, 0x220) | 0x20U);

	vdec_misc_w(c, VDEC_MISC_CTRL, 3);
	vdec_mc_w(c, 0x090, 4);
	vdec_vldtop_w(c, 0x058, 0xffffffffU);
	vdec_mc_w(c, VDEC_MC_PIC_WIDTH, sps->coded_w);
	vdec_mc_w(c, VDEC_MC_PIC_HEIGHT, sps->coded_h);
	vdec_misc_w(c, VDEC_MISC_CTRL, 0x10);
	vdec_vldtop_w(c, 0x070, sps->coded_w | (sps->coded_h << 16));

	vdec_avcvld_w(c, 0x280, 0x7fffbcb7U);
	vdec_avcvld_w(c, 0x26c, 0x7fffbcb7U);

	vdec_mc_w(c, VDEC_MC_PP_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_Y_ADDR, cur_y >> 9);
	vdec_mc_w(c, VDEC_MC_PP_C_ADDR, cur_c >> 8);
	vdec_mc_w(c, VDEC_MC_PP_OUT_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_FILTER_MODE, 3);
	vdec_mc_w(c, VDEC_MC_PP_X_END, mb_w - 1);
	vdec_mc_w(c, VDEC_MC_PP_Y_END, mb_h - 1);
	vdec_mc_w(c, VDEC_MC_PP_MB_WIDTH, mb_w);

	vdec_mc_w(c, VDEC_MC_DDR_END, (cur_y + y_size + (y_size >> 1)) >> 4);
	vdec_mc_w(c, VDEC_MC_DDR_START, cur_y >> 4);
	vdec_mc_w(c, VDEC_MC_DDR_PROT_EN, 1);
	vdec_mc_w(c, 0x5e4, 0x20000);
	vdec_mc_w(c, 0x560, cur_y);
	vdec_mc_w(c, 0x55c, y_size);
	vdec_mc_w(c, VDEC_MC_VP8_MB_WIDTH, mb_w);

	vdec_avcvld_w(c, 0x2c8, 0xf900a03bU);
	vdec_avcvld_w(c, 0x2d0, 0x08009101U);
	vdec_avcvld_w(c, 0x2b4, 0xffffffffU);
	vdec_avcvld_w(c, 0x2b8, 0xffffffffU);
	vdec_mv_w(c, 0x20c, (u32)(h264_mv_dma(h, cur_dpb) >> 4));

	reg9c = ((u32)sh->slice_qp_delta & 0x7fU) |
		((sh->disable_deblocking_filter_idc & 3U) << 7) |
		(((u32)sh->slice_alpha_c0_offset_div2 & 0xfU) << 9) |
		(((u32)sh->slice_beta_offset_div2 & 0xfU) << 13) |
		((sh->nal_ref_idc & 3U) << 17) |
		((sh->is_idr ? 1U : 0U) << 19) |
		((sh->cabac_init_idc & 3U) << 20);
	vdec_avcvld_w(c, 0x09c, reg9c);

	if (pps->entropy_coding_mode_flag) {
		vdec_avcvld_w(c, 0x234, 1);
		readl_poll_timeout_atomic(c + VDEC_AVC_VLD_OFF + 0x25c,
					  val, !(val & BIT(25)), 1, H264_POLL_US);
	}

	vdec_mc_w(c, 0x5e4, vdec_mc_r(c, 0x5e4) | 0x1000U);
	vdec_mc_w(c, VDEC_MC_ARB_CTRL, vdec_mc_r(c, VDEC_MC_ARB_CTRL) | BIT(24));
	vdec_mc_w(c, 0x768, (vdec_mc_r(c, 0x768) & ~7U) | 4U);
	vdec_vldtop_w(c, 0x06c, mb_w * mb_h);
	vdec_vldtop_w(c, 0x050, 0xffffffffU);

	vdec_mc_w(c, VDEC_MC_MV_PRED_ADDR, (u32)h->mv_pred_buf.dma);
	vdec_mc_w(c, VDEC_MC_PP_WRAP_ADDR, (u32)h->pp_wrap_buf.dma);
	vdec_avcvld_w(c, 0x2d0, 0x08001201U);
	vdec_avcvld_w(c, 0x2d4, 0x00204008U);
	(void)vdec_avcvld_r(c, 0x000);
	vdec_vldtop_w(c, 0x09c, (vdec_vldtop_r(c, 0x09c) & ~0x1fffU) | 0x800U);

	if (sps->coded_w * sps->coded_h > 0x1fe000U) {
		vdec_misc_w(c, VDEC_MISC_DCM_CFG, 0x001eff10U);
		vdec_pp_w(c, 0xb80, vdec_pp_r(c, 0xb80) | 0x1000U);
	}

	vdec_misc_w(c, 0x028, vdec_misc_r(c, 0x028) | 1U);
	vdec_misc_w(c, 0x03c, cur_y);
	vdec_misc_w(c, 0x040, cur_y + (u32)ctx->dpb[cur_dpb].yuv.size);
	vdec_misc_w(c, 0x054, (u32)h->mv_pool.dma);
	vdec_misc_w(c, 0x058, (u32)(h->mv_pool.dma + h->mv_pool.size));

	vdec_avcvld_w(c, 0x084, 0x6600e007U);

	/* Arm IRQ and trigger slice decode */
	mt6789_vdec_arm_irq(dev);
	vdec_avcvld_w(c, 0x238, 1);

	ret = mt6789_vdec_wait_irq(dev, MT6789_VDEC_IRQ_TIMEOUT_MS);
	if (ret) {
		dev_err(dev->dev,
			"H264 slice decode timeout: type=%u mb=%u fn=%u poc=%d avc_25c=0x%x\n",
			sh->slice_type, sh->first_mb_in_slice, sh->frame_num,
			cur_poc, vdec_avcvld_r(c, 0x25c));
		return ret;
	}

	*last_sh = *sh;
	*used_sps_out = sps;
	if (pic_complete_out)
		*pic_complete_out = !!(vdec_avcvld_r(c, 0x278) & BIT(31));
	return 0;
}

/* ---- Codec Ops ---- */

static int mt6789_h264_init(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_h264_ctx *h;
	int ret;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;

	h->active_sps_id = -1;
	h->max_long_term_frame_idx = -1;

	ret = mt6789_vdec_alloc_dma(ctx->dev, &h->pred_buf, 0xa000, false);
	if (ret)
		goto err;
	ret = mt6789_vdec_alloc_dma(ctx->dev, &h->mv_pred_buf, 0xf000, false);
	if (ret)
		goto err;
	ret = mt6789_vdec_alloc_dma(ctx->dev, &h->pp_wrap_buf, 0x1e000, false);
	if (ret)
		goto err;

	ctx->codec_priv = h;
	return 0;

err:
	mt6789_vdec_free_dma(ctx->dev, &h->pp_wrap_buf);
	mt6789_vdec_free_dma(ctx->dev, &h->mv_pred_buf);
	mt6789_vdec_free_dma(ctx->dev, &h->pred_buf);
	kfree(h);
	return ret;
}

static void mt6789_h264_deinit(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_h264_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	mt6789_vdec_free_dma(ctx->dev, &h->mv_pool);
	mt6789_vdec_free_dma(ctx->dev, &h->pp_wrap_buf);
	mt6789_vdec_free_dma(ctx->dev, &h->mv_pred_buf);
	mt6789_vdec_free_dma(ctx->dev, &h->pred_buf);
	kfree(h);
	ctx->codec_priv = NULL;
}

static int mt6789_h264_probe_header(struct mt6789_vdec_ctx *ctx,
				    const u8 *data, size_t size,
				    u32 *width, u32 *height, u32 *min_dpb)
{
	size_t pos = 0, nal_len;
	const u8 *nal;
	struct h264_sps *sps;
	int ret = -EAGAIN;

	sps = kmalloc(sizeof(*sps), GFP_KERNEL);
	if (!sps)
		return -ENOMEM;

	while (h264_find_next_nal(data, size, &pos, &nal, &nal_len)) {
		u8 nal_type;

		if (nal_len < 2)
			continue;
		nal_type = nal[0] & 0x1f;
		if (nal_type == H264_NAL_SPS &&
		    h264_parse_sps(nal, nal_len, sps) == 0) {
			u32 dpb = max_t(u32, sps->max_num_ref_frames,
					sps->max_dec_frame_buffering) + 2;

			*width = sps->disp_w;
			*height = sps->disp_h;
			*min_dpb = clamp_t(u32, dpb, 4, 16);
			ret = 0;
			break;
		}
	}
	kfree(sps);
	return ret;
}

static int mt6789_h264_decode(struct mt6789_vdec_ctx *ctx,
			      const u8 *data, size_t size, u64 timestamp)
{
	struct mt6789_h264_ctx *h = ctx->codec_priv;
	size_t pos = 0, nal_len;
	const u8 *nal;
	int cur_dpb = -1;
	s32 cur_poc = 0;
	const struct h264_sps *used_sps = NULL;
	int ret = 0;

	if (!h)
		return -EINVAL;

	memset(&h->last_sh, 0, sizeof(h->last_sh));

	while (h264_find_next_nal(data, size, &pos, &nal, &nal_len)) {
		u8 nal_type;

		if (nal_len < 1)
			continue;
		nal_type = nal[0] & 0x1f;

		switch (nal_type) {
		case H264_NAL_SPS:
			if (h264_parse_sps(nal, nal_len, &h->sps_tmp) == 0)
				h->sps[h->sps_tmp.sps_id] = h->sps_tmp;
			break;
		case H264_NAL_PPS:
			if (h264_parse_pps(nal, nal_len, h->sps, &h->pps_tmp) == 0)
				h->pps[h->pps_tmp.pps_id] = h->pps_tmp;
			break;
		case H264_NAL_SLICE:
		case H264_NAL_IDR_SLICE: {
			bool pic_done = false;
			size_t rem_len = (size_t)((data + size) - nal);

			ret = h264_decode_slice(ctx, h, nal, rem_len,
						&cur_dpb, &cur_poc,
						&h->last_sh, &used_sps,
						&pic_done);
			if (ret)
				return ret;
			if (pic_done)
				pos = size;
			break;
		}
		default:
			/* Ignore SEI, AUD, filler, etc. */
			break;
		}
	}

	if (cur_dpb >= 0 && used_sps) {
		h264_mark_reference_picture(ctx, h, used_sps, &h->last_sh,
					    cur_dpb, cur_poc, timestamp);
	}

	return 0;
}

static void mt6789_h264_flush(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_h264_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	h264_flush_all_dpb(ctx, h, false);
}

static void mt6789_h264_reset(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_h264_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	memset(h->dpb, 0, sizeof(h->dpb));
	h->prev_poc_msb = 0;
	h->prev_poc_lsb = 0;
	h->prev_frame_num = 0;
	h->prev_frame_num_offset = 0;
	h->max_long_term_frame_idx = -1;
	h264_sync_dpb_ref_masks(ctx, h);
}

const struct mt6789_vdec_ops mt6789_vdec_h264_ops = {
	.init = mt6789_h264_init,
	.deinit = mt6789_h264_deinit,
	.probe_header = mt6789_h264_probe_header,
	.decode = mt6789_h264_decode,
	.flush = mt6789_h264_flush,
	.reset = mt6789_h264_reset,
};
