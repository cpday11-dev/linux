// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) H.265/HEVC stateful hardware video decoder.
 *
 * Implements ITU-T H.265 / ISO 23008-2 Main profile (8-bit 4:2:0) Annex-B
 * decoding using the MT6789 direct-MMIO HEVC_VLD / VLD_TOP / MC / MV / PP
 * hardware pipeline, outputting native MM21 16x32 macroblock-tiled DPB
 * frames (non-UFO) which the core driver detiles to linear NV12/NV12M.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mt6789_vdec.h"
#include "mt6789_vdec_regs.h"

#define HEVC_MAX_SPS		16
#define HEVC_MAX_PPS		64
#define HEVC_MAX_STRPS		65
#define HEVC_MAX_REFS		16
#define HEVC_MAX_LT_SPS		32
#define HEVC_MAX_TILE_COLS	20
#define HEVC_MAX_TILE_ROWS	22
#define HEVC_POLL_US		50000

/* HEVC NAL unit types (Table 7-1) */
#define HEVC_NAL_TRAIL_N	0
#define HEVC_NAL_TRAIL_R	1
#define HEVC_NAL_TSA_N		2
#define HEVC_NAL_TSA_R		3
#define HEVC_NAL_STSA_N		4
#define HEVC_NAL_STSA_R		5
#define HEVC_NAL_RADL_N		6
#define HEVC_NAL_RADL_R		7
#define HEVC_NAL_RASL_N		8
#define HEVC_NAL_RASL_R		9
#define HEVC_NAL_BLA_W_LP	16
#define HEVC_NAL_BLA_W_RADL	17
#define HEVC_NAL_BLA_N_LP	18
#define HEVC_NAL_IDR_W_RADL	19
#define HEVC_NAL_IDR_N_LP	20
#define HEVC_NAL_CRA_NUT	21
#define HEVC_NAL_VPS		32
#define HEVC_NAL_SPS		33
#define HEVC_NAL_PPS		34

/* HEVC slice types (Table 7-7) */
#define HEVC_SLICE_B		0
#define HEVC_SLICE_P		1
#define HEVC_SLICE_I		2

/* ---- Default Scaling Lists (ITU-T H.265 Table 7-5 / 7-6, raster order) ---- */

static const u8 hevc_default_4x4[16] = {
	16, 16, 16, 16,
	16, 16, 16, 16,
	16, 16, 16, 16,
	16, 16, 16, 16,
};

static const u8 hevc_default_intra_8x8[64] = {
	16, 16, 16, 16, 17, 18, 21, 24,
	16, 16, 16, 16, 17, 19, 22, 25,
	16, 16, 17, 18, 20, 22, 25, 29,
	16, 16, 18, 21, 24, 27, 31, 36,
	17, 17, 20, 24, 30, 35, 41, 47,
	18, 19, 22, 27, 35, 44, 54, 65,
	21, 22, 25, 31, 41, 54, 70, 88,
	24, 25, 29, 36, 47, 65, 88, 115,
};

static const u8 hevc_default_inter_8x8[64] = {
	16, 16, 16, 16, 17, 18, 20, 24,
	16, 16, 16, 17, 18, 20, 24, 25,
	16, 16, 17, 18, 20, 24, 25, 28,
	16, 17, 18, 20, 24, 25, 28, 33,
	17, 18, 20, 24, 25, 28, 33, 41,
	18, 20, 24, 25, 28, 33, 41, 54,
	20, 24, 25, 28, 33, 41, 54, 71,
	24, 25, 28, 33, 41, 54, 71, 91,
};

/* Up-right diagonal scan orders (raster index = y * N + x) */
static const u8 hevc_diag_scan4x4[16] = {
	 0,  4,  1,  8,  5,  2, 12,  9,
	 6,  3, 13, 10,  7, 14, 11, 15,
};

static const u8 hevc_diag_scan8x8[64] = {
	 0,  8,  1, 16,  9,  2, 24, 17,
	10,  3, 32, 25, 18, 11,  4, 40,
	33, 26, 19, 12,  5, 48, 41, 34,
	27, 20, 13,  6, 56, 49, 42, 35,
	28, 21, 14,  7, 57, 50, 43, 36,
	29, 22, 15, 58, 51, 44, 37, 30,
	23, 59, 52, 45, 38, 31, 60, 53,
	46, 39, 61, 54, 47, 62, 55, 63,
};

/* ---- Data Structures ---- */

struct hevc_scaling_list {
	u8 sl4x4[6][16];
	u8 sl8x8[6][64];
	u8 sl16x16[6][64];
	u8 sl32x32[2][64];
	u8 dc16x16[6];
	u8 dc32x32[2];
};

struct hevc_st_rps {
	u8 num_negative_pics;
	u8 num_positive_pics;
	u8 num_delta_pocs;
	u8 ref_rps_num_delta_pocs;
	s32 delta_poc_s0[HEVC_MAX_REFS];
	u8 used_s0[HEVC_MAX_REFS];
	s32 delta_poc_s1[HEVC_MAX_REFS];
	u8 used_s1[HEVC_MAX_REFS];
};

struct hevc_sps {
	bool valid;
	u8 sps_id;
	u8 max_sub_layers_minus1;
	u8 chroma_format_idc;
	u8 separate_colour_plane_flag;
	u32 pic_width;
	u32 pic_height;
	u32 disp_w;
	u32 disp_h;
	u32 conf_win_left;
	u32 conf_win_right;
	u32 conf_win_top;
	u32 conf_win_bottom;
	u8 bit_depth_luma_minus8;
	u8 bit_depth_chroma_minus8;
	u8 log2_max_poc_lsb_minus4;
	u8 max_dec_pic_buffering_minus1;
	u8 max_num_reorder_pics;
	u8 log2_min_cb_size_minus3;
	u8 log2_diff_max_min_cb_size;
	u8 log2_min_tb_size_minus2;
	u8 log2_diff_max_min_tb_size;
	u8 max_tf_depth_inter;
	u8 max_tf_depth_intra;
	u8 scaling_list_enabled_flag;
	u8 sps_scaling_list_data_present_flag;
	struct hevc_scaling_list sl;
	u8 amp_enabled_flag;
	u8 sao_enabled_flag;
	u8 pcm_enabled_flag;
	u8 pcm_bit_depth_luma_minus1;
	u8 pcm_bit_depth_chroma_minus1;
	u8 log2_min_pcm_cb_size_minus3;
	u8 log2_diff_max_min_pcm_cb_size;
	u8 pcm_loop_filter_disabled_flag;
	u8 num_st_rps;
	struct hevc_st_rps st_rps[HEVC_MAX_STRPS];
	u8 long_term_ref_pics_present_flag;
	u8 num_lt_ref_pics_sps;
	u16 lt_ref_pic_poc_lsb_sps[HEVC_MAX_LT_SPS];
	u8 used_by_curr_pic_lt_sps_flag[HEVC_MAX_LT_SPS];
	u8 temporal_mvp_enabled_flag;
	u8 strong_intra_smoothing_enabled_flag;
};

struct hevc_pps {
	bool valid;
	u8 pps_id;
	u8 sps_id;
	u8 dependent_slice_segments_enabled_flag;
	u8 output_flag_present_flag;
	u8 num_extra_slice_header_bits;
	u8 sign_data_hiding_enabled_flag;
	u8 cabac_init_present_flag;
	u8 num_ref_idx_l0_default_active_minus1;
	u8 num_ref_idx_l1_default_active_minus1;
	s8 init_qp_minus26;
	u8 constrained_intra_pred_flag;
	u8 transform_skip_enabled_flag;
	u8 cu_qp_delta_enabled_flag;
	u8 diff_cu_qp_delta_depth;
	s8 cb_qp_offset;
	s8 cr_qp_offset;
	u8 slice_chroma_qp_offsets_present_flag;
	u8 weighted_pred_flag;
	u8 weighted_bipred_flag;
	u8 transquant_bypass_enabled_flag;
	u8 tiles_enabled_flag;
	u8 entropy_coding_sync_enabled_flag;
	u8 num_tile_columns_minus1;
	u8 num_tile_rows_minus1;
	u8 uniform_spacing_flag;
	u16 col_width_minus1[HEVC_MAX_TILE_COLS];
	u16 row_height_minus1[HEVC_MAX_TILE_ROWS];
	u8 loop_filter_across_tiles_enabled_flag;
	u8 loop_filter_across_slices_enabled_flag;
	u8 deblocking_filter_control_present_flag;
	u8 deblocking_filter_override_enabled_flag;
	u8 deblocking_filter_disabled_flag;
	s8 beta_offset_div2;
	s8 tc_offset_div2;
	u8 pps_scaling_list_data_present_flag;
	struct hevc_scaling_list sl;
	u8 lists_modification_present_flag;
	u8 log2_parallel_merge_level_minus2;
	u8 slice_segment_header_extension_present_flag;
};

struct hevc_slice_hdr {
	u8 nal_unit_type;
	u8 temporal_id;
	u8 first_slice_segment_in_pic_flag;
	u8 no_output_of_prior_pics_flag;
	u8 pps_id;
	u8 dependent_slice_segment_flag;
	u32 slice_segment_address;
	u8 slice_type;
	u8 pic_output_flag;
	u32 poc_lsb;
	struct hevc_st_rps st_rps;
	u8 num_lt_pics;
	s32 lt_poc[HEVC_MAX_REFS];
	u8 lt_used[HEVC_MAX_REFS];
	u8 lt_check_msb[HEVC_MAX_REFS];
	u8 slice_temporal_mvp_enabled_flag;
	u8 slice_sao_luma_flag;
	u8 slice_sao_chroma_flag;
	u8 num_ref_idx_l0_active;
	u8 num_ref_idx_l1_active;
	u8 mvd_l1_zero_flag;
	u8 cabac_init_flag;
	u8 collocated_from_l0_flag;
	u8 collocated_ref_idx;
	u8 five_minus_max_num_merge_cand;
	s32 slice_qp;
	s8 slice_cb_qp_offset;
	s8 slice_cr_qp_offset;
	u8 deblocking_filter_disabled_flag;
	s8 beta_offset_div2;
	s8 tc_offset_div2;
	u8 loop_filter_across_slices_enabled_flag;
	u32 num_poc_total_curr;
	u32 vld_reg_bc;
};

struct hevc_dpb_entry {
	bool active;
	bool is_short_term;
	bool is_long_term;
	bool output_needed;
	s32 poc;
	u64 timestamp;
};

struct hevc_rpl_info {
	u32 num_poc_total_curr;
	int l0_dpb[HEVC_MAX_REFS];
	int l1_dpb[HEVC_MAX_REFS];
	s8 l0_delta_poc[HEVC_MAX_REFS];
	s8 l1_delta_poc[HEVC_MAX_REFS];
	u8 l0_is_lt[HEVC_MAX_REFS];
	u8 l1_is_lt[HEVC_MAX_REFS];
	u8 cleared_dpb[MT6789_VDEC_MAX_DPB];
	u32 num_cleared;
	u32 no_backward_pred_flag;
};

struct mt6789_hevc_ctx {
	struct hevc_sps sps[HEVC_MAX_SPS];
	struct hevc_pps pps[HEVC_MAX_PPS];
	int active_sps_id;

	/* Scratch structs kept off the kernel stack */
	struct hevc_sps sps_tmp;
	struct hevc_pps pps_tmp;
	struct hevc_slice_hdr sh_tmp;
	struct hevc_rpl_info rpl_tmp;

	/* Per-DPB MV buffer pool */
	struct mt6789_vdec_dma_buf mv_pool;
	u32 mv_stride;
	u32 dpb_alloc_w;
	u32 dpb_alloc_h;

	/* DPB & POC state */
	struct hevc_dpb_entry dpb[MT6789_VDEC_MAX_DPB];
	s32 prev_poc_msb;
	u32 prev_poc_lsb;
	bool first_pic_decoded;
	bool no_rasl_output_flag;
};

/* ---- Helpers ---- */

static inline bool hevc_is_vcl(u8 nal_type)
{
	return nal_type <= HEVC_NAL_CRA_NUT;
}

static inline bool hevc_is_irap(u8 nal_type)
{
	return nal_type >= HEVC_NAL_BLA_W_LP && nal_type <= HEVC_NAL_CRA_NUT;
}

static inline bool hevc_is_idr(u8 nal_type)
{
	return nal_type == HEVC_NAL_IDR_W_RADL || nal_type == HEVC_NAL_IDR_N_LP;
}

static inline bool hevc_is_bla(u8 nal_type)
{
	return nal_type >= HEVC_NAL_BLA_W_LP && nal_type <= HEVC_NAL_BLA_N_LP;
}

static inline bool hevc_is_rasl(u8 nal_type)
{
	return nal_type == HEVC_NAL_RASL_N || nal_type == HEVC_NAL_RASL_R;
}

static inline bool hevc_is_radl(u8 nal_type)
{
	return nal_type == HEVC_NAL_RADL_N || nal_type == HEVC_NAL_RADL_R;
}

static inline bool hevc_is_slnr(u8 nal_type)
{
	return nal_type == HEVC_NAL_TRAIL_N || nal_type == HEVC_NAL_TSA_N ||
	       nal_type == HEVC_NAL_STSA_N || nal_type == HEVC_NAL_RADL_N ||
	       nal_type == HEVC_NAL_RASL_N;
}

static inline u32 hevc_ceil_log2(u32 v)
{
	u32 bits = 0;

	if (v <= 1)
		return 0;
	v--;
	while (v) {
		bits++;
		v >>= 1;
	}
	return bits;
}

static inline dma_addr_t hevc_mv_dma(struct mt6789_hevc_ctx *h, int idx)
{
	return h->mv_pool.dma + (dma_addr_t)idx * h->mv_stride;
}

/* ---- Annex-B NAL Splitter & RBSP BitReader ---- */

static bool hevc_find_next_nal(const u8 *data, size_t size, size_t *pos,
			       const u8 **nal_out, size_t *nal_len_out)
{
	size_t i = *pos;
	size_t start, end;

	while (i + 3 <= size) {
		if (data[i] == 0 && data[i + 1] == 0) {
			if (data[i + 2] == 1) {
				i += 3;
				goto found;
			}
			if (i + 4 <= size && data[i + 2] == 0 &&
			    data[i + 3] == 1) {
				i += 4;
				goto found;
			}
		}
		i++;
	}
	*pos = size;
	return false;

found:
	start = i;
	end = size;
	while (i + 3 <= size) {
		if (data[i] == 0 && data[i + 1] == 0 &&
		    (data[i + 2] == 1 ||
		     (i + 4 <= size && data[i + 2] == 0 && data[i + 3] == 1))) {
			end = i;
			break;
		}
		i++;
	}
	while (end > start && data[end - 1] == 0)
		end--;

	*pos = (end < size) ? i : size;
	*nal_out = data + start;
	*nal_len_out = end - start;
	return true;
}

struct hevc_rbsp {
	const u8 *data;
	size_t size;
	size_t byte_pos;
	u8 cur_byte;
	u8 bit_left;
	u8 zero_cnt;
	bool err;
};

static void rbsp_init(struct hevc_rbsp *r, const u8 *data, size_t size)
{
	r->data = data;
	r->size = size;
	r->byte_pos = 0;
	r->cur_byte = 0;
	r->bit_left = 0;
	r->zero_cnt = 0;
	r->err = false;
}

static bool rbsp_next_byte(struct hevc_rbsp *r)
{
	while (r->byte_pos < r->size) {
		u8 b = r->data[r->byte_pos++];

		if (r->zero_cnt == 2 && b == 0x03) {
			r->zero_cnt = 0;
			continue;
		}
		r->zero_cnt = (b == 0x00) ? min_t(u8, r->zero_cnt + 1, 2) : 0;
		r->cur_byte = b;
		r->bit_left = 8;
		return true;
	}
	r->err = true;
	r->cur_byte = 0;
	r->bit_left = 8;
	return false;
}

static u32 rbsp_u1(struct hevc_rbsp *r)
{
	u32 bit;

	if (!r->bit_left && !rbsp_next_byte(r))
		return 0;
	r->bit_left--;
	bit = (r->cur_byte >> r->bit_left) & 1U;
	return bit;
}

static u32 rbsp_u(struct hevc_rbsp *r, unsigned int n)
{
	u32 v = 0;

	while (n--)
		v = (v << 1) | rbsp_u1(r);
	return v;
}

static void rbsp_skip(struct hevc_rbsp *r, unsigned int n)
{
	while (n-- && !r->err)
		(void)rbsp_u1(r);
}

static u32 rbsp_ue(struct hevc_rbsp *r)
{
	unsigned int zeros = 0;

	while (!rbsp_u1(r) && !r->err && zeros < 31)
		zeros++;
	if (r->err || zeros >= 31)
		return 0;
	return ((1U << zeros) - 1U) + rbsp_u(r, zeros);
}

static s32 rbsp_se(struct hevc_rbsp *r)
{
	u32 v = rbsp_ue(r);

	return (v & 1U) ? (s32)((v + 1U) >> 1) : -(s32)(v >> 1);
}

/* ---- Scaling List Helpers ---- */

static void hevc_scaling_list_set_default(struct hevc_scaling_list *sl)
{
	unsigned int i;

	for (i = 0; i < 6; i++) {
		memcpy(sl->sl4x4[i], hevc_default_4x4, 16);
		memcpy(sl->sl8x8[i],
		       i < 3 ? hevc_default_intra_8x8 : hevc_default_inter_8x8,
		       64);
		memcpy(sl->sl16x16[i],
		       i < 3 ? hevc_default_intra_8x8 : hevc_default_inter_8x8,
		       64);
		sl->dc16x16[i] = 16;
	}
	memcpy(sl->sl32x32[0], hevc_default_intra_8x8, 64);
	memcpy(sl->sl32x32[1], hevc_default_inter_8x8, 64);
	sl->dc32x32[0] = 16;
	sl->dc32x32[1] = 16;
}

static u8 *hevc_sl_ptr(struct hevc_scaling_list *sl, u32 size_id, u32 mat_id)
{
	switch (size_id) {
	case 0:
		return sl->sl4x4[mat_id];
	case 1:
		return sl->sl8x8[mat_id];
	case 2:
		return sl->sl16x16[mat_id];
	default:
		return sl->sl32x32[mat_id ? 1 : 0];
	}
}

static void hevc_parse_scaling_list(struct hevc_rbsp *r,
				    struct hevc_scaling_list *sl)
{
	u32 size_id, mat_id;

	hevc_scaling_list_set_default(sl);

	for (size_id = 0; size_id < 4; size_id++) {
		u32 step = (size_id == 3) ? 3 : 1;

		for (mat_id = 0; mat_id < 6; mat_id += step) {
			u32 slot = (size_id == 3) ? (mat_id / 3) : mat_id;
			u8 *dst = hevc_sl_ptr(sl, size_id, slot);
			u32 coef_num = (size_id == 0) ? 16 : 64;
			u32 pred_mode = rbsp_u1(r);

			if (!pred_mode) {
				u32 delta = rbsp_ue(r);

				if (delta == 0) {
					/* Use default table already filled */
				} else {
					u32 ref_id = (mat_id >= delta * step) ?
						     (mat_id - delta * step) : 0;
					u32 ref_slot = (size_id == 3) ?
						       (ref_id / 3) : ref_id;

					memcpy(dst,
					       hevc_sl_ptr(sl, size_id, ref_slot),
					       coef_num);
					if (size_id == 2)
						sl->dc16x16[slot] =
							sl->dc16x16[ref_slot];
					else if (size_id == 3)
						sl->dc32x32[slot] =
							sl->dc32x32[ref_slot];
				}
			} else {
				const u8 *scan = (size_id == 0) ?
						 hevc_diag_scan4x4 :
						 hevc_diag_scan8x8;
				int next_coef = 8;
				u32 i;

				if (size_id > 1) {
					s32 dc_m8 = rbsp_se(r);

					next_coef = dc_m8 + 8;
					if (size_id == 2)
						sl->dc16x16[slot] = (u8)next_coef;
					else
						sl->dc32x32[slot] = (u8)next_coef;
				}
				for (i = 0; i < coef_num; i++) {
					s32 delta = rbsp_se(r);

					next_coef = (next_coef + delta + 256) & 0xff;
					dst[scan[i]] = (u8)next_coef;
				}
			}
		}
	}
}

/* ---- Short-Term RPS Parser (RBSP and HW Barrel Shifter variants) ---- */

static void hevc_parse_st_rps_rbsp(struct hevc_rbsp *r, struct hevc_st_rps *rps,
				   const struct hevc_st_rps *sps_rps,
				   u32 st_rps_idx, u32 num_sps_rps)
{
	u32 inter_pred = 0;
	unsigned int i, j;

	memset(rps, 0, sizeof(*rps));
	if (st_rps_idx != 0)
		inter_pred = rbsp_u1(r);

	if (inter_pred) {
		u32 delta_idx_m1 = (st_rps_idx == num_sps_rps) ? rbsp_ue(r) : 0;
		u32 delta_rps_sign = rbsp_u1(r);
		u32 abs_delta_rps_m1 = rbsp_ue(r);
		s32 delta_rps = (1 - 2 * (s32)delta_rps_sign) *
				(s32)(abs_delta_rps_m1 + 1);
		u32 ref_idx = (st_rps_idx > delta_idx_m1) ?
			      (st_rps_idx - delta_idx_m1 - 1) : 0;
		const struct hevc_st_rps *ref = &sps_rps[ref_idx];
		u8 used_by_curr[HEVC_MAX_REFS + 1];
		u8 use_delta[HEVC_MAX_REFS + 1];
		u32 ref_num = min_t(u32, ref->num_delta_pocs, HEVC_MAX_REFS);

		rps->ref_rps_num_delta_pocs = ref_num;
		for (j = 0; j <= ref_num; j++) {
			used_by_curr[j] = rbsp_u1(r);
			use_delta[j] = used_by_curr[j] ? 1 : rbsp_u1(r);
		}

		/* Negative pics (S0) */
		i = 0;
		for (j = ref->num_positive_pics; j > 0; j--) {
			u32 idx = ref->num_negative_pics + j - 1;
			s32 d_poc = ref->delta_poc_s1[j - 1] + delta_rps;

			if (d_poc < 0 && use_delta[idx] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s0[i] = d_poc;
				rps->used_s0[i] = used_by_curr[idx];
				i++;
			}
		}
		if (delta_rps < 0 && use_delta[ref_num] && i < HEVC_MAX_REFS) {
			rps->delta_poc_s0[i] = delta_rps;
			rps->used_s0[i] = used_by_curr[ref_num];
			i++;
		}
		for (j = 0; j < ref->num_negative_pics; j++) {
			s32 d_poc = ref->delta_poc_s0[j] + delta_rps;

			if (d_poc < 0 && use_delta[j] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s0[i] = d_poc;
				rps->used_s0[i] = used_by_curr[j];
				i++;
			}
		}
		rps->num_negative_pics = i;

		/* Positive pics (S1) */
		i = 0;
		for (j = ref->num_negative_pics; j > 0; j--) {
			s32 d_poc = ref->delta_poc_s0[j - 1] + delta_rps;

			if (d_poc > 0 && use_delta[j - 1] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s1[i] = d_poc;
				rps->used_s1[i] = used_by_curr[j - 1];
				i++;
			}
		}
		if (delta_rps > 0 && use_delta[ref_num] && i < HEVC_MAX_REFS) {
			rps->delta_poc_s1[i] = delta_rps;
			rps->used_s1[i] = used_by_curr[ref_num];
			i++;
		}
		for (j = 0; j < ref->num_positive_pics; j++) {
			u32 idx = ref->num_negative_pics + j;
			s32 d_poc = ref->delta_poc_s1[j] + delta_rps;

			if (d_poc > 0 && use_delta[idx] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s1[i] = d_poc;
				rps->used_s1[i] = used_by_curr[idx];
				i++;
			}
		}
		rps->num_positive_pics = i;
	} else {
		u32 num_neg = min_t(u32, rbsp_ue(r), HEVC_MAX_REFS);
		u32 num_pos = min_t(u32, rbsp_ue(r), HEVC_MAX_REFS);
		s32 prev = 0;

		rps->num_negative_pics = num_neg;
		rps->num_positive_pics = num_pos;
		for (i = 0; i < num_neg; i++) {
			u32 d = rbsp_ue(r) + 1;

			prev -= (s32)d;
			rps->delta_poc_s0[i] = prev;
			rps->used_s0[i] = rbsp_u1(r);
		}
		prev = 0;
		for (i = 0; i < num_pos; i++) {
			u32 d = rbsp_ue(r) + 1;

			prev += (s32)d;
			rps->delta_poc_s1[i] = prev;
			rps->used_s1[i] = rbsp_u1(r);
		}
	}
	rps->num_delta_pocs = rps->num_negative_pics + rps->num_positive_pics;
}

/* ---- SPS / PPS Parsers ---- */

static void hevc_skip_ptl(struct hevc_rbsp *r, u32 max_sub_layers_minus1)
{
	u8 sub_prof[8] = { 0 };
	u8 sub_lvl[8] = { 0 };
	u32 i;

	/* general_profile_space..general_level_idc = 96 bits (12 bytes) */
	rbsp_skip(r, 96);

	for (i = 0; i < max_sub_layers_minus1 && i < 8; i++) {
		sub_prof[i] = rbsp_u1(r);
		sub_lvl[i] = rbsp_u1(r);
	}
	if (max_sub_layers_minus1 > 0) {
		for (i = max_sub_layers_minus1; i < 8; i++)
			rbsp_skip(r, 2);
	}
	for (i = 0; i < max_sub_layers_minus1 && i < 8; i++) {
		if (sub_prof[i])
			rbsp_skip(r, 88);
		if (sub_lvl[i])
			rbsp_skip(r, 8);
	}
}

static int hevc_parse_sps(const u8 *nal, size_t nal_len, struct hevc_sps *sps)
{
	struct hevc_rbsp r;
	u32 sub_order_flag, i;
	u32 sps_id, w, h, ctb_log2;

	if (nal_len < 4)
		return -EINVAL;

	memset(sps, 0, sizeof(*sps));
	rbsp_init(&r, nal + 2, nal_len - 2);

	(void)rbsp_u(&r, 4); /* sps_video_parameter_set_id */
	sps->max_sub_layers_minus1 = rbsp_u(&r, 3);
	if (sps->max_sub_layers_minus1 > 6)
		return -EINVAL;
	(void)rbsp_u1(&r); /* sps_temporal_id_nesting_flag */

	hevc_skip_ptl(&r, sps->max_sub_layers_minus1);

	sps_id = rbsp_ue(&r);
	if (sps_id >= HEVC_MAX_SPS)
		return -EINVAL;
	sps->sps_id = sps_id;

	sps->chroma_format_idc = rbsp_ue(&r);
	if (sps->chroma_format_idc == 3)
		sps->separate_colour_plane_flag = rbsp_u1(&r);
	if (sps->chroma_format_idc != 1)
		return -EINVAL; /* 4:2:0 only */

	w = rbsp_ue(&r);
	h = rbsp_ue(&r);
	if (w < 16 || h < 16 || w > MT6789_VDEC_MAX_W || h > MT6789_VDEC_MAX_H)
		return -EINVAL;
	sps->pic_width = w;
	sps->pic_height = h;

	if (rbsp_u1(&r)) { /* conformance_window_flag */
		sps->conf_win_left = rbsp_ue(&r);
		sps->conf_win_right = rbsp_ue(&r);
		sps->conf_win_top = rbsp_ue(&r);
		sps->conf_win_bottom = rbsp_ue(&r);
	}
	sps->disp_w = w - 2U * (sps->conf_win_left + sps->conf_win_right);
	sps->disp_h = h - 2U * (sps->conf_win_top + sps->conf_win_bottom);
	if (sps->disp_w < 16 || sps->disp_w > w)
		sps->disp_w = w;
	if (sps->disp_h < 16 || sps->disp_h > h)
		sps->disp_h = h;

	sps->bit_depth_luma_minus8 = rbsp_ue(&r);
	sps->bit_depth_chroma_minus8 = rbsp_ue(&r);
	if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
		return -EINVAL; /* 8-bit Main profile only (NV12/NV12M) */

	sps->log2_max_poc_lsb_minus4 = rbsp_ue(&r);
	if (sps->log2_max_poc_lsb_minus4 > 12)
		return -EINVAL;

	sub_order_flag = rbsp_u1(&r);
	for (i = sub_order_flag ? 0 : sps->max_sub_layers_minus1;
	     i <= sps->max_sub_layers_minus1; i++) {
		sps->max_dec_pic_buffering_minus1 = rbsp_ue(&r);
		sps->max_num_reorder_pics = rbsp_ue(&r);
		(void)rbsp_ue(&r); /* sps_max_latency_increase_plus1 */
	}

	sps->log2_min_cb_size_minus3 = rbsp_ue(&r);
	sps->log2_diff_max_min_cb_size = rbsp_ue(&r);
	ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		   sps->log2_diff_max_min_cb_size;
	if (ctb_log2 < 4 || ctb_log2 > 6)
		return -EINVAL;

	sps->log2_min_tb_size_minus2 = rbsp_ue(&r);
	sps->log2_diff_max_min_tb_size = rbsp_ue(&r);
	sps->max_tf_depth_inter = rbsp_ue(&r);
	sps->max_tf_depth_intra = rbsp_ue(&r);

	sps->scaling_list_enabled_flag = rbsp_u1(&r);
	hevc_scaling_list_set_default(&sps->sl);
	if (sps->scaling_list_enabled_flag) {
		sps->sps_scaling_list_data_present_flag = rbsp_u1(&r);
		if (sps->sps_scaling_list_data_present_flag)
			hevc_parse_scaling_list(&r, &sps->sl);
	}

	sps->amp_enabled_flag = rbsp_u1(&r);
	sps->sao_enabled_flag = rbsp_u1(&r);
	sps->pcm_enabled_flag = rbsp_u1(&r);
	if (sps->pcm_enabled_flag) {
		sps->pcm_bit_depth_luma_minus1 = rbsp_u(&r, 4);
		sps->pcm_bit_depth_chroma_minus1 = rbsp_u(&r, 4);
		sps->log2_min_pcm_cb_size_minus3 = rbsp_ue(&r);
		sps->log2_diff_max_min_pcm_cb_size = rbsp_ue(&r);
		sps->pcm_loop_filter_disabled_flag = rbsp_u1(&r);
	}

	sps->num_st_rps = rbsp_ue(&r);
	if (sps->num_st_rps > 64)
		return -EINVAL;
	for (i = 0; i < sps->num_st_rps; i++)
		hevc_parse_st_rps_rbsp(&r, &sps->st_rps[i], sps->st_rps, i,
				       sps->num_st_rps);

	sps->long_term_ref_pics_present_flag = rbsp_u1(&r);
	if (sps->long_term_ref_pics_present_flag) {
		u32 poc_bits = sps->log2_max_poc_lsb_minus4 + 4;

		sps->num_lt_ref_pics_sps = rbsp_ue(&r);
		if (sps->num_lt_ref_pics_sps > HEVC_MAX_LT_SPS)
			return -EINVAL;
		for (i = 0; i < sps->num_lt_ref_pics_sps; i++) {
			sps->lt_ref_pic_poc_lsb_sps[i] = rbsp_u(&r, poc_bits);
			sps->used_by_curr_pic_lt_sps_flag[i] = rbsp_u1(&r);
		}
	}

	sps->temporal_mvp_enabled_flag = rbsp_u1(&r);
	sps->strong_intra_smoothing_enabled_flag = rbsp_u1(&r);

	if (r.err)
		return -EINVAL;

	sps->valid = true;
	return 0;
}

static int hevc_parse_pps(const u8 *nal, size_t nal_len, struct hevc_pps *pps)
{
	struct hevc_rbsp r;
	u32 pps_id, sps_id, i;

	if (nal_len < 3)
		return -EINVAL;

	memset(pps, 0, sizeof(*pps));
	rbsp_init(&r, nal + 2, nal_len - 2);

	pps_id = rbsp_ue(&r);
	sps_id = rbsp_ue(&r);
	if (pps_id >= HEVC_MAX_PPS || sps_id >= HEVC_MAX_SPS)
		return -EINVAL;
	pps->pps_id = pps_id;
	pps->sps_id = sps_id;

	pps->dependent_slice_segments_enabled_flag = rbsp_u1(&r);
	pps->output_flag_present_flag = rbsp_u1(&r);
	pps->num_extra_slice_header_bits = rbsp_u(&r, 3);
	pps->sign_data_hiding_enabled_flag = rbsp_u1(&r);
	pps->cabac_init_present_flag = rbsp_u1(&r);
	pps->num_ref_idx_l0_default_active_minus1 = rbsp_ue(&r);
	pps->num_ref_idx_l1_default_active_minus1 = rbsp_ue(&r);
	pps->init_qp_minus26 = rbsp_se(&r);
	pps->constrained_intra_pred_flag = rbsp_u1(&r);
	pps->transform_skip_enabled_flag = rbsp_u1(&r);
	pps->cu_qp_delta_enabled_flag = rbsp_u1(&r);
	if (pps->cu_qp_delta_enabled_flag)
		pps->diff_cu_qp_delta_depth = rbsp_ue(&r);

	pps->cb_qp_offset = rbsp_se(&r);
	pps->cr_qp_offset = rbsp_se(&r);
	pps->slice_chroma_qp_offsets_present_flag = rbsp_u1(&r);
	pps->weighted_pred_flag = rbsp_u1(&r);
	pps->weighted_bipred_flag = rbsp_u1(&r);
	pps->transquant_bypass_enabled_flag = rbsp_u1(&r);
	pps->tiles_enabled_flag = rbsp_u1(&r);
	pps->entropy_coding_sync_enabled_flag = rbsp_u1(&r);

	pps->uniform_spacing_flag = 1;
	pps->loop_filter_across_tiles_enabled_flag = 1;
	if (pps->tiles_enabled_flag) {
		pps->num_tile_columns_minus1 = rbsp_ue(&r);
		pps->num_tile_rows_minus1 = rbsp_ue(&r);
		if (pps->num_tile_columns_minus1 >= HEVC_MAX_TILE_COLS ||
		    pps->num_tile_rows_minus1 >= HEVC_MAX_TILE_ROWS)
			return -EINVAL;
		pps->uniform_spacing_flag = rbsp_u1(&r);
		if (!pps->uniform_spacing_flag) {
			for (i = 0; i < pps->num_tile_columns_minus1; i++)
				pps->col_width_minus1[i] = rbsp_ue(&r);
			for (i = 0; i < pps->num_tile_rows_minus1; i++)
				pps->row_height_minus1[i] = rbsp_ue(&r);
		}
		pps->loop_filter_across_tiles_enabled_flag = rbsp_u1(&r);
	}

	pps->loop_filter_across_slices_enabled_flag = rbsp_u1(&r);
	pps->deblocking_filter_control_present_flag = rbsp_u1(&r);
	if (pps->deblocking_filter_control_present_flag) {
		pps->deblocking_filter_override_enabled_flag = rbsp_u1(&r);
		pps->deblocking_filter_disabled_flag = rbsp_u1(&r);
		if (!pps->deblocking_filter_disabled_flag) {
			pps->beta_offset_div2 = rbsp_se(&r);
			pps->tc_offset_div2 = rbsp_se(&r);
		}
	}

	pps->pps_scaling_list_data_present_flag = rbsp_u1(&r);
	hevc_scaling_list_set_default(&pps->sl);
	if (pps->pps_scaling_list_data_present_flag)
		hevc_parse_scaling_list(&r, &pps->sl);

	pps->lists_modification_present_flag = rbsp_u1(&r);
	pps->log2_parallel_merge_level_minus2 = rbsp_ue(&r);
	pps->slice_segment_header_extension_present_flag = rbsp_u1(&r);

	if (r.err)
		return -EINVAL;

	pps->valid = true;
	return 0;
}

/* ---- MT6789 HEVC Hardware Register Primitives ---- */

static void hevc_hw_reset(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	val = vdec_vld_r(c, VDEC_VLD_INPUT_STATUS);
	if (val & BIT(15))
		readl_poll_timeout_atomic(c + VDEC_VLD_OFF +
					  VDEC_VLD_INPUT_STATUS,
					  val, val & BIT(0), 1, HEVC_POLL_US);

	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x101);
	vdec_misc_w(c, VDEC_MISC_RESET_CTRL, 0);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x101);

	/* Non-UFO 8-bit HEVC PDN / clock gating config (H265_HAL_GetPDNSetting) */
	vdec_misc_w(c, VDEC_MISC_CRC_CFG, 0x0000feffU);
	vdec_misc_w(c, VDEC_MISC_BUS_CFG, 0x77e30180U);
	vdec_misc_w(c, VDEC_MISC_ERR_MASK, 0xfffdfa60U);
	vdec_misc_w(c, VDEC_MISC_SRAM_EN, 2);

	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);
	mt6789_vdec_gcon_write(dev, VDEC_GCON_SRAM_CFG, 1);
	vdec_misc_w(c, VDEC_MISC_LAT_CFG, 1);
	vdec_misc_w(c, VDEC_MISC_CTRL, 0x100);

	/* Enable HEVC VLD engine (H265_HAL_InitVDecHW) */
	vdec_hevcvld_w(c, 0x084, 1);
}

static int hevc_hw_init_barrel_shifter(struct mt6789_vdec_dev *dev,
				       dma_addr_t bs_dma, size_t bs_len,
				       size_t buf_size)
{
	void __iomem *c = dev->core;
	u32 start = (u32)bs_dma;
	u32 end = (u32)(bs_dma + buf_size);
	u32 wptr = (u32)(bs_dma + ALIGN(bs_len + 64, 64));
	u32 val;
	int ret;

	if (wptr > end)
		wptr = end;

	vdec_vld_w(c, 0x0ec, 0x10000000U);
	vdec_vld_w(c, VDEC_VLD_VSTART, start >> 6);
	vdec_vld_w(c, VDEC_VLD_VEND, end >> 6);

	val = vdec_vld_r(c, VDEC_VLD_INPUT_STATUS);
	if (val & BIT(15))
		readl_poll_timeout_atomic(c + VDEC_VLD_OFF +
					  VDEC_VLD_INPUT_STATUS,
					  val, val & BIT(0), 1, HEVC_POLL_US);

	vdec_vld_w(c, VDEC_VLD_RPTR, start);
	vdec_vld_w(c, VDEC_VLD_WPTR, wptr & ~0x3fU);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x100);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);
	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x00100000U);

	ret = readl_poll_timeout_atomic(c + VDEC_VLD_OFF + VDEC_VLD_FETCH_STATUS,
					val, val & BIT(0), 1, HEVC_POLL_US);
	if (ret) {
		dev_err(dev->dev,
			"HEVC VLD fetch timeout (vld_e8=0x%x vld_f4=0x%x)\n",
			val, vdec_vld_r(c, VDEC_VLD_INPUT_STATUS));
		return ret;
	}

	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x00800000U);
	(void)vdec_hevcvld_r(c, 0x000);
	return 0;
}

static inline u32 hevc_hw_u(struct mt6789_vdec_dev *dev, unsigned int n)
{
	void __iomem *c = dev->core;
	u32 v;

	if (!n)
		return 0;
	if (n == 32) {
		v = vdec_hevcvld_r(c, 0x000);
		(void)vdec_hevcvld_r(c, 0x080);
		return v;
	}
	v = vdec_hevcvld_r(c, 0x000) >> (32U - n);
	(void)vdec_hevcvld_r(c, n << 2);
	return v;
}

static inline u32 hevc_hw_u1(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 v = vdec_hevcvld_r(c, 0x000) >> 31;

	(void)vdec_hevcvld_r(c, 0x004);
	return v;
}

static inline u32 hevc_hw_ue(struct mt6789_vdec_dev *dev)
{
	return vdec_hevcvld_r(dev->core, 0x098);
}

static inline s32 hevc_hw_se(struct mt6789_vdec_dev *dev)
{
	return (s32)vdec_hevcvld_r(dev->core, 0x09c);
}

static void hevc_hw_trailing_bits(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 bit_off = (vdec_hevcvld_r(c, 0x084) >> 8) & 7U;

	if (bit_off)
		(void)vdec_hevcvld_r(c, 0x20U - (bit_off << 2));
	else
		(void)vdec_hevcvld_r(c, 0x20U);
}

static u32 hevc_hw_get_start_code(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 w, sc, val;

	w = vdec_hevcvld_r(c, 0x000);
	if ((w & 0xffffff00U) != 0x00000100U) {
		vdec_hevcvld_w(c, 0x084, vdec_hevcvld_r(c, 0x084) | 0x10U);
		vdec_hevcvld_w(c, 0x094, 0x100U);
		readl_poll_timeout_atomic(c + VDEC_HEVC_VLD_OFF + 0x094,
					  val, !(val & 0x100U), 1, HEVC_POLL_US);
		w = vdec_hevcvld_r(c, 0x000);
	}

	if (w == 0x00000001U) {
		(void)vdec_hevcvld_r(c, 0x000);
		(void)vdec_hevcvld_r(c, 0x020); /* shift 8 bits -> 00 00 01 xx */
	}

	/* Shift 8 bits to expose 00 01 <nal_hdr0> <nal_hdr1>, then consume 32 */
	(void)vdec_hevcvld_r(c, 0x000);
	(void)vdec_hevcvld_r(c, 0x020);
	sc = vdec_hevcvld_r(c, 0x000);
	(void)vdec_hevcvld_r(c, 0x080);
	(void)vdec_hevcvld_r(c, 0x000);
	return sc;
}

static void hevc_hw_rpl_modification(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	vdec_hevcvld_w(c, 0x094, 0x10U);
	readl_poll_timeout_atomic(c + VDEC_HEVC_VLD_OFF + 0x094,
				  val, !(val & 0x10U), 1, HEVC_POLL_US);
}

static void hevc_hw_pred_weight_table(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	vdec_hevcvld_w(c, 0x094, 0x01U);
	readl_poll_timeout_atomic(c + VDEC_HEVC_VLD_OFF + 0x094,
				  val, !(val & 0x01U), 1, HEVC_POLL_US);
}

static void hevc_parse_st_rps_hw(struct mt6789_vdec_dev *dev,
				 struct hevc_st_rps *rps,
				 const struct hevc_st_rps *sps_rps,
				 u32 num_sps_rps)
{
	u32 inter_pred = 0;
	unsigned int i, j;

	memset(rps, 0, sizeof(*rps));
	if (num_sps_rps != 0)
		inter_pred = hevc_hw_u1(dev);

	if (inter_pred) {
		u32 delta_idx_m1 = hevc_hw_ue(dev);
		u32 delta_rps_sign = hevc_hw_u1(dev);
		u32 abs_delta_rps_m1 = hevc_hw_ue(dev);
		s32 delta_rps = (1 - 2 * (s32)delta_rps_sign) *
				(s32)(abs_delta_rps_m1 + 1);
		u32 ref_idx = (num_sps_rps > delta_idx_m1) ?
			      (num_sps_rps - delta_idx_m1 - 1) : 0;
		const struct hevc_st_rps *ref = &sps_rps[ref_idx];
		u8 used_by_curr[HEVC_MAX_REFS + 1];
		u8 use_delta[HEVC_MAX_REFS + 1];
		u32 ref_num = min_t(u32, ref->num_delta_pocs, HEVC_MAX_REFS);

		rps->ref_rps_num_delta_pocs = ref_num;
		for (j = 0; j <= ref_num; j++) {
			used_by_curr[j] = hevc_hw_u1(dev);
			use_delta[j] = used_by_curr[j] ? 1 : hevc_hw_u1(dev);
		}

		i = 0;
		for (j = ref->num_positive_pics; j > 0; j--) {
			u32 idx = ref->num_negative_pics + j - 1;
			s32 d_poc = ref->delta_poc_s1[j - 1] + delta_rps;

			if (d_poc < 0 && use_delta[idx] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s0[i] = d_poc;
				rps->used_s0[i] = used_by_curr[idx];
				i++;
			}
		}
		if (delta_rps < 0 && use_delta[ref_num] && i < HEVC_MAX_REFS) {
			rps->delta_poc_s0[i] = delta_rps;
			rps->used_s0[i] = used_by_curr[ref_num];
			i++;
		}
		for (j = 0; j < ref->num_negative_pics; j++) {
			s32 d_poc = ref->delta_poc_s0[j] + delta_rps;

			if (d_poc < 0 && use_delta[j] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s0[i] = d_poc;
				rps->used_s0[i] = used_by_curr[j];
				i++;
			}
		}
		rps->num_negative_pics = i;

		i = 0;
		for (j = ref->num_negative_pics; j > 0; j--) {
			s32 d_poc = ref->delta_poc_s0[j - 1] + delta_rps;

			if (d_poc > 0 && use_delta[j - 1] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s1[i] = d_poc;
				rps->used_s1[i] = used_by_curr[j - 1];
				i++;
			}
		}
		if (delta_rps > 0 && use_delta[ref_num] && i < HEVC_MAX_REFS) {
			rps->delta_poc_s1[i] = delta_rps;
			rps->used_s1[i] = used_by_curr[ref_num];
			i++;
		}
		for (j = 0; j < ref->num_positive_pics; j++) {
			u32 idx = ref->num_negative_pics + j;
			s32 d_poc = ref->delta_poc_s1[j] + delta_rps;

			if (d_poc > 0 && use_delta[idx] && i < HEVC_MAX_REFS) {
				rps->delta_poc_s1[i] = d_poc;
				rps->used_s1[i] = used_by_curr[idx];
				i++;
			}
		}
		rps->num_positive_pics = i;
	} else {
		u32 num_neg = min_t(u32, hevc_hw_ue(dev), HEVC_MAX_REFS);
		u32 num_pos = min_t(u32, hevc_hw_ue(dev), HEVC_MAX_REFS);
		s32 prev = 0;

		rps->num_negative_pics = num_neg;
		rps->num_positive_pics = num_pos;
		for (i = 0; i < num_neg; i++) {
			u32 d = hevc_hw_ue(dev) + 1;

			prev -= (s32)d;
			rps->delta_poc_s0[i] = prev;
			rps->used_s0[i] = hevc_hw_u1(dev);
		}
		prev = 0;
		for (i = 0; i < num_pos; i++) {
			u32 d = hevc_hw_ue(dev) + 1;

			prev += (s32)d;
			rps->delta_poc_s1[i] = prev;
			rps->used_s1[i] = hevc_hw_u1(dev);
		}
	}
	rps->num_delta_pocs = rps->num_negative_pics + rps->num_positive_pics;
}

/* ---- MT6789 HEVC Hardware Register Programming ---- */

static void hevc_hw_set_sps(struct mt6789_vdec_dev *dev,
			    const struct hevc_sps *sps,
			    const struct hevc_pps *pps)
{
	void __iomem *c = dev->core;
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 ctb_size = 1U << ctb_log2;
	u32 ctb_w = DIV_ROUND_UP(sps->pic_width, ctb_size);
	u32 ctb_h = DIV_ROUND_UP(sps->pic_height, ctb_size);
	u32 log2_min_cb = sps->log2_min_cb_size_minus3 + 3;
	u32 log2_min_tb = sps->log2_min_tb_size_minus2 + 2;
	u32 log2_max_tb = log2_min_tb + sps->log2_diff_max_min_tb_size;
	u32 log2_min_pcm = sps->log2_min_pcm_cb_size_minus3 + 3;
	u32 st_bits, lt_bits, reg;

	/* VLD_TOP picture/CTB dimensions and bit depth */
	vdec_vldtop_w(c, 0x068,
		      ((ctb_w - 1) & 0xfffU) | (((ctb_h - 1) & 0xfffU) << 16));
	vdec_vldtop_w(c, 0x070,
		      (sps->pic_width & 0xffffU) |
		      ((sps->pic_height & 0xffffU) << 16));
	vdec_vldtop_w(c, 0x094,
		      (ctb_w & 0xfffU) | ((ctb_h & 0xfffU) << 16));
	vdec_vldtop_w(c, 0x100,
		      (sps->bit_depth_luma_minus8 & 0xfU) |
		      ((sps->bit_depth_chroma_minus8 & 0xfU) << 4));

	/* HEVC_VLD + 0xa0 */
	reg = (sps->chroma_format_idc & 3U) |
	      ((sps->pcm_enabled_flag & 1U) << 2) |
	      ((pps->lists_modification_present_flag & 1U) << 3) |
	      ((sps->amp_enabled_flag & 1U) << 4) |
	      ((sps->sao_enabled_flag & 1U) << 5) |
	      ((sps->pcm_loop_filter_disabled_flag & 1U) << 6) |
	      ((sps->temporal_mvp_enabled_flag & 1U) << 7) |
	      ((sps->pcm_bit_depth_luma_minus1 & 0xfU) << 8) |
	      ((sps->pcm_bit_depth_chroma_minus1 & 0xfU) << 12) |
	      ((sps->num_lt_ref_pics_sps & 0x3fU) << 16) |
	      ((sps->long_term_ref_pics_present_flag & 1U) << 22) |
	      ((sps->num_st_rps & 0x7fU) << 24);
	vdec_hevcvld_w(c, 0x0a0, reg);

	/* HEVC_VLD + 0xa4: POC LSB bits + RPS index bit widths (min 1) */
	st_bits = max_t(u32, 1, hevc_ceil_log2(sps->num_st_rps & 0x7fU));
	lt_bits = max_t(u32, 1, hevc_ceil_log2(sps->num_lt_ref_pics_sps & 0x3fU));
	reg = ((sps->log2_max_poc_lsb_minus4 + 4U) & 0x1fU) |
	      ((st_bits & 7U) << 8) |
	      ((lt_bits & 7U) << 12) |
	      ((sps->strong_intra_smoothing_enabled_flag & 1U) << 16);
	vdec_hevcvld_w(c, 0x0a4, reg);

	/* HEVC_VLD + 0xa8: CB/TB/PCM log2 sizes & transform hierarchy depth */
	reg = (log2_min_cb & 7U) |
	      ((ctb_log2 & 7U) << 4) |
	      ((log2_min_tb & 7U) << 8) |
	      ((log2_max_tb & 7U) << 12) |
	      ((log2_min_pcm & 7U) << 16) |
	      ((sps->log2_diff_max_min_pcm_cb_size & 7U) << 20) |
	      ((sps->max_tf_depth_inter & 7U) << 24) |
	      ((sps->max_tf_depth_intra & 7U) << 28);
	vdec_hevcvld_w(c, 0x0a8, reg);
}

static void hevc_hw_set_pps(struct mt6789_vdec_dev *dev,
			    const struct hevc_sps *sps,
			    const struct hevc_pps *pps)
{
	void __iomem *c = dev->core;
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 min_qp_delta_log2 = ctb_log2 - pps->diff_cu_qp_delta_depth;
	u32 reg;

	/* HEVC_VLD + 0xac */
	reg = (pps->sign_data_hiding_enabled_flag & 1U) |
	      ((pps->cabac_init_present_flag & 1U) << 1) |
	      ((pps->constrained_intra_pred_flag & 1U) << 2) |
	      ((pps->transform_skip_enabled_flag & 1U) << 3) |
	      ((pps->weighted_pred_flag & 1U) << 4) |
	      ((pps->weighted_bipred_flag & 1U) << 5) |
	      ((pps->output_flag_present_flag & 1U) << 6) |
	      ((pps->transquant_bypass_enabled_flag & 1U) << 7) |
	      ((pps->dependent_slice_segments_enabled_flag & 1U) << 8) |
	      ((pps->entropy_coding_sync_enabled_flag & 1U) << 9) |
	      ((pps->slice_segment_header_extension_present_flag & 1U) << 11) |
	      ((pps->num_ref_idx_l0_default_active_minus1 & 0xfU) << 16) |
	      ((pps->num_ref_idx_l1_default_active_minus1 & 0xfU) << 20) |
	      (((pps->log2_parallel_merge_level_minus2 + 2U) & 7U) << 24) |
	      ((pps->num_extra_slice_header_bits & 7U) << 28);
	vdec_hevcvld_w(c, 0x0ac, reg);

	/* HEVC_VLD + 0xb0 */
	reg = (pps->cu_qp_delta_enabled_flag & 1U) |
	      ((pps->slice_chroma_qp_offsets_present_flag & 1U) << 1) |
	      ((min_qp_delta_log2 & 7U) << 4) |
	      (((u32)(pps->init_qp_minus26 + 26) & 0x7fU) << 8) |
	      (((u32)pps->cb_qp_offset & 0x1fU) << 16) |
	      (((u32)pps->cr_qp_offset & 0x1fU) << 24);
	vdec_hevcvld_w(c, 0x0b0, reg);

	/* HEVC_VLD + 0xb4 */
	reg = (pps->tiles_enabled_flag & 1U) |
	      ((pps->num_tile_columns_minus1 & 0x1fU) << 8) |
	      ((pps->num_tile_rows_minus1 & 0x1fU) << 16) |
	      ((pps->loop_filter_across_tiles_enabled_flag & 1U) << 24);
	vdec_hevcvld_w(c, 0x0b4, reg);

	/* HEVC_VLD + 0xb8 */
	reg = (pps->loop_filter_across_slices_enabled_flag & 1U) |
	      ((pps->deblocking_filter_control_present_flag & 1U) << 1) |
	      ((pps->deblocking_filter_override_enabled_flag & 1U) << 2) |
	      ((pps->deblocking_filter_disabled_flag & 1U) << 3) |
	      (((u32)pps->beta_offset_div2 & 0x1fU) << 4) |
	      (((u32)pps->tc_offset_div2 & 0x1fU) << 9);
	vdec_hevcvld_w(c, 0x0b8, reg);
}

static void hevc_hw_set_shdr(struct mt6789_vdec_dev *dev,
			     const struct hevc_sps *sps,
			     const struct hevc_pps *pps,
			     const struct hevc_slice_hdr *sh)
{
	void __iomem *c = dev->core;
	u32 l0_m1 = (sh->num_ref_idx_l0_active - 1U) & 0xfU;
	u32 l1_m1 = (sh->num_ref_idx_l1_active - 1U) & 0xfU;
	u32 max_merge = (5U - sh->five_minus_max_num_merge_cand) & 7U;
	u32 n_curr = sh->num_poc_total_curr;
	u32 n_curr_bits = hevc_ceil_log2(n_curr);
	u32 reg;

	/* HEVC_VLD + 0xbc */
	vdec_hevcvld_w(c, 0x0bc, sh->vld_reg_bc);

	/* HEVC_VLD + 0xc0 */
	reg = (((sh->slice_sao_luma_flag & sps->sao_enabled_flag) & 1U) << 5) |
	      (((sh->slice_sao_chroma_flag & sps->sao_enabled_flag) & 1U) << 6) |
	      ((sh->cabac_init_flag & 1U) << 7) |
	      (((u32)sh->slice_qp & 0x7fU) << 8) |
	      (((u32)(pps->cb_qp_offset + sh->slice_cb_qp_offset) & 0x1fU) << 16) |
	      (((u32)(pps->cr_qp_offset + sh->slice_cr_qp_offset) & 0x1fU) << 24);
	vdec_hevcvld_w(c, 0x0c0, reg);

	/* HEVC_VLD + 0xc4 */
	reg = l0_m1 |
	      (l1_m1 << 4) |
	      ((sh->collocated_ref_idx & 0xfU) << 8) |
	      (max_merge << 12) |
	      (((u32)sh->beta_offset_div2 & 0x1fU) << 16) |
	      (((u32)sh->tc_offset_div2 & 0x1fU) << 21) |
	      ((sh->slice_temporal_mvp_enabled_flag & 1U) << 26) |
	      ((sh->collocated_from_l0_flag & 1U) << 27) |
	      ((sh->mvd_l1_zero_flag & 1U) << 28) |
	      ((sh->loop_filter_across_slices_enabled_flag & 1U) << 29) |
	      ((sh->deblocking_filter_disabled_flag & 1U) << 30);
	vdec_hevcvld_w(c, 0x0c4, reg);

	/* HEVC_VLD + 0xc8 */
	reg = (sh->st_rps.ref_rps_num_delta_pocs & 0x1fU) |
	      ((sh->st_rps.num_delta_pocs & 0x3fU) << 8);
	vdec_hevcvld_w(c, 0x0c8, reg);

	/* HEVC_VLD + 0xcc */
	vdec_hevcvld_w(c, 0x0cc, (n_curr & 0xfU) | ((n_curr_bits & 7U) << 4));

	/* HEVC_VLD + 0xf4 */
	vdec_hevcvld_w(c, 0x0f4, 0xffff0015U | ((u32)sh->nal_unit_type << 8));
}

static void hevc_hw_set_tiles(struct mt6789_vdec_dev *dev,
			      const struct hevc_sps *sps,
			      const struct hevc_pps *pps)
{
	void __iomem *c = dev->core;
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 ctb_size = 1U << ctb_log2;
	u32 ctb_w = DIV_ROUND_UP(sps->pic_width, ctb_size);
	u32 ctb_h = DIV_ROUND_UP(sps->pic_height, ctb_size);
	u32 num_cols = pps->tiles_enabled_flag ?
		       (pps->num_tile_columns_minus1 + 1U) : 1U;
	u32 num_rows = pps->tiles_enabled_flag ?
		       (pps->num_tile_rows_minus1 + 1U) : 1U;
	u32 col_mask[17] = { 0 };
	u32 row_mask[17] = { 0 };
	u32 acc, i;

	acc = 0;
	for (i = 0; i < num_cols; i++) {
		u32 w;

		if (!pps->tiles_enabled_flag || pps->uniform_spacing_flag)
			w = ((i + 1) * ctb_w) / num_cols - (i * ctb_w) / num_cols;
		else if (i + 1 < num_cols)
			w = pps->col_width_minus1[i] + 1U;
		else
			w = (ctb_w > acc) ? (ctb_w - acc) : 1U;

		acc += w;
		if (acc > 0) {
			u32 edge = acc - 1;

			if (edge < 512)
				col_mask[edge >> 5] |= BIT(edge & 31);
			else
				col_mask[16] |= BIT(edge & 31);
		}
	}

	acc = 0;
	for (i = 0; i < num_rows; i++) {
		u32 h;

		if (!pps->tiles_enabled_flag || pps->uniform_spacing_flag)
			h = ((i + 1) * ctb_h) / num_rows - (i * ctb_h) / num_rows;
		else if (i + 1 < num_rows)
			h = pps->row_height_minus1[i] + 1U;
		else
			h = (ctb_h > acc) ? (ctb_h - acc) : 1U;

		acc += h;
		if (acc > 0) {
			u32 edge = acc - 1;

			if (edge < 512)
				row_mask[edge >> 5] |= BIT(edge & 31);
			else
				row_mask[16] |= BIT(edge & 31);
		}
	}

	for (i = 0; i < 16; i++)
		vdec_hevcvld_w(c, 0x140 + i * 4, col_mask[i]);
	vdec_hevcvld_w(c, 0x1c0, col_mask[16]);

	for (i = 0; i < 16; i++)
		vdec_hevcvld_w(c, 0x180 + i * 4, row_mask[i]);
	vdec_hevcvld_w(c, 0x1d0, row_mask[16]);
}

static void hevc_hw_assign_quant_param(struct mt6789_vdec_dev *dev,
				       const struct hevc_sps *sps,
				       const struct hevc_pps *pps)
{
	void __iomem *c = dev->core;
	const struct hevc_scaling_list *sl;
	u32 addr = 0;
	unsigned int m, col;

	vdec_pp_w(c, 0x630, sps->scaling_list_enabled_flag ? 1U : 0U);
	if (!sps->scaling_list_enabled_flag)
		return;

	sl = pps->pps_scaling_list_data_present_flag ? &pps->sl : &sps->sl;

	/* DC coefficients for 16x16 (6 matrices) and 32x32 (2 matrices) */
	vdec_pp_w(c, 0x634,
		  (u32)sl->dc16x16[0] |
		  ((u32)sl->dc16x16[1] << 8) |
		  ((u32)sl->dc16x16[2] << 16) |
		  ((u32)sl->dc16x16[3] << 24));
	vdec_pp_w(c, 0x638,
		  (u32)sl->dc16x16[4] |
		  ((u32)sl->dc16x16[5] << 8) |
		  ((u32)sl->dc32x32[0] << 16) |
		  ((u32)sl->dc32x32[1] << 24));

	vdec_pp_w(c, 0x504, vdec_pp_r(c, 0x504) | 1U);

	/* 6 x 4x4 matrices (column-major, 4 words each = 24 words) */
	for (m = 0; m < 6; m++) {
		const u8 *p = sl->sl4x4[m];

		for (col = 0; col < 4; col++) {
			u32 w = (u32)p[col] |
				((u32)p[col + 4] << 8) |
				((u32)p[col + 8] << 16) |
				((u32)p[col + 12] << 24);

			vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, addr++);
			vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA, w);
		}
	}

	/* 6 x 8x8, 6 x 16x16, 2 x 32x32 (column-major, 16 words each) */
	for (m = 0; m < 14; m++) {
		const u8 *p;

		if (m < 6)
			p = sl->sl8x8[m];
		else if (m < 12)
			p = sl->sl16x16[m - 6];
		else
			p = sl->sl32x32[m - 12];

		for (col = 0; col < 8; col++) {
			u32 w0 = (u32)p[col] |
				 ((u32)p[col + 8] << 8) |
				 ((u32)p[col + 16] << 16) |
				 ((u32)p[col + 24] << 24);
			u32 w1 = (u32)p[col + 32] |
				 ((u32)p[col + 40] << 8) |
				 ((u32)p[col + 48] << 16) |
				 ((u32)p[col + 56] << 24);

			vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, addr++);
			vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA, w0);
			vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, addr++);
			vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA, w1);
		}
	}

	vdec_pp_w(c, 0x504, 0);
}

static void hevc_hw_set_pic_info(struct mt6789_vdec_ctx *ctx,
				 const struct hevc_sps *sps, int cur_dpb)
{
	void __iomem *c = ctx->dev->core;
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 ctb_size = 1U << ctb_log2;
	u32 aw = ALIGN(sps->pic_width, max_t(u32, ctb_size, 16));
	u32 ah = ALIGN(sps->pic_height, max_t(u32, ctb_size, 32));
	u32 cur_y = (u32)ctx->dpb[cur_dpb].yuv.dma;
	u32 cur_c = cur_y + ctx->dpb[cur_dpb].c_offset;

	vdec_mc_w(c, 0xaf8, vdec_mc_r(c, 0xaf8) | 0x100U);
	vdec_mc_w(c, VDEC_MC_PIC_WIDTH, sps->pic_width);
	vdec_mc_w(c, VDEC_MC_PIC_HEIGHT, sps->pic_height);
	vdec_mc_w(c, VDEC_MC_VP8_MB_WIDTH, ctx->dpb[cur_dpb].aligned_w >> 4);

	vdec_mc_w(c, VDEC_MC_PP_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_Y_ADDR, cur_y >> 9);
	vdec_mc_w(c, VDEC_MC_PP_C_ADDR, cur_c >> 8);
	vdec_mc_w(c, VDEC_MC_PP_MB_WIDTH, aw >> 4);
	vdec_mc_w(c, VDEC_MC_PP_FILTER_MODE, sps->chroma_format_idc ? 3U : 2U);
	vdec_mc_w(c, VDEC_MC_PP_OUT_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_X_END, (aw >> 4) - 1U);
	vdec_mc_w(c, VDEC_MC_PP_Y_END, (ah >> 4) - 1U);
}

static void hevc_hw_set_ref_pic_list(struct mt6789_vdec_ctx *ctx,
				     struct mt6789_hevc_ctx *h,
				     const struct hevc_rpl_info *rpl,
				     int cur_dpb, size_t au_size,
				     bool first_slice)
{
	void __iomem *c = ctx->dev->core;
	u32 cur_y = (u32)ctx->dpb[cur_dpb].yuv.dma;
	u32 cur_c = cur_y + ctx->dpb[cur_dpb].c_offset;
	u32 cur_mv = (u32)(hevc_mv_dma(h, cur_dpb) >> 4);
	u32 n_curr = rpl->num_poc_total_curr;
	unsigned int i;

	/* Disable UFO & Jump mode (8-bit non-UFO MM21) */
	vdec_mc_w(c, 0xa60, 0);
	vdec_pp_w(c, 0xb80, vdec_pp_r(c, 0xb80) & ~0x4U);
	vdec_ufo_w(c, 0x00c, vdec_ufo_r(c, 0x00c) & ~0x1U);

	if (first_slice) {
		u32 best_idx = 0;
		u32 best_abs = U32_MAX;

		for (i = 0; i < 16; i++) {
			vdec_mc_w(c, 0x4dc + i * 4, cur_y);
			vdec_mc_w(c, 0x45c + i * 4, cur_y);
			vdec_mc_w(c, 0xbe0 + i * 4, cur_c);
			vdec_mc_w(c, 0xc60 + i * 4, cur_c);
			vdec_mv_w(c, 0x000 + i * 4, cur_mv);
			vdec_mv_w(c, 0x040 + i * 4, cur_mv);
		}

		vdec_hevcvld_w(c, 0x0e0, 0xfffef7fbU);
		vdec_hevcvld_w(c, 0x0d0, (u32)au_size + 5U);
		vdec_hevcvld_w(c, 0x2ac,
			       vdec_hevcvld_r(c, 0x2ac) | BIT(31));
		vdec_hevcvld_w(c, 0x0d4, 0x04011d01U);
		vdec_pp_w(c, 0x040, 0x0000f011U);

		for (i = 0; i < n_curr; i++) {
			u32 d = (u32)abs((int)rpl->l0_delta_poc[i]);

			if (d < best_abs) {
				best_abs = d;
				best_idx = i;
			}
		}
		vdec_mv_w(c, 0x210, best_idx << 4);
	}

	vdec_mv_w(c, 0x320, rpl->no_backward_pred_flag);

	if (n_curr > 0) {
		u32 lt_mask = 0;

		for (i = 0; i < 16; i++) {
			u32 k = i % n_curr;

			if (rpl->l0_is_lt[k])
				lt_mask |= BIT(i);
			if (rpl->l1_is_lt[k])
				lt_mask |= BIT(i + 16);
		}
		vdec_mv_w(c, 0x324, lt_mask);
	}

	/* Evicted ref buffer IDs (packed 4 bytes/word, 1-based DPB index) */
	if (rpl->num_cleared > 0) {
		u32 word = 0;

		for (i = 0; i < rpl->num_cleared; i++) {
			u32 shift = (i & 3U) * 8U;

			if ((i & 3U) == 0)
				word = 0;
			word |= (((u32)rpl->cleared_dpb[i] + 1U) & 0x1fU) << shift;
			if ((i & 3U) == 3 || i + 1 == rpl->num_cleared)
				vdec_mv_w(c, 0x328 + (i & ~3U), word);
		}
	}

	/* MV POC deltas and 1-based DPB IDs for L0 (0x338..0x374) & L1 (0x378..0x3b4) */
	if (n_curr > 0) {
		for (i = 0; i < 16; i++) {
			u32 k = i % n_curr;
			u32 l0_id = ((u32)rpl->l0_dpb[k] + 1U) & 0x1fU;
			u32 l1_id = ((u32)rpl->l1_dpb[k] + 1U) & 0x1fU;

			vdec_mv_w(c, 0x338 + i * 4,
				  ((u32)(u8)rpl->l0_delta_poc[k]) | (l0_id << 8));
			vdec_mv_w(c, 0x378 + i * 4,
				  ((u32)(u8)rpl->l1_delta_poc[k]) | (l1_id << 8));
		}
	}

	/* Current picture MV write pointer */
	vdec_mv_w(c, 0x20c, cur_mv);
	vdec_mc_w(c, 0xb5c, vdec_mc_r(c, 0xb5c) | 1U);

	/* Reference Y / C / MV pointers for all 16 L0 and L1 HW slots */
	if (n_curr > 0) {
		for (i = 0; i < 16; i++) {
			u32 k = i % n_curr;
			int idx0 = rpl->l0_dpb[k];
			int idx1 = rpl->l1_dpb[k];
			u32 y0 = (u32)ctx->dpb[idx0].yuv.dma;
			u32 c0 = y0 + ctx->dpb[idx0].c_offset;
			u32 y1 = (u32)ctx->dpb[idx1].yuv.dma;
			u32 c1 = y1 + ctx->dpb[idx1].c_offset;

			vdec_mv_w(c, 0x000 + i * 4,
				  (u32)(hevc_mv_dma(h, idx0) >> 4));
			vdec_mc_w(c, 0x45c + i * 4, y0);
			vdec_mc_w(c, 0xbe0 + i * 4, c0);

			vdec_mv_w(c, 0x040 + i * 4,
				  (u32)(hevc_mv_dma(h, idx1) >> 4));
			vdec_mc_w(c, 0x4dc + i * 4, y1);
			vdec_mc_w(c, 0xc60 + i * 4, c1);
		}
	}
}

static void hevc_hw_esl_setting(struct mt6789_vdec_dev *dev,
				const struct hevc_sps *sps,
				const struct hevc_pps *pps)
{
	void __iomem *c = dev->core;
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 ctb_size = 1U << ctb_log2;
	u32 reg_1f0;

	if (!pps->tiles_enabled_flag)
		vdec_pp_w(c, 0xb80, vdec_pp_r(c, 0xb80) | 0x1000U);

	vdec_misc_w(c, VDEC_MISC_DCM_CFG,
		    vdec_misc_r(c, VDEC_MISC_DCM_CFG) | 0x10U);

	if (ctb_size == 16)
		reg_1f0 = 0x001e0fffU;
	else if (ctb_size == 32)
		reg_1f0 = 0x00790fffU;
	else
		reg_1f0 = 0x01e40fffU;

	vdec_misc_w(c, 0x1f0, reg_1f0);
}

/* ---- DPB Management, POC & RefPicSet ---- */

static void hevc_sync_dpb_ref_masks(struct mt6789_vdec_ctx *ctx,
				    struct mt6789_hevc_ctx *h)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		struct hevc_dpb_entry *e = &h->dpb[i];

		if (e->active &&
		    (e->is_short_term || e->is_long_term || e->output_needed))
			ctx->dpb[i].ref_mask = 1;
		else
			ctx->dpb[i].ref_mask = 0;
	}
}

static void hevc_bump_lowest_poc(struct mt6789_vdec_ctx *ctx,
				 struct mt6789_hevc_ctx *h)
{
	int best = -1;
	s32 best_poc = S32_MAX;
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		if (h->dpb[i].active && h->dpb[i].output_needed &&
		    (best < 0 || h->dpb[i].poc < best_poc)) {
			best = (int)i;
			best_poc = h->dpb[i].poc;
		}
	}
	if (best < 0)
		return;

	h->dpb[best].output_needed = false;
	if (!h->dpb[best].is_short_term && !h->dpb[best].is_long_term)
		h->dpb[best].active = false;

	mt6789_vdec_queue_display(ctx, best, h->dpb[best].timestamp, false);
	hevc_sync_dpb_ref_masks(ctx, h);
}

static void hevc_flush_all_dpb(struct mt6789_vdec_ctx *ctx,
			       struct mt6789_hevc_ctx *h,
			       bool output_frames, bool clear_refs)
{
	unsigned int i;

	if (output_frames) {
		while (true) {
			int best = -1;
			s32 best_poc = S32_MAX;

			for (i = 0; i < ctx->dpb_count; i++) {
				if (h->dpb[i].active &&
				    h->dpb[i].output_needed &&
				    (best < 0 || h->dpb[i].poc < best_poc)) {
					best = (int)i;
					best_poc = h->dpb[i].poc;
				}
			}
			if (best < 0)
				break;
			h->dpb[best].output_needed = false;
			if (clear_refs) {
				h->dpb[best].is_short_term = false;
				h->dpb[best].is_long_term = false;
				h->dpb[best].active = false;
			} else if (!h->dpb[best].is_short_term &&
				   !h->dpb[best].is_long_term) {
				h->dpb[best].active = false;
			}
			mt6789_vdec_queue_display(ctx, best,
						  h->dpb[best].timestamp,
						  false);
		}
	}

	if (clear_refs) {
		for (i = 0; i < ctx->dpb_count; i++) {
			h->dpb[i].is_short_term = false;
			h->dpb[i].is_long_term = false;
			h->dpb[i].output_needed = false;
			h->dpb[i].active = false;
		}
	}
	hevc_sync_dpb_ref_masks(ctx, h);
}

static int hevc_ensure_buffers(struct mt6789_vdec_ctx *ctx,
			       struct mt6789_hevc_ctx *h,
			       const struct hevc_sps *sps)
{
	u32 ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		       sps->log2_diff_max_min_cb_size;
	u32 ctb_size = 1U << ctb_log2;
	u32 alloc_w = ALIGN(sps->pic_width, max_t(u32, ctb_size, 16));
	u32 alloc_h = ALIGN(sps->pic_height, max_t(u32, ctb_size, 32));
	u32 need_dpb = clamp_t(u32, sps->max_dec_pic_buffering_minus1 + 4U,
			       6, MT6789_VDEC_MAX_DPB);
	u32 mv_stride = ALIGN((((alloc_w << 2) & ~0x3fU) * (alloc_h >> 4)) + 512U,
			      4096U);
	size_t mv_total = (size_t)mv_stride * need_dpb;
	unsigned int i;
	int ret;

	if (ctx->dpb_count >= need_dpb &&
	    h->dpb_alloc_w == alloc_w && h->dpb_alloc_h == alloc_h &&
	    h->mv_pool.va && h->mv_pool.size >= mv_total) {
		for (i = 0; i < ctx->dpb_count; i++) {
			ctx->dpb[i].width = sps->disp_w;
			ctx->dpb[i].height = sps->disp_h;
		}
		return 0;
	}

	hevc_flush_all_dpb(ctx, h, true, true);

	ret = mt6789_vdec_ensure_dpb(ctx, need_dpb, alloc_w, alloc_h);
	if (ret)
		return ret;

	/* Set visible display dimensions for MM21 detiler */
	for (i = 0; i < ctx->dpb_count; i++) {
		ctx->dpb[i].width = sps->disp_w;
		ctx->dpb[i].height = sps->disp_h;
	}

	mt6789_vdec_free_dma(ctx->dev, &h->mv_pool);
	ret = mt6789_vdec_alloc_dma(ctx->dev, &h->mv_pool, mv_total, false);
	if (ret)
		return ret;

	h->mv_stride = mv_stride;
	h->dpb_alloc_w = alloc_w;
	h->dpb_alloc_h = alloc_h;
	return 0;
}

static s32 hevc_calc_poc(struct mt6789_hevc_ctx *h, const struct hevc_sps *sps,
			 const struct hevc_slice_hdr *sh)
{
	u32 max_poc_lsb = 1U << (sps->log2_max_poc_lsb_minus4 + 4U);
	s32 poc_msb;
	s32 poc;

	if (hevc_is_idr(sh->nal_unit_type)) {
		poc_msb = 0;
		poc = 0;
	} else if (hevc_is_bla(sh->nal_unit_type) ||
		   (sh->nal_unit_type == HEVC_NAL_CRA_NUT &&
		    !h->first_pic_decoded)) {
		poc_msb = 0;
		poc = (s32)sh->poc_lsb;
	} else {
		if ((s32)sh->poc_lsb < (s32)h->prev_poc_lsb &&
		    (h->prev_poc_lsb - sh->poc_lsb) >= (max_poc_lsb >> 1))
			poc_msb = h->prev_poc_msb + (s32)max_poc_lsb;
		else if ((s32)sh->poc_lsb > (s32)h->prev_poc_lsb &&
			 (sh->poc_lsb - h->prev_poc_lsb) > (max_poc_lsb >> 1))
			poc_msb = h->prev_poc_msb - (s32)max_poc_lsb;
		else
			poc_msb = h->prev_poc_msb;
		poc = poc_msb + (s32)sh->poc_lsb;
	}

	if (sh->temporal_id == 0 &&
	    !hevc_is_rasl(sh->nal_unit_type) &&
	    !hevc_is_radl(sh->nal_unit_type) &&
	    !hevc_is_slnr(sh->nal_unit_type)) {
		h->prev_poc_msb = poc_msb;
		h->prev_poc_lsb = sh->poc_lsb;
	}

	return poc;
}

static int hevc_find_dpb_by_poc(struct mt6789_vdec_ctx *ctx,
				struct mt6789_hevc_ctx *h,
				s32 poc, int cur_dpb, u32 lsb_mask,
				bool check_msb)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		if ((int)i == cur_dpb || !h->dpb[i].active)
			continue;
		if (!h->dpb[i].is_short_term && !h->dpb[i].is_long_term)
			continue;
		if (check_msb) {
			if (h->dpb[i].poc == poc)
				return (int)i;
		} else {
			if (((u32)h->dpb[i].poc & lsb_mask) ==
			    ((u32)poc & lsb_mask))
				return (int)i;
		}
	}
	return -1;
}

static void hevc_apply_rps_and_build_rpl(struct mt6789_vdec_ctx *ctx,
					 struct mt6789_hevc_ctx *h,
					 const struct hevc_sps *sps,
					 const struct hevc_slice_hdr *sh,
					 int cur_dpb, s32 cur_poc,
					 struct hevc_rpl_info *rpl)
{
	u32 lsb_mask = (1U << (sps->log2_max_poc_lsb_minus4 + 4U)) - 1U;
	bool was_ref[MT6789_VDEC_MAX_DPB] = { false };
	bool keep_st[MT6789_VDEC_MAX_DPB] = { false };
	bool keep_lt[MT6789_VDEC_MAX_DPB] = { false };
	int st_bef[HEVC_MAX_REFS], st_aft[HEVC_MAX_REFS], lt_cur[HEVC_MAX_REFS];
	u32 n_bef = 0, n_aft = 0, n_lt = 0;
	unsigned int i, k;

	memset(rpl, 0, sizeof(*rpl));

	for (i = 0; i < ctx->dpb_count; i++)
		was_ref[i] = h->dpb[i].active &&
			     (h->dpb[i].is_short_term || h->dpb[i].is_long_term);

	/* Match short-term negative (Before) */
	for (i = 0; i < sh->st_rps.num_negative_pics; i++) {
		s32 target = cur_poc + sh->st_rps.delta_poc_s0[i];
		int idx = hevc_find_dpb_by_poc(ctx, h, target, cur_dpb,
					       lsb_mask, true);
		if (idx >= 0) {
			keep_st[idx] = true;
			if (sh->st_rps.used_s0[i] && n_bef < HEVC_MAX_REFS)
				st_bef[n_bef++] = idx;
		}
	}

	/* Match short-term positive (After) */
	for (i = 0; i < sh->st_rps.num_positive_pics; i++) {
		s32 target = cur_poc + sh->st_rps.delta_poc_s1[i];
		int idx = hevc_find_dpb_by_poc(ctx, h, target, cur_dpb,
					       lsb_mask, true);
		if (idx >= 0) {
			keep_st[idx] = true;
			if (sh->st_rps.used_s1[i] && n_aft < HEVC_MAX_REFS)
				st_aft[n_aft++] = idx;
		}
	}

	/* Match long-term refs */
	for (i = 0; i < sh->num_lt_pics; i++) {
		int idx = hevc_find_dpb_by_poc(ctx, h, sh->lt_poc[i], cur_dpb,
					       lsb_mask, sh->lt_check_msb[i]);
		if (idx >= 0) {
			keep_lt[idx] = true;
			if (sh->lt_used[i] && n_lt < HEVC_MAX_REFS)
				lt_cur[n_lt++] = idx;
		}
	}

	/* Update DPB ref marks & record newly cleared refs for MV unit */
	for (i = 0; i < ctx->dpb_count; i++) {
		if ((int)i == cur_dpb || !h->dpb[i].active)
			continue;
		h->dpb[i].is_short_term = keep_st[i];
		h->dpb[i].is_long_term = keep_lt[i];
		if (!keep_st[i] && !keep_lt[i]) {
			if (was_ref[i] && rpl->num_cleared < MT6789_VDEC_MAX_DPB)
				rpl->cleared_dpb[rpl->num_cleared++] = (u8)i;
			if (!h->dpb[i].output_needed)
				h->dpb[i].active = false;
		}
	}

	/* Build RefPicListTemp0 = [StCurrBefore, StCurrAfter, LtCurr] */
	k = 0;
	for (i = 0; i < n_bef && k < HEVC_MAX_REFS; i++, k++) {
		int idx = st_bef[i];

		rpl->l0_dpb[k] = idx;
		rpl->l0_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l0_is_lt[k] = 0;
	}
	for (i = 0; i < n_aft && k < HEVC_MAX_REFS; i++, k++) {
		int idx = st_aft[i];

		rpl->l0_dpb[k] = idx;
		rpl->l0_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l0_is_lt[k] = 0;
	}
	for (i = 0; i < n_lt && k < HEVC_MAX_REFS; i++, k++) {
		int idx = lt_cur[i];

		rpl->l0_dpb[k] = idx;
		rpl->l0_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l0_is_lt[k] = 1;
	}
	rpl->num_poc_total_curr = k;

	/* Build RefPicListTemp1 = [StCurrAfter, StCurrBefore, LtCurr] */
	k = 0;
	for (i = 0; i < n_aft && k < HEVC_MAX_REFS; i++, k++) {
		int idx = st_aft[i];

		rpl->l1_dpb[k] = idx;
		rpl->l1_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l1_is_lt[k] = 0;
	}
	for (i = 0; i < n_bef && k < HEVC_MAX_REFS; i++, k++) {
		int idx = st_bef[i];

		rpl->l1_dpb[k] = idx;
		rpl->l1_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l1_is_lt[k] = 0;
	}
	for (i = 0; i < n_lt && k < HEVC_MAX_REFS; i++, k++) {
		int idx = lt_cur[i];

		rpl->l1_dpb[k] = idx;
		rpl->l1_delta_poc[k] = clamp_t(s32, cur_poc - h->dpb[idx].poc,
					       -128, 127);
		rpl->l1_is_lt[k] = 1;
	}

	/* NoBackwardPredFlag: 1 iff all active L0/L1 refs have POC <= cur_poc */
	rpl->no_backward_pred_flag = 0;
	if (rpl->num_poc_total_curr > 0) {
		u32 no_bwd = 1;

		for (i = 0; i < sh->num_ref_idx_l0_active; i++) {
			int idx = rpl->l0_dpb[i % rpl->num_poc_total_curr];

			if (h->dpb[idx].poc > cur_poc) {
				no_bwd = 0;
				break;
			}
		}
		if (no_bwd && sh->slice_type == HEVC_SLICE_B) {
			for (i = 0; i < sh->num_ref_idx_l1_active; i++) {
				int idx = rpl->l1_dpb[i % rpl->num_poc_total_curr];

				if (h->dpb[idx].poc > cur_poc) {
					no_bwd = 0;
					break;
				}
			}
		}
		rpl->no_backward_pred_flag = no_bwd;
	}

	hevc_sync_dpb_ref_masks(ctx, h);
}

/* ---- Single-Picture / Multi-Slice HW Decode ---- */

static int hevc_decode_slice_au(struct mt6789_vdec_ctx *ctx,
				struct mt6789_hevc_ctx *h,
				const u8 *slice_au, size_t slice_au_len,
				u64 timestamp)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	void __iomem *c = dev->core;
	struct hevc_slice_hdr *sh = &h->sh_tmp;
	struct hevc_rpl_info *rpl = &h->rpl_tmp;
	const struct hevc_pps *pps;
	const struct hevc_sps *sps;
	u8 *bs;
	u32 sc, ctb_log2, ctb_size, ctb_w, ctb_h, pic_size_ctbs, addr_bits;
	u32 n_curr, n_curr_bits, out_cnt, i;
	int cur_dpb;
	s32 cur_poc;
	int ret;

	if (slice_au_len < 3)
		return -EINVAL;

	ret = mt6789_vdec_ensure_bs_buf(ctx, slice_au_len + 16);
	if (ret)
		return ret;

	/*
	 * Stage 00 00 01 <VCL AU from first slice onwards> + 00 00 01 0b
	 * sentinel + 512 zero tail at 4 KB-aligned bs_buf.dma.
	 */
	bs = ctx->bs_buf.va;
	bs[0] = 0x00;
	bs[1] = 0x00;
	bs[2] = 0x01;
	memcpy(bs + 3, slice_au, slice_au_len);
	bs[3 + slice_au_len + 0] = 0x00;
	bs[3 + slice_au_len + 1] = 0x00;
	bs[3 + slice_au_len + 2] = 0x01;
	bs[3 + slice_au_len + 3] = 0x0b;
	memset(bs + 3 + slice_au_len + 4, 0, 512);
	wmb();

	hevc_hw_reset(dev);
	ret = hevc_hw_init_barrel_shifter(dev, ctx->bs_buf.dma,
					  slice_au_len + 7, ctx->bs_buf.size);
	if (ret)
		return ret;

	sc = hevc_hw_get_start_code(dev);
	if ((sc & 0xffff0000U) != 0x00010000U) {
		dev_err(dev->dev, "HEVC HW start code sync failed (0x%08x)\n",
			sc);
		return -EIO;
	}

	memset(sh, 0, sizeof(*sh));
	sh->nal_unit_type = (sc >> 9) & 0x3fU;
	sh->temporal_id = (sc & 7U) ? ((sc & 7U) - 1U) : 0U;

	sh->first_slice_segment_in_pic_flag = hevc_hw_u1(dev);
	if (hevc_is_irap(sh->nal_unit_type))
		sh->no_output_of_prior_pics_flag = hevc_hw_u1(dev);

	sh->pps_id = hevc_hw_ue(dev);
	if (sh->pps_id >= HEVC_MAX_PPS || !h->pps[sh->pps_id].valid)
		return -EINVAL;
	pps = &h->pps[sh->pps_id];
	if (pps->sps_id >= HEVC_MAX_SPS || !h->sps[pps->sps_id].valid)
		return -EINVAL;
	sps = &h->sps[pps->sps_id];
	h->active_sps_id = pps->sps_id;

	/* Program SPS/PPS early so HW PredWeightTable sees chroma_format_idc=1 */
	hevc_hw_set_sps(dev, sps, pps);
	hevc_hw_set_pps(dev, sps, pps);

	ctb_log2 = sps->log2_min_cb_size_minus3 + 3 +
		   sps->log2_diff_max_min_cb_size;
	ctb_size = 1U << ctb_log2;
	ctb_w = DIV_ROUND_UP(sps->pic_width, ctb_size);
	ctb_h = DIV_ROUND_UP(sps->pic_height, ctb_size);
	pic_size_ctbs = ctb_w * ctb_h;
	addr_bits = hevc_ceil_log2(pic_size_ctbs);

	if (!sh->first_slice_segment_in_pic_flag) {
		if (pps->dependent_slice_segments_enabled_flag)
			sh->dependent_slice_segment_flag = hevc_hw_u1(dev);
		if (addr_bits > 0)
			sh->slice_segment_address = hevc_hw_u(dev, addr_bits);
	}

	/* Defaults from PPS */
	sh->pic_output_flag = 1;
	sh->collocated_from_l0_flag = 1;
	sh->deblocking_filter_disabled_flag = pps->deblocking_filter_disabled_flag;
	sh->beta_offset_div2 = pps->beta_offset_div2;
	sh->tc_offset_div2 = pps->tc_offset_div2;
	sh->loop_filter_across_slices_enabled_flag =
		pps->loop_filter_across_slices_enabled_flag;

	if (!sh->dependent_slice_segment_flag) {
		if (pps->num_extra_slice_header_bits)
			(void)hevc_hw_u(dev, pps->num_extra_slice_header_bits);

		sh->slice_type = hevc_hw_ue(dev);
		if (sh->slice_type > HEVC_SLICE_I)
			return -EINVAL;

		if (pps->output_flag_present_flag)
			sh->pic_output_flag = hevc_hw_u1(dev);

		if (sps->separate_colour_plane_flag)
			(void)hevc_hw_u(dev, 2);

		sh->vld_reg_bc = ((addr_bits & 0x1fU) << 20) |
				 ((sh->slice_type & 3U) << 28) |
				 ((sh->dependent_slice_segment_flag & 1U) << 30) |
				 ((hevc_is_idr(sh->nal_unit_type) ? 1U : 0U) << 31);
		vdec_hevcvld_w(c, 0x0bc, sh->vld_reg_bc);

		if (!hevc_is_idr(sh->nal_unit_type)) {
			u32 poc_bits = sps->log2_max_poc_lsb_minus4 + 4U;

			sh->poc_lsb = hevc_hw_u(dev, poc_bits);

			if (!hevc_hw_u1(dev)) { /* short_term_ref_pic_set_sps_flag == 0 */
				hevc_parse_st_rps_hw(dev, &sh->st_rps,
						     sps->st_rps,
						     sps->num_st_rps);
			} else if (sps->num_st_rps > 1) {
				u32 idx_bits = hevc_ceil_log2(sps->num_st_rps);
				u32 idx = hevc_hw_u(dev, idx_bits);

				if (idx < sps->num_st_rps)
					sh->st_rps = sps->st_rps[idx];
			} else if (sps->num_st_rps == 1) {
				sh->st_rps = sps->st_rps[0];
			}

			if (sps->long_term_ref_pics_present_flag) {
				u32 num_lt_sps = 0, num_lt_pics = 0;
				u32 prev_delta_msb = 0;

				if (sps->num_lt_ref_pics_sps > 0)
					num_lt_sps = hevc_hw_ue(dev);
				num_lt_pics = hevc_hw_ue(dev);
				sh->num_lt_pics = min_t(u32,
							num_lt_sps + num_lt_pics,
							HEVC_MAX_REFS);

				for (i = 0; i < num_lt_sps + num_lt_pics; i++) {
					u32 poc_lsb_lt = 0;
					u8 used_lt = 0;
					u8 delta_msb_flag = 0;
					u32 delta_msb_cycle = 0;

					if (i < num_lt_sps) {
						u32 lt_idx = 0;

						if (sps->num_lt_ref_pics_sps > 1)
							lt_idx = hevc_hw_u(
								dev,
								hevc_ceil_log2(sps->num_lt_ref_pics_sps));
						if (lt_idx < sps->num_lt_ref_pics_sps) {
							poc_lsb_lt = sps->lt_ref_pic_poc_lsb_sps[lt_idx];
							used_lt = sps->used_by_curr_pic_lt_sps_flag[lt_idx];
						}
					} else {
						poc_lsb_lt = hevc_hw_u(dev, poc_bits);
						used_lt = hevc_hw_u1(dev);
					}

					delta_msb_flag = hevc_hw_u1(dev);
					if (delta_msb_flag) {
						u32 d = hevc_hw_ue(dev);

						if (i == 0 || i == num_lt_sps)
							prev_delta_msb = 0;
						delta_msb_cycle = d + prev_delta_msb;
						prev_delta_msb = delta_msb_cycle;
					}

					if (i < HEVC_MAX_REFS) {
						sh->lt_poc[i] = (s32)poc_lsb_lt;
						sh->lt_used[i] = used_lt;
						sh->lt_check_msb[i] = delta_msb_flag;
						if (delta_msb_flag) {
							/* Filled with cur_poc MSB below */
							sh->lt_poc[i] =
								((s32)delta_msb_cycle << poc_bits) |
								(s32)poc_lsb_lt;
						}
					}
				}
			}

			if (sps->temporal_mvp_enabled_flag)
				sh->slice_temporal_mvp_enabled_flag =
					hevc_hw_u1(dev);
		}

		if (sps->sao_enabled_flag) {
			sh->slice_sao_luma_flag = hevc_hw_u1(dev);
			sh->slice_sao_chroma_flag = hevc_hw_u1(dev);
		}

		/* Count NumPocTotalCurr for HW RPL_Modification */
		n_curr = 0;
		for (i = 0; i < sh->st_rps.num_negative_pics; i++)
			n_curr += sh->st_rps.used_s0[i] ? 1U : 0U;
		for (i = 0; i < sh->st_rps.num_positive_pics; i++)
			n_curr += sh->st_rps.used_s1[i] ? 1U : 0U;
		for (i = 0; i < sh->num_lt_pics; i++)
			n_curr += sh->lt_used[i] ? 1U : 0U;
		sh->num_poc_total_curr = n_curr;

		if (sh->slice_type == HEVC_SLICE_P ||
		    sh->slice_type == HEVC_SLICE_B) {
			sh->num_ref_idx_l0_active =
				pps->num_ref_idx_l0_default_active_minus1 + 1U;
			sh->num_ref_idx_l1_active =
				(sh->slice_type == HEVC_SLICE_B) ?
				(pps->num_ref_idx_l1_default_active_minus1 + 1U) : 0U;

			if (hevc_hw_u1(dev)) { /* num_ref_idx_active_override_flag */
				sh->num_ref_idx_l0_active = hevc_hw_ue(dev) + 1U;
				if (sh->slice_type == HEVC_SLICE_B)
					sh->num_ref_idx_l1_active =
						hevc_hw_ue(dev) + 1U;
			}

			/* Write L0/L1 active counts into HEVC_VLD + 0xc4 for HW RPL/Weight */
			vdec_hevcvld_w(c, 0x0c4,
				       ((sh->num_ref_idx_l0_active - 1U) & 0xfU) |
				       (((sh->num_ref_idx_l1_active - 1U) & 0xfU) << 4));

			if (pps->lists_modification_present_flag && n_curr > 1) {
				n_curr_bits = hevc_ceil_log2(n_curr);
				vdec_hevcvld_w(c, 0x0cc,
					       (n_curr & 0xfU) |
					       ((n_curr_bits & 7U) << 4));
				hevc_hw_rpl_modification(dev);
			}

			if (sh->slice_type == HEVC_SLICE_B)
				sh->mvd_l1_zero_flag = hevc_hw_u1(dev);
			if (pps->cabac_init_present_flag)
				sh->cabac_init_flag = hevc_hw_u1(dev);

			if (sh->slice_temporal_mvp_enabled_flag) {
				if (sh->slice_type == HEVC_SLICE_B)
					sh->collocated_from_l0_flag =
						hevc_hw_u1(dev);
				if ((sh->collocated_from_l0_flag &&
				     sh->num_ref_idx_l0_active > 1) ||
				    (!sh->collocated_from_l0_flag &&
				     sh->num_ref_idx_l1_active > 1))
					sh->collocated_ref_idx = hevc_hw_ue(dev);
			}

			if ((pps->weighted_pred_flag &&
			     sh->slice_type == HEVC_SLICE_P) ||
			    (pps->weighted_bipred_flag &&
			     sh->slice_type == HEVC_SLICE_B))
				hevc_hw_pred_weight_table(dev);

			sh->five_minus_max_num_merge_cand = hevc_hw_ue(dev);
		}

		sh->slice_qp = 26 + pps->init_qp_minus26 + hevc_hw_se(dev);
		if (pps->slice_chroma_qp_offsets_present_flag) {
			sh->slice_cb_qp_offset = hevc_hw_se(dev);
			sh->slice_cr_qp_offset = hevc_hw_se(dev);
		}

		if (pps->deblocking_filter_override_enabled_flag &&
		    hevc_hw_u1(dev)) {
			sh->deblocking_filter_disabled_flag = hevc_hw_u1(dev);
			if (!sh->deblocking_filter_disabled_flag) {
				sh->beta_offset_div2 = hevc_hw_se(dev);
				sh->tc_offset_div2 = hevc_hw_se(dev);
			}
		}

		if (pps->loop_filter_across_slices_enabled_flag &&
		    (sh->slice_sao_luma_flag || sh->slice_sao_chroma_flag ||
		     !sh->deblocking_filter_disabled_flag))
			sh->loop_filter_across_slices_enabled_flag =
				hevc_hw_u1(dev);
	}

	/* Entry point offsets (tiles / WPP) */
	if (pps->tiles_enabled_flag || pps->entropy_coding_sync_enabled_flag) {
		u32 num_entries = hevc_hw_ue(dev);

		if (num_entries > 0) {
			u32 offset_len = hevc_hw_ue(dev) + 1U;

			for (i = 0; i < num_entries; i++)
				(void)hevc_hw_u(dev, offset_len);
		}
	}

	/* Slice segment header extension */
	if (pps->slice_segment_header_extension_present_flag) {
		u32 ext_len = hevc_hw_ue(dev);

		for (i = 0; i < ext_len; i++)
			(void)hevc_hw_u(dev, 8);
	}

	/* Byte-align barrel shifter to CABAC payload */
	hevc_hw_trailing_bits(dev);

	/* Ensure DPB & MV pools sized for this SPS */
	ret = hevc_ensure_buffers(ctx, h, sps);
	if (ret)
		return ret;

	/* Compute POC and resolve LT MSB-delta POCs */
	cur_poc = hevc_calc_poc(h, sps, sh);
	if (sh->num_lt_pics > 0) {
		u32 poc_bits = sps->log2_max_poc_lsb_minus4 + 4U;
		u32 lsb_mask = (1U << poc_bits) - 1U;
		s32 cur_msb = cur_poc - (s32)sh->poc_lsb;

		for (i = 0; i < sh->num_lt_pics; i++) {
			if (sh->lt_check_msb[i]) {
				u32 cycle = (u32)sh->lt_poc[i] >> poc_bits;
				u32 lsb = (u32)sh->lt_poc[i] & lsb_mask;

				sh->lt_poc[i] = cur_msb -
						(s32)(cycle << poc_bits) +
						(s32)lsb;
			}
		}
	}

	/* IRAP handling: flush prior pictures */
	if (hevc_is_irap(sh->nal_unit_type)) {
		bool clear_refs = hevc_is_idr(sh->nal_unit_type) ||
				  hevc_is_bla(sh->nal_unit_type);
		bool no_rasl = clear_refs || !h->first_pic_decoded;

		h->no_rasl_output_flag = no_rasl;
		if (clear_refs || !h->first_pic_decoded)
			hevc_flush_all_dpb(ctx, h,
					   !sh->no_output_of_prior_pics_flag,
					   clear_refs);
		else
			hevc_flush_all_dpb(ctx, h,
					   !sh->no_output_of_prior_pics_flag,
					   false);
	}

	/* Skip RASL pictures after CRA/BLA if NoRaslOutputFlag */
	if (hevc_is_rasl(sh->nal_unit_type) && h->no_rasl_output_flag)
		return 0;

	/* Apply RPS & build L0/L1 reference lists before allocating cur_dpb */
	hevc_apply_rps_and_build_rpl(ctx, h, sps, sh, -1, cur_poc, rpl);

	/* Allocate free DPB slot, bumping lowest-POC if needed */
	cur_dpb = mt6789_vdec_get_free_dpb(ctx);
	if (cur_dpb < 0) {
		hevc_bump_lowest_poc(ctx, h);
		cur_dpb = mt6789_vdec_get_free_dpb(ctx);
		if (cur_dpb < 0)
			return -EBUSY;
	}

	/* Program HW pipeline in exact H265_HAL_SetReg order */
	hevc_hw_set_ref_pic_list(ctx, h, rpl, cur_dpb, slice_au_len, true);
	hevc_hw_set_pic_info(ctx, sps, cur_dpb);
	hevc_hw_assign_quant_param(dev, sps, pps);
	hevc_hw_set_shdr(dev, sps, pps, sh);
	hevc_hw_set_sps(dev, sps, pps);
	hevc_hw_set_pps(dev, sps, pps);
	hevc_hw_set_tiles(dev, sps, pps);
	hevc_hw_esl_setting(dev, sps, pps);

	/* H265_HAL_DecStart: dummy read, arm IRQ, trigger */
	(void)vdec_hevcvld_r(c, 0x000);
	mt6789_vdec_arm_irq(dev);
	vdec_hevcvld_w(c, 0x090, 1);

	ret = mt6789_vdec_wait_irq(dev, MT6789_VDEC_IRQ_TIMEOUT_MS);
	if (ret) {
		dev_err(dev->dev,
			"HEVC decode timeout: nal=%u type=%u poc=%d hevc_278=0x%x\n",
			sh->nal_unit_type, sh->slice_type, cur_poc,
			vdec_hevcvld_r(c, 0x278));
		return ret;
	}

	/* Insert decoded frame into DPB as short-term reference + output */
	h->dpb[cur_dpb].active = true;
	h->dpb[cur_dpb].is_short_term = true;
	h->dpb[cur_dpb].is_long_term = false;
	h->dpb[cur_dpb].output_needed = sh->pic_output_flag ? true : false;
	h->dpb[cur_dpb].poc = cur_poc;
	h->dpb[cur_dpb].timestamp = timestamp;
	h->first_pic_decoded = true;
	hevc_sync_dpb_ref_masks(ctx, h);

	/* Output lowest-POC frames exceeding max_num_reorder_pics */
	out_cnt = 0;
	for (i = 0; i < ctx->dpb_count; i++) {
		if (h->dpb[i].active && h->dpb[i].output_needed)
			out_cnt++;
	}
	while (out_cnt > sps->max_num_reorder_pics) {
		hevc_bump_lowest_poc(ctx, h);
		out_cnt--;
	}

	return 0;
}

/* ---- Codec Ops ---- */

static int mt6789_hevc_init(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_hevc_ctx *h;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;

	h->active_sps_id = -1;
	ctx->codec_priv = h;
	return 0;
}

static void mt6789_hevc_deinit(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_hevc_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	mt6789_vdec_free_dma(ctx->dev, &h->mv_pool);
	kfree(h);
	ctx->codec_priv = NULL;
}

static int mt6789_hevc_probe_header(struct mt6789_vdec_ctx *ctx,
				    const u8 *data, size_t size,
				    u32 *width, u32 *height, u32 *min_dpb)
{
	size_t pos = 0, nal_len;
	const u8 *nal;
	struct hevc_sps *sps;
	int ret = -EAGAIN;

	sps = kmalloc(sizeof(*sps), GFP_KERNEL);
	if (!sps)
		return -ENOMEM;

	while (hevc_find_next_nal(data, size, &pos, &nal, &nal_len)) {
		u8 nal_type;

		if (nal_len < 3)
			continue;
		nal_type = (nal[0] >> 1) & 0x3fU;
		if (nal_type == HEVC_NAL_SPS &&
		    hevc_parse_sps(nal, nal_len, sps) == 0) {
			u32 dpb = sps->max_dec_pic_buffering_minus1 + 3U;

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

static int mt6789_hevc_decode(struct mt6789_vdec_ctx *ctx,
			      const u8 *data, size_t size, u64 timestamp)
{
	struct mt6789_hevc_ctx *h = ctx->codec_priv;
	size_t pos = 0, nal_len;
	const u8 *nal;
	const u8 *first_vcl = NULL;

	if (!h)
		return -EINVAL;

	while (hevc_find_next_nal(data, size, &pos, &nal, &nal_len)) {
		u8 nal_type;

		if (nal_len < 2)
			continue;
		nal_type = (nal[0] >> 1) & 0x3fU;

		if (nal_type == HEVC_NAL_SPS) {
			if (hevc_parse_sps(nal, nal_len, &h->sps_tmp) == 0)
				h->sps[h->sps_tmp.sps_id] = h->sps_tmp;
		} else if (nal_type == HEVC_NAL_PPS) {
			if (hevc_parse_pps(nal, nal_len, &h->pps_tmp) == 0)
				h->pps[h->pps_tmp.pps_id] = h->pps_tmp;
		} else if (hevc_is_vcl(nal_type)) {
			if (!first_vcl)
				first_vcl = nal;
		}
	}

	if (!first_vcl)
		return 0;

	return hevc_decode_slice_au(ctx, h, first_vcl,
				    (size_t)((data + size) - first_vcl),
				    timestamp);
}

static void mt6789_hevc_flush(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_hevc_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	hevc_flush_all_dpb(ctx, h, true, false);
}

static void mt6789_hevc_reset(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_hevc_ctx *h = ctx->codec_priv;

	if (!h)
		return;

	memset(h->dpb, 0, sizeof(h->dpb));
	h->prev_poc_msb = 0;
	h->prev_poc_lsb = 0;
	h->first_pic_decoded = false;
	h->no_rasl_output_flag = false;
	hevc_sync_dpb_ref_masks(ctx, h);
}

const struct mt6789_vdec_ops mt6789_vdec_hevc_ops = {
	.init = mt6789_hevc_init,
	.deinit = mt6789_hevc_deinit,
	.probe_header = mt6789_hevc_probe_header,
	.decode = mt6789_hevc_decode,
	.flush = mt6789_hevc_flush,
	.reset = mt6789_hevc_reset,
};
