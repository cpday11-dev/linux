// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) VP9 stateful hardware video decoder.
 *
 * Implements VP9 Profile 0 (8-bit 4:2:0) decoding (including superframes,
 * show_existing_frame, segmentation, inter-frame reference scaling, tiled
 * frames, and backward probability adaptation) using the MT6789 direct-MMIO
 * VP9_VLD / VLD / VLD_TOP / BS2 / MC / MV / PP hardware pipeline, outputting
 * native MM21 16x32 macroblock-tiled DPB frames (64x64 superblock aligned,
 * non-UFO) which the core driver detiles to linear NV12/NV12M.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mt6789_vdec.h"
#include "mt6789_vdec_regs.h"

#define VP9_NUM_REF_FRAMES	8
#define VP9_REFS_PER_FRAME	3
#define VP9_NUM_FRAME_CTXS	4
#define VP9_MAX_SEGMENTS	8
#define VP9_MAX_SUPERFRAME	8
#define VP9_MAX_TILE_ROWS	4
#define VP9_MAX_TILE_COLS	64
#define VP9_TILE_BUF_SIZE	4096U
#define VP9_PROB_BUF_SIZE	2560U
#define VP9_COUNT_BUF_SIZE	16384U
#define VP9_POLL_US		50000U

#define VP9_KEY_FRAME		0
#define VP9_INTER_FRAME		1

#define VP9_TX_MODE_SELECT	4
#define VP9_INTERP_SWITCHABLE	4

#define VP9_REF_SINGLE		0
#define VP9_REF_COMPOUND	1
#define VP9_REF_SELECT		2

#define VP9_SEG_LVL_ALT_Q	0
#define VP9_SEG_LVL_ALT_L	1
#define VP9_SEG_LVL_REF_FRAME	2
#define VP9_SEG_LVL_SKIP	3

#define VP9_BAND_CTXS(band)	((band) == 0 ? 3U : 6U)

/* ---- Standard VP9 8-bit Quantizer Lookup Tables (VP9 Spec 8.6.1) ---- */

static const u16 vp9_dc_qlookup[256] = {
	4, 8, 8, 9, 10, 11, 12, 12, 13, 14, 15, 16, 17, 18, 19, 19,
	20, 21, 22, 23, 24, 25, 26, 26, 27, 28, 29, 30, 31, 32, 32, 33,
	34, 35, 36, 37, 38, 38, 39, 40, 41, 42, 43, 43, 44, 45, 46, 47,
	48, 48, 49, 50, 51, 52, 53, 53, 54, 55, 56, 57, 57, 58, 59, 60,
	61, 62, 62, 63, 64, 65, 66, 66, 67, 68, 69, 70, 70, 71, 72, 73,
	74, 74, 75, 76, 77, 78, 78, 79, 80, 81, 81, 82, 83, 84, 85, 85,
	87, 88, 90, 92, 93, 95, 96, 98, 99, 101, 102, 104, 105, 107, 108, 110,
	111, 113, 114, 116, 117, 118, 120, 121, 123, 125, 127, 129, 131, 134, 136, 138,
	140, 142, 144, 146, 148, 150, 152, 154, 156, 158, 161, 164, 166, 169, 172, 174,
	177, 180, 182, 185, 187, 190, 192, 195, 199, 202, 205, 208, 211, 214, 217, 220,
	223, 226, 230, 233, 237, 240, 243, 247, 250, 253, 257, 261, 265, 269, 272, 276,
	280, 284, 288, 292, 296, 300, 304, 309, 313, 317, 322, 326, 330, 335, 340, 344,
	349, 354, 359, 364, 369, 374, 379, 384, 389, 395, 400, 406, 411, 417, 423, 429,
	435, 441, 447, 454, 461, 467, 475, 482, 489, 497, 505, 513, 522, 530, 539, 549,
	559, 569, 579, 590, 602, 614, 626, 640, 654, 668, 684, 700, 717, 736, 755, 775,
	796, 819, 843, 869, 896, 925, 955, 988, 1022, 1058, 1098, 1139, 1184, 1232, 1282, 1336,
};

static const u16 vp9_ac_qlookup[256] = {
	4, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
	23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38,
	39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54,
	55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70,
	71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86,
	87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 102,
	104, 106, 108, 110, 112, 114, 116, 118, 120, 122, 124, 126, 128, 130, 132, 134,
	136, 138, 140, 142, 144, 146, 148, 150, 152, 155, 158, 161, 164, 167, 170, 173,
	176, 179, 182, 185, 188, 191, 194, 197, 200, 203, 207, 211, 215, 219, 223, 227,
	231, 235, 239, 243, 247, 251, 255, 260, 265, 270, 275, 280, 285, 290, 295, 300,
	305, 311, 317, 323, 329, 335, 341, 347, 353, 359, 366, 373, 380, 387, 394, 401,
	408, 416, 424, 432, 440, 448, 456, 465, 474, 483, 492, 501, 510, 520, 530, 540,
	550, 560, 571, 582, 593, 604, 615, 627, 639, 651, 663, 676, 689, 702, 715, 729,
	743, 757, 771, 786, 801, 816, 832, 848, 864, 881, 898, 915, 933, 951, 969, 988,
	1007, 1026, 1046, 1066, 1087, 1108, 1129, 1151, 1173, 1196, 1219, 1243, 1267, 1292, 1317, 1343,
	1369, 1396, 1423, 1451, 1479, 1508, 1537, 1567, 1597, 1628, 1660, 1692, 1725, 1759, 1793, 1828,
};

static const u8 vp9_literal_to_filter[4] = { 1, 0, 2, 3 };

/* ---- Exact MT6789 VP9 Hardware Probabilities & Counts Footprints ---- */

struct vp9_hw_probs {
	struct {
		u8 probs[6][3];
		u8 pad[2];
	} coef_probs[4][2][2][6];		/* 0x000..0x77f (1920 B) */

	u8 y_mode_prob[4][16];			/* 0x780..0x7bf (64 B) */
	u8 switch_interp_prob[4][16];		/* 0x7c0..0x7ff (64 B) */
	u8 seg[32];				/* 0x800..0x81f (32 B, HW internal) */
	u8 comp_inter_prob[16];			/* 0x820..0x82f (16 B) */
	u8 comp_ref_prob[16];			/* 0x830..0x83f (16 B) */
	u8 single_ref_prob[5][2];		/* 0x840..0x849 (10 B) */
	u8 single_ref_pad[6];			/* 0x84a..0x84f (6 B) */

	u8 joint[3];				/* 0x850..0x852 (3 B) */
	u8 joint_pad[13];			/* 0x853..0x85f (13 B) */
	struct {
		u8 sign;
		u8 classes[10];
		u8 pad[5];
	} sign_classes[2];			/* 0x860..0x87f (32 B) */
	struct {
		u8 class0;
		u8 bits[10];
		u8 pad[5];
	} class0_bits[2];			/* 0x880..0x89f (32 B) */
	struct {
		u8 class0_fp[2][3];
		u8 fp[3];
		u8 class0_hp;
		u8 hp;
		u8 pad[5];
	} class0_fp_hp[2];			/* 0x8a0..0x8bf (32 B) */

	u8 uv_mode_prob[10][16];		/* 0x8c0..0x95f (160 B) */
	u8 uv_mode_pad[2][16];			/* 0x960..0x97f (32 B) */

	u8 partition_prob[16][4];		/* 0x980..0x9bf (64 B) */
	u8 inter_mode_probs[7][4];		/* 0x9c0..0x9db (28 B) */
	u8 skip_probs[4];			/* 0x9dc..0x9df (4 B) */
	u8 tx_p8x8[2][4];			/* 0x9e0..0x9e7 (8 B) */
	u8 tx_p16x16[2][4];			/* 0x9e8..0x9ef (8 B) */
	u8 tx_p32x32[2][4];			/* 0x9f0..0x9f7 (8 B) */
	u8 intra_inter_prob[8];			/* 0x9f8..0x9ff (8 B) */
} __packed;

struct vp9_hw_counts {
	union {
		struct {
			u32 band_0[3];
			u32 pad0;
			u32 band_1_5[5][6];
			u32 pad1[2];
		} eob_branch[4][2][2];
		u32 eob_branch_space[256 * 4];
	};					/* 0x0000..0x0fff (4096 B) */

	struct {
		u32 band_0[3][4];
		u32 band_1_5[5][6][4];
	} coef_probs[4][2][2];			/* 0x1000..0x30ff (8448 B) */

	u32 intra_inter[4][2];			/* 0x3100 */
	u32 comp_inter[5][2];			/* 0x3120 */
	u32 comp_inter_pad[2];			/* 0x3148 */
	u32 comp_ref[5][2];			/* 0x3150 */
	u32 comp_ref_pad[2];			/* 0x3178 */
	u32 single_ref[5][2][2];		/* 0x3180 */
	u32 inter_mode[7][4];			/* 0x31d0 */
	u32 y_mode[4][12];			/* 0x3240 */
	u32 uv_mode[10][10];			/* 0x3300 */
	u32 partition[16][4];			/* 0x3490 */
	u32 switchable_interp[4][4];		/* 0x3590 */
	u32 tx_p8x8[2][2];			/* 0x35d0 */
	u32 tx_p16x16[2][4];			/* 0x35e0 */
	u32 tx_p32x32[2][4];			/* 0x3600 */
	u32 skip[3][4];				/* 0x3620 */
	u32 joint[4];				/* 0x3650 */

	struct {
		u32 sign[2];
		u32 class0[2];
		u32 classes[12];
		u32 bits[10][2];
		u32 pad[4];
		u32 class0_fp[2][4];
		u32 fp[4];
		u32 class0_hp[2];
		u32 hp[2];
	} mvcomp[2];				/* 0x3660..0x381f */

	u32 reserved[126][4];			/* 0x3820..0x3fff */
} __packed;

/* ---- Standard VP9 Default Probabilities (VP9 Spec Section 10.5) ---- */

static const struct vp9_hw_probs vp9_default_probs = {
	.coef_probs = {
		{ /* tx = 4x4 */
			{ /* plane 0 (Y) */
				{ /* intra */
					{ .probs = { {195,  29, 183}, { 84,  49, 136}, {  8,  42,  71} } },
					{ .probs = { { 31, 107, 169}, { 35,  99, 159}, { 17,  82, 140}, {  8,  66, 114}, {  2,  44,  76}, {  1,  19,  32} } },
					{ .probs = { { 40, 132, 201}, { 29, 114, 187}, { 13,  91, 157}, {  7,  75, 127}, {  3,  58,  95}, {  1,  28,  47} } },
					{ .probs = { { 69, 142, 221}, { 42, 122, 201}, { 15,  91, 159}, {  6,  67, 121}, {  1,  42,  77}, {  1,  17,  31} } },
					{ .probs = { {102, 148, 228}, { 67, 117, 204}, { 17,  82, 154}, {  6,  59, 114}, {  2,  39,  75}, {  1,  15,  29} } },
					{ .probs = { {156,  57, 233}, {119,  57, 212}, { 58,  48, 163}, { 29,  40, 124}, { 12,  30,  81}, {  3,  12,  31} } },
				},
				{ /* inter */
					{ .probs = { {191, 107, 226}, {124, 117, 204}, { 25,  99, 155} } },
					{ .probs = { { 29, 148, 210}, { 37, 126, 194}, {  8,  93, 157}, {  2,  68, 118}, {  1,  39,  69}, {  1,  17,  33} } },
					{ .probs = { { 41, 151, 213}, { 27, 123, 193}, {  3,  82, 144}, {  1,  58, 105}, {  1,  32,  60}, {  1,  13,  26} } },
					{ .probs = { { 59, 159, 220}, { 23, 126, 198}, {  4,  88, 151}, {  1,  66, 114}, {  1,  38,  71}, {  1,  18,  34} } },
					{ .probs = { {114, 136, 232}, { 51, 114, 207}, { 11,  83, 155}, {  3,  56, 105}, {  1,  33,  65}, {  1,  17,  34} } },
					{ .probs = { {149,  65, 234}, {121,  57, 215}, { 61,  49, 166}, { 28,  36, 114}, { 12,  25,  76}, {  3,  16,  42} } },
				},
			},
			{ /* plane 1 (UV) */
				{ /* intra */
					{ .probs = { {214,  49, 220}, {132,  63, 188}, { 42,  65, 137} } },
					{ .probs = { { 85, 137, 221}, {104, 131, 216}, { 49, 111, 192}, { 21,  87, 155}, {  2,  49,  87}, {  1,  16,  28} } },
					{ .probs = { { 89, 163, 230}, { 90, 137, 220}, { 29, 100, 183}, { 10,  70, 135}, {  2,  42,  81}, {  1,  17,  33} } },
					{ .probs = { {108, 167, 237}, { 55, 133, 222}, { 15,  97, 179}, {  4,  72, 135}, {  1,  45,  85}, {  1,  19,  38} } },
					{ .probs = { {124, 146, 240}, { 66, 124, 224}, { 17,  88, 175}, {  4,  58, 122}, {  1,  36,  75}, {  1,  18,  37} } },
					{ .probs = { {141,  79, 241}, {126,  70, 227}, { 66,  58, 182}, { 30,  44, 136}, { 12,  34,  96}, {  2,  20,  47} } },
				},
				{ /* inter */
					{ .probs = { {229,  99, 249}, {143, 111, 235}, { 46, 109, 192} } },
					{ .probs = { { 82, 158, 236}, { 94, 146, 224}, { 25, 117, 191}, {  9,  87, 149}, {  3,  56,  99}, {  1,  33,  57} } },
					{ .probs = { { 83, 167, 237}, { 68, 145, 222}, { 10, 103, 177}, {  2,  72, 131}, {  1,  41,  79}, {  1,  20,  39} } },
					{ .probs = { { 99, 167, 239}, { 47, 141, 224}, { 10, 104, 178}, {  2,  73, 133}, {  1,  44,  85}, {  1,  22,  47} } },
					{ .probs = { {127, 145, 243}, { 71, 129, 228}, { 17,  93, 177}, {  3,  61, 124}, {  1,  41,  84}, {  1,  21,  52} } },
					{ .probs = { {157,  78, 244}, {140,  72, 231}, { 69,  58, 184}, { 31,  44, 137}, { 14,  38, 105}, {  8,  23,  61} } },
				},
			},
		},
		{ /* tx = 8x8 */
			{ /* plane 0 (Y) */
				{ /* intra */
					{ .probs = { {125,  34, 187}, { 52,  41, 133}, {  6,  31,  56} } },
					{ .probs = { { 37, 109, 153}, { 51, 102, 147}, { 23,  87, 128}, {  8,  67, 101}, {  1,  41,  63}, {  1,  19,  29} } },
					{ .probs = { { 31, 154, 185}, { 17, 127, 175}, {  6,  96, 145}, {  2,  73, 114}, {  1,  51,  82}, {  1,  28,  45} } },
					{ .probs = { { 23, 163, 200}, { 10, 131, 185}, {  2,  93, 148}, {  1,  67, 111}, {  1,  41,  69}, {  1,  14,  24} } },
					{ .probs = { { 29, 176, 217}, { 12, 145, 201}, {  3, 101, 156}, {  1,  69, 111}, {  1,  39,  63}, {  1,  14,  23} } },
					{ .probs = { { 57, 192, 233}, { 25, 154, 215}, {  6, 109, 167}, {  3,  78, 118}, {  1,  48,  69}, {  1,  21,  29} } },
				},
				{ /* inter */
					{ .probs = { {202, 105, 245}, {108, 106, 216}, { 18,  90, 144} } },
					{ .probs = { { 33, 172, 219}, { 64, 149, 206}, { 14, 117, 177}, {  5,  90, 141}, {  2,  61,  95}, {  1,  37,  57} } },
					{ .probs = { { 33, 179, 220}, { 11, 140, 198}, {  1,  89, 148}, {  1,  60, 104}, {  1,  33,  57}, {  1,  12,  21} } },
					{ .probs = { { 30, 181, 221}, {  8, 141, 198}, {  1,  87, 145}, {  1,  58, 100}, {  1,  31,  55}, {  1,  12,  20} } },
					{ .probs = { { 32, 186, 224}, {  7, 142, 198}, {  1,  86, 143}, {  1,  58, 100}, {  1,  31,  55}, {  1,  12,  22} } },
					{ .probs = { { 57, 192, 227}, { 20, 143, 204}, {  3,  96, 154}, {  1,  68, 112}, {  1,  42,  69}, {  1,  19,  32} } },
				},
			},
			{ /* plane 1 (UV) */
				{ /* intra */
					{ .probs = { {212,  35, 215}, {113,  47, 169}, { 29,  48, 105} } },
					{ .probs = { { 74, 129, 203}, {106, 120, 203}, { 49, 107, 178}, { 19,  84, 144}, {  4,  50,  84}, {  1,  15,  25} } },
					{ .probs = { { 71, 172, 217}, { 44, 141, 209}, { 15, 102, 173}, {  6,  76, 133}, {  2,  51,  89}, {  1,  24,  42} } },
					{ .probs = { { 64, 185, 231}, { 31, 148, 216}, {  8, 103, 175}, {  3,  74, 131}, {  1,  46,  81}, {  1,  18,  30} } },
					{ .probs = { { 65, 196, 235}, { 25, 157, 221}, {  5, 105, 174}, {  1,  67, 120}, {  1,  38,  69}, {  1,  15,  30} } },
					{ .probs = { { 65, 204, 238}, { 30, 156, 224}, {  7, 107, 177}, {  2,  70, 124}, {  1,  42,  73}, {  1,  18,  34} } },
				},
				{ /* inter */
					{ .probs = { {225,  86, 251}, {144, 104, 235}, { 42,  99, 181} } },
					{ .probs = { { 85, 175, 239}, {112, 165, 229}, { 29, 136, 200}, { 12, 103, 162}, {  6,  77, 123}, {  2,  53,  84} } },
					{ .probs = { { 75, 183, 239}, { 30, 155, 221}, {  3, 106, 171}, {  1,  74, 128}, {  1,  44,  76}, {  1,  17,  28} } },
					{ .probs = { { 73, 185, 240}, { 27, 159, 222}, {  2, 107, 172}, {  1,  75, 127}, {  1,  42,  73}, {  1,  17,  29} } },
					{ .probs = { { 62, 190, 238}, { 21, 159, 222}, {  2, 107, 172}, {  1,  72, 122}, {  1,  40,  71}, {  1,  18,  32} } },
					{ .probs = { { 61, 199, 240}, { 27, 161, 226}, {  4, 113, 180}, {  1,  76, 129}, {  1,  46,  80}, {  1,  23,  41} } },
				},
			},
		},
		{ /* tx = 16x16 */
			{ /* plane 0 (Y) */
				{ /* intra */
					{ .probs = { {  7,  27, 153}, {  5,  30,  95}, {  1,  16,  30} } },
					{ .probs = { { 50,  75, 127}, { 57,  75, 124}, { 27,  67, 108}, { 10,  54,  86}, {  1,  33,  52}, {  1,  12,  18} } },
					{ .probs = { { 43, 125, 151}, { 26, 108, 148}, {  7,  83, 122}, {  2,  59,  89}, {  1,  38,  60}, {  1,  17,  27} } },
					{ .probs = { { 23, 144, 163}, { 13, 112, 154}, {  2,  75, 117}, {  1,  50,  81}, {  1,  31,  51}, {  1,  14,  23} } },
					{ .probs = { { 18, 162, 185}, {  6, 123, 171}, {  1,  78, 125}, {  1,  51,  86}, {  1,  31,  54}, {  1,  14,  23} } },
					{ .probs = { { 15, 199, 227}, {  3, 150, 204}, {  1,  91, 146}, {  1,  55,  95}, {  1,  30,  53}, {  1,  11,  20} } },
				},
				{ /* inter */
					{ .probs = { { 19,  55, 240}, { 19,  59, 196}, {  3,  52, 105} } },
					{ .probs = { { 41, 166, 207}, {104, 153, 199}, { 31, 123, 181}, { 14, 101, 152}, {  5,  72, 106}, {  1,  36,  52} } },
					{ .probs = { { 35, 176, 211}, { 12, 131, 190}, {  2,  88, 144}, {  1,  60, 101}, {  1,  36,  60}, {  1,  16,  28} } },
					{ .probs = { { 28, 183, 213}, {  8, 134, 191}, {  1,  86, 142}, {  1,  56,  96}, {  1,  30,  53}, {  1,  12,  20} } },
					{ .probs = { { 20, 190, 215}, {  4, 135, 192}, {  1,  84, 139}, {  1,  53,  91}, {  1,  28,  49}, {  1,  11,  20} } },
					{ .probs = { { 13, 196, 216}, {  2, 137, 192}, {  1,  86, 143}, {  1,  57,  99}, {  1,  32,  56}, {  1,  13,  24} } },
				},
			},
			{ /* plane 1 (UV) */
				{ /* intra */
					{ .probs = { {211,  29, 217}, { 96,  47, 156}, { 22,  43,  87} } },
					{ .probs = { { 78, 120, 193}, {111, 116, 186}, { 46, 102, 164}, { 15,  80, 128}, {  2,  49,  76}, {  1,  18,  28} } },
					{ .probs = { { 71, 161, 203}, { 42, 132, 192}, { 10,  98, 150}, {  3,  69, 109}, {  1,  44,  70}, {  1,  18,  29} } },
					{ .probs = { { 57, 186, 211}, { 30, 140, 196}, {  4,  93, 146}, {  1,  62, 102}, {  1,  38,  65}, {  1,  16,  27} } },
					{ .probs = { { 47, 199, 217}, { 14, 145, 196}, {  1,  88, 142}, {  1,  57,  98}, {  1,  36,  62}, {  1,  15,  26} } },
					{ .probs = { { 26, 219, 229}, {  5, 155, 207}, {  1,  94, 151}, {  1,  60, 104}, {  1,  36,  62}, {  1,  16,  28} } },
				},
				{ /* inter */
					{ .probs = { {233,  29, 248}, {146,  47, 220}, { 43,  52, 140} } },
					{ .probs = { {100, 163, 232}, {179, 161, 222}, { 63, 142, 204}, { 37, 113, 174}, { 26,  89, 137}, { 18,  68,  97} } },
					{ .probs = { { 85, 181, 230}, { 32, 146, 209}, {  7, 100, 164}, {  3,  71, 121}, {  1,  45,  77}, {  1,  18,  30} } },
					{ .probs = { { 65, 187, 230}, { 20, 148, 207}, {  2,  97, 159}, {  1,  68, 116}, {  1,  40,  70}, {  1,  14,  29} } },
					{ .probs = { { 40, 194, 227}, {  8, 147, 204}, {  1,  94, 155}, {  1,  65, 112}, {  1,  39,  66}, {  1,  14,  26} } },
					{ .probs = { { 16, 208, 228}, {  3, 151, 207}, {  1,  98, 160}, {  1,  67, 117}, {  1,  41,  74}, {  1,  17,  31} } },
				},
			},
		},
		{ /* tx = 32x32 */
			{ /* plane 0 (Y) */
				{ /* intra */
					{ .probs = { { 17,  38, 140}, {  7,  34,  80}, {  1,  17,  29} } },
					{ .probs = { { 37,  75, 128}, { 41,  76, 128}, { 26,  66, 116}, { 12,  52,  94}, {  2,  32,  55}, {  1,  10,  16} } },
					{ .probs = { { 50, 127, 154}, { 37, 109, 152}, { 16,  82, 121}, {  5,  59,  85}, {  1,  35,  54}, {  1,  13,  20} } },
					{ .probs = { { 40, 142, 167}, { 17, 110, 157}, {  2,  71, 112}, {  1,  44,  72}, {  1,  27,  45}, {  1,  11,  17} } },
					{ .probs = { { 30, 175, 188}, {  9, 124, 169}, {  1,  74, 116}, {  1,  48,  78}, {  1,  30,  49}, {  1,  11,  18} } },
					{ .probs = { { 10, 222, 223}, {  2, 150, 194}, {  1,  83, 128}, {  1,  48,  79}, {  1,  27,  45}, {  1,  11,  17} } },
				},
				{ /* inter */
					{ .probs = { { 36,  41, 235}, { 29,  36, 193}, { 10,  27, 111} } },
					{ .probs = { { 85, 165, 222}, {177, 162, 215}, {110, 135, 195}, { 57, 113, 168}, { 23,  83, 120}, { 10,  49,  61} } },
					{ .probs = { { 85, 190, 223}, { 36, 139, 200}, {  5,  90, 146}, {  1,  60, 103}, {  1,  38,  65}, {  1,  18,  30} } },
					{ .probs = { { 72, 202, 223}, { 23, 141, 199}, {  2,  86, 140}, {  1,  56,  97}, {  1,  36,  61}, {  1,  16,  27} } },
					{ .probs = { { 55, 218, 225}, { 13, 145, 200}, {  1,  86, 141}, {  1,  57,  99}, {  1,  35,  61}, {  1,  13,  22} } },
					{ .probs = { { 15, 235, 212}, {  1, 132, 184}, {  1,  84, 139}, {  1,  57,  97}, {  1,  34,  56}, {  1,  14,  23} } },
				},
			},
			{ /* plane 1 (UV) */
				{ /* intra */
					{ .probs = { {181,  21, 201}, { 61,  37, 123}, { 10,  38,  71} } },
					{ .probs = { { 47, 106, 172}, { 95, 104, 173}, { 42,  93, 159}, { 18,  77, 131}, {  4,  50,  81}, {  1,  17,  23} } },
					{ .probs = { { 62, 147, 199}, { 44, 130, 189}, { 28, 102, 154}, { 18,  75, 115}, {  2,  44,  65}, {  1,  12,  19} } },
					{ .probs = { { 55, 153, 210}, { 24, 130, 194}, {  3,  93, 146}, {  1,  61,  97}, {  1,  31,  50}, {  1,  10,  16} } },
					{ .probs = { { 49, 186, 223}, { 17, 148, 204}, {  1,  96, 142}, {  1,  53,  83}, {  1,  26,  44}, {  1,  11,  17} } },
					{ .probs = { { 13, 217, 212}, {  2, 136, 180}, {  1,  78, 124}, {  1,  50,  83}, {  1,  29,  49}, {  1,  14,  23} } },
				},
				{ /* inter */
					{ .probs = { {197,  13, 247}, { 82,  17, 222}, { 25,  17, 162} } },
					{ .probs = { {126, 186, 247}, {234, 191, 243}, {176, 177, 234}, {104, 158, 220}, { 66, 128, 186}, { 55,  90, 137} } },
					{ .probs = { {111, 197, 242}, { 46, 158, 219}, {  9, 104, 171}, {  2,  65, 125}, {  1,  44,  80}, {  1,  17,  91} } },
					{ .probs = { {104, 208, 245}, { 39, 168, 224}, {  3, 109, 162}, {  1,  79, 124}, {  1,  50, 102}, {  1,  43, 102} } },
					{ .probs = { { 84, 220, 246}, { 31, 177, 231}, {  2, 115, 180}, {  1,  79, 134}, {  1,  55,  77}, {  1,  60,  79} } },
					{ .probs = { { 43, 243, 240}, {  8, 180, 217}, {  1, 115, 166}, {  1,  84, 121}, {  1,  51,  67}, {  1,  16,   6} } },
				},
			},
		},
	},
	.y_mode_prob = {
		{  65,  32,  18, 144, 162, 194,  41,  51,  98 },
		{ 132,  68,  18, 165, 217, 196,  45,  40,  78 },
		{ 173,  80,  19, 176, 240, 193,  64,  35,  46 },
		{ 221, 135,  38, 194, 248, 121,  96,  85,  29 },
	},
	.switch_interp_prob = {
		{ 235, 162 },
		{  36, 255 },
		{  34,   3 },
		{ 149, 144 },
	},
	.comp_inter_prob = { 239, 183, 119, 96, 41 },
	.comp_ref_prob = { 50, 126, 123, 221, 226 },
	.single_ref_prob = {
		{  33,  16 },
		{  77,  74 },
		{ 142, 142 },
		{ 172, 170 },
		{ 238, 247 },
	},
	.joint = { 32, 64, 96 },
	.sign_classes = {
		{ .sign = 128, .classes = { 224, 144, 192, 168, 192, 176, 192, 198, 198, 245 } },
		{ .sign = 128, .classes = { 216, 128, 176, 160, 176, 176, 192, 198, 198, 208 } },
	},
	.class0_bits = {
		{ .class0 = 216, .bits = { 136, 140, 148, 160, 176, 192, 224, 234, 234, 240 } },
		{ .class0 = 208, .bits = { 136, 140, 148, 160, 176, 192, 224, 234, 234, 240 } },
	},
	.class0_fp_hp = {
		{
			.class0_fp = { { 128, 128, 64 }, { 96, 112, 64 } },
			.fp = { 64, 96, 64 },
			.class0_hp = 160,
			.hp = 128,
		},
		{
			.class0_fp = { { 128, 128, 64 }, { 96, 112, 64 } },
			.fp = { 64, 96, 64 },
			.class0_hp = 160,
			.hp = 128,
		},
	},
	.uv_mode_prob = {
		{ 120,   7,  76, 176, 208, 126,  28,  54, 103 },
		{  48,  12, 154, 155, 139,  90,  34, 117, 119 },
		{  67,   6,  25, 204, 243, 158,  13,  21,  96 },
		{  97,   5,  44, 131, 176, 139,  48,  68,  97 },
		{  83,   5,  42, 156, 111, 152,  26,  49, 152 },
		{  80,   5,  58, 178,  74,  83,  33,  62, 145 },
		{  86,   5,  32, 154, 192, 168,  14,  22, 163 },
		{  85,   5,  32, 156, 216, 148,  19,  29,  73 },
		{  77,   7,  64, 116, 132, 122,  37, 126, 120 },
		{ 101,  21, 107, 181, 192, 103,  19,  67, 125 },
	},
	.partition_prob = {
		{ 199, 122, 141 }, { 147,  63, 159 }, { 148, 133, 118 }, { 121, 104, 114 },
		{ 174,  73,  87 }, {  92,  41,  83 }, {  82,  99,  50 }, {  53,  39,  39 },
		{ 177,  58,  59 }, {  68,  26,  63 }, {  52,  79,  25 }, {  17,  14,  12 },
		{ 222,  34,  30 }, {  72,  16,  44 }, {  58,  32,  12 }, {  10,   7,   6 },
	},
	.inter_mode_probs = {
		{  2, 173, 34 },
		{  7, 145, 85 },
		{  7, 166, 63 },
		{  7,  94, 66 },
		{  8,  64, 46 },
		{ 17,  81, 31 },
		{ 25,  29, 30 },
	},
	.skip_probs = { 192, 128, 64 },
	.tx_p8x8 = { { 100 }, { 66 } },
	.tx_p16x16 = { { 20, 152 }, { 15, 101 } },
	.tx_p32x32 = { { 3, 136, 37 }, { 5, 52, 13 } },
	.intra_inter_prob = { 9, 102, 187, 225 },
};

/* ---- Per-Context VP9 Decoder State ---- */

struct vp9_seg_state {
	u8 enabled;
	u8 update_map;
	u8 temporal_update;
	u8 update_data;
	u8 abs_or_delta;
	u8 tree_probs[7];
	u8 pred_probs[3];
	u8 feature_mask[VP9_MAX_SEGMENTS];
	s16 feature_data[VP9_MAX_SEGMENTS][4];
};

struct vp9_lf_state {
	u8 level;
	u8 sharpness;
	u8 delta_enabled;
	s8 ref_deltas[4];
	s8 mode_deltas[2];
};

struct vp9_frame_hdr {
	u8 profile;
	u8 frame_type;
	u8 show_frame;
	u8 error_resilient_mode;
	u8 intra_only;
	u8 reset_frame_context;
	u8 refresh_frame_flags;
	u8 ref_idx[VP9_REFS_PER_FRAME];
	u8 ref_sign_bias[4];
	u8 allow_high_precision_mv;
	u8 interpolation_filter;
	u8 refresh_frame_context;
	u8 frame_parallel_decoding_mode;
	u8 frame_context_idx;

	u32 width;
	u32 height;
	u32 mi_cols;
	u32 mi_rows;

	u8 base_q_idx;
	s8 delta_q_y_dc;
	s8 delta_q_uv_dc;
	s8 delta_q_uv_ac;
	bool lossless;

	u8 tile_cols_log2;
	u8 tile_rows_log2;
	u32 uncomp_hdr_bytes;
	u32 comp_hdr_bytes;

	/* Compressed header state */
	u8 tx_mode;
	u8 ref_mode;
	u8 comp_fixed_ref;
	u8 comp_var_ref[2];

	/* Resolved per-segment dequantizers: [seg][Y_dc, Y_ac, UV_dc, UV_ac] */
	u16 dequant[VP9_MAX_SEGMENTS][4];
};

struct mt6789_vp9_ctx {
	/* DMA working buffers (coherent) */
	struct mt6789_vdec_dma_buf mv_buf;
	struct mt6789_vdec_dma_buf tile_buf;
	struct mt6789_vdec_dma_buf seg_id_buf;
	struct mt6789_vdec_dma_buf prob_buf;
	struct mt6789_vdec_dma_buf count_buf;

	u32 work_sb_w;
	u32 work_sb_h;

	/* 8-slot VP9 reference frame map -> DPB indices (-1 = unset) */
	int ref_frame_map[VP9_NUM_REF_FRAMES];

	/* 4 persistent VP9 probability contexts + scratch working copy */
	struct vp9_hw_probs frame_contexts[VP9_NUM_FRAME_CTXS];
	struct vp9_hw_probs scratch_probs;

	/* Persistent segmentation & loop filter state */
	struct vp9_seg_state seg;
	struct vp9_lf_state lf;

	/* Previous decoded frame state (for use_prev_mv & coef adaptation) */
	u32 prev_width;
	u32 prev_height;
	u8 prev_frame_type;
	u8 prev_intra_only;
	u8 prev_show_frame;
	bool have_decoded;

	/* Per-frame scratch (kept off kernel stack) */
	struct vp9_frame_hdr hdr;
	dma_addr_t tile_pa[VP9_MAX_TILE_ROWS][VP9_MAX_TILE_COLS];
	u32 tile_sz[VP9_MAX_TILE_ROWS][VP9_MAX_TILE_COLS];
};

/* ---- Software Bitstream Reader (for Superframe & Header Probe) ---- */

struct vp9_sw_br {
	const u8 *data;
	size_t size;
	size_t bitpos;
	bool err;
};

static u32 vp9_sw_u(struct vp9_sw_br *br, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < n; i++) {
		size_t byte = br->bitpos >> 3;
		unsigned int shift = 7U - (br->bitpos & 7U);

		if (byte >= br->size) {
			br->err = true;
			return 0;
		}
		val = (val << 1) | ((br->data[byte] >> shift) & 1U);
		br->bitpos++;
	}
	return val;
}

static void vp9_parse_superframe(const u8 *data, size_t size,
				 size_t *offs, size_t *lens,
				 unsigned int *count)
{
	u8 marker;
	unsigned int bytes_per_size, frames, idx_sz, i;
	size_t pos;

	*count = 1;
	offs[0] = 0;
	lens[0] = size;

	if (size < 2)
		return;

	marker = data[size - 1];
	if ((marker & 0xe0U) != 0xc0U)
		return;

	bytes_per_size = ((marker >> 3) & 0x3U) + 1U;
	frames = (marker & 0x7U) + 1U;
	idx_sz = 2U + frames * bytes_per_size;

	if (size < idx_sz || data[size - idx_sz] != marker)
		return;

	pos = 0;
	for (i = 0; i < frames; i++) {
		const u8 *p = data + (size - idx_sz) + 1U + i * bytes_per_size;
		u32 fsz = 0;
		unsigned int b;

		for (b = 0; b < bytes_per_size; b++)
			fsz |= (u32)p[b] << (b * 8U);

		if (pos + fsz > size - idx_sz || fsz == 0) {
			/* Malformed index: fall back to single raw frame */
			*count = 1;
			offs[0] = 0;
			lens[0] = size;
			return;
		}
		offs[i] = pos;
		lens[i] = fsz;
		pos += fsz;
	}

	*count = frames;
}

/* ---- Persistent State Helpers ---- */

static void vp9_reset_past_independence(struct mt6789_vp9_ctx *v)
{
	memset(&v->seg, 0, sizeof(v->seg));
	memset(v->seg.tree_probs, 0xff, sizeof(v->seg.tree_probs));
	memset(v->seg.pred_probs, 0xff, sizeof(v->seg.pred_probs));

	v->lf.delta_enabled = 1;
	v->lf.ref_deltas[0] = 1;
	v->lf.ref_deltas[1] = 0;
	v->lf.ref_deltas[2] = -1;
	v->lf.ref_deltas[3] = -1;
	v->lf.mode_deltas[0] = 0;
	v->lf.mode_deltas[1] = 0;
}

static void vp9_reset_state(struct mt6789_vdec_ctx *ctx,
			    struct mt6789_vp9_ctx *v)
{
	unsigned int i;

	for (i = 0; i < VP9_NUM_REF_FRAMES; i++)
		v->ref_frame_map[i] = -1;

	for (i = 0; i < ctx->dpb_count; i++)
		ctx->dpb[i].ref_mask = 0;

	for (i = 0; i < VP9_NUM_FRAME_CTXS; i++)
		v->frame_contexts[i] = vp9_default_probs;

	vp9_reset_past_independence(v);

	v->prev_width = 0;
	v->prev_height = 0;
	v->prev_frame_type = VP9_KEY_FRAME;
	v->prev_intra_only = 0;
	v->prev_show_frame = 0;
	v->have_decoded = false;
}

static void vp9_sync_dpb_ref_masks(struct mt6789_vdec_ctx *ctx,
				   struct mt6789_vp9_ctx *v)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++)
		ctx->dpb[i].ref_mask = 0;

	for (i = 0; i < VP9_NUM_REF_FRAMES; i++) {
		int idx = v->ref_frame_map[i];

		if (idx >= 0 && idx < (int)ctx->dpb_count)
			ctx->dpb[idx].ref_mask |= BIT(i);
	}
}

/* ---- MT6789 VP9 Hardware Register Primitives ---- */

static inline u32 vp9_bs2_r(void __iomem *core, u32 reg)
{
	return vdec_vp8vld2_r(core, reg);
}

static inline void vp9_bs2_w(void __iomem *core, u32 reg, u32 val)
{
	vdec_vp8vld2_w(core, reg, val);
}

static void vp9_hw_reset(struct mt6789_vdec_dev *dev)
{
	void __iomem *c = dev->core;
	u32 val;

	mt6789_vdec_socgcon_write(dev, VDEC_SOC_GCON_CKEN, 1);
	mt6789_vdec_gcon_write(dev, VDEC_GCON_CKEN, 1);
	vdec_misc_w(c, VDEC_MISC_RESET_CTRL, 0);
	vdec_misc_w(c, VDEC_MISC_LAT_CFG, 1);
	mt6789_vdec_gcon_write(dev, VDEC_GCON_SRAM_CFG, 1);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x101);

	/* Non-UFO 8-bit VP9 PDN settings (VP9_HAL_GetPDNSetting) */
	vdec_misc_w(c, VDEC_MISC_CRC_CFG, 0x0000fdffU);
	vdec_misc_w(c, VDEC_MISC_BUS_CFG, 0x71e31182U);
	vdec_misc_w(c, VDEC_MISC_ERR_MASK, 0xfffff041U);
	vdec_misc_w(c, VDEC_MISC_SRAM_EN, 2);

	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);
	vdec_misc_w(c, VDEC_MISC_CTRL, 3);
	vdec_vp9vld_w(c, 0x0a4, 1);
	vdec_vp9vld_w(c, 0x1a8, 1);
	readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x1a8, val,
				  !(val & BIT(0)), 1, VP9_POLL_US);
}

static int vp9_hw_init_barrel_shifter(struct mt6789_vdec_dev *dev,
				      dma_addr_t bs_dma, size_t bs_len)
{
	void __iomem *c = dev->core;
	u32 start = (u32)bs_dma;
	u32 end = (u32)(bs_dma + bs_len);
	u32 vstart = start >> 6;
	u32 vend = (end + 512U) >> 6;
	u32 val;
	int ret, i;

	vdec_vld_w(c, VDEC_VLD_VSTART, vstart);
	vdec_vld_w(c, VDEC_VLD_VEND, vend);
	vp9_bs2_w(c, VDEC_VLD_VSTART, vstart);
	vp9_bs2_w(c, VDEC_VLD_VEND, vend);

	vdec_vld_w(c, 0x0ec, vdec_vld_r(c, 0x0ec) | 0x10000000U);
	vp9_bs2_w(c, 0x0ec, vp9_bs2_r(c, 0x0ec) | 0x10000000U);

	val = vdec_vld_r(c, VDEC_VLD_INPUT_STATUS);
	if (val & BIT(15)) {
		ret = readl_poll_timeout_atomic(c + VDEC_VLD_OFF +
						VDEC_VLD_INPUT_STATUS,
						val, val & BIT(0), 1,
						VP9_POLL_US);
		if (ret)
			return ret;
	}

	vdec_vld_w(c, VDEC_VLD_RPTR, start);
	vdec_vld_w(c, VDEC_VLD_WPTR, (end & ~0x3fU) + 0x200U);

	for (i = 0; i < 5; i++)
		vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0x100);
	vdec_vld_w(c, VDEC_VLD_SOFT_RESET, 0);

	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x00100000U);
	ret = readl_poll_timeout_atomic(c + VDEC_VLD_OFF +
					VDEC_VLD_FETCH_STATUS,
					val, val & BIT(0), 1, VP9_POLL_US);
	if (ret)
		return ret;

	vdec_vld_w(c, VDEC_VLD_BARREL_CTRL, 0x00800000U);

	/* Reset VP9_VLD consumed-bits counter */
	vdec_vp9vld_w(c, 0x144, 1);
	vdec_vp9vld_w(c, 0x144, 0);
	return 0;
}

static inline u32 vp9_hw_raw_u(void __iomem *c, unsigned int n)
{
	u32 val;

	if (!n)
		return 0;
	val = vdec_vp9vld_r(c, 0x000) >> (32U - n);
	(void)vdec_vp9vld_r(c, n << 2);
	return val;
}

static inline u32 vp9_hw_raw_bit(void __iomem *c)
{
	u32 val = vdec_vp9vld_r(c, 0x000) >> 31;

	(void)vdec_vp9vld_r(c, 0x004);
	return val;
}

static inline s32 vp9_hw_raw_delta(void __iomem *c, unsigned int n)
{
	u32 mag;

	if (!vp9_hw_raw_bit(c))
		return 0;
	mag = vp9_hw_raw_u(c, n);
	return vp9_hw_raw_bit(c) ? -(s32)mag : (s32)mag;
}

static inline u32 vp9_hw_bits_count(void __iomem *c)
{
	return vdec_vp9vld_r(c, 0x138);
}

static inline void vp9_hw_reset_bits_count(void __iomem *c)
{
	vdec_vp9vld_w(c, 0x144, 1);
	vdec_vp9vld_w(c, 0x144, 0);
}

static int vp9_hw_init_bool(void __iomem *c)
{
	u32 val;

	vdec_vp9vld_w(c, 0x110, 1);
	return readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x110,
					 val, val & BIT(16), 1, VP9_POLL_US);
}

static inline u32 vp9_hw_bool_lit(void __iomem *c, unsigned int n)
{
	return vdec_vp9vld_r(c, 0x080 + (n << 2));
}

static inline u32 vp9_hw_bool_bit(void __iomem *c)
{
	return vdec_vp9vld_r(c, 0x084);
}

static int vp9_hw_update_prob_cmd(void __iomem *c, u32 bit)
{
	u32 val;

	vdec_vp9vld_w(c, 0x0c8, bit);
	vdec_vp9vld_w(c, 0x0c8, 0);
	return readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x0cc,
					 val, val & bit, 1, VP9_POLL_US);
}

static void vp9_hw_load_probs(void __iomem *c, const struct vp9_hw_probs *p)
{
	const u32 *w = (const u32 *)p;
	unsigned int i;

	/*
	 * Coef probs (bytes 0x000..0x77f, 96 bands x 5 words):
	 * first 4 words per band -> SRAM0 [0x000..0x17f],
	 * 5th word per band      -> SRAM1 [0x00..0x5f].
	 */
	vdec_vp9vld_w(c, 0x198, 0x10000);
	vdec_vp9vld_w(c, 0x1a0, 0x10000);
	for (i = 0; i < 96; i++) {
		vdec_vp9vld_w(c, 0x19c, w[i * 5 + 0]);
		vdec_vp9vld_w(c, 0x19c, w[i * 5 + 1]);
		vdec_vp9vld_w(c, 0x19c, w[i * 5 + 2]);
		vdec_vp9vld_w(c, 0x19c, w[i * 5 + 3]);
		vdec_vp9vld_w(c, 0x1a4, w[i * 5 + 4]);
	}

	/* SRAM0 [0x180..0x19f]: y_mode_prob + switch_interp_prob (0x780..0x7ff) */
	vdec_vp9vld_w(c, 0x198, 0x10180);
	for (i = 0x780 / 4; i < 0x800 / 4; i++)
		vdec_vp9vld_w(c, 0x19c, w[i]);

	/*
	 * Skip SRAM0 [0x1a0..0x1a7] (seg[32] at 0x800..0x81f, managed via
	 * VP9_VLD + 0x1f0..0x1f8). Load SRAM0 [0x1a8..0x1ff] (0x820..0x97f).
	 */
	vdec_vp9vld_w(c, 0x198, 0x101a8);
	for (i = 0x820 / 4; i < 0x980 / 4; i++)
		vdec_vp9vld_w(c, 0x19c, w[i]);

	/* SRAM1 [0x60..0x7f]: partition, inter_mode, skip, tx, intra_inter */
	vdec_vp9vld_w(c, 0x1a0, 0x10060);
	for (i = 0x980 / 4; i < 0xa00 / 4; i++)
		vdec_vp9vld_w(c, 0x1a4, w[i]);
}

static int vp9_hw_wdma_probs(void __iomem *c, dma_addr_t dma)
{
	u32 val;
	int ret;

	vdec_vldtop_w(c, 0x188, 0);
	vdec_vp9vld_w(c, 0x1dc, 2);
	vdec_vp9vld_w(c, 0x1e0, (u32)dma);
	vdec_vp9vld_w(c, 0x1e8, 2);
	ret = readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x1ec,
					val, val & BIT(0), 1, VP9_POLL_US);
	dma_rmb();
	return ret;
}

static int vp9_hw_wdma_counts(void __iomem *c, dma_addr_t dma)
{
	u32 val;
	int ret;

	vdec_vldtop_w(c, 0x188, 0);
	vdec_vp9vld_w(c, 0x1dc, 1);
	vdec_vp9vld_w(c, 0x1e0, (u32)dma);
	vdec_vp9vld_w(c, 0x1e8, 1);
	ret = readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x1ec,
					val, val & BIT(0), 1, VP9_POLL_US);
	dma_rmb();
	return ret;
}

/* ---- Standard VP9 Backward Probability Adaptation (VP9 Spec 8.4) ---- */

static inline u8 vp9_merge_prob(u8 pre_prob, u32 ct0, u32 ct1,
				u32 count_sat, u32 max_uf)
{
	u32 den = ct0 + ct1;
	u32 prob, count, factor;

	if (!den)
		return pre_prob;

	prob = clamp_t(u32, ((ct0 << 8) + (den >> 1)) / den, 1U, 255U);
	count = min_t(u32, den, count_sat);
	factor = (max_uf * count) / count_sat;

	return (u8)((pre_prob * (256U - factor) + prob * factor + 128U) >> 8);
}

static inline u8 vp9_adapt_prob(u8 pre_prob, const u32 c[2])
{
	return vp9_merge_prob(pre_prob, c[0], c[1], 20, 128);
}

static void vp9_adapt_inter_mode(u8 *dst, const u8 *pre, const u32 *c)
{
	dst[0] = vp9_merge_prob(pre[0], c[2], c[1] + c[0] + c[3], 20, 128);
	dst[1] = vp9_merge_prob(pre[1], c[0], c[1] + c[3], 20, 128);
	dst[2] = vp9_merge_prob(pre[2], c[1], c[3], 20, 128);
}

static void vp9_adapt_intra_mode(u8 *dst, const u8 *pre, const u32 *c)
{
	u32 sum = c[1] + c[2] + c[3] + c[4] + c[5] + c[6] + c[7] + c[8] + c[9];
	u32 s2;

	dst[0] = vp9_merge_prob(pre[0], c[0], sum, 20, 128);
	sum -= c[9];
	dst[1] = vp9_merge_prob(pre[1], c[9], sum, 20, 128);
	sum -= c[1];
	dst[2] = vp9_merge_prob(pre[2], c[1], sum, 20, 128);
	s2 = c[2] + c[4] + c[5];
	sum -= s2;
	dst[3] = vp9_merge_prob(pre[3], s2, sum, 20, 128);
	s2 -= c[2];
	dst[4] = vp9_merge_prob(pre[4], c[2], s2, 20, 128);
	dst[5] = vp9_merge_prob(pre[5], c[4], c[5], 20, 128);
	sum -= c[3];
	dst[6] = vp9_merge_prob(pre[6], c[3], sum, 20, 128);
	sum -= c[8];
	dst[7] = vp9_merge_prob(pre[7], c[8], sum, 20, 128);
	dst[8] = vp9_merge_prob(pre[8], c[6], c[7], 20, 128);
}

static void vp9_adapt_4sym(u8 *dst, const u8 *pre, const u32 *c)
{
	dst[0] = vp9_merge_prob(pre[0], c[0], c[1] + c[2] + c[3], 20, 128);
	dst[1] = vp9_merge_prob(pre[1], c[1], c[2] + c[3], 20, 128);
	dst[2] = vp9_merge_prob(pre[2], c[2], c[3], 20, 128);
}

static void vp9_adapt_3sym(u8 *dst, const u8 *pre, const u32 *c)
{
	dst[0] = vp9_merge_prob(pre[0], c[0], c[1] + c[2], 20, 128);
	dst[1] = vp9_merge_prob(pre[1], c[1], c[2], 20, 128);
}

static void vp9_adapt_mv_class(u8 *dst, const u8 *pre, const u32 *c)
{
	u32 sum = c[1] + c[2] + c[3] + c[4] + c[5] +
		  c[6] + c[7] + c[8] + c[9] + c[10];

	dst[0] = vp9_merge_prob(pre[0], c[0], sum, 20, 128);
	sum -= c[1];
	dst[1] = vp9_merge_prob(pre[1], c[1], sum, 20, 128);
	sum -= c[2] + c[3];
	dst[2] = vp9_merge_prob(pre[2], c[2] + c[3], sum, 20, 128);
	dst[3] = vp9_merge_prob(pre[3], c[2], c[3], 20, 128);
	sum -= c[4] + c[5];
	dst[4] = vp9_merge_prob(pre[4], c[4] + c[5], sum, 20, 128);
	dst[5] = vp9_merge_prob(pre[5], c[4], c[5], 20, 128);
	sum -= c[6];
	dst[6] = vp9_merge_prob(pre[6], c[6], sum, 20, 128);
	dst[7] = vp9_merge_prob(pre[7], c[7] + c[8], c[9] + c[10], 20, 128);
	dst[8] = vp9_merge_prob(pre[8], c[7], c[8], 20, 128);
	dst[9] = vp9_merge_prob(pre[9], c[9], c[10], 20, 128);
}

static void vp9_adapt_coef_probs(struct vp9_hw_probs *dst,
				 const struct vp9_hw_probs *pre,
				 const struct vp9_hw_counts *cnt,
				 u32 uf)
{
	unsigned int tx, pl, ref, band, ctx;

	for (tx = 0; tx < 4; tx++) {
		for (pl = 0; pl < 2; pl++) {
			for (ref = 0; ref < 2; ref++) {
				for (band = 0; band < 6; band++) {
					unsigned int nctx = VP9_BAND_CTXS(band);

					for (ctx = 0; ctx < nctx; ctx++) {
						const u32 *c;
						u32 eob_branch, ct1;
						const u8 *pp =
							pre->coef_probs[tx][pl][ref][band].probs[ctx];
						u8 *dp =
							dst->coef_probs[tx][pl][ref][band].probs[ctx];

						if (band == 0) {
							c = cnt->coef_probs[tx][pl][ref].band_0[ctx];
							eob_branch = cnt->eob_branch[tx][pl][ref].band_0[ctx];
						} else {
							c = cnt->coef_probs[tx][pl][ref].band_1_5[band - 1][ctx];
							eob_branch = cnt->eob_branch[tx][pl][ref].band_1_5[band - 1][ctx];
						}

						ct1 = (eob_branch > c[3]) ?
						      (eob_branch - c[3]) : 0;
						dp[0] = vp9_merge_prob(pp[0], c[3], ct1, 24, uf);
						dp[1] = vp9_merge_prob(pp[1], c[0], c[1] + c[2], 24, uf);
						dp[2] = vp9_merge_prob(pp[2], c[1], c[2], 24, uf);
					}
				}
			}
		}
	}
}

static void vp9_adapt_noncoef_probs(struct vp9_hw_probs *dst,
				    const struct vp9_hw_probs *pre,
				    const struct vp9_hw_counts *cnt,
				    const struct vp9_frame_hdr *hdr)
{
	unsigned int i, j;

	for (i = 0; i < 4; i++)
		dst->intra_inter_prob[i] =
			vp9_adapt_prob(pre->intra_inter_prob[i],
				       cnt->intra_inter[i]);

	for (i = 0; i < 5; i++)
		dst->comp_inter_prob[i] =
			vp9_adapt_prob(pre->comp_inter_prob[i],
				       cnt->comp_inter[i]);

	for (i = 0; i < 5; i++)
		dst->comp_ref_prob[i] =
			vp9_adapt_prob(pre->comp_ref_prob[i],
				       cnt->comp_ref[i]);

	if (hdr->ref_mode != VP9_REF_COMPOUND) {
		for (i = 0; i < 5; i++)
			for (j = 0; j < 2; j++)
				dst->single_ref_prob[i][j] =
					vp9_adapt_prob(pre->single_ref_prob[i][j],
						       cnt->single_ref[i][j]);
	}

	for (i = 0; i < 7; i++)
		vp9_adapt_inter_mode(dst->inter_mode_probs[i],
				     pre->inter_mode_probs[i],
				     cnt->inter_mode[i]);

	for (i = 0; i < 4; i++)
		vp9_adapt_intra_mode(dst->y_mode_prob[i],
				     pre->y_mode_prob[i],
				     cnt->y_mode[i]);

	for (i = 0; i < 10; i++)
		vp9_adapt_intra_mode(dst->uv_mode_prob[i],
				     pre->uv_mode_prob[i],
				     cnt->uv_mode[i]);

	for (i = 0; i < 16; i++)
		vp9_adapt_4sym(dst->partition_prob[i],
			       pre->partition_prob[i],
			       cnt->partition[i]);

	for (i = 0; i < 3; i++)
		dst->skip_probs[i] =
			vp9_adapt_prob(pre->skip_probs[i], cnt->skip[i]);

	if (hdr->interpolation_filter == VP9_INTERP_SWITCHABLE) {
		for (i = 0; i < 4; i++)
			vp9_adapt_3sym(dst->switch_interp_prob[i],
				       pre->switch_interp_prob[i],
				       cnt->switchable_interp[i]);
	}

	if (hdr->tx_mode == VP9_TX_MODE_SELECT) {
		for (i = 0; i < 2; i++) {
			dst->tx_p8x8[i][0] =
				vp9_adapt_prob(pre->tx_p8x8[i][0],
					       cnt->tx_p8x8[i]);
			vp9_adapt_3sym(dst->tx_p16x16[i],
				       pre->tx_p16x16[i],
				       cnt->tx_p16x16[i]);
			vp9_adapt_4sym(dst->tx_p32x32[i],
				       pre->tx_p32x32[i],
				       cnt->tx_p32x32[i]);
		}
	}

	vp9_adapt_4sym(dst->joint, pre->joint, cnt->joint);

	for (i = 0; i < 2; i++) {
		dst->sign_classes[i].sign =
			vp9_adapt_prob(pre->sign_classes[i].sign,
				       cnt->mvcomp[i].sign);
		vp9_adapt_mv_class(dst->sign_classes[i].classes,
				   pre->sign_classes[i].classes,
				   cnt->mvcomp[i].classes);
		dst->class0_bits[i].class0 =
			vp9_adapt_prob(pre->class0_bits[i].class0,
				       cnt->mvcomp[i].class0);
		for (j = 0; j < 10; j++)
			dst->class0_bits[i].bits[j] =
				vp9_adapt_prob(pre->class0_bits[i].bits[j],
					       cnt->mvcomp[i].bits[j]);
		for (j = 0; j < 2; j++)
			vp9_adapt_4sym(dst->class0_fp_hp[i].class0_fp[j],
				       pre->class0_fp_hp[i].class0_fp[j],
				       cnt->mvcomp[i].class0_fp[j]);
		vp9_adapt_4sym(dst->class0_fp_hp[i].fp,
			       pre->class0_fp_hp[i].fp,
			       cnt->mvcomp[i].fp);
		if (hdr->allow_high_precision_mv) {
			dst->class0_fp_hp[i].class0_hp =
				vp9_adapt_prob(pre->class0_fp_hp[i].class0_hp,
					       cnt->mvcomp[i].class0_hp);
			dst->class0_fp_hp[i].hp =
				vp9_adapt_prob(pre->class0_fp_hp[i].hp,
					       cnt->mvcomp[i].hp);
		}
	}
}

/* ---- Working Buffers & DPB Management ---- */

static int vp9_ensure_buffers(struct mt6789_vdec_ctx *ctx,
			      struct mt6789_vp9_ctx *v,
			      u32 width, u32 height, bool is_key)
{
	u32 alloc_w = ALIGN(width, 64);
	u32 alloc_h = ALIGN(height, 64);
	u32 sb_w = alloc_w >> 6;
	u32 sb_h = alloc_h >> 6;
	size_t mv_sz = (size_t)sb_w * sb_h * 1152U + 2304U;
	size_t seg_sz = (size_t)sb_w * sb_h * 32U + 256U;
	int ret;

	/* Fixed-size working buffers */
	if (!v->tile_buf.va) {
		ret = mt6789_vdec_alloc_dma(ctx->dev, &v->tile_buf,
					    VP9_TILE_BUF_SIZE, false);
		if (ret)
			return ret;
	}
	if (!v->prob_buf.va) {
		ret = mt6789_vdec_alloc_dma(ctx->dev, &v->prob_buf,
					    VP9_PROB_BUF_SIZE, false);
		if (ret)
			return ret;
	}
	if (!v->count_buf.va) {
		ret = mt6789_vdec_alloc_dma(ctx->dev, &v->count_buf,
					    VP9_COUNT_BUF_SIZE, false);
		if (ret)
			return ret;
	}

	/* Resolution-dependent MV and Seg-ID buffers */
	if (!v->mv_buf.va || v->mv_buf.size < mv_sz ||
	    !v->seg_id_buf.va || v->seg_id_buf.size < seg_sz) {
		mt6789_vdec_free_dma(ctx->dev, &v->mv_buf);
		mt6789_vdec_free_dma(ctx->dev, &v->seg_id_buf);

		ret = mt6789_vdec_alloc_dma(ctx->dev, &v->mv_buf, mv_sz, false);
		if (ret)
			return ret;
		ret = mt6789_vdec_alloc_dma(ctx->dev, &v->seg_id_buf,
					    seg_sz, false);
		if (ret)
			return ret;
		v->work_sb_w = sb_w;
		v->work_sb_h = sb_h;
	}

	/*
	 * DPB pool: 12 slots (8 VP9 reference slots + 4 headroom).
	 * Keep existing DPB intact on inter-frame size shrink so reference
	 * frames at the prior resolution remain valid for inter scaling.
	 */
	if (ctx->dpb_count < 12 || alloc_w > ctx->dpb_w ||
	    alloc_h > ctx->dpb_h ||
	    (is_key && (alloc_w != ctx->dpb_w || alloc_h != ctx->dpb_h))) {
		unsigned int i;

		for (i = 0; i < VP9_NUM_REF_FRAMES; i++)
			v->ref_frame_map[i] = -1;

		ret = mt6789_vdec_ensure_dpb(ctx, 12, alloc_w, alloc_h);
		if (ret)
			return ret;
	}

	return 0;
}

/* ---- VP9 Uncompressed & Compressed Header Parsing (via HW Shifter) ---- */

static int vp9_parse_uncomp_header_hw(struct mt6789_vdec_ctx *ctx,
				      struct mt6789_vp9_ctx *v,
				      struct vp9_frame_hdr *hdr)
{
	void __iomem *c = ctx->dev->core;
	struct vp9_seg_state *seg = &v->seg;
	struct vp9_lf_state *lf = &v->lf;
	u32 marker, profile, show_existing;
	u32 sb64_cols, min_log2, max_log2, bits, pad;
	unsigned int i, j;

	memset(hdr, 0, sizeof(*hdr));

	marker = vp9_hw_raw_u(c, 2);
	if (marker != 2)
		return -EINVAL;

	profile = vp9_hw_raw_bit(c);
	profile |= vp9_hw_raw_bit(c) << 1;
	if (profile == 3)
		profile += vp9_hw_raw_bit(c);
	if (profile != 0)
		return -EOPNOTSUPP;
	hdr->profile = profile;

	show_existing = vp9_hw_raw_bit(c);
	if (show_existing)
		return -EAGAIN; /* Handled before HW init */

	hdr->frame_type = vp9_hw_raw_bit(c);
	hdr->show_frame = vp9_hw_raw_bit(c);
	hdr->error_resilient_mode = vp9_hw_raw_bit(c);

	if (hdr->frame_type == VP9_KEY_FRAME) {
		if (vp9_hw_raw_u(c, 8) != 0x49 ||
		    vp9_hw_raw_u(c, 8) != 0x83 ||
		    vp9_hw_raw_u(c, 8) != 0x42)
			return -EINVAL;

		/* Profile 0 color_config(): color_space(3) + color_range(1) */
		if (vp9_hw_raw_u(c, 3) == 7)
			return -EOPNOTSUPP; /* sRGB forbidden in Profile 0 */
		(void)vp9_hw_raw_bit(c);

		hdr->refresh_frame_flags = 0xff;
		hdr->width = vp9_hw_raw_u(c, 16) + 1U;
		hdr->height = vp9_hw_raw_u(c, 16) + 1U;
		if (vp9_hw_raw_bit(c)) {
			/* render_width / render_height (ignored for decode) */
			(void)vp9_hw_raw_u(c, 16);
			(void)vp9_hw_raw_u(c, 16);
		}
	} else {
		hdr->intra_only = hdr->show_frame ? 0 : vp9_hw_raw_bit(c);
		hdr->reset_frame_context =
			hdr->error_resilient_mode ? 0 : vp9_hw_raw_u(c, 2);

		if (hdr->intra_only) {
			if (vp9_hw_raw_u(c, 8) != 0x49 ||
			    vp9_hw_raw_u(c, 8) != 0x83 ||
			    vp9_hw_raw_u(c, 8) != 0x42)
				return -EINVAL;

			hdr->refresh_frame_flags = vp9_hw_raw_u(c, 8);
			hdr->width = vp9_hw_raw_u(c, 16) + 1U;
			hdr->height = vp9_hw_raw_u(c, 16) + 1U;
			if (vp9_hw_raw_bit(c)) {
				(void)vp9_hw_raw_u(c, 16);
				(void)vp9_hw_raw_u(c, 16);
			}
		} else {
			bool found_size = false;

			hdr->refresh_frame_flags = vp9_hw_raw_u(c, 8);
			for (i = 0; i < VP9_REFS_PER_FRAME; i++) {
				hdr->ref_idx[i] = vp9_hw_raw_u(c, 3);
				hdr->ref_sign_bias[i + 1] = vp9_hw_raw_bit(c);
			}

			/* frame_size_with_refs() */
			for (i = 0; i < VP9_REFS_PER_FRAME; i++) {
				if (vp9_hw_raw_bit(c)) {
					int dpb_idx =
						v->ref_frame_map[hdr->ref_idx[i]];

					if (dpb_idx < 0 ||
					    dpb_idx >= (int)ctx->dpb_count)
						return -EINVAL;
					hdr->width = ctx->dpb[dpb_idx].width;
					hdr->height = ctx->dpb[dpb_idx].height;
					found_size = true;
					break;
				}
			}
			if (!found_size) {
				hdr->width = vp9_hw_raw_u(c, 16) + 1U;
				hdr->height = vp9_hw_raw_u(c, 16) + 1U;
			}
			if (vp9_hw_raw_bit(c)) {
				(void)vp9_hw_raw_u(c, 16);
				(void)vp9_hw_raw_u(c, 16);
			}

			hdr->allow_high_precision_mv = vp9_hw_raw_bit(c);
			if (vp9_hw_raw_bit(c))
				hdr->interpolation_filter = VP9_INTERP_SWITCHABLE;
			else
				hdr->interpolation_filter =
					vp9_literal_to_filter[vp9_hw_raw_u(c, 2)];
		}
	}

	if (hdr->width < MT6789_VDEC_MIN_W || hdr->width > MT6789_VDEC_MAX_W ||
	    hdr->height < MT6789_VDEC_MIN_H || hdr->height > MT6789_VDEC_MAX_H)
		return -EINVAL;

	hdr->mi_cols = (hdr->width + 7U) >> 3;
	hdr->mi_rows = (hdr->height + 7U) >> 3;

	if (hdr->error_resilient_mode) {
		hdr->refresh_frame_context = 0;
		hdr->frame_parallel_decoding_mode = 1;
	} else {
		hdr->refresh_frame_context = vp9_hw_raw_bit(c);
		hdr->frame_parallel_decoding_mode = vp9_hw_raw_bit(c);
	}
	hdr->frame_context_idx = vp9_hw_raw_u(c, 2);

	/* setup_past_independence() & frame context reset (VP9 Spec 6.2) */
	if (hdr->frame_type == VP9_KEY_FRAME || hdr->intra_only ||
	    hdr->error_resilient_mode) {
		vp9_reset_past_independence(v);
		memset(hdr->ref_sign_bias, 0, sizeof(hdr->ref_sign_bias));

		if (hdr->frame_type == VP9_KEY_FRAME ||
		    hdr->error_resilient_mode ||
		    hdr->reset_frame_context == 3) {
			for (i = 0; i < VP9_NUM_FRAME_CTXS; i++)
				v->frame_contexts[i] = vp9_default_probs;
		} else if (hdr->reset_frame_context == 2) {
			v->frame_contexts[hdr->frame_context_idx] =
				vp9_default_probs;
		}
		hdr->frame_context_idx = 0;
	}

	/* loop_filter_params() */
	lf->level = vp9_hw_raw_u(c, 6);
	lf->sharpness = vp9_hw_raw_u(c, 3);
	lf->delta_enabled = vp9_hw_raw_bit(c);
	if (lf->delta_enabled) {
		if (vp9_hw_raw_bit(c)) { /* delta_update */
			for (i = 0; i < 4; i++) {
				if (vp9_hw_raw_bit(c)) {
					u32 mag = vp9_hw_raw_u(c, 6);

					lf->ref_deltas[i] =
						vp9_hw_raw_bit(c) ?
						-(s8)mag : (s8)mag;
				}
			}
			for (i = 0; i < 2; i++) {
				if (vp9_hw_raw_bit(c)) {
					u32 mag = vp9_hw_raw_u(c, 6);

					lf->mode_deltas[i] =
						vp9_hw_raw_bit(c) ?
						-(s8)mag : (s8)mag;
				}
			}
		}
	}

	/* quantization_params() */
	hdr->base_q_idx = vp9_hw_raw_u(c, 8);
	hdr->delta_q_y_dc = (s8)vp9_hw_raw_delta(c, 4);
	hdr->delta_q_uv_dc = (s8)vp9_hw_raw_delta(c, 4);
	hdr->delta_q_uv_ac = (s8)vp9_hw_raw_delta(c, 4);
	hdr->lossless = (hdr->base_q_idx == 0 && hdr->delta_q_y_dc == 0 &&
			 hdr->delta_q_uv_dc == 0 && hdr->delta_q_uv_ac == 0);

	/* segmentation_params() */
	seg->update_map = 0;
	seg->temporal_update = 0;
	seg->update_data = 0;
	seg->enabled = vp9_hw_raw_bit(c);
	if (seg->enabled) {
		seg->update_map = vp9_hw_raw_bit(c);
		if (seg->update_map) {
			for (i = 0; i < 7; i++)
				seg->tree_probs[i] =
					vp9_hw_raw_bit(c) ?
					vp9_hw_raw_u(c, 8) : 0xff;
			seg->temporal_update = vp9_hw_raw_bit(c);
			if (seg->temporal_update) {
				for (i = 0; i < 3; i++)
					seg->pred_probs[i] =
						vp9_hw_raw_bit(c) ?
						vp9_hw_raw_u(c, 8) : 0xff;
			} else {
				memset(seg->pred_probs, 0xff,
				       sizeof(seg->pred_probs));
			}
		}

		seg->update_data = vp9_hw_raw_bit(c);
		if (seg->update_data) {
			static const u8 feat_bits[4] = { 8, 6, 2, 0 };
			static const u8 feat_signed[4] = { 1, 1, 0, 0 };

			seg->abs_or_delta = vp9_hw_raw_bit(c);
			memset(seg->feature_mask, 0, sizeof(seg->feature_mask));
			memset(seg->feature_data, 0, sizeof(seg->feature_data));

			for (i = 0; i < VP9_MAX_SEGMENTS; i++) {
				for (j = 0; j < 4; j++) {
					if (vp9_hw_raw_bit(c)) {
						u32 val = vp9_hw_raw_u(c, feat_bits[j]);
						s16 sval = (s16)val;

						seg->feature_mask[i] |= BIT(j);
						if (feat_signed[j] &&
						    vp9_hw_raw_bit(c))
							sval = -sval;
						seg->feature_data[i][j] = sval;
					}
				}
			}
		}
	}

	/* tile_info() */
	sb64_cols = (hdr->mi_cols + 7U) >> 3;
	min_log2 = 0;
	while ((64U << min_log2) < sb64_cols)
		min_log2++;
	max_log2 = 1;
	while ((sb64_cols >> max_log2) >= 4U)
		max_log2++;
	max_log2--;

	hdr->tile_cols_log2 = min_log2;
	while (hdr->tile_cols_log2 < max_log2 && vp9_hw_raw_bit(c))
		hdr->tile_cols_log2++;

	hdr->tile_rows_log2 = vp9_hw_raw_bit(c);
	if (hdr->tile_rows_log2)
		hdr->tile_rows_log2 += vp9_hw_raw_bit(c);

	if ((1U << hdr->tile_cols_log2) > VP9_MAX_TILE_COLS ||
	    (1U << hdr->tile_rows_log2) > VP9_MAX_TILE_ROWS)
		return -EINVAL;

	/* Compute per-segment dequantizer table */
	for (i = 0; i < VP9_MAX_SEGMENTS; i++) {
		int q = hdr->base_q_idx;

		if (seg->enabled && (seg->feature_mask[i] & BIT(VP9_SEG_LVL_ALT_Q))) {
			q = seg->abs_or_delta ?
			    seg->feature_data[i][VP9_SEG_LVL_ALT_Q] :
			    (q + seg->feature_data[i][VP9_SEG_LVL_ALT_Q]);
			q = clamp(q, 0, 255);
		}
		hdr->dequant[i][0] = vp9_dc_qlookup[clamp(q + hdr->delta_q_y_dc, 0, 255)];
		hdr->dequant[i][1] = vp9_ac_qlookup[q];
		hdr->dequant[i][2] = vp9_dc_qlookup[clamp(q + hdr->delta_q_uv_dc, 0, 255)];
		hdr->dequant[i][3] = vp9_ac_qlookup[clamp(q + hdr->delta_q_uv_ac, 0, 255)];
	}

	hdr->comp_hdr_bytes = vp9_hw_raw_u(c, 16);
	if (!hdr->comp_hdr_bytes)
		return -EINVAL;

	/* Byte-align barrel shifter right onto the compressed header start */
	bits = vp9_hw_bits_count(c);
	pad = (8U - (bits & 7U)) & 7U;
	if (pad)
		(void)vp9_hw_raw_u(c, pad);
	hdr->uncomp_hdr_bytes = DIV_ROUND_UP(bits, 8U);

	return 0;
}

static void vp9_hw_set_uncompressed(struct mt6789_vdec_dev *dev,
				    const struct mt6789_vp9_ctx *v,
				    const struct vp9_frame_hdr *hdr)
{
	void __iomem *c = dev->core;
	const struct vp9_seg_state *seg = &v->seg;
	const struct vp9_lf_state *lf = &v->lf;
	u32 sb_w = (hdr->width + 63U) >> 6;
	u32 sb_h = (hdr->height + 63U) >> 6;
	bool is_inter = (hdr->frame_type != VP9_KEY_FRAME && !hdr->intra_only);
	u32 flags, seg_reg = 0;
	unsigned int i;

	vdec_vldtop_w(c, 0x070, hdr->width | (hdr->height << 16));
	vdec_vldtop_w(c, 0x068, (sb_w - 1U) | ((sb_h - 1U) << 16));
	vdec_vp9vld_w(c, 0x0a4, 1);

	flags = (is_inter ? BIT(0) : 0) |
		(hdr->intra_only ? BIT(1) : 0) |
		(hdr->lossless ? BIT(2) : 0) |
		(hdr->frame_parallel_decoding_mode ? BIT(3) : 0) |
		(hdr->error_resilient_mode ? BIT(4) : 0) |
		(seg->enabled ? BIT(8) : 0) |
		(seg->update_map ? BIT(9) : 0) |
		(seg->temporal_update ? BIT(10) : 0) |
		(((u32)hdr->interpolation_filter & 0x7U) << 24) |
		(hdr->allow_high_precision_mv ? BIT(31) : 0);
	vdec_vp9vld_w(c, 0x0a8, flags);

	/*
	 * VP9_VLD + 0xac:
	 *   [7:0]   = seg skip feature enable mask
	 *   [23:8]  = seg ref_frame value (2 bits per segment 0..7)
	 *   [31:24] = seg ref_frame feature enable mask
	 */
	for (i = 0; i < VP9_MAX_SEGMENTS; i++) {
		if (seg->feature_mask[i] & BIT(VP9_SEG_LVL_SKIP))
			seg_reg |= BIT(i);
		seg_reg |= ((u32)seg->feature_data[i][VP9_SEG_LVL_REF_FRAME] & 0x3U) <<
			   (8U + i * 2U);
		if (seg->feature_mask[i] & BIT(VP9_SEG_LVL_REF_FRAME))
			seg_reg |= BIT(24U + i);
	}
	vdec_vp9vld_w(c, 0x0ac, seg_reg);

	/* Loop filter config */
	vdec_pp_w(c, 0x0d8,
		  ((u32)lf->level << 16) |
		  ((u32)lf->sharpness << 8) |
		  (u32)lf->delta_enabled);
	if (lf->delta_enabled) {
		u32 ref_d = (u8)lf->ref_deltas[0] |
			    ((u32)(u8)lf->ref_deltas[1] << 8) |
			    ((u32)(u8)lf->ref_deltas[2] << 16) |
			    ((u32)(u8)lf->ref_deltas[3] << 24);
		u32 mode_d = (u8)lf->mode_deltas[0] |
			     ((u32)(u8)lf->mode_deltas[1] << 8);

		vdec_pp_w(c, 0x0dc, ref_d);
		vdec_pp_w(c, 0x0e0, mode_d);
	}

	if (seg->enabled) {
		u32 seg_lf_en = 0, seg_lf0 = 0, seg_lf1 = 0;

		for (i = 0; i < VP9_MAX_SEGMENTS; i++) {
			if (seg->feature_mask[i] & BIT(VP9_SEG_LVL_ALT_L)) {
				u8 v8 = (u8)(s8)seg->feature_data[i][VP9_SEG_LVL_ALT_L];

				seg_lf_en |= BIT(i);
				if (i < 4)
					seg_lf0 |= (u32)v8 << (i * 8U);
				else
					seg_lf1 |= (u32)v8 << ((i - 4U) * 8U);
			}
		}
		if (seg_lf_en)
			seg_lf_en |= ((u32)seg->abs_or_delta << 8);

		vdec_pp_w(c, 0x0e4, seg_lf_en);
		vdec_pp_w(c, 0x0e8, seg_lf0);
		vdec_pp_w(c, 0x0ec, seg_lf1);

		/* Segmentation map probs & DMA buffer */
		vdec_vp9vld_w(c, 0x1f0,
			      (u32)seg->tree_probs[0] |
			      ((u32)seg->tree_probs[1] << 8) |
			      ((u32)seg->tree_probs[2] << 16) |
			      ((u32)seg->tree_probs[3] << 24));
		vdec_vp9vld_w(c, 0x1f4,
			      (u32)seg->tree_probs[4] |
			      ((u32)seg->tree_probs[5] << 8) |
			      ((u32)seg->tree_probs[6] << 16));
		vdec_vp9vld_w(c, 0x1f8,
			      (u32)seg->pred_probs[0] |
			      ((u32)seg->pred_probs[1] << 8) |
			      ((u32)seg->pred_probs[2] << 16));
		vdec_vldtop_w(c, 0x118, (u32)v->seg_id_buf.dma);
		vdec_vldtop_w(c, 0x11c, (u32)v->seg_id_buf.dma);
	}

	if (hdr->lossless)
		vdec_pp_w(c, 0x9c0, 0x0e00);
}

static int vp9_parse_comp_header_hw(struct mt6789_vdec_dev *dev,
				    struct vp9_frame_hdr *hdr)
{
	void __iomem *c = dev->core;
	int ret;

	ret = vp9_hw_init_bool(c);
	if (ret)
		return ret;

	/* tx_mode */
	if (hdr->lossless) {
		hdr->tx_mode = 0;
	} else {
		hdr->tx_mode = vp9_hw_bool_lit(c, 2);
		if (hdr->tx_mode == 3)
			hdr->tx_mode += vp9_hw_bool_bit(c);
	}
	vdec_vp9vld_w(c, 0x0b4, hdr->tx_mode);

	if (hdr->tx_mode == VP9_TX_MODE_SELECT) {
		ret = vp9_hw_update_prob_cmd(c, BIT(0));
		if (ret)
			return ret;
	}

	/* coef_probs & skip_probs */
	ret = vp9_hw_update_prob_cmd(c, BIT(1));
	if (ret)
		return ret;
	ret = vp9_hw_update_prob_cmd(c, BIT(2));
	if (ret)
		return ret;

	if (hdr->frame_type == VP9_KEY_FRAME || hdr->intra_only) {
		hdr->ref_mode = VP9_REF_SINGLE;
		return 0;
	}

	/* inter_mode_probs */
	ret = vp9_hw_update_prob_cmd(c, BIT(3));
	if (ret)
		return ret;

	if (hdr->interpolation_filter == VP9_INTERP_SWITCHABLE) {
		ret = vp9_hw_update_prob_cmd(c, BIT(4));
		if (ret)
			return ret;
	}

	/* intra_inter_probs */
	ret = vp9_hw_update_prob_cmd(c, BIT(5));
	if (ret)
		return ret;

	/* compound prediction mode */
	if ((hdr->ref_sign_bias[1] != hdr->ref_sign_bias[2] ||
	     hdr->ref_sign_bias[1] != hdr->ref_sign_bias[3]) &&
	    vp9_hw_bool_bit(c)) {
		hdr->ref_mode = vp9_hw_bool_bit(c) ?
				VP9_REF_SELECT : VP9_REF_COMPOUND;

		if (hdr->ref_sign_bias[1] == hdr->ref_sign_bias[2]) {
			hdr->comp_fixed_ref = 3;
			hdr->comp_var_ref[0] = 1;
			hdr->comp_var_ref[1] = 2;
		} else if (hdr->ref_sign_bias[1] == hdr->ref_sign_bias[3]) {
			hdr->comp_fixed_ref = 2;
			hdr->comp_var_ref[0] = 1;
			hdr->comp_var_ref[1] = 3;
		} else {
			hdr->comp_fixed_ref = 1;
			hdr->comp_var_ref[0] = 2;
			hdr->comp_var_ref[1] = 3;
		}
	} else {
		hdr->ref_mode = VP9_REF_SINGLE;
	}

	if (hdr->ref_mode == VP9_REF_SELECT) {
		ret = vp9_hw_update_prob_cmd(c, BIT(6));
		if (ret)
			return ret;
	}
	if (hdr->ref_mode != VP9_REF_COMPOUND) {
		ret = vp9_hw_update_prob_cmd(c, BIT(7));
		if (ret)
			return ret;
	}
	if (hdr->ref_mode != VP9_REF_SINGLE) {
		ret = vp9_hw_update_prob_cmd(c, BIT(8));
		if (ret)
			return ret;
	}

	/* y_mode_probs, partition_probs, mvd_int, mvd_fp, [mvd_hp] */
	ret = vp9_hw_update_prob_cmd(c, BIT(9));
	if (ret)
		return ret;
	ret = vp9_hw_update_prob_cmd(c, BIT(10));
	if (ret)
		return ret;
	ret = vp9_hw_update_prob_cmd(c, BIT(11));
	if (ret)
		return ret;
	ret = vp9_hw_update_prob_cmd(c, BIT(12));
	if (ret)
		return ret;
	if (hdr->allow_high_precision_mv) {
		ret = vp9_hw_update_prob_cmd(c, BIT(13));
		if (ret)
			return ret;
	}

	return 0;
}

static void vp9_hw_set_pic_info(struct mt6789_vdec_ctx *ctx,
				struct mt6789_vp9_ctx *v,
				const struct vp9_frame_hdr *hdr,
				int cur_dpb)
{
	void __iomem *c = ctx->dev->core;
	const struct mt6789_vdec_dpb_buf *cur = &ctx->dpb[cur_dpb];
	const struct mt6789_vdec_dpb_buf *refs[VP9_REFS_PER_FRAME];
	bool frame_is_intra = (hdr->frame_type == VP9_KEY_FRAME || hdr->intra_only);
	bool use_prev_mv;
	u32 ref_cfg, mb_w, mb_h, val;
	unsigned int r;

	/* VP9_VLD + 0xb0: ref_mode, sign_bias, compound fixed/var refs */
	ref_cfg = (u32)hdr->ref_mode |
		  ((u32)hdr->comp_fixed_ref << 8) |
		  ((u32)hdr->ref_sign_bias[1] << 17) |
		  ((u32)hdr->ref_sign_bias[2] << 18) |
		  ((u32)hdr->ref_sign_bias[3] << 19) |
		  ((u32)hdr->comp_var_ref[0] << 24) |
		  ((u32)hdr->comp_var_ref[1] << 26);
	vdec_vp9vld_w(c, 0x0b0, ref_cfg);

	/* Temporal MV prediction enable (VP9 Spec 6.5.1) */
	use_prev_mv = v->have_decoded && !frame_is_intra &&
		      !hdr->error_resilient_mode &&
		      v->prev_frame_type != VP9_KEY_FRAME &&
		      !v->prev_intra_only && v->prev_show_frame &&
		      hdr->width == v->prev_width &&
		      hdr->height == v->prev_height;

	val = vdec_mv_r(c, 0x3c4);
	if (use_prev_mv)
		val |= BIT(0);
	else
		val &= ~BIT(0);
	vdec_mv_w(c, 0x3c4, val);

	vdec_mv_w(c, 0x3c0, (u32)(v->mv_buf.dma >> 4));
	vdec_mv_w(c, 0x20c, (u32)(v->mv_buf.dma >> 4));

	/* Reference DPB Y/C addresses */
	for (r = 0; r < VP9_REFS_PER_FRAME; r++) {
		int idx = frame_is_intra ? cur_dpb : v->ref_frame_map[hdr->ref_idx[r]];

		if (idx < 0 || idx >= (int)ctx->dpb_count)
			idx = cur_dpb;
		refs[r] = &ctx->dpb[idx];
	}
	vdec_mc_w(c, 0xd28, (u32)refs[0]->yuv.dma);
	vdec_mc_w(c, 0xd34, (u32)(refs[0]->yuv.dma + refs[0]->c_offset));
	vdec_mc_w(c, 0xd2c, (u32)refs[1]->yuv.dma);
	vdec_mc_w(c, 0xd38, (u32)(refs[1]->yuv.dma + refs[1]->c_offset));
	vdec_mc_w(c, 0xd30, (u32)refs[2]->yuv.dma);
	vdec_mc_w(c, 0xd3c, (u32)(refs[2]->yuv.dma + refs[2]->c_offset));

	/* Inter reference dimensions, scaling, pitch, and RRF block limits */
	if (hdr->frame_type != VP9_KEY_FRAME) {
		u32 scale_en[VP9_REFS_PER_FRAME];
		u32 rrf_w[VP9_REFS_PER_FRAME];
		u32 rrf_h[VP9_REFS_PER_FRAME];

		for (r = 0; r < VP9_REFS_PER_FRAME; r++)
			scale_en[r] = (refs[r]->width != hdr->width ||
				       refs[r]->height != hdr->height) ? 1U : 0U;

		vdec_mc_w(c, 0xd80,
			  (scale_en[0] << 8) | (scale_en[1] << 4) | scale_en[2]);

		for (r = 0; r < VP9_REFS_PER_FRAME; r++) {
			u32 rw = refs[r]->width;
			u32 rh = refs[r]->height;
			u32 pitch = ALIGN(rw, 64) >> 4;

			vdec_mc_w(c, 0xd4c + r * 4U, (rw << 16) | rh);

			if (scale_en[r]) {
				u32 x_scale = (rw << 14) / hdr->width;
				u32 y_scale = (rh << 14) / hdr->height;
				u32 x_step = x_scale >> 10;
				u32 y_step = y_scale >> 10;

				vdec_mc_w(c, 0xd40 + r * 4U,
					  (x_step << 16) | y_step);
				vdec_mc_w(c, 0xd58 + r * 8U, x_scale);
				vdec_mc_w(c, 0xd5c + r * 8U, y_scale);
				rrf_w[r] = (x_scale < 16401U) ? 4U : 3U;
				rrf_h[r] = (y_scale < 16401U) ? 4U : 3U;
			} else {
				rrf_w[r] = 7;
				rrf_h[r] = 7;
			}

			vdec_mc_w(c, 0xd70 + r * 4U, pitch);
		}

		vdec_mc_w(c, 0xd7c,
			  (rrf_w[0] << 24) | (rrf_w[1] << 20) |
			  (rrf_w[2] << 16) | (rrf_h[0] << 8) |
			  (rrf_h[1] << 4) | rrf_h[2]);
	}

	/* MC MI rows/cols: mi_rows in [15:0], mi_cols in [31:16] */
	vdec_mc_w(c, 0xd88, hdr->mi_rows | (hdr->mi_cols << 16));

	/* Post-processor MM21 output setup (64x64 superblock aligned) */
	mb_w = ALIGN(hdr->width, 64) >> 4;
	mb_h = ALIGN(hdr->height, 64) >> 4;
	vdec_mc_w(c, VDEC_MC_PP_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_Y_ADDR, (u32)(cur->yuv.dma >> 9));
	vdec_mc_w(c, VDEC_MC_PP_C_ADDR, (u32)((cur->yuv.dma + cur->c_offset) >> 8));
	vdec_mc_w(c, VDEC_MC_PP_MB_WIDTH, mb_w);
	vdec_mc_w(c, VDEC_MC_PP_FILTER_MODE, 3);
	vdec_mc_w(c, VDEC_MC_PP_OUT_ENABLE, 1);
	vdec_mc_w(c, VDEC_MC_PP_X_END, mb_w - 1U);
	vdec_mc_w(c, VDEC_MC_PP_Y_END, mb_h - 1U);
	vdec_pp_w(c, 0x0f0, hdr->width | (hdr->height << 16));

	/* SQT dequantization SRAM table (8 segments x {Y_dc/Y_ac, UV_dc/UV_ac}) */
	vdec_pp_w(c, 0x504, 1);
	for (r = 0; r < VP9_MAX_SEGMENTS; r++) {
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, r * 2U);
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA,
			   (u32)hdr->dequant[r][0] |
			   ((u32)hdr->dequant[r][1] << 16));
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_ADDR, r * 2U + 1U);
		vdec_vld_w(c, VDEC_VLD_Q_SRAM_DATA,
			   (u32)hdr->dequant[r][2] |
			   ((u32)hdr->dequant[r][3] << 16));
	}
	vdec_pp_w(c, 0x504, 0);

	/* Non-UFO mode & picture dimensions */
	vdec_mc_w(c, 0xa60, 0);
	vdec_mc_w(c, VDEC_MC_PIC_WIDTH, hdr->width);
	vdec_mc_w(c, VDEC_MC_PIC_HEIGHT, hdr->height);
}

static inline u32 vp9_tile_mi_offset(u32 idx, u32 mi_num, u32 log2)
{
	u32 sbs = (mi_num + 7U) >> 3;
	u32 off = ((idx * sbs) >> log2) << 3;

	return min(off, mi_num);
}

static int vp9_hw_set_tiles(struct mt6789_vdec_ctx *ctx,
			    struct mt6789_vp9_ctx *v,
			    const struct vp9_frame_hdr *hdr,
			    const u8 *frame_va, dma_addr_t frame_dma,
			    size_t frame_len)
{
	void __iomem *c = ctx->dev->core;
	u32 rows = 1U << hdr->tile_rows_log2;
	u32 cols = 1U << hdr->tile_cols_log2;
	u32 sb_h[VP9_MAX_TILE_ROWS];
	u32 sb_w[VP9_MAX_TILE_COLS];
	u32 actual_rows = 0, total_tiles;
	u32 off = hdr->uncomp_hdr_bytes + hdr->comp_hdr_bytes;
	u32 *tb = v->tile_buf.va;
	u32 r, col;

	if (off >= frame_len)
		return -EINVAL;

	/* Parse tile offsets and sizes in bitstream order */
	for (r = 0; r < rows; r++) {
		for (col = 0; col < cols; col++) {
			u32 tsz;

			if (r == rows - 1U && col == cols - 1U) {
				if (off >= frame_len)
					return -EINVAL;
				tsz = (u32)(frame_len - off);
			} else {
				const u8 *p;

				if (off + 4U > frame_len)
					return -EINVAL;
				p = frame_va + off;
				tsz = ((u32)p[0] << 24) | ((u32)p[1] << 16) |
				      ((u32)p[2] << 8) | (u32)p[3];
				off += 4U;
				if (off + tsz > frame_len)
					return -EINVAL;
			}
			v->tile_pa[r][col] = frame_dma + off;
			v->tile_sz[r][col] = tsz;
			off += tsz;
		}
	}

	/* Compute per-tile superblock heights & widths */
	for (r = 0; r < rows; r++) {
		u32 s = vp9_tile_mi_offset(r, hdr->mi_rows, hdr->tile_rows_log2);
		u32 e = vp9_tile_mi_offset(r + 1U, hdr->mi_rows, hdr->tile_rows_log2);

		sb_h[r] = (e - s + 7U) >> 3;
		if (sb_h[r])
			actual_rows++;
	}
	for (col = 0; col < cols; col++) {
		u32 s = vp9_tile_mi_offset(col, hdr->mi_cols, hdr->tile_cols_log2);
		u32 e = vp9_tile_mi_offset(col + 1U, hdr->mi_cols, hdr->tile_cols_log2);

		sb_w[col] = (e - s + 7U) >> 3;
	}
	if (!actual_rows)
		return -EINVAL;

	total_tiles = actual_rows << hdr->tile_cols_log2;

	vdec_vp9vld_w(c, 0x0c4, (cols - 1U) | ((actual_rows - 1U) << 16));
	vdec_vp9vld_w(c, 0x100, 0);

	for (r = 0; r < rows; r++) {
		if (!sb_h[r])
			continue;
		for (col = 0; col < cols; col++) {
			u32 pa = (u32)v->tile_pa[r][col];
			u32 tsz = v->tile_sz[r][col];
			u32 rel = (pa - (u32)frame_dma) & 0xfU;
			u32 w0 = (tsz + rel) << 3;
			u32 w1 = pa & ~0xfU;
			u32 w2 = (pa & 0xfU) << 3;
			u32 w3 = (((sb_h[r] - 1U) & 0x1ffU) << 6) |
				 ((sb_w[col] - 1U) & 0x3fU);

			if (total_tiles <= 8U) {
				vdec_vp9vld_w(c, 0x104, w0);
				vdec_vp9vld_w(c, 0x104, w1);
				vdec_vp9vld_w(c, 0x104, w2);
				vdec_vp9vld_w(c, 0x104, w3);
			} else {
				*tb++ = w0;
				*tb++ = w1;
				*tb++ = w2;
				*tb++ = w3;
			}
		}
	}

	vdec_vld_w(c, 0x140, 0x00100014U);
	vp9_bs2_w(c, 0x140, 0x00100014U);

	if (total_tiles > 8U) {
		dma_wmb();
		vdec_vldtop_w(c, 0x0b8, (u32)v->tile_buf.dma);
		vdec_vp9vld_w(c, 0x0bc, 0x00000111U);
	} else {
		vdec_vp9vld_w(c, 0x0bc, 0x00010111U);
	}

	return 0;
}

/* ---- Decode One VP9 Frame (Subframe) ---- */

static int vp9_decode_single_frame(struct mt6789_vdec_ctx *ctx,
				   struct mt6789_vp9_ctx *v,
				   const u8 *data, size_t size,
				   u64 timestamp)
{
	struct mt6789_vdec_dev *dev = ctx->dev;
	void __iomem *c = dev->core;
	struct vp9_frame_hdr *hdr = &v->hdr;
	struct vp9_sw_br br = { .data = data, .size = size };
	u32 marker, profile, show_existing, val;
	bool frame_is_intra;
	int cur_dpb, ret;
	unsigned int i;

	if (size < 2)
		return -EINVAL;

	/* Fast-path check for show_existing_frame (zero HW touch needed) */
	marker = vp9_sw_u(&br, 2);
	if (marker != 2)
		return -EINVAL;
	profile = vp9_sw_u(&br, 1);
	profile |= vp9_sw_u(&br, 1) << 1;
	if (profile == 3)
		profile += vp9_sw_u(&br, 1);
	if (profile != 0)
		return -EOPNOTSUPP;
	show_existing = vp9_sw_u(&br, 1);
	if (show_existing) {
		u32 map_idx = vp9_sw_u(&br, 3);
		int dpb_idx;

		if (br.err)
			return -EINVAL;
		dpb_idx = v->ref_frame_map[map_idx];
		if (dpb_idx < 0 || dpb_idx >= (int)ctx->dpb_count)
			return -EINVAL;
		return mt6789_vdec_queue_display(ctx, dpb_idx, timestamp, false);
	}

	/* Stage linear subframe in page-aligned DMA buffer with 2 KB zero tail */
	ret = mt6789_vdec_ensure_bs_buf(ctx, size);
	if (ret)
		return ret;
	memcpy(ctx->bs_buf.va, data, size);
	memset((u8 *)ctx->bs_buf.va + size, 0, 2048);
	dma_wmb();

	/* Reset VDEC HW & initialize barrel shifter */
	vp9_hw_reset(dev);
	ret = vp9_hw_init_barrel_shifter(dev, ctx->bs_buf.dma, size);
	if (ret)
		return ret;

	/* Parse uncompressed header using HW raw bitreader */
	ret = vp9_parse_uncomp_header_hw(ctx, v, hdr);
	if (ret)
		return ret;

	if (hdr->uncomp_hdr_bytes + hdr->comp_hdr_bytes > size)
		return -EINVAL;

	frame_is_intra = (hdr->frame_type == VP9_KEY_FRAME || hdr->intra_only);

	/* Ensure working buffers & 64x64-aligned MM21 DPB pool */
	ret = vp9_ensure_buffers(ctx, v, hdr->width, hdr->height,
				 hdr->frame_type == VP9_KEY_FRAME);
	if (ret)
		return ret;

	/* Zero seg_id map on past independence or frame size change */
	if (frame_is_intra || hdr->error_resilient_mode ||
	    hdr->width != v->prev_width || hdr->height != v->prev_height) {
		memset(v->seg_id_buf.va, 0, v->seg_id_buf.size);
		dma_wmb();
	}

	/* Acquire a free DPB slot and stamp its per-frame MM21 geometry */
	cur_dpb = mt6789_vdec_get_free_dpb(ctx);
	if (cur_dpb < 0)
		return -EBUSY;

	{
		u32 aw = ALIGN(hdr->width, 64);
		u32 ah = ALIGN(hdr->height, 64);
		u32 y_sz = aw * ah;

		ctx->dpb[cur_dpb].width = hdr->width;
		ctx->dpb[cur_dpb].height = hdr->height;
		ctx->dpb[cur_dpb].aligned_w = aw;
		ctx->dpb[cur_dpb].aligned_h = ah;
		ctx->dpb[cur_dpb].y_size = y_sz;
		ctx->dpb[cur_dpb].c_offset = y_sz;
		ctx->dpb[cur_dpb].timestamp = timestamp;
	}

	/* Program uncompressed header registers & load active context probs */
	vp9_hw_set_uncompressed(dev, v, hdr);
	vp9_hw_load_probs(c, &v->frame_contexts[hdr->frame_context_idx]);

	/* Parse compressed header (HW-accelerated probability delta updates) */
	vp9_hw_reset_bits_count(c);
	ret = vp9_parse_comp_header_hw(dev, hdr);
	if (ret)
		return ret;

	/* Program picture / MC / PP / SQT / tile registers */
	vp9_hw_set_pic_info(ctx, v, hdr, cur_dpb);
	ret = vp9_hw_set_tiles(ctx, v, hdr, ctx->bs_buf.va,
			       ctx->bs_buf.dma, size);
	if (ret)
		return ret;

	/* Clear HW symbol counts SRAM & configure seg prefetch */
	vdec_vp9vld_w(c, 0x1a8, 1);
	ret = readl_poll_timeout_atomic(c + VDEC_VP9_VLD_OFF + 0x1a8,
					val, !(val & BIT(0)), 1, VP9_POLL_US);
	if (ret)
		return ret;

	vdec_vldtop_w(c, 0x124,
		      (vdec_vldtop_r(c, 0x124) & 0xffff0000U) | 0x0010U);

	/* Trigger hardware decode (Vdec_Drv_VP9_Trigger_Dec) */
	if (hdr->width * hdr->height > 0x1fe000U) {
		vdec_misc_w(c, VDEC_MISC_DCM_CFG, 0x0030ff10U);
		vdec_misc_w(c, 0x1f0, 0x01d00fffU);
	}

	mt6789_vdec_arm_irq(dev);
	vdec_vp9vld_w(c, 0x0b8, 1);

	ret = mt6789_vdec_wait_irq(dev, MT6789_VDEC_IRQ_TIMEOUT_MS);
	if (ret) {
		dev_err(dev->dev,
			"VP9 decode timeout: %ux%u type=%u intra_only=%u tiles=%ux%u\n",
			hdr->width, hdr->height, hdr->frame_type,
			hdr->intra_only, 1U << hdr->tile_cols_log2,
			1U << hdr->tile_rows_log2);
		return ret;
	}

	/* Read back post-compressed-header probs and symbol counts via WDMA */
	if (hdr->refresh_frame_context) {
		const struct vp9_hw_probs *pre_fc =
			&v->frame_contexts[hdr->frame_context_idx];

		ret = vp9_hw_wdma_probs(c, v->prob_buf.dma);
		if (ret)
			return ret;

		if (hdr->error_resilient_mode ||
		    hdr->frame_parallel_decoding_mode) {
			memcpy(&v->frame_contexts[hdr->frame_context_idx],
			       v->prob_buf.va, sizeof(struct vp9_hw_probs));
		} else {
			const struct vp9_hw_counts *cnt = v->count_buf.va;
			u32 uf = (!frame_is_intra &&
				  v->prev_frame_type == VP9_KEY_FRAME) ?
				 128U : 112U;

			ret = vp9_hw_wdma_counts(c, v->count_buf.dma);
			if (ret)
				return ret;

			/*
			 * On intra frames, preserve post-compressed-header
			 * non-coef probs (tx/skip) from WDMA while adapting
			 * coef probs from pre_fc. On inter frames, backward
			 * adaptation merges counts with pre_fc (VP9 Spec 8.4).
			 */
			if (frame_is_intra) {
				memcpy(&v->scratch_probs, v->prob_buf.va,
				       sizeof(v->scratch_probs));
				vp9_adapt_coef_probs(&v->scratch_probs,
						     pre_fc, cnt, uf);
			} else {
				v->scratch_probs = *pre_fc;
				vp9_adapt_coef_probs(&v->scratch_probs,
						     pre_fc, cnt, uf);
				vp9_adapt_noncoef_probs(&v->scratch_probs,
							pre_fc, cnt, hdr);
			}

			v->frame_contexts[hdr->frame_context_idx] =
				v->scratch_probs;
		}
	}

	/* Update 8-slot reference frame map */
	for (i = 0; i < VP9_NUM_REF_FRAMES; i++) {
		if (hdr->refresh_frame_flags & BIT(i))
			v->ref_frame_map[i] = cur_dpb;
	}
	vp9_sync_dpb_ref_masks(ctx, v);

	/* Update previous-frame metadata */
	v->prev_width = hdr->width;
	v->prev_height = hdr->height;
	v->prev_frame_type = hdr->frame_type;
	v->prev_intra_only = hdr->intra_only;
	v->prev_show_frame = hdr->show_frame;
	v->have_decoded = true;

	/* Queue for CAPTURE delivery if visible */
	if (hdr->show_frame) {
		ret = mt6789_vdec_queue_display(ctx, cur_dpb, timestamp, false);
		if (ret)
			return ret;
	}

	return 0;
}

/* ---- V4L2 Codec Ops ---- */

static int vp9_init(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vp9_ctx *v;

	BUILD_BUG_ON(sizeof(struct vp9_hw_probs) != VP9_PROB_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct vp9_hw_counts) != VP9_COUNT_BUF_SIZE);

	v = kzalloc(sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;

	ctx->codec_priv = v;
	vp9_reset_state(ctx, v);
	return 0;
}

static void vp9_deinit(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vp9_ctx *v = ctx->codec_priv;

	if (!v)
		return;

	mt6789_vdec_free_dma(ctx->dev, &v->mv_buf);
	mt6789_vdec_free_dma(ctx->dev, &v->tile_buf);
	mt6789_vdec_free_dma(ctx->dev, &v->seg_id_buf);
	mt6789_vdec_free_dma(ctx->dev, &v->prob_buf);
	mt6789_vdec_free_dma(ctx->dev, &v->count_buf);
	kfree(v);
	ctx->codec_priv = NULL;
}

static int vp9_probe_single(const u8 *data, size_t size,
			    u32 *width, u32 *height)
{
	struct vp9_sw_br br = { .data = data, .size = size };
	u32 marker, profile, show_existing, frame_type, show_frame;
	u32 err_res, intra_only;

	if (size < 10)
		return -EAGAIN;

	marker = vp9_sw_u(&br, 2);
	if (marker != 2)
		return -EINVAL;

	profile = vp9_sw_u(&br, 1);
	profile |= vp9_sw_u(&br, 1) << 1;
	if (profile == 3)
		profile += vp9_sw_u(&br, 1);
	if (profile != 0)
		return -EOPNOTSUPP;

	show_existing = vp9_sw_u(&br, 1);
	if (show_existing)
		return -EAGAIN;

	frame_type = vp9_sw_u(&br, 1);
	show_frame = vp9_sw_u(&br, 1);
	err_res = vp9_sw_u(&br, 1);

	if (frame_type == VP9_KEY_FRAME) {
		if (vp9_sw_u(&br, 8) != 0x49 ||
		    vp9_sw_u(&br, 8) != 0x83 ||
		    vp9_sw_u(&br, 8) != 0x42)
			return -EINVAL;
		if (vp9_sw_u(&br, 3) == 7)
			return -EOPNOTSUPP;
		(void)vp9_sw_u(&br, 1);
		*width = vp9_sw_u(&br, 16) + 1U;
		*height = vp9_sw_u(&br, 16) + 1U;
	} else {
		intra_only = show_frame ? 0 : vp9_sw_u(&br, 1);
		if (!err_res)
			(void)vp9_sw_u(&br, 2);
		if (intra_only) {
			if (vp9_sw_u(&br, 8) != 0x49 ||
			    vp9_sw_u(&br, 8) != 0x83 ||
			    vp9_sw_u(&br, 8) != 0x42)
				return -EINVAL;
			(void)vp9_sw_u(&br, 8); /* refresh_frame_flags */
			*width = vp9_sw_u(&br, 16) + 1U;
			*height = vp9_sw_u(&br, 16) + 1U;
		} else {
			/* Inter frame: check if explicit size is carried */
			unsigned int i;

			(void)vp9_sw_u(&br, 8); /* refresh_frame_flags */
			for (i = 0; i < VP9_REFS_PER_FRAME; i++)
				(void)vp9_sw_u(&br, 4); /* ref_idx(3) + bias(1) */
			for (i = 0; i < VP9_REFS_PER_FRAME; i++) {
				if (vp9_sw_u(&br, 1))
					return -EAGAIN; /* Inherits ref size */
			}
			*width = vp9_sw_u(&br, 16) + 1U;
			*height = vp9_sw_u(&br, 16) + 1U;
		}
	}

	if (br.err || !*width || !*height ||
	    *width > MT6789_VDEC_MAX_W || *height > MT6789_VDEC_MAX_H)
		return -EINVAL;

	return 0;
}

static int vp9_probe_header(struct mt6789_vdec_ctx *ctx, const u8 *data,
			    size_t size, u32 *width, u32 *height, u32 *min_dpb)
{
	size_t offs[VP9_MAX_SUPERFRAME], lens[VP9_MAX_SUPERFRAME];
	unsigned int count, i;
	int ret;

	vp9_parse_superframe(data, size, offs, lens, &count);

	for (i = 0; i < count; i++) {
		ret = vp9_probe_single(data + offs[i], lens[i], width, height);
		if (ret == 0) {
			*min_dpb = 4;
			return 0;
		}
	}

	return -EAGAIN;
}

static int vp9_decode(struct mt6789_vdec_ctx *ctx, const u8 *data,
		      size_t size, u64 timestamp)
{
	struct mt6789_vp9_ctx *v = ctx->codec_priv;
	size_t offs[VP9_MAX_SUPERFRAME], lens[VP9_MAX_SUPERFRAME];
	unsigned int count, i;
	int ret;

	vp9_parse_superframe(data, size, offs, lens, &count);

	for (i = 0; i < count; i++) {
		ret = vp9_decode_single_frame(ctx, v, data + offs[i],
					      lens[i], timestamp);
		if (ret)
			return ret;
	}

	return 0;
}

static void vp9_flush(struct mt6789_vdec_ctx *ctx)
{
	/* VP9 emits frames immediately in display order; nothing buffered */
}

static void vp9_reset(struct mt6789_vdec_ctx *ctx)
{
	struct mt6789_vp9_ctx *v = ctx->codec_priv;

	if (v)
		vp9_reset_state(ctx, v);
}

const struct mt6789_vdec_ops mt6789_vdec_vp9_ops = {
	.init = vp9_init,
	.deinit = vp9_deinit,
	.probe_header = vp9_probe_header,
	.decode = vp9_decode,
	.flush = vp9_flush,
	.reset = vp9_reset,
};
