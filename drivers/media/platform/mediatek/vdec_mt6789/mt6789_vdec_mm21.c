// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MM21 (16x32 luma / 16x16 chroma macroblock-tiled NV12) to
 * linear NV12/NV12M detiler for MT6789 VDEC.
 *
 * Each MM21 luma tile is 16x32 bytes (512 bytes, 32 linear rows of 16 bytes),
 * stored in raster order of tiles across ALIGN(w, 16) x ALIGN(h, 32).
 * Each MM21 chroma tile is 16x16 bytes (256 bytes, 16 linear rows of 16 bytes
 * of interleaved U,V pairs), stored in raster order matching the luma grid.
 */
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/types.h>

#include "mt6789_vdec.h"

static inline void copy_16bytes(u8 *dst, const u8 *src)
{
	u64 a, b;

	memcpy(&a, src, 8);
	memcpy(&b, src + 8, 8);
	memcpy(dst, &a, 8);
	memcpy(dst + 8, &b, 8);
}

void mt6789_vdec_mm21_to_nv12(const u8 *src_y, const u8 *src_uv,
			      u32 src_aligned_w, u32 src_aligned_h,
			      u8 *dst_y, u32 dst_y_stride,
			      u8 *dst_uv, u32 dst_uv_stride,
			      u32 copy_w, u32 copy_h)
{
	u32 tiles_x = src_aligned_w >> 4;
	u32 copy_tiles_x = min_t(u32, DIV_ROUND_UP(copy_w, 16), tiles_x);
	u32 full_tiles_x = copy_w >> 4;
	u32 rem_x = copy_w & 15;
	u32 ty, tx, r;

	/* Detile Y plane: 16x32 tiles */
	for (ty = 0; (ty << 5) < copy_h; ty++) {
		u32 y0 = ty << 5;
		u32 rows = min_t(u32, 32, copy_h - y0);
		const u8 *tile_row = src_y + (size_t)ty * tiles_x * 512;
		u8 *dst_band = dst_y + (size_t)y0 * dst_y_stride;

		for (tx = 0; tx < full_tiles_x; tx++) {
			const u8 *tile = tile_row + (size_t)tx * 512;
			u8 *d = dst_band + ((size_t)tx << 4);

			for (r = 0; r < rows; r++) {
				copy_16bytes(d, tile + (r << 4));
				d += dst_y_stride;
			}
		}

		if (rem_x && full_tiles_x < copy_tiles_x) {
			const u8 *tile = tile_row + (size_t)full_tiles_x * 512;
			u8 *d = dst_band + ((size_t)full_tiles_x << 4);

			for (r = 0; r < rows; r++) {
				memcpy(d, tile + (r << 4), rem_x);
				d += dst_y_stride;
			}
		}
	}

	/* Detile UV plane: 16x16 tiles (interleaved U,V bytes, height = copy_h/2) */
	{
		u32 uv_h = (copy_h + 1) >> 1;
		u32 uv_w = ALIGN(copy_w, 2);
		u32 uv_full_tiles_x = uv_w >> 4;
		u32 uv_rem_x = uv_w & 15;
		u32 uv_copy_tiles_x = min_t(u32, DIV_ROUND_UP(uv_w, 16), tiles_x);

		for (ty = 0; (ty << 4) < uv_h; ty++) {
			u32 y0 = ty << 4;
			u32 rows = min_t(u32, 16, uv_h - y0);
			const u8 *tile_row = src_uv + (size_t)ty * tiles_x * 256;
			u8 *dst_band = dst_uv + (size_t)y0 * dst_uv_stride;

			for (tx = 0; tx < uv_full_tiles_x; tx++) {
				const u8 *tile = tile_row + (size_t)tx * 256;
				u8 *d = dst_band + ((size_t)tx << 4);

				for (r = 0; r < rows; r++) {
					copy_16bytes(d, tile + (r << 4));
					d += dst_uv_stride;
				}
			}

			if (uv_rem_x && uv_full_tiles_x < uv_copy_tiles_x) {
				const u8 *tile = tile_row +
						 (size_t)uv_full_tiles_x * 256;
				u8 *d = dst_band + ((size_t)uv_full_tiles_x << 4);

				for (r = 0; r < rows; r++) {
					memcpy(d, tile + (r << 4), uv_rem_x);
					d += dst_uv_stride;
				}
			}
		}
	}
}
