/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 VENC V4L2 M2M stateful encoder internal header.
 */

#ifndef _MT6789_VENC_H_
#define _MT6789_VENC_H_

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define MT6789_VENC_NAME		"mt6789-venc"

#define MT6789_VENC_MIN_W		64U
#define MT6789_VENC_MAX_W		2560U
#define MT6789_VENC_MIN_H		64U
#define MT6789_VENC_MAX_H		1440U
#define MT6789_VENC_DEF_W		1280U
#define MT6789_VENC_DEF_H		720U

#define MT6789_VENC_RCPU_CODE_SIZE	32832U /* 0x8040 */
#define MT6789_VENC_RCPU_INFO_SIZE	2048U  /* 0x0800 */
#define MT6789_VENC_FRRC_INFO_SIZE	2048U  /* 0x0800 */
#define MT6789_VENC_HDR_DMA_SIZE	4096U
#define MT6789_VENC_MAX_HDR_SIZE	512U

#define MT6789_VENC_FW_H264		"mediatek/mt6789/venc_h264_rcpu.bin"
#define MT6789_VENC_FW_HEVC_VBR		"mediatek/mt6789/venc_hevc_rcpu_vbr.bin"
#define MT6789_VENC_FW_HEVC_CBR		"mediatek/mt6789/venc_hevc_rcpu_cbr.bin"

#define MT6789_VENC_IRQ_TIMEOUT_MS	1000U

enum mt6789_venc_fmt_type {
	MT6789_FMT_OUTPUT,
	MT6789_FMT_CAPTURE,
};

struct mt6789_venc_fmt {
	u32 fourcc;
	enum mt6789_venc_fmt_type type;
	u8 num_planes;
	u8 scan_type;
	bool swap_uv;		/* true for YVU420 / YVU420M */
	bool is_3plane_yuv;
	bool is_contiguous;	/* single vb2 plane holding all Y/U/V data */
};

struct mt6789_venc_dma_buf {
	void *va;
	dma_addr_t dma;
	size_t size;
};

struct mt6789_venc_frame_in {
	dma_addr_t y_dma;
	dma_addr_t u_dma;
	dma_addr_t v_dma;
};

struct mt6789_venc_bs_out {
	void *va;
	dma_addr_t dma;
	size_t size;
	size_t bytesused;
	bool is_keyframe;
};

struct mt6789_venc_params {
	u32 bitrate;		/* bits/s */
	u32 bitrate_mode;	/* V4L2_MPEG_VIDEO_BITRATE_MODE_{VBR,CBR,CQ} */
	u32 gop_size;
	u32 header_mode;	/* SEPARATE / JOINED_WITH_1ST_FRAME */
	bool prepend_spspps;
	bool frame_rc_en;
	u32 fps_num;
	u32 fps_den;
	u32 const_qp;		/* for CQ mode */

	/* H.264 specific */
	u32 h264_profile;
	u32 h264_level;
	u32 h264_entropy;
	u32 h264_i_qp;
	u32 h264_p_qp;
	u32 h264_min_qp;
	u32 h264_max_qp;

	/* HEVC specific */
	u32 hevc_profile;
	u32 hevc_tier;
	u32 hevc_level;
	u32 hevc_i_qp;
	u32 hevc_p_qp;
	u32 hevc_min_qp;
	u32 hevc_max_qp;
};

struct mt6789_venc_dev {
	struct device *dev;
	void __iomem *base;
	int irq;
	struct clk_bulk_data *clks;
	int num_clks;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;

	struct mutex dev_mutex;		/* serializes ioctls/vb2 */
	struct mutex hw_mutex;		/* serializes hardware jobs */
	struct workqueue_struct *encode_wq;

	spinlock_t irq_lock;
	struct completion irq_done;
	u32 irq_status;
	u32 irq_wait_mask;

	/* Track which ctx currently owns HW state */
	struct mt6789_venc_ctx *last_ctx;
};

struct mt6789_venc_ctx {
	struct v4l2_fh fh;
	struct mt6789_venc_dev *dev;
	struct v4l2_ctrl_handler ctrl_handler;
	struct work_struct encode_work;

	/* Formats */
	const struct mt6789_venc_fmt *out_fmt;
	const struct mt6789_venc_fmt *cap_fmt;
	struct v4l2_pix_format_mplane out_pix;
	struct v4l2_pix_format_mplane cap_pix;
	struct v4l2_rect crop;

	struct mt6789_venc_params params;

	/* Stream state */
	bool bufs_allocated;
	bool hdr_ready;
	bool hdr_sent;
	bool force_keyframe;
	bool draining;
	bool eos_sent;
	u32 frame_idx;		/* total encoded frames in session */
	u32 gop_cnt;		/* frames since last IDR */
	u32 last_idr_idx;
	u32 idr_id;
	u32 out_seq;
	u32 cap_seq;

	/* HEVC SAO adaptive state */
	u32 hevc_sao_luma;
	u32 hevc_sao_chroma;
	bool hevc_seq_configured;

	/* Cached Annex-B parameter sets (SPS+PPS or VPS+SPS+PPS) */
	u8 hdr_data[MT6789_VENC_MAX_HDR_SIZE];
	size_t hdr_len;

	/* Per-context DMA working buffers */
	struct mt6789_venc_dma_buf rec_luma;
	struct mt6789_venc_dma_buf rec_chroma;
	struct mt6789_venc_dma_buf ref_luma;
	struct mt6789_venc_dma_buf ref_chroma;
	struct mt6789_venc_dma_buf mv1;
	struct mt6789_venc_dma_buf mv2;
	struct mt6789_venc_dma_buf rcpu_code;
	struct mt6789_venc_dma_buf rcpu_info;
	struct mt6789_venc_dma_buf frrc_info;
	struct mt6789_venc_dma_buf hdr_dma;
};

static inline void venc_write(struct mt6789_venc_dev *dev, u32 reg, u32 val)
{
	writel(val, dev->base + reg);
}

static inline u32 venc_read(struct mt6789_venc_dev *dev, u32 reg)
{
	return readl(dev->base + reg);
}

/* Shared hardware & buffer helpers (in mt6789_venc_drv.c) */
void mt6789_venc_hw_reset(struct mt6789_venc_dev *dev);
void mt6789_venc_hw_dump_debug(struct mt6789_venc_dev *dev, const char *tag,
			       const struct mt6789_venc_frame_in *in,
			       const struct mt6789_venc_bs_out *out);
int mt6789_venc_hw_trigger_wait(struct mt6789_venc_dev *dev, u32 irq_en,
				u32 hw_mode_sel, u32 trig, u32 wait_mask,
				u32 *status_out);
int mt6789_venc_alloc_dma(struct mt6789_venc_dev *dev,
			  struct mt6789_venc_dma_buf *buf, size_t size);
void mt6789_venc_free_dma(struct mt6789_venc_dev *dev,
			  struct mt6789_venc_dma_buf *buf);
int mt6789_venc_load_rcpu_fw(struct mt6789_venc_ctx *ctx, const char *fw_name);
u32 mt6789_venc_get_fps(const struct mt6789_venc_ctx *ctx);
u32 mt6789_venc_calc_uv_pitch_mb(const struct mt6789_venc_ctx *ctx);

/* H.264 codec backend (mt6789_venc_h264.c) */
int mt6789_venc_h264_init_stream(struct mt6789_venc_ctx *ctx);
void mt6789_venc_h264_deinit_stream(struct mt6789_venc_ctx *ctx);
int mt6789_venc_h264_build_headers(struct mt6789_venc_ctx *ctx);
int mt6789_venc_h264_encode_frame(struct mt6789_venc_ctx *ctx,
				  const struct mt6789_venc_frame_in *in,
				  struct mt6789_venc_bs_out *out,
				  bool prepend_hdr);

/* HEVC codec backend (mt6789_venc_hevc.c) */
int mt6789_venc_hevc_init_stream(struct mt6789_venc_ctx *ctx);
void mt6789_venc_hevc_deinit_stream(struct mt6789_venc_ctx *ctx);
int mt6789_venc_hevc_build_headers(struct mt6789_venc_ctx *ctx);
int mt6789_venc_hevc_encode_frame(struct mt6789_venc_ctx *ctx,
				  const struct mt6789_venc_frame_in *in,
				  struct mt6789_venc_bs_out *out,
				  bool prepend_hdr);

#endif /* _MT6789_VENC_H_ */
