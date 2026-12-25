/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 (Helio G99) V4L2 M2M stateful hardware video decoder driver.
 */
#ifndef _MT6789_VDEC_H_
#define _MT6789_VDEC_H_

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>

#define MT6789_VDEC_NAME		"mt6789-vdec"
#define MT6789_VDEC_MIN_W		16U
#define MT6789_VDEC_MIN_H		16U
#define MT6789_VDEC_MAX_W		2560U
#define MT6789_VDEC_MAX_H		1440U
#define MT6789_VDEC_DEF_W		1280U
#define MT6789_VDEC_DEF_H		720U
#define MT6789_VDEC_DEF_BS_SIZE		(2U * 1024U * 1024U)
#define MT6789_VDEC_IRQ_TIMEOUT_MS	1000U
#define MT6789_VDEC_MAX_DPB		20
#define MT6789_VDEC_OUT_RING_SIZE	32

struct mt6789_vdec_dev;
struct mt6789_vdec_ctx;

struct mt6789_vdec_dma_buf {
	void *va;
	dma_addr_t dma;
	size_t size;
	bool noncoherent;
};

struct mt6789_vdec_dpb_buf {
	struct mt6789_vdec_dma_buf yuv;
	u32 width;
	u32 height;
	u32 aligned_w;
	u32 aligned_h;
	u32 y_size;
	u32 c_offset;
	u64 timestamp;
	bool in_use;
	u32 display_cnt;
	u32 ref_mask;
	s32 poc;
};

struct mt6789_vdec_out_entry {
	int dpb_idx;
	u64 timestamp;
	bool error;
};

enum mt6789_vdec_fmt_type {
	MT6789_VDEC_FMT_OUTPUT = 0,
	MT6789_VDEC_FMT_CAPTURE = 1,
};

struct mt6789_vdec_ops {
	int (*init)(struct mt6789_vdec_ctx *ctx);
	void (*deinit)(struct mt6789_vdec_ctx *ctx);
	int (*probe_header)(struct mt6789_vdec_ctx *ctx, const u8 *data,
			    size_t size, u32 *width, u32 *height,
			    u32 *min_dpb);
	int (*decode)(struct mt6789_vdec_ctx *ctx, const u8 *data,
		      size_t size, u64 timestamp);
	void (*flush)(struct mt6789_vdec_ctx *ctx);
	void (*reset)(struct mt6789_vdec_ctx *ctx);
};

struct mt6789_vdec_fmt {
	u32 fourcc;
	enum mt6789_vdec_fmt_type type;
	u32 num_planes;
	u32 max_w;
	u32 max_h;
	const struct mt6789_vdec_ops *ops;
};

struct mt6789_vdec_dev {
	struct device *dev;
	void __iomem *core;
	void __iomem *soc_gcon;
	struct regmap *vdecsys;
	int irq;
	struct clk_bulk_data *clks;
	int num_clks;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct workqueue_struct *decode_wq;

	struct mutex dev_mutex;
	struct mutex hw_mutex;
	spinlock_t irq_lock;
	struct completion irq_done;
	bool irq_armed;
	u32 irq_status;
	struct mt6789_vdec_ctx *last_ctx;
};

struct mt6789_vdec_ctx {
	struct v4l2_fh fh;
	struct mt6789_vdec_dev *dev;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *min_cap_ctrl;
	struct work_struct decode_work;

	const struct mt6789_vdec_fmt *out_fmt;
	const struct mt6789_vdec_fmt *cap_fmt;
	struct v4l2_pix_format_mplane out_pix;
	struct v4l2_pix_format_mplane cap_pix;
	struct v4l2_rect crop;

	enum v4l2_colorspace colorspace;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quantization;
	enum v4l2_xfer_func xfer_func;

	/* Staging linear bitstream DMA buffer (with 2 KB zero tail) */
	struct mt6789_vdec_dma_buf bs_buf;

	/* Internal MM21 DPB pool owned by kernel */
	struct mt6789_vdec_dpb_buf dpb[MT6789_VDEC_MAX_DPB];
	u32 dpb_count;
	u32 dpb_w;
	u32 dpb_h;

	/* FIFO of decoded DPB frames awaiting delivery to CAPTURE buffers */
	struct mt6789_vdec_out_entry out_ring[MT6789_VDEC_OUT_RING_SIZE];
	u32 out_head;
	u32 out_tail;
	u32 out_count;

	/* Codec-private state */
	void *codec_priv;
	bool codec_inited;

	/* Stateful decoder lifecycle flags */
	bool header_parsed;
	bool drc_pending;
	bool draining;
	bool flushed;
	bool eos_sent;
	u32 out_seq;
	u32 cap_seq;
};

/* Shared core helpers (mt6789_vdec_drv.c) */
int mt6789_vdec_alloc_dma(struct mt6789_vdec_dev *dev,
			  struct mt6789_vdec_dma_buf *buf, size_t size,
			  bool noncoherent);
void mt6789_vdec_free_dma(struct mt6789_vdec_dev *dev,
			  struct mt6789_vdec_dma_buf *buf);
int mt6789_vdec_ensure_bs_buf(struct mt6789_vdec_ctx *ctx, size_t payload_size);
int mt6789_vdec_ensure_dpb(struct mt6789_vdec_ctx *ctx, u32 count,
			   u32 width, u32 height);
void mt6789_vdec_free_dpb(struct mt6789_vdec_ctx *ctx);
int mt6789_vdec_get_free_dpb(struct mt6789_vdec_ctx *ctx);
int mt6789_vdec_queue_display(struct mt6789_vdec_ctx *ctx, int dpb_idx,
			      u64 timestamp, bool error);

void mt6789_vdec_gcon_write(struct mt6789_vdec_dev *dev, u32 reg, u32 val);
void mt6789_vdec_socgcon_write(struct mt6789_vdec_dev *dev, u32 reg, u32 val);
void mt6789_vdec_arm_irq(struct mt6789_vdec_dev *dev);
int mt6789_vdec_wait_irq(struct mt6789_vdec_dev *dev, u32 timeout_ms);

/* MM21 16x32 tiled -> linear NV12/NV12M detiler (mt6789_vdec_mm21.c) */
void mt6789_vdec_mm21_to_nv12(const u8 *src_y, const u8 *src_uv,
			      u32 src_aligned_w, u32 src_aligned_h,
			      u8 *dst_y, u32 dst_y_stride,
			      u8 *dst_uv, u32 dst_uv_stride,
			      u32 copy_w, u32 copy_h);

/* Codec backends */
extern const struct mt6789_vdec_ops mt6789_vdec_h264_ops;
extern const struct mt6789_vdec_ops mt6789_vdec_hevc_ops;
extern const struct mt6789_vdec_ops mt6789_vdec_vp9_ops;
extern const struct mt6789_vdec_ops mt6789_vdec_vp8_ops;

#endif /* _MT6789_VDEC_H_ */
