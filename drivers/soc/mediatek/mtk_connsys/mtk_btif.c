// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 BTIF + APDMA VFF Transport Driver
 *
 * Clean mainline platform driver for the AP-to-CONNSYS BTIF serial/DMA bridge
 * (btif@1100c000 + TX/RX APDMA VFF channels at 0x10217b00 / 0x10217b80).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include "mtk_connsys_internal.h"

/* AP BTIF registers (base 0x1100c000) */
#define BTIF_RBR		0x00
#define BTIF_THR		0x00
#define BTIF_IER		0x04
#define   BTIF_IER_RXFEN	BIT(0)
#define   BTIF_IER_TXEEN	BIT(1)
#define BTIF_IIR		0x08
#define   BTIF_IIR_NINT		BIT(0)
#define   BTIF_IIR_TX_EMPTY	BIT(1)
#define   BTIF_IIR_RX		BIT(2)
#define BTIF_FIFOCTRL		0x08
#define   BTIF_FIFO_CLR_RX	BIT(1)
#define   BTIF_FIFO_CLR_TX	BIT(2)
#define BTIF_FAKELCR		0x0C
#define BTIF_LSR		0x14
#define   BTIF_LSR_DR		BIT(0)
#define   BTIF_LSR_THRE		BIT(5)
#define   BTIF_LSR_TEMT		BIT(6)
#define BTIF_SLEEP_EN		0x48
#define BTIF_DMA_EN		0x4C
#define   BTIF_DMA_RX_EN	BIT(0)
#define   BTIF_DMA_TX_EN	BIT(1)
#define   BTIF_DMA_AUTORST_EN	BIT(2)
#define BTIF_RTOCNT		0x54
#define BTIF_TRI_LVL		0x60
#define   BTIF_TRI_LVL_VAL	((8 << 0) | (1 << 4)) /* TX=8, RX=1, LOOP=0 */
#define BTIF_WAK		0x64
#define   BTIF_WAK_BIT		BIT(0)
#define BTIF_HANDSHAKE		0x6C
#define   BTIF_HANDSHAKE_EN	BIT(0)

/* APDMA VFF channel registers (TX 0x10217b00, RX 0x10217b80) */
#define VFF_INT_FLAG		0x00
#define   VFF_TX_INT_FLAG	BIT(0)	/* W0C on TX! */
#define   VFF_RX_INT_THRE	BIT(0)	/* W1C on RX! */
#define   VFF_RX_INT_DONE	BIT(1)	/* W1C on RX! */
#define VFF_INT_EN		0x04
#define VFF_EN			0x08
#define VFF_RST			0x0C
#define   VFF_WARM_RST		BIT(0)
#define   VFF_HARD_RST		BIT(1)
#define VFF_STOP		0x10
#define VFF_FLUSH		0x14
#define VFF_ADDR		0x1C
#define VFF_LEN			0x24
#define VFF_THRE		0x28
#define VFF_WPT			0x2C
#define VFF_RPT			0x30
#define VFF_INT_BUF_SIZE	0x38
#define VFF_VALID_SIZE		0x3C
#define VFF_LEFT_SIZE		0x40
#define VFF_ADDR_H		0x54

#define VFF_PTR_MASK		0x0000FFFFU
#define VFF_WRAP_BIT		BIT(16)

#define BTIF_VFF_SIZE		8192U
#define BTIF_TX_THRE		(BTIF_VFF_SIZE - 7U)
#define BTIF_RX_THRE		1U

struct mtk_btif_dev {
	struct device *dev;
	void __iomem *base;
	void __iomem *tx_dma_base;
	void __iomem *rx_dma_base;

	int btif_irq;
	int tx_dma_irq;
	int rx_dma_irq;

	struct clk *clk_btif;
	struct clk *clk_apdma;

	u8 *tx_vff_virt;
	dma_addr_t tx_vff_dma;
	u8 *rx_vff_virt;
	dma_addr_t rx_vff_dma;

	bool use_dma;
	bool opened;
	bool clk_on;
	bool irqs_enabled;
	unsigned int tx_flush_cnt;

	spinlock_t tx_lock;
	spinlock_t rx_lock;
	struct mutex state_lock;

	mtk_btif_rx_cb_t rx_cb;
	void *rx_ctx;
};

static DEFINE_SPINLOCK(mtk_btif_global_lock);
static struct mtk_btif_dev *mtk_btif_global_dev;

struct mtk_btif_dev *mtk_btif_get(void)
{
	struct mtk_btif_dev *btif;
	unsigned long flags;

	spin_lock_irqsave(&mtk_btif_global_lock, flags);
	btif = mtk_btif_global_dev;
	if (btif)
		get_device(btif->dev);
	spin_unlock_irqrestore(&mtk_btif_global_lock, flags);

	return btif;
}

void mtk_btif_put(struct mtk_btif_dev *btif)
{
	if (btif)
		put_device(btif->dev);
}

static void mtk_btif_vff_reset(void __iomem *dma_base)
{
	u32 val;

	writel(0, dma_base + VFF_INT_EN);
	writel(VFF_WARM_RST, dma_base + VFF_RST);
	if (readl_poll_timeout_atomic(dma_base + VFF_EN, val,
				      !(val & BIT(0)), 100, 2000)) {
		writel(VFF_HARD_RST, dma_base + VFF_RST);
		udelay(100);
		writel(0, dma_base + VFF_RST);
	}
}

static void mtk_btif_hw_init_core(struct mtk_btif_dev *btif)
{
	u32 val;

	writel(0, btif->base + BTIF_FAKELCR);

	val = readl(btif->base + BTIF_HANDSHAKE);
	writel(val | BTIF_HANDSHAKE_EN, btif->base + BTIF_HANDSHAKE);

	/* Clear RX and TX FIFOs */
	writel(BTIF_FIFO_CLR_RX, btif->base + BTIF_FIFOCTRL);
	writel(0, btif->base + BTIF_FIFOCTRL);
	writel(BTIF_FIFO_CLR_TX, btif->base + BTIF_FIFOCTRL);
	writel(0, btif->base + BTIF_FIFOCTRL);

	/* TX trigger=8, RX trigger=1, loopback off */
	writel(BTIF_TRI_LVL_VAL, btif->base + BTIF_TRI_LVL);

	/* Disable DMA initially, enable autorst */
	val = readl(btif->base + BTIF_DMA_EN);
	val &= ~(BTIF_DMA_RX_EN | BTIF_DMA_TX_EN);
	val |= BTIF_DMA_AUTORST_EN;
	writel(val, btif->base + BTIF_DMA_EN);

	/* PIO IRQs: RX enable, TX empty disable */
	writel(BTIF_IER_RXFEN, btif->base + BTIF_IER);
}

static void mtk_btif_tx_dma_hw_init(struct mtk_btif_dev *btif)
{
	u32 val;

	mtk_btif_vff_reset(btif->tx_dma_base);

	writel(lower_32_bits(btif->tx_vff_dma), btif->tx_dma_base + VFF_ADDR);
	writel(upper_32_bits(btif->tx_vff_dma), btif->tx_dma_base + VFF_ADDR_H);
	writel(BTIF_VFF_SIZE, btif->tx_dma_base + VFF_LEN);
	writel(BTIF_TX_THRE, btif->tx_dma_base + VFF_THRE);
	writel(0, btif->tx_dma_base + VFF_WPT);
	writel(0, btif->tx_dma_base + VFF_RPT);
	btif->tx_flush_cnt = 0;

	/* TX VFF_INT_FLAG is W0C */
	val = readl(btif->tx_dma_base + VFF_INT_FLAG);
	writel(val & ~VFF_TX_INT_FLAG, btif->tx_dma_base + VFF_INT_FLAG);

	/* Keep TX IRQ masked until needed */
	writel(0, btif->tx_dma_base + VFF_INT_EN);
	writel(BIT(0), btif->tx_dma_base + VFF_EN);

	val = readl(btif->base + BTIF_DMA_EN);
	writel(val | BTIF_DMA_TX_EN, btif->base + BTIF_DMA_EN);
}

static void mtk_btif_rx_dma_hw_init(struct mtk_btif_dev *btif)
{
	u32 val;

	mtk_btif_vff_reset(btif->rx_dma_base);

	writel(lower_32_bits(btif->rx_vff_dma), btif->rx_dma_base + VFF_ADDR);
	writel(upper_32_bits(btif->rx_vff_dma), btif->rx_dma_base + VFF_ADDR_H);
	writel(BTIF_VFF_SIZE, btif->rx_dma_base + VFF_LEN);
	writel(BTIF_RX_THRE, btif->rx_dma_base + VFF_THRE);
	writel(0, btif->rx_dma_base + VFF_WPT);
	writel(0, btif->rx_dma_base + VFF_RPT);

	/* RX VFF_INT_FLAG is W1C */
	writel(VFF_RX_INT_THRE | VFF_RX_INT_DONE,
	       btif->rx_dma_base + VFF_INT_FLAG);
	writel(VFF_RX_INT_THRE | VFF_RX_INT_DONE,
	       btif->rx_dma_base + VFF_INT_EN);
	writel(BIT(0), btif->rx_dma_base + VFF_EN);

	val = readl(btif->base + BTIF_DMA_EN);
	writel(val | BTIF_DMA_RX_EN, btif->base + BTIF_DMA_EN);
}

static void mtk_btif_deliver_rx(struct mtk_btif_dev *btif, const u8 *buf,
				size_t len)
{
	mtk_btif_rx_cb_t cb = READ_ONCE(btif->rx_cb);
	void *ctx = READ_ONCE(btif->rx_ctx);

	if (cb && len > 0)
		cb(ctx, buf, len);
}

static irqreturn_t mtk_btif_pio_irq(int irq, void *data)
{
	struct mtk_btif_dev *btif = data;
	u8 tmp[64];
	size_t n = 0;
	u32 iir;

	iir = readl(btif->base + BTIF_IIR);
	if (iir & BTIF_IIR_NINT)
		return IRQ_NONE;

	spin_lock(&btif->rx_lock);
	while ((readl(btif->base + BTIF_LSR) & BTIF_LSR_DR) && n < sizeof(tmp))
		tmp[n++] = readl(btif->base + BTIF_RBR) & 0xFF;
	spin_unlock(&btif->rx_lock);

	if (n)
		mtk_btif_deliver_rx(btif, tmp, n);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_btif_tx_dma_irq(int irq, void *data)
{
	struct mtk_btif_dev *btif = data;
	u32 flag, vff_len, valid_size, left_len;
	unsigned long flags;

	spin_lock_irqsave(&btif->tx_lock, flags);
	if (!btif->clk_on || !btif->opened) {
		spin_unlock_irqrestore(&btif->tx_lock, flags);
		return IRQ_NONE;
	}

	/* TX VFF_INT_FLAG is W0C: always clear latched flag first */
	flag = readl(btif->tx_dma_base + VFF_INT_FLAG);
	writel(flag & ~VFF_TX_INT_FLAG, btif->tx_dma_base + VFF_INT_FLAG);

	vff_len = readl(btif->tx_dma_base + VFF_LEN);
	valid_size = readl(btif->tx_dma_base + VFF_VALID_SIZE);
	left_len = readl(btif->tx_dma_base + VFF_LEFT_SIZE);

	if (valid_size > 0 && valid_size < 8) {
		if (!(readl(btif->tx_dma_base + VFF_STOP) & BIT(0)))
			writel(BIT(0), btif->tx_dma_base + VFF_FLUSH);
		/* Flush drains trailing 1..7 bytes autonomously; mask IRQ now */
		writel(0, btif->tx_dma_base + VFF_INT_EN);
		btif->tx_flush_cnt = 0;
	} else if (vff_len == left_len || ++btif->tx_flush_cnt >= 16) {
		writel(0, btif->tx_dma_base + VFF_INT_EN);
		btif->tx_flush_cnt = 0;
	}
	spin_unlock_irqrestore(&btif->tx_lock, flags);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_btif_rx_dma_irq(int irq, void *data)
{
	struct mtk_btif_dev *btif = data;
	u32 flag, wpt, rpt, rpt_off, avail, chunk;
	unsigned long flags;
	int loops;

	spin_lock_irqsave(&btif->rx_lock, flags);
	if (!btif->clk_on || !btif->opened) {
		spin_unlock_irqrestore(&btif->rx_lock, flags);
		return IRQ_NONE;
	}

	writel(0, btif->rx_dma_base + VFF_INT_EN);
	flag = readl(btif->rx_dma_base + VFF_INT_FLAG);
	if (flag)
		writel(flag, btif->rx_dma_base + VFF_INT_FLAG); /* W1C */

	for (loops = 0; loops < 64; loops++) {
		avail = readl(btif->rx_dma_base + VFF_VALID_SIZE);
		if (!avail || avail > BTIF_VFF_SIZE)
			break;

		rpt = readl(btif->rx_dma_base + VFF_RPT);
		wpt = readl(btif->rx_dma_base + VFF_WPT);
		(void)wpt;
		rpt_off = rpt & VFF_PTR_MASK;
		if (rpt_off >= BTIF_VFF_SIZE)
			rpt_off = 0;

		dma_rmb();

		chunk = min_t(u32, avail, BTIF_VFF_SIZE - rpt_off);
		mtk_btif_deliver_rx(btif, btif->rx_vff_virt + rpt_off, chunk);

		rpt_off += chunk;
		if (rpt_off >= BTIF_VFF_SIZE) {
			rpt_off -= BTIF_VFF_SIZE;
			rpt ^= VFF_WRAP_BIT;
		}
		rpt = (rpt & VFF_WRAP_BIT) | rpt_off;
		writel(rpt, btif->rx_dma_base + VFF_RPT);
	}

	writel(VFF_RX_INT_THRE | VFF_RX_INT_DONE,
	       btif->rx_dma_base + VFF_INT_EN);
	spin_unlock_irqrestore(&btif->rx_lock, flags);

	return IRQ_HANDLED;
}

static int mtk_btif_write_dma(struct mtk_btif_dev *btif, const u8 *buf,
			      size_t len)
{
	unsigned long flags;
	size_t remain = len;
	const u8 *src = buf;
	int tries = 0;

	while (remain > 0) {
		u32 left, wpt, wpt_off, chunk, valid, val;

		spin_lock_irqsave(&btif->tx_lock, flags);
		if (!btif->clk_on || !btif->opened) {
			spin_unlock_irqrestore(&btif->tx_lock, flags);
			return -ENODEV;
		}

		/*
		 * Wait for any previous <8B flush to complete; APDMA HW clears
		 * VFF_EN automatically when a flush finishes, so re-enable it.
		 */
		if (readl(btif->tx_dma_base + VFF_FLUSH) & BIT(0)) {
			spin_unlock_irqrestore(&btif->tx_lock, flags);
			if (++tries > 200)
				return -ETIMEDOUT;
			udelay(50);
			continue;
		}

		/* Mask TX IRQ while updating VFF ring pointers */
		writel(0, btif->tx_dma_base + VFF_INT_EN);

		if (!(readl(btif->tx_dma_base + VFF_EN) & BIT(0)))
			writel(BIT(0), btif->tx_dma_base + VFF_EN);

		left = readl(btif->tx_dma_base + VFF_LEFT_SIZE);
		if (left == 0) {
			spin_unlock_irqrestore(&btif->tx_lock, flags);
			if (++tries > 500)
				return -ETIMEDOUT;
			udelay(50);
			continue;
		}

		chunk = min_t(u32, remain, left);
		wpt = readl(btif->tx_dma_base + VFF_WPT);
		wpt_off = wpt & VFF_PTR_MASK;
		if (wpt_off >= BTIF_VFF_SIZE)
			wpt_off = 0;

		if (wpt_off + chunk <= BTIF_VFF_SIZE) {
			memcpy(btif->tx_vff_virt + wpt_off, src, chunk);
			wpt_off += chunk;
			if (wpt_off == BTIF_VFF_SIZE) {
				wpt_off = 0;
				wpt ^= VFF_WRAP_BIT;
			}
		} else {
			u32 first = BTIF_VFF_SIZE - wpt_off;

			memcpy(btif->tx_vff_virt + wpt_off, src, first);
			memcpy(btif->tx_vff_virt, src + first, chunk - first);
			wpt_off = chunk - first;
			wpt ^= VFF_WRAP_BIT;
		}

		dma_wmb();
		wpt = (wpt & VFF_WRAP_BIT) | wpt_off;
		writel(wpt, btif->tx_dma_base + VFF_WPT);

		/*
		 * APDMA TX drains VFF in 8-byte bursts; flush immediately if
		 * <8 bytes remain, otherwise clear stale TX flag (W0C) and arm
		 * TX IRQ so trailing 1..7B left after 8B bursts get flushed.
		 */
		valid = readl(btif->tx_dma_base + VFF_VALID_SIZE);
		if (valid > 0 && valid < 8) {
			if (!readl_poll_timeout_atomic(btif->tx_dma_base + VFF_FLUSH,
						       val, !(val & BIT(0)),
						       5, 500))
				writel(BIT(0), btif->tx_dma_base + VFF_FLUSH);
		} else if (valid >= 8) {
			val = readl(btif->tx_dma_base + VFF_INT_FLAG);
			writel(val & ~VFF_TX_INT_FLAG,
			       btif->tx_dma_base + VFF_INT_FLAG);
			btif->tx_flush_cnt = 0;
			writel(BIT(0), btif->tx_dma_base + VFF_INT_EN);
		}

		spin_unlock_irqrestore(&btif->tx_lock, flags);

		src += chunk;
		remain -= chunk;
		tries = 0;
	}

	return len;
}

static int mtk_btif_write_pio(struct mtk_btif_dev *btif, const u8 *buf,
			      size_t len)
{
	size_t i;
	u32 lsr;

	for (i = 0; i < len; i++) {
		if (readl_poll_timeout(btif->base + BTIF_LSR, lsr,
				       lsr & (BTIF_LSR_THRE | BTIF_LSR_TEMT),
				       10, 50000))
			return -ETIMEDOUT;
		writel(buf[i], btif->base + BTIF_THR);
	}

	return len;
}

int mtk_btif_write(struct mtk_btif_dev *btif, const u8 *buf, size_t len)
{
	if (!btif || !buf || !len)
		return -EINVAL;

	if (btif->use_dma)
		return mtk_btif_write_dma(btif, buf, len);

	return mtk_btif_write_pio(btif, buf, len);
}

static void mtk_btif_irqs_enable(struct mtk_btif_dev *btif)
{
	if (btif->irqs_enabled)
		return;
	if (btif->use_dma) {
		enable_irq(btif->tx_dma_irq);
		enable_irq(btif->rx_dma_irq);
	} else {
		enable_irq(btif->btif_irq);
	}
	btif->irqs_enabled = true;
}

static void mtk_btif_irqs_disable(struct mtk_btif_dev *btif)
{
	if (!btif->irqs_enabled)
		return;
	if (btif->use_dma) {
		disable_irq(btif->rx_dma_irq);
		disable_irq(btif->tx_dma_irq);
	} else {
		disable_irq(btif->btif_irq);
	}
	btif->irqs_enabled = false;
}

int mtk_btif_open(struct mtk_btif_dev *btif, mtk_btif_rx_cb_t rx_cb, void *ctx)
{
	int ret;

	guard(mutex)(&btif->state_lock);
	if (btif->opened)
		return 0;

	ret = clk_prepare_enable(btif->clk_btif);
	if (ret)
		return ret;

	if (btif->use_dma) {
		ret = clk_prepare_enable(btif->clk_apdma);
		if (ret) {
			clk_disable_unprepare(btif->clk_btif);
			return ret;
		}
	}

	WRITE_ONCE(btif->rx_cb, rx_cb);
	WRITE_ONCE(btif->rx_ctx, ctx);
	btif->clk_on = true;
	btif->opened = true;

	mtk_btif_hw_init_core(btif);

	if (btif->use_dma) {
		writel(0, btif->base + BTIF_IER);
		mtk_btif_tx_dma_hw_init(btif);
		mtk_btif_rx_dma_hw_init(btif);
	}
	mtk_btif_irqs_enable(btif);

	return 0;
}

void mtk_btif_close(struct mtk_btif_dev *btif)
{
	unsigned long flags;

	guard(mutex)(&btif->state_lock);
	if (!btif->opened)
		return;

	mtk_btif_irqs_disable(btif);

	spin_lock_irqsave(&btif->rx_lock, flags);
	btif->opened = false;
	WRITE_ONCE(btif->rx_cb, NULL);
	WRITE_ONCE(btif->rx_ctx, NULL);
	spin_unlock_irqrestore(&btif->rx_lock, flags);

	if (btif->clk_on) {
		if (btif->use_dma) {
			writel(0, btif->rx_dma_base + VFF_INT_EN);
			writel(0, btif->tx_dma_base + VFF_INT_EN);
			writel(0, btif->rx_dma_base + VFF_EN);
			writel(0, btif->tx_dma_base + VFF_EN);
			clk_disable_unprepare(btif->clk_apdma);
		}
		writel(0, btif->base + BTIF_IER);
		clk_disable_unprepare(btif->clk_btif);
		btif->clk_on = false;
	}
}

int mtk_btif_enter_dpidle(struct mtk_btif_dev *btif)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);
	unsigned long flags;

	guard(mutex)(&btif->state_lock);
	if (!btif->opened || !btif->clk_on)
		return 0;

	/* Drain TX/RX pipelines before gating clocks */
	while (time_before(jiffies, deadline)) {
		bool tx_idle = (readl(btif->base + BTIF_LSR) & BTIF_LSR_TEMT) != 0;
		bool rx_idle = (readl(btif->base + BTIF_LSR) & BTIF_LSR_DR) == 0;

		if (btif->use_dma) {
			tx_idle = tx_idle &&
				  readl(btif->tx_dma_base + VFF_VALID_SIZE) == 0 &&
				  readl(btif->tx_dma_base + VFF_INT_BUF_SIZE) == 0 &&
				  !(readl(btif->tx_dma_base + VFF_FLUSH) & BIT(0));
			rx_idle = rx_idle &&
				  readl(btif->rx_dma_base + VFF_VALID_SIZE) == 0;
		}
		if (tx_idle && rx_idle)
			break;
		usleep_range(500, 1000);
	}

	/* Disable level-triggered BTIF/APDMA IRQs before gating clocks */
	mtk_btif_irqs_disable(btif);

	spin_lock_irqsave(&btif->rx_lock, flags);
	spin_lock(&btif->tx_lock);
	btif->clk_on = false;
	spin_unlock(&btif->tx_lock);
	spin_unlock_irqrestore(&btif->rx_lock, flags);

	if (btif->use_dma)
		clk_disable_unprepare(btif->clk_apdma);
	clk_disable_unprepare(btif->clk_btif);

	return 0;
}

int mtk_btif_exit_dpidle(struct mtk_btif_dev *btif)
{
	unsigned long flags;
	int ret;

	guard(mutex)(&btif->state_lock);
	if (!btif->opened || btif->clk_on)
		return 0;

	ret = clk_prepare_enable(btif->clk_btif);
	if (ret)
		return ret;

	if (btif->use_dma) {
		ret = clk_prepare_enable(btif->clk_apdma);
		if (ret) {
			clk_disable_unprepare(btif->clk_btif);
			return ret;
		}
		/* Re-initialize APDMA if deep idle reset channel state */
		if (!readl(btif->tx_dma_base + VFF_LEN) ||
		    !readl(btif->rx_dma_base + VFF_LEN) ||
		    !(readl(btif->rx_dma_base + VFF_EN) & BIT(0))) {
			mtk_btif_hw_init_core(btif);
			writel(0, btif->base + BTIF_IER);
			mtk_btif_tx_dma_hw_init(btif);
			mtk_btif_rx_dma_hw_init(btif);
		}
	}

	spin_lock_irqsave(&btif->rx_lock, flags);
	spin_lock(&btif->tx_lock);
	btif->clk_on = true;
	spin_unlock(&btif->tx_lock);
	spin_unlock_irqrestore(&btif->rx_lock, flags);

	mtk_btif_irqs_enable(btif);

	return 0;
}

int mtk_btif_wakeup_consys(struct mtk_btif_dev *btif)
{
	bool temp_clk = false;
	int ret;

	guard(mutex)(&btif->state_lock);
	if (!btif->clk_on) {
		ret = clk_prepare_enable(btif->clk_btif);
		if (ret)
			return ret;
		temp_clk = true;
	}

	/*
	 * Pulse AP BTIF_WAK (0x1100c064) low for >128 us (>4x 32 kHz RTC cycles),
	 * then high to raise the CONNSYS wakeup signal.
	 */
	writel(0, btif->base + BTIF_WAK);
	usleep_range(128, 160);
	writel(BTIF_WAK_BIT, btif->base + BTIF_WAK);

	if (temp_clk)
		clk_disable_unprepare(btif->clk_btif);

	return 0;
}

static int mtk_btif_probe(struct platform_device *pdev)
{
	struct mtk_btif_dev *btif;
	int ret;

	btif = devm_kzalloc(&pdev->dev, sizeof(*btif), GFP_KERNEL);
	if (!btif)
		return -ENOMEM;

	btif->dev = &pdev->dev;
	spin_lock_init(&btif->tx_lock);
	spin_lock_init(&btif->rx_lock);
	mutex_init(&btif->state_lock);

	btif->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(btif->base))
		return PTR_ERR(btif->base);

	btif->tx_dma_base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(btif->tx_dma_base))
		return PTR_ERR(btif->tx_dma_base);

	btif->rx_dma_base = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(btif->rx_dma_base))
		return PTR_ERR(btif->rx_dma_base);

	btif->btif_irq = platform_get_irq(pdev, 0);
	if (btif->btif_irq < 0)
		return btif->btif_irq;

	btif->tx_dma_irq = platform_get_irq(pdev, 1);
	if (btif->tx_dma_irq < 0)
		return btif->tx_dma_irq;

	btif->rx_dma_irq = platform_get_irq(pdev, 2);
	if (btif->rx_dma_irq < 0)
		return btif->rx_dma_irq;

	btif->clk_btif = devm_clk_get(&pdev->dev, "btifc");
	if (IS_ERR(btif->clk_btif))
		return PTR_ERR(btif->clk_btif);

	btif->clk_apdma = devm_clk_get(&pdev->dev, "apdmac");
	if (IS_ERR(btif->clk_apdma))
		return PTR_ERR(btif->clk_apdma);

	/*
	 * MT6789 APDMA VFF buffers must reside in 32-bit DMA space (matching
	 * OOT GFP_DMA32 allocation) so APDMA bursts do not cross 4 GiB.
	 */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (!ret) {
		btif->tx_vff_virt = dmam_alloc_coherent(&pdev->dev,
							BTIF_VFF_SIZE,
							&btif->tx_vff_dma,
							GFP_KERNEL | GFP_DMA32);
		btif->rx_vff_virt = dmam_alloc_coherent(&pdev->dev,
							BTIF_VFF_SIZE,
							&btif->rx_vff_dma,
							GFP_KERNEL | GFP_DMA32);
		if (btif->tx_vff_virt && btif->rx_vff_virt)
			btif->use_dma = true;
	}

	ret = devm_request_irq(&pdev->dev, btif->btif_irq, mtk_btif_pio_irq,
			       IRQF_NO_AUTOEN, "mtk-btif", btif);
	if (ret)
		return ret;

	ret = devm_request_irq(&pdev->dev, btif->tx_dma_irq,
			       mtk_btif_tx_dma_irq, IRQF_NO_AUTOEN,
			       "mtk-btif-tx-dma", btif);
	if (ret)
		return ret;

	ret = devm_request_irq(&pdev->dev, btif->rx_dma_irq,
			       mtk_btif_rx_dma_irq, IRQF_NO_AUTOEN,
			       "mtk-btif-rx-dma", btif);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, btif);

	scoped_guard(spinlock_irqsave, &mtk_btif_global_lock)
		mtk_btif_global_dev = btif;

	dev_info(&pdev->dev,
		 "MT6789 BTIF probed (mode=%s, vff=%uB, tx=%pad rx=%pad)\n",
		 btif->use_dma ? "apdma" : "pio", BTIF_VFF_SIZE,
		 &btif->tx_vff_dma, &btif->rx_vff_dma);
	return 0;
}

static void mtk_btif_remove(struct platform_device *pdev)
{
	struct mtk_btif_dev *btif = platform_get_drvdata(pdev);

	mtk_btif_close(btif);
	scoped_guard(spinlock_irqsave, &mtk_btif_global_lock) {
		if (mtk_btif_global_dev == btif)
			mtk_btif_global_dev = NULL;
	}
}

static const struct of_device_id mtk_btif_of_match[] = {
	{ .compatible = "mediatek,mt6789-btif" },
	{ .compatible = "mediatek,btif" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_btif_of_match);

struct platform_driver mtk_btif_driver = {
	.probe = mtk_btif_probe,
	.remove = mtk_btif_remove,
	.driver = {
		.name = "mtk-btif",
		.of_match_table = mtk_btif_of_match,
	},
};
