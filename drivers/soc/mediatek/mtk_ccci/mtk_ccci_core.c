// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CCCI cellular modem core driver (Phase 5.2: LK pre-load
 * verification, EL3 SiP SMC boot handshake, CCIF0 mailbox, MD WDT IRQ,
 * and HS1/HS2 runtime feature negotiation).
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/arm-smccc.h>
#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/printk.h>
#include <linux/random.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>

#include <linux/soc/mediatek/mtk_ccci.h>

static DEFINE_SPINLOCK(mtk_ccci_global_lock);
static struct mtk_ccci_dev *mtk_ccci_global_dev;
static ATOMIC_NOTIFIER_HEAD(mtk_ccci_state_notifiers);

static void mtk_ccci_set_state(struct mtk_ccci_dev *ccci,
			       enum mtk_ccci_state state)
{
	WRITE_ONCE(ccci->state, state);
	atomic_notifier_call_chain(&mtk_ccci_state_notifiers, state, ccci);
}

enum mtk_ccci_state mtk_ccci_get_md_state(void)
{
	unsigned long flags;
	enum mtk_ccci_state state = MTK_CCCI_STATE_INIT;

	spin_lock_irqsave(&mtk_ccci_global_lock, flags);
	if (mtk_ccci_global_dev)
		state = READ_ONCE(mtk_ccci_global_dev->state);
	spin_unlock_irqrestore(&mtk_ccci_global_lock, flags);

	return state;
}
EXPORT_SYMBOL_GPL(mtk_ccci_get_md_state);

int mtk_ccci_register_state_notifier(struct notifier_block *nb)
{
	return atomic_notifier_chain_register(&mtk_ccci_state_notifiers, nb);
}
EXPORT_SYMBOL_GPL(mtk_ccci_register_state_notifier);

int mtk_ccci_unregister_state_notifier(struct notifier_block *nb)
{
	return atomic_notifier_chain_unregister(&mtk_ccci_state_notifiers, nb);
}
EXPORT_SYMBOL_GPL(mtk_ccci_unregister_state_notifier);

int mtk_ccci_get_consys_smem(phys_addr_t *phys, size_t *size)
{
	unsigned long flags;
	int ret = -ENODEV;

	if (!phys || !size)
		return -EINVAL;

	spin_lock_irqsave(&mtk_ccci_global_lock, flags);
	if (mtk_ccci_global_dev &&
	    mtk_ccci_global_dev->c_smem_phys &&
	    mtk_ccci_global_dev->smem.consys.size) {
		*phys = mtk_ccci_global_dev->c_smem_phys +
			mtk_ccci_global_dev->smem.consys.ap_off;
		*size = mtk_ccci_global_dev->smem.consys.size;
		ret = 0;
	}
	spin_unlock_irqrestore(&mtk_ccci_global_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_ccci_get_consys_smem);

/* Gen95 (MT6789 / MT6295M) CCIF0 normal and exception ringbuffer sizes */
static const u32 mtk_ccif_rx_sz[MTK_CCIF_QUEUE_NUM] = {
	80 * 1024, 80 * 1024, 40 * 1024, 80 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024,  0 * 1024,
	 8 * 1024,  0 * 1024,  0 * 1024,  0 * 1024,
	 0 * 1024,  0 * 1024,  0 * 1024,  0 * 1024,
};

static const u32 mtk_ccif_tx_sz[MTK_CCIF_QUEUE_NUM] = {
	128 * 1024, 40 * 1024,  8 * 1024, 40 * 1024,
	 20 * 1024, 20 * 1024, 64 * 1024,  0 * 1024,
	  8 * 1024,  0 * 1024,  0 * 1024,  0 * 1024,
	  0 * 1024,  0 * 1024,  0 * 1024,  0 * 1024,
};

static const u32 mtk_ccif_exp_sz[MTK_CCIF_QUEUE_NUM] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0,
	 0,         0,        8 * 1024, 0,
	 0,         0,        0,        0,
	 0,         0,        0,        0,
};

struct mtk_ccb_cfg {
	u32 dl_page_size;
	u32 ul_page_size;
	u32 dl_buff_size;
	u32 ul_buff_size;
};

/*
 * Gen95 (MT6789) CCB channel table: 20 entries (18 DHL + 1 MD_MONITOR +
 * 1 META) totaling 0x17c000 B in SMEM_USER_CCB_DATA.
 */
static const struct mtk_ccb_cfg mtk_ccb_configs[] = {
	{  1024,  1024,  32768,  32768 }, /* [ 0] DHL Ctrl */
	{ 20480,   128, 122880,    128 }, /* [ 1] DHL Exception */
	{   512,  1024,  36864,  32768 }, /* [ 2] DHL PS */
	{   512,   128,  32768,    128 }, /* [ 3] DHL HWLOGGER1 */
	{   512,   128,  32768,    128 }, /* [ 4] DHL HWLOGGER2 */
	{   512,   128, 131072,    128 }, /* [ 5] DHL HWLOGGER3 */
	{   128,   128,    128,    128 }, /* [ 6] DHL dummy */
	{   128,   128,    128,    128 }, /* [ 7] DHL dummy */
	{   128,   128,    128,    128 }, /* [ 8] DHL dummy */
	{   128,   128,    128,    128 }, /* [ 9] DHL dummy */
	{   128,   128,    128,    128 }, /* [10] DHL dummy */
	{   128,   128,    128,    128 }, /* [11] DHL dummy */
	{   128,   128,    128,    128 }, /* [12] DHL dummy */
	{   128,   128,    128,    128 }, /* [13] DHL dummy */
	{   128,   128,    128,    128 }, /* [14] DHL dummy */
	{   128,   128,    128,    128 }, /* [15] DHL dummy */
	{   128,   128,    128,    128 }, /* [16] DHL dummy */
	{   128,   128,    640,    128 }, /* [17] DHL dummy padding */
	{   512,  1024,  16384,  16384 }, /* [18] MD_MONITOR */
	{ 66560, 66560, 532480, 532480 }, /* [19] META */
};

static const char *const mtk_ccci_state_names[] = {
	[MTK_CCCI_STATE_INIT]		= "init",
	[MTK_CCCI_STATE_PARKED]		= "parked",
	[MTK_CCCI_STATE_BOOTING]	= "booting",
	[MTK_CCCI_STATE_HS1_DONE]	= "hs1_done",
	[MTK_CCCI_STATE_READY]		= "ready",
	[MTK_CCCI_STATE_EXCEPTION]	= "exception",
	[MTK_CCCI_STATE_FAILED]		= "failed",
};

static int mtk_ccci_smc(u32 req_id, u32 sub_op, u32 arg,
			struct arm_smccc_res *res)
{
	long smc_ret;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, req_id, sub_op, arg,
		      0, 0, 0, 0, res);
	smc_ret = (long)res->a0;
	if (smc_ret == SMCCC_RET_NOT_SUPPORTED)
		return -EOPNOTSUPP;
	if (smc_ret < 0)
		return -EACCES;

	return 0;
}

static void mtk_ccci_peek_md1rom(struct mtk_ccci_dev *ccci)
{
	void __iomem *md_va;
	phys_addr_t dsp_phys = ccci->md_img_phys + 0x07200000;

	md_va = ioremap_wc(ccci->md_img_phys, 0x20);
	if (md_va) {
		u32 w0 = readl(md_va + 0x0);
		u32 w1 = readl(md_va + 0x4);
		u32 w2 = readl(md_va + 0x8);
		u32 w3 = readl(md_va + 0xc);

		dev_dbg(ccci->dev, "md1rom @ %pa: %08x %08x %08x %08x\n",
			&ccci->md_img_phys, w0, w1, w2, w3);
		if (w0 == 0 || w0 == 0xffffffff)
			dev_warn(ccci->dev,
				 "md1rom unreadable (EMI MPU may still be locked)\n");
		iounmap(md_va);
	}

	md_va = ioremap_wc(dsp_phys, 0x20);
	if (md_va) {
		dev_dbg(ccci->dev, "md1dsp @ %pa: %08x %08x %08x %08x\n",
			&dsp_phys,
			readl(md_va + 0x0), readl(md_va + 0x4),
			readl(md_va + 0x8), readl(md_va + 0xc));
		iounmap(md_va);
	}
}

static void mtk_ccif_read_sram(struct mtk_ccci_dev *ccci, u32 off,
			       void *dst, u32 len)
{
	u32 *out = dst;
	u32 i;

	for (i = 0; i < len / 4; i++)
		out[i] = readl(ccci->ccif_ap_base + APCCIF_CHDATA + off + i * 4);
}

static void mtk_ccif_write_sram(struct mtk_ccci_dev *ccci, u32 off,
				const void *src, u32 len)
{
	const u32 *in = src;
	u32 i;

	for (i = 0; i < len / 4; i++)
		writel(in[i], ccci->ccif_ap_base + APCCIF_CHDATA + off + i * 4);
	/* Ensure CCIF SRAM payload writes complete before ringing doorbell */
	wmb();
}

static void mtk_ccif_hw_reset(struct mtk_ccci_dev *ccci)
{
	u32 i;

	if (ccci->infracfg && ccci->ccif_hw_reset_ver == 0) {
		regmap_write(ccci->infracfg, MTK_INFRA_AO_RST3_SET,
			     MTK_INFRA_RST3_CCIF0_BIT);
		usleep_range(10, 20);
		regmap_write(ccci->infracfg, MTK_INFRA_AO_RST3_CLR,
			     MTK_INFRA_RST3_CCIF0_BIT);
	}

	for (i = 0; i < ccci->ccif_sram_size; i += 4) {
		writel(0, ccci->ccif_ap_base + APCCIF_CHDATA + i);
		writel(0, ccci->ccif_md_base + APCCIF_CHDATA + i);
	}

	/* Write Gen95 bootup trace / MDSS_DBG footer at tail of CCIF0 SRAM */
	writel(MTK_CCIF_RTBN_MAGIC,
	       ccci->ccif_ap_base + APCCIF_CHDATA + ccci->ccif_sram_size - 12);
	writel(ccci->smem.mdss_dbg.md_addr,
	       ccci->ccif_ap_base + APCCIF_CHDATA + ccci->ccif_sram_size - 8);
	writel(ccci->smem.mdss_dbg.size,
	       ccci->ccif_ap_base + APCCIF_CHDATA + ccci->ccif_sram_size - 4);

	writel(0xffffffff, ccci->ccif_ap_base + APCCIF_ACK);
	memset(ccci->tx_seq, 0, sizeof(ccci->tx_seq));
	/* Ensure CCIF0 HW reset and SRAM footer complete before MD boot */
	wmb();

	dev_dbg(ccci->dev, "CCIF0 reset: irq0_mask=0x%08x irq1_mask=0x%08x\n",
		readl(ccci->ccif_ap_base + APCCIF_IRQ0_MASK),
		readl(ccci->ccif_ap_base + APCCIF_IRQ1_MASK));
}

static void mtk_ccci_dump_timeout_state(struct mtk_ccci_dev *ccci)
{
	u32 off, w0, w1, w2, w3;

	dev_err(ccci->dev,
		"AP_CCIF0: con=0x%x busy=0x%x start=0x%x rch=0x%x irq0m=0x%x irq1m=0x%x\n",
		readl(ccci->ccif_ap_base + APCCIF_CON),
		readl(ccci->ccif_ap_base + APCCIF_BUSY),
		readl(ccci->ccif_ap_base + APCCIF_START),
		readl(ccci->ccif_ap_base + APCCIF_RCHNUM),
		readl(ccci->ccif_ap_base + APCCIF_IRQ0_MASK),
		readl(ccci->ccif_ap_base + APCCIF_IRQ1_MASK));
	dev_err(ccci->dev,
		"MD_CCIF0: con=0x%x busy=0x%x start=0x%x rch=0x%x\n",
		readl(ccci->ccif_md_base + APCCIF_CON),
		readl(ccci->ccif_md_base + APCCIF_BUSY),
		readl(ccci->ccif_md_base + APCCIF_START),
		readl(ccci->ccif_md_base + APCCIF_RCHNUM));

	for (off = 0; off < ccci->ccif_sram_size; off += 16) {
		w0 = readl(ccci->ccif_ap_base + APCCIF_CHDATA + off);
		w1 = readl(ccci->ccif_ap_base + APCCIF_CHDATA + off + 4);
		w2 = readl(ccci->ccif_ap_base + APCCIF_CHDATA + off + 8);
		w3 = readl(ccci->ccif_ap_base + APCCIF_CHDATA + off + 12);
		if (w0 || w1 || w2 || w3)
			dev_err(ccci->dev, "CCIF_SRAM[+0x%03x]: %08x %08x %08x %08x\n",
				off, w0, w1, w2, w3);
	}

	w0 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off);
	w1 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + 4);
	w2 = readl(ccci->nc_smem_virt + ccci->smem.mdss_dbg.ap_off);
	w3 = readl(ccci->nc_smem_virt + ccci->smem.mdss_dbg.ap_off + 4);
	if (w0 || w1 || w2 || w3)
		dev_err(ccci->dev, "SMEM_DBG: mdccci=%08x %08x mdss=%08x %08x\n",
			w0, w1, w2, w3);
}

static int mtk_ccif_ring_doorbell(struct mtk_ccci_dev *ccci, u32 ch)
{
	unsigned long flags;
	u32 busy;

	spin_lock_irqsave(&ccci->ccif_lock, flags);
	busy = readl(ccci->ccif_ap_base + APCCIF_BUSY);
	if (busy & BIT(ch)) {
		spin_unlock_irqrestore(&ccci->ccif_lock, flags);
		return -EBUSY;
	}
	writel(BIT(ch), ccci->ccif_ap_base + APCCIF_BUSY);
	writel(ch, ccci->ccif_ap_base + APCCIF_TCHNUM);
	/* Ensure doorbell write is posted before releasing lock */
	wmb();
	spin_unlock_irqrestore(&ccci->ccif_lock, flags);
	return 0;
}

int mtk_ccci_tx_send(struct mtk_ccci_dev *ccci, u32 q, void *buf, u32 len)
{
	struct mtk_ccci_header *hdr = buf;
	unsigned long flags;
	bool assert_bit;
	u16 seq;
	int ret, db_ret;

	if (q >= MTK_CCIF_QUEUE_NUM || !buf || len < sizeof(*hdr) ||
	    hdr->channel >= MTK_CCCI_MAX_CH)
		return -EINVAL;

	spin_lock_irqsave(&ccci->tx_lock, flags);

	seq = ccci->tx_seq[hdr->channel]++ & MTK_CCCI_SEQ_MASK;
	assert_bit = true;
	if ((hdr->channel == CCCI_CH_RPC_TX || hdr->channel == CCCI_CH_FS_TX) &&
	    READ_ONCE(ccci->state) != MTK_CCCI_STATE_HS1_DONE)
		assert_bit = false;
	hdr->seq_assert = FIELD_PREP(MTK_CCCI_SEQ_MASK, seq) |
			  (assert_bit ? MTK_CCCI_ASSERT_BIT : 0);

	ret = mtk_ccci_rb_write(&ccci->rb_normal[q], buf, len);
	if (ret != len) {
		spin_unlock_irqrestore(&ccci->tx_lock, flags);
		return ret < 0 ? ret : -EIO;
	}

	db_ret = mtk_ccif_ring_doorbell(ccci, q);
	spin_unlock_irqrestore(&ccci->tx_lock, flags);

	/*
	 * If APCCIF_BUSY is already set for queue q, MD already has a pending
	 * doorbell interrupt and will drain all queued ringbuffer packets.
	 */
	if (db_ret && db_ret != -EBUSY)
		return db_ret;

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccci_tx_send);

void mtk_ccci_register_wwan_ops(struct mtk_ccci_dev *ccci,
				const struct mtk_ccci_wwan_ops *ops)
{
	guard(mutex)(&ccci->wwan_lock);
	rcu_assign_pointer(ccci->wwan_ops, ops);
}
EXPORT_SYMBOL_GPL(mtk_ccci_register_wwan_ops);

void mtk_ccci_unregister_wwan_ops(struct mtk_ccci_dev *ccci)
{
	scoped_guard(mutex, &ccci->wwan_lock)
		rcu_assign_pointer(ccci->wwan_ops, NULL);
	synchronize_rcu();
}
EXPORT_SYMBOL_GPL(mtk_ccci_unregister_wwan_ops);

static void mtk_ccci_wwan_aux_release(struct device *dev)
{
	struct auxiliary_device *adev = to_auxiliary_dev(dev);
	struct mtk_ccci_aux_dev *aux =
		container_of(adev, struct mtk_ccci_aux_dev, adev);

	kfree(aux);
}

static void mtk_ccci_wwan_aux_register(struct mtk_ccci_dev *ccci)
{
	struct mtk_ccci_aux_dev *aux;
	int ret;

	aux = kzalloc_obj(*aux);
	if (!aux)
		return;

	aux->ccci = ccci;
	aux->adev.name = MTK_CCCI_WWAN_AUX_NAME;
	aux->adev.id = 0;
	aux->adev.dev.parent = ccci->dev;
	aux->adev.dev.release = mtk_ccci_wwan_aux_release;

	ret = auxiliary_device_init(&aux->adev);
	if (ret) {
		kfree(aux);
		dev_warn(ccci->dev, "WWAN auxiliary init failed (%d)\n", ret);
		return;
	}

	ret = auxiliary_device_add(&aux->adev);
	if (ret) {
		auxiliary_device_uninit(&aux->adev);
		dev_warn(ccci->dev, "WWAN auxiliary add failed (%d)\n", ret);
		return;
	}

	ccci->wwan_aux = aux;
}

static void mtk_ccci_wwan_aux_unregister(struct mtk_ccci_dev *ccci)
{
	if (!ccci->wwan_aux)
		return;

	auxiliary_device_delete(&ccci->wwan_aux->adev);
	auxiliary_device_uninit(&ccci->wwan_aux->adev);
	ccci->wwan_aux = NULL;
}

/*
 * Parse LK's ccci_tag_mem (0xbf7f0000) without touching EMI-MPU-locked md1img
 * DRAM directly. Supports both v1 (16-byte tag name) and v2 (64-byte tag name).
 */
struct mtk_lk_tag_v1 {
	char name[16];
	u32 data_off;
	u32 data_sz;
	u32 next_off;
} __packed;

struct mtk_lk_tag_v2 {
	char name[64];
	u32 data_off;
	u32 data_sz;
	u32 next_off;
} __packed;

static bool mtk_ccci_tag_name_valid(const char *name, size_t max_len)
{
	size_t i, len = 0;

	for (i = 0; i < max_len; i++) {
		if (name[i] == '\0')
			break;
		if (!isprint((unsigned char)name[i]))
			return false;
		len++;
	}
	return len >= 3 && len < max_len;
}

struct mtk_lk_nc_smem_node {
	u32 ap_offset;
	u32 md_offset;
	u32 size;
	u32 id;
} __packed;

struct mtk_lk_rt_smem_region {
	u64 base_ap_view_phy;
	u64 base_ap_view_vir;
	u32 id;
	u32 ap_offset;
	u32 size;
	u32 align;
	u32 flags;
	u32 md_offset;
} __packed;

struct mtk_lk_csmem_item {
	u64 csmem_buffer_addr;
	u32 md_offset;
	u32 csmem_buffer_size;
	u32 item_cnt;
} __packed;

static void mtk_ccci_init_smem_defaults(struct mtk_ccci_dev *ccci)
{
	struct mtk_ccci_smem_layout *s = &ccci->smem;

	s->mdccci_dbg    = (struct mtk_ccci_smem_region){ NC_OFF_MDCCCI_DBG,    MTK_MD_NC_SMEM_MD_BASE + NC_OFF_MDCCCI_DBG,    0x800 };
	s->mdss_dbg      = (struct mtk_ccci_smem_region){ NC_OFF_MDSS_DBG,      MTK_MD_NC_SMEM_MD_BASE + NC_OFF_MDSS_DBG,      NC_SZ_MDSS_DBG };
	s->ee_total_size = NC_SZ_EE_TOTAL;
	s->runtime_ap    = (struct mtk_ccci_smem_region){ NC_OFF_RUNTIME_AP,    MTK_MD_NC_SMEM_MD_BASE + NC_OFF_RUNTIME_AP,    NC_SZ_RUNTIME_AP };
	s->runtime_md    = (struct mtk_ccci_smem_region){ NC_OFF_RUNTIME_MD,    MTK_MD_NC_SMEM_MD_BASE + NC_OFF_RUNTIME_MD,    NC_SZ_RUNTIME_MD };
	s->dbm           = (struct mtk_ccci_smem_region){ NC_OFF_DBM,           MTK_MD_NC_SMEM_MD_BASE + NC_OFF_DBM,           NC_SZ_DBM_BODY + 16 };
	s->ccism_scp     = (struct mtk_ccci_smem_region){ NC_OFF_CCISM_SCP,     MTK_MD_NC_SMEM_MD_BASE + NC_OFF_CCISM_SCP,     NC_SZ_CCISM_SCP };
	s->ccb_ctrl      = (struct mtk_ccci_smem_region){ NC_OFF_CCB_CTRL,      MTK_MD_NC_SMEM_MD_BASE + NC_OFF_CCB_CTRL,      NC_SZ_CCB_CTRL };
	s->netd          = (struct mtk_ccci_smem_region){ NC_OFF_NETD,          MTK_MD_NC_SMEM_MD_BASE + NC_OFF_NETD,          NC_SZ_NETD };
	s->usb           = (struct mtk_ccci_smem_region){ NC_OFF_USB,           MTK_MD_NC_SMEM_MD_BASE + NC_OFF_USB,           NC_SZ_USB };
	s->audio         = (struct mtk_ccci_smem_region){ NC_OFF_AUDIO,         MTK_MD_NC_SMEM_MD_BASE + NC_OFF_AUDIO,         NC_SZ_AUDIO };
	s->ccism_mcu     = (struct mtk_ccci_smem_region){ NC_OFF_CCISM_MCU,     MTK_MD_NC_SMEM_MD_BASE + NC_OFF_CCISM_MCU,     NC_SZ_CCISM_MCU };
	s->ccism_mcu_exp = (struct mtk_ccci_smem_region){ NC_OFF_CCISM_MCU_EXP, MTK_MD_NC_SMEM_MD_BASE + NC_OFF_CCISM_MCU_EXP, NC_SZ_CCISM_MCU_EXP };
	s->md_drdi       = (struct mtk_ccci_smem_region){ NC_OFF_MD_DRDI,       MTK_MD_NC_SMEM_MD_BASE + NC_OFF_MD_DRDI,       NC_SZ_MD_DRDI };
	s->md_data       = (struct mtk_ccci_smem_region){ NC_OFF_MD_DATA,       MTK_MD_NC_SMEM_MD_BASE + NC_OFF_MD_DATA,       NC_SZ_MD_DATA };
	s->ccb_data      = (struct mtk_ccci_smem_region){ C_OFF_CCB_DATA,       MTK_MD_C_SMEM_MD_BASE + C_OFF_CCB_DATA,        C_SZ_CCB_DATA };
	s->dhl_raw       = (struct mtk_ccci_smem_region){ C_OFF_DHL_RAW,        MTK_MD_C_SMEM_MD_BASE + C_OFF_DHL_RAW,         C_SZ_DHL_RAW };
	s->consys        = (struct mtk_ccci_smem_region){ C_OFF_CONSYS,         MTK_MD_C_SMEM_MD_BASE + C_OFF_CONSYS,          C_SZ_CONSYS };
	s->usip          = (struct mtk_ccci_smem_region){ C_OFF_USIP,           MTK_MD_C_SMEM_MD_BASE + C_OFF_USIP,            C_SZ_USIP };
}

static void mtk_ccci_apply_lk_smem_entry(struct mtk_ccci_dev *ccci, u32 id,
					 u32 ap_off, u32 md_addr, u32 size,
					 bool is_cache, bool *saw_dhl_raw)
{
	struct mtk_ccci_smem_layout *s = &ccci->smem;
	struct mtk_ccci_smem_region r = {
		.ap_off = ap_off,
		.md_addr = md_addr,
		.size = size,
	};

	if (!size)
		return;

	if (!is_cache) {
		switch (id) {
		case MTK_SMEM_USER_RAW_DBM:
			s->dbm = r;
			break;
		case MTK_SMEM_USER_RAW_CCB_CTRL:
			s->ccb_ctrl = r;
			break;
		case MTK_SMEM_USER_RAW_NETD:
			s->netd = r;
			break;
		case MTK_SMEM_USER_RAW_USB:
			s->usb = r;
			break;
		case MTK_SMEM_USER_RAW_AUDIO:
			s->audio = r;
			break;
		case MTK_SMEM_USER_RAW_MDCCCI_DBG:
			s->mdccci_dbg = r;
			break;
		case MTK_SMEM_USER_RAW_MDSS_DBG:
			s->mdss_dbg = r;
			break;
		case MTK_SMEM_USER_RAW_RUNTIME_DATA:
			if (size >= NC_SZ_RUNTIME_AP + NC_SZ_RUNTIME_MD) {
				s->runtime_ap = (struct mtk_ccci_smem_region){
					ap_off, md_addr, NC_SZ_RUNTIME_AP
				};
				s->runtime_md = (struct mtk_ccci_smem_region){
					ap_off + NC_SZ_RUNTIME_AP,
					md_addr + NC_SZ_RUNTIME_AP,
					NC_SZ_RUNTIME_MD
				};
			}
			break;
		case MTK_SMEM_USER_CCISM_SCP:
			s->ccism_scp = r;
			break;
		case MTK_SMEM_USER_CCISM_MCU:
			s->ccism_mcu = r;
			break;
		case MTK_SMEM_USER_CCISM_MCU_EXP:
			s->ccism_mcu_exp = r;
			break;
		case MTK_SMEM_USER_MD_DRDI:
			s->md_drdi = r;
			break;
		case MTK_SMEM_USER_MD_DATA:
			s->md_data = r;
			break;
		default:
			break;
		}
		s->from_lk_tags = true;
		return;
	}

	switch (id) {
	case MTK_SMEM_USER_CCB_DHL:
		if (size >= C_SZ_CCB_DATA) {
			s->ccb_data = (struct mtk_ccci_smem_region){
				ap_off, md_addr, C_SZ_CCB_DATA
			};
			if (!*saw_dhl_raw && size > C_OFF_DHL_RAW) {
				s->dhl_raw = (struct mtk_ccci_smem_region){
					ap_off + C_OFF_DHL_RAW,
					md_addr + C_OFF_DHL_RAW,
					size - C_OFF_DHL_RAW
				};
			}
		} else {
			s->ccb_data = r;
		}
		break;
	case MTK_SMEM_USER_RAW_DHL:
		s->dhl_raw = r;
		*saw_dhl_raw = true;
		break;
	case MTK_SMEM_USER_RAW_MD_CONSYS:
		s->consys = r;
		break;
	case MTK_SMEM_USER_RAW_USIP:
		s->usip = r;
		break;
	default:
		break;
	}
	s->from_lk_tags = true;
}

static void mtk_ccci_verify_lk_tags(struct mtk_ccci_dev *ccci)
{
	void __iomem *tag_va;
	bool found_md = false, saw_dhl_raw = false;
	u32 off = 0, cnt = 0;
	u32 nc_layout_off = 0, nc_layout_sz = 0, nc_layout_num = 0;
	u32 nc_ext_off = 0, nc_ext_sz = 0, nc_ext_num = 0;
	u32 c_layout_off = 0, c_layout_sz = 0, c_layout_num = 0;
	u32 c_legacy_off = 0, c_legacy_sz = 0;
	u32 cache_md_offset = MTK_MD_C_SMEM_MD_BASE - MTK_MD_NC_SMEM_MD_BASE;
	int pass;

	static_assert(sizeof(struct mtk_lk_nc_smem_node) == 16);
	static_assert(sizeof(struct mtk_lk_rt_smem_region) == 40);
	static_assert(sizeof(struct mtk_lk_csmem_item) == 20);

	if (!ccci->tag_mem_phys || !ccci->tag_mem_size)
		return;

	tag_va = ioremap_wc(ccci->tag_mem_phys, ccci->tag_mem_size);
	if (!tag_va) {
		dev_warn(ccci->dev, "failed to map ccci_tag_mem\n");
		return;
	}

	for (pass = 0; pass < 2 && cnt == 0; pass++) {
		bool is_v2 = (pass == 1);
		size_t hdr_sz = is_v2 ? sizeof(struct mtk_lk_tag_v2) :
					sizeof(struct mtk_lk_tag_v1);
		size_t name_sz = is_v2 ? 64 : 16;

		off = 0;
		cnt = 0;
		while (cnt < 64 && off + hdr_sz <= ccci->tag_mem_size) {
			union {
				struct mtk_lk_tag_v1 v1;
				struct mtk_lk_tag_v2 v2;
			} tag;
			const char *tname;
			u32 d_off, d_sz, next_off;

			memcpy_fromio(&tag, tag_va + off, hdr_sz);
			tname = is_v2 ? tag.v2.name : tag.v1.name;
			d_off = is_v2 ? tag.v2.data_off : tag.v1.data_off;
			d_sz = is_v2 ? tag.v2.data_sz : tag.v1.data_sz;
			next_off = is_v2 ? tag.v2.next_off : tag.v1.next_off;

			if (!mtk_ccci_tag_name_valid(tname, name_sz))
				break;
			if (d_off > ccci->tag_mem_size ||
			    d_sz > ccci->tag_mem_size - d_off)
				break;

			cnt++;
			if (!strcmp(tname, "md1_chk") ||
			    !strcmp(tname, "hdr_tbl_inf") ||
			    !strcmp(tname, "md1img"))
				found_md = true;

			if (!strcmp(tname, "md1_chk") && d_sz >= 512) {
				char magic[16] = {};

				memcpy_fromio(magic, tag_va + d_off, 12);
				dev_info(ccci->dev,
					 "LK tag md1_chk: magic=%.12s size=%u\n",
					 magic, d_sz);
			} else if (!strcmp(tname, "nc_smem_layout_num") && d_sz >= 4) {
				memcpy_fromio(&nc_layout_num, tag_va + d_off, 4);
			} else if (!strcmp(tname, "nc_smem_layout")) {
				nc_layout_off = d_off;
				nc_layout_sz = d_sz;
			} else if (!strcmp(tname, "nc_smem_info_ext_num") && d_sz >= 4) {
				memcpy_fromio(&nc_ext_num, tag_va + d_off, 4);
			} else if (!strcmp(tname, "nc_smem_info_ext")) {
				nc_ext_off = d_off;
				nc_ext_sz = d_sz;
			} else if (!strcmp(tname, "c_smem_layout_num") && d_sz >= 4) {
				memcpy_fromio(&c_layout_num, tag_va + d_off, 4);
			} else if (!strcmp(tname, "c_smem_layout")) {
				c_layout_off = d_off;
				c_layout_sz = d_sz;
			} else if (!strcmp(tname, "md1_bank4_cache_layout")) {
				c_legacy_off = d_off;
				c_legacy_sz = d_sz;
			} else if ((!strcmp(tname, "md1_smem_cahce_offset") ||
				    !strcmp(tname, "md1_bank4_cache_offset")) &&
				   d_sz >= 4) {
				memcpy_fromio(&cache_md_offset, tag_va + d_off, 4);
			}

			if (next_off <= off || next_off >= ccci->tag_mem_size)
				break;
			off = next_off;
		}
	}

	/* Parse newer 40-byte LK nc_smem_layout first, then 16-byte nc_smem_info_ext */
	if (nc_layout_sz >= sizeof(struct mtk_lk_rt_smem_region)) {
		u32 count = nc_layout_sz / sizeof(struct mtk_lk_rt_smem_region);
		u32 i;

		if (nc_layout_num && nc_layout_num < count)
			count = nc_layout_num;
		for (i = 0; i < count; i++) {
			struct mtk_lk_rt_smem_region reg;

			memcpy_fromio(&reg, tag_va + nc_layout_off + i * sizeof(reg),
				      sizeof(reg));
			dev_info(ccci->dev,
				 "LK nc_smem[%u]: id=%u ap_off=0x%x md_off=0x%x sz=0x%x\n",
				 i, reg.id, reg.ap_offset, reg.md_offset, reg.size);
			mtk_ccci_apply_lk_smem_entry(ccci, reg.id, reg.ap_offset,
						     MTK_MD_NC_SMEM_MD_BASE + reg.md_offset,
						     reg.size, false, &saw_dhl_raw);
		}
	} else if (nc_ext_sz >= sizeof(struct mtk_lk_nc_smem_node)) {
		u32 count = nc_ext_sz / sizeof(struct mtk_lk_nc_smem_node);
		u32 i;

		if (nc_ext_num && nc_ext_num < count)
			count = nc_ext_num;
		for (i = 0; i < count; i++) {
			struct mtk_lk_nc_smem_node node;

			memcpy_fromio(&node, tag_va + nc_ext_off + i * sizeof(node),
				      sizeof(node));
			dev_info(ccci->dev,
				 "LK nc_ext[%u]: id=%u ap_off=0x%x md_off=0x%x sz=0x%x\n",
				 i, node.id, node.ap_offset, node.md_offset, node.size);
			mtk_ccci_apply_lk_smem_entry(ccci, node.id, node.ap_offset,
						     MTK_MD_NC_SMEM_MD_BASE + node.md_offset,
						     node.size, false, &saw_dhl_raw);
		}
	}

	if (c_layout_sz >= sizeof(struct mtk_lk_rt_smem_region)) {
		u32 count = c_layout_sz / sizeof(struct mtk_lk_rt_smem_region);
		u32 i;

		if (c_layout_num && c_layout_num < count)
			count = c_layout_num;
		for (i = 0; i < count; i++) {
			struct mtk_lk_rt_smem_region reg;

			memcpy_fromio(&reg, tag_va + c_layout_off + i * sizeof(reg),
				      sizeof(reg));
			dev_info(ccci->dev,
				 "LK c_smem[%u]: id=%u ap_off=0x%x md_off=0x%x sz=0x%x\n",
				 i, reg.id, reg.ap_offset, reg.md_offset, reg.size);
			mtk_ccci_apply_lk_smem_entry(ccci, reg.id, reg.ap_offset,
						     MTK_MD_NC_SMEM_MD_BASE + reg.md_offset,
						     reg.size, true, &saw_dhl_raw);
		}
	} else if (c_legacy_sz >= sizeof(struct mtk_lk_csmem_item)) {
		u32 count = c_legacy_sz / sizeof(struct mtk_lk_csmem_item);
		u32 i;

		for (i = 0; i < count; i++) {
			struct mtk_lk_csmem_item item;
			u32 ap_off = 0;

			memcpy_fromio(&item, tag_va + c_legacy_off + i * sizeof(item),
				      sizeof(item));
			if (item.csmem_buffer_addr >= ccci->c_smem_phys)
				ap_off = (u32)(item.csmem_buffer_addr - ccci->c_smem_phys);
			dev_info(ccci->dev,
				 "LK c_legacy[%u]: id=%u ap_off=0x%x md_off=0x%x sz=0x%x\n",
				 i, item.item_cnt, ap_off, item.md_offset,
				 item.csmem_buffer_size);
			mtk_ccci_apply_lk_smem_entry(ccci, item.item_cnt, ap_off,
						     MTK_MD_NC_SMEM_MD_BASE + cache_md_offset + item.md_offset,
						     item.csmem_buffer_size, true, &saw_dhl_raw);
		}
	}

	/* Keep ee_total_size at NC_SZ_EE_TOTAL (0x10000), matching stock ccci_md_all.ko. */
	iounmap(tag_va);

	ccci->lk_tag_count = cnt;
	ccci->lk_verified = found_md;
	dev_info(ccci->dev,
		 "LK ccci_tag_mem @ %pa: tags=%u md1_verified=%d smem_from_lk=%d drdi=0x%x/0x%x data=0x%x/0x%x\n",
		 &ccci->tag_mem_phys, cnt, found_md, ccci->smem.from_lk_tags,
		 ccci->smem.md_drdi.ap_off, ccci->smem.md_drdi.size,
		 ccci->smem.md_data.ap_off, ccci->smem.md_data.size);
}

static int mtk_ccci_init_smem_and_rings(struct mtk_ccci_dev *ccci)
{
	const struct mtk_ccci_smem_layout *s = &ccci->smem;
	void __iomem *base;
	u32 off, normal_off, i, clear_len, dbm_body;
	int ret;

	/* Clear runtime data, DBG, force-assert, CCISM_SCP, CCB_CTRL, MCU rings */
	if (s->md_drdi.ap_off > s->mdccci_dbg.ap_off &&
	    s->md_drdi.ap_off <= ccci->nc_smem_size) {
		clear_len = s->md_drdi.ap_off - s->mdccci_dbg.ap_off;
		memset_io(ccci->nc_smem_virt + s->mdccci_dbg.ap_off, 0, clear_len);
	}

	/* DBM header/tail guard pattern (matches Gen95 AP-MD boot contract) */
	base = ccci->nc_smem_virt + s->dbm.ap_off;
	dbm_body = (s->dbm.size >= 16) ? min_t(u32, s->dbm.size - 16, NC_SZ_DBM_BODY) :
					 NC_SZ_DBM_BODY;
	writel(MTK_CCCI_DBM_GUARD, base + 0);
	writel(MTK_CCCI_DBM_GUARD, base + 4);
	for (i = 0; i < dbm_body / 4; i++)
		writel(0, base + 8 + i * 4);
	writel(MTK_CCCI_DBM_GUARD, base + 8 + dbm_body);
	writel(MTK_CCCI_DBM_GUARD, base + 12 + dbm_body);

	/* Initialize Gen95 CCB control headers (guard band 0xeeff0011) */
	base = ccci->nc_smem_virt + s->ccb_ctrl.ap_off;
	for (i = 0; i < ARRAY_SIZE(mtk_ccb_configs); i++) {
		struct mtk_ccci_ccb_hdr hdr = {
			.dl_page_size		= mtk_ccb_configs[i].dl_page_size,
			.dl_data_buffer_size	= mtk_ccb_configs[i].dl_buff_size,
			.dl_guard_band_e	= MTK_CCCI_CCB_GUARD_INIT,
			.ul_page_size		= mtk_ccb_configs[i].ul_page_size,
			.ul_data_buffer_size	= mtk_ccb_configs[i].ul_buff_size,
			.ul_guard_band_e	= MTK_CCCI_CCB_GUARD_INIT,
		};

		memcpy_toio(base + i * sizeof(hdr), &hdr, sizeof(hdr));
	}

	/* Normal CCIF0 ringbuffers in SMEM_USER_CCISM_MCU */
	off = 0;
	for (i = 0; i < MTK_CCIF_QUEUE_NUM; i++) {
		u32 q_total = CCCI_RBF_CTL_LEN + mtk_ccif_rx_sz[i] +
			      mtk_ccif_tx_sz[i];

		if (off + q_total > s->ccism_mcu.size) {
			dev_err(ccci->dev, "normal ringbuf overflow at q%u\n", i);
			return -ENOSPC;
		}
		ret = mtk_ccci_rb_create(&ccci->rb_normal[i],
					 ccci->nc_smem_virt + s->ccism_mcu.ap_off + off,
					 mtk_ccif_rx_sz[i], mtk_ccif_tx_sz[i]);
		if (ret)
			return ret;
		off += q_total;
	}
	normal_off = off;

	/* Exception CCIF0 ringbuffers in SMEM_USER_CCISM_MCU_EXP */
	off = 0;
	for (i = 0; i < MTK_CCIF_QUEUE_NUM; i++) {
		u32 q_total = CCCI_RBF_CTL_LEN + mtk_ccif_exp_sz[i] * 2;

		if (off + q_total > s->ccism_mcu_exp.size)
			break;
		ret = mtk_ccci_rb_create(&ccci->rb_exp[i],
					 ccci->nc_smem_virt + s->ccism_mcu_exp.ap_off + off,
					 mtk_ccif_exp_sz[i], mtk_ccif_exp_sz[i]);
		if (ret)
			return ret;
		off += q_total;
	}

	/* Ensure all SMEM ringbuffer initializations are visible to MD */
	wmb();
	dev_dbg(ccci->dev, "initialized %u CCIF0 ringbufs (normal=0x%x B, exp=0x%x B)\n",
		MTK_CCIF_QUEUE_NUM, normal_off, off);
	return 0;
}

static void mtk_ccci_config_ap_features(u8 ap_feats[CCCI_FEATURE_COUNT])
{
	static const u8 supported[] = {
		RT_FEAT_BOOT_INFO,
		RT_FEAT_EXCEPTION_SHM,
		RT_FEAT_CCIF_SHM,
		RT_FEAT_MISC_DMA_REMAP,
		RT_FEAT_MISC_RTC_32K_LESS,
		RT_FEAT_MISC_RANDOM_SEED,
		RT_FEAT_MISC_GPS_COCLOCK,
		RT_FEAT_MISC_SBP_ID,
		RT_FEAT_MISC_CCCI,
		RT_FEAT_MISC_CLIB_TIME,
		RT_FEAT_MISC_C2K,
		RT_FEAT_MD_IMAGE_START,
		RT_FEAT_CCISM_SHM,
		RT_FEAT_CCB_SHM,
		RT_FEAT_DHL_RAW_SHM,
		RT_FEAT_DT_NETD_SHM,
		RT_FEAT_DT_USB_SHM,
		RT_FEAT_EE_AFTER_EPOF,
		RT_FEAT_AP_CCMNI_MTU,
		RT_FEAT_LWA_SHM,
		RT_FEAT_AUDIO_RAW_SHM,
		RT_FEAT_MULTI_MD_MPU,
		RT_FEAT_CCISM_EXP_SHM,
		RT_FEAT_MD_CONSYS_SHM,
		RT_FEAT_MD_USIP_SHM,
		RT_FEAT_MD_MTEE_ENABLE,
		RT_FEAT_AMMS_DRDI_COPY,
		RT_FEAT_MD_DATA_SMEM,
	};
	size_t i;

	memset(ap_feats, 0, CCCI_FEATURE_COUNT);
	for (i = 0; i < CCCI_RT_FEATURE_MAX; i++)
		ap_feats[i] = CCCI_FEAT_PACK(CCCI_FEAT_NOT_SUPPORT, 0);
	for (i = 0; i < ARRAY_SIZE(supported); i++)
		ap_feats[supported[i]] = CCCI_FEAT_PACK(CCCI_FEAT_MUST_SUPPORT, 0);
}

static int mtk_ccci_append_rt(u8 *buf, size_t max_sz, size_t *pos,
			      const struct mtk_ccci_rt_feature *ft,
			      const void *payload)
{
	if (*pos + sizeof(*ft) + ft->data_len > max_sz)
		return -ENOSPC;

	memcpy(buf + *pos, ft, sizeof(*ft));
	*pos += sizeof(*ft);
	if (ft->data_len && payload) {
		memcpy(buf + *pos, payload, ft->data_len);
		*pos += ft->data_len;
	}
	return 0;
}

static int mtk_ccci_prepare_and_send_hs2(struct mtk_ccci_dev *ccci,
					 const struct mtk_ccci_md_query *md_q)
{
	struct mtk_ccci_ap_query_v2_1 ap_q;
	struct mtk_ccci_header up_hdr;
	u8 ap_feats[CCCI_FEATURE_COUNT];
	u8 *rt_buf;
	size_t pos = 0;
	u32 i;
	int ret = 0;

	if (md_q->head_pattern != CCCI_MD_FEATURE_PATTERN ||
	    md_q->tail_pattern != CCCI_MD_FEATURE_PATTERN) {
		dev_err(ccci->dev, "HS1 bad feature pattern: head=0x%08x tail=0x%08x\n",
			md_q->head_pattern, md_q->tail_pattern);
		return -EPROTO;
	}

	rt_buf = kzalloc(NC_SZ_RUNTIME_AP, GFP_KERNEL);
	if (!rt_buf)
		return -ENOMEM;

	mtk_ccci_config_ap_features(ap_feats);

	for (i = 0; i < CCCI_FEATURE_COUNT; i++) {
		struct mtk_ccci_rt_feature ft = { .feature_id = i };
		struct mtk_ccci_rt_boot_info binfo = {};
		struct mtk_ccci_rt_shm shm = {};
		struct mtk_ccci_rt_misc misc = {};
		struct timespec64 ts;
		u32 u32_val = 0;
		u8 md_m = CCCI_FEAT_MASK(md_q->feature_set[i]);
		u8 md_v = CCCI_FEAT_VER(md_q->feature_set[i]);
		u8 ap_m = CCCI_FEAT_MASK(ap_feats[i]);
		u8 ap_v = CCCI_FEAT_VER(ap_feats[i]);
		const void *payload = NULL;

		if (md_m == CCCI_FEAT_MUST_SUPPORT && ap_m < CCCI_FEAT_MUST_SUPPORT) {
			dev_err(ccci->dev, "HS1 feature %u required by MD but unsupported\n", i);
			ret = -EOPNOTSUPP;
			goto out_free;
		}

		if (md_m == CCCI_FEAT_NOT_EXIST || md_m == CCCI_FEAT_MUST_SUPPORT) {
			ft.support_info = md_q->feature_set[i];
		} else if (md_m == CCCI_FEAT_OPTIONAL) {
			if (md_v == ap_v && ap_m >= CCCI_FEAT_MUST_SUPPORT)
				ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_MUST_SUPPORT, ap_v);
			else
				ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_NOT_SUPPORT, ap_v);
		} else if (md_m == CCCI_FEAT_BACKWARD_COMPAT) {
			if (md_v >= ap_v && ap_m >= CCCI_FEAT_MUST_SUPPORT)
				ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_MUST_SUPPORT, ap_v);
			else
				ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_NOT_SUPPORT, ap_v);
		} else {
			ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_NOT_SUPPORT, 0);
		}

		if (CCCI_FEAT_MASK(ft.support_info) == CCCI_FEAT_MUST_SUPPORT) {
			switch (i) {
			case RT_FEAT_BOOT_INFO:
				binfo.boot_channel = CCCI_CH_CONTROL_RX;
				ft.data_len = sizeof(binfo);
				payload = &binfo;
				break;
			case RT_FEAT_EXCEPTION_SHM:
				shm.addr = ccci->smem.mdccci_dbg.md_addr;
				shm.size = ccci->smem.ee_total_size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_CCIF_SHM:
				shm.addr = ccci->smem.ccism_mcu.md_addr;
				shm.size = ccci->smem.ccism_mcu.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_CCISM_SHM:
				shm.addr = ccci->smem.ccism_scp.md_addr;
				shm.size = ccci->smem.ccism_scp.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_CCB_SHM:
				misc.feature[0] = ccci->smem.ccb_ctrl.md_addr;
				misc.feature[1] = ccci->smem.ccb_ctrl.size;
				misc.feature[2] = ccci->smem.ccb_data.md_addr;
				misc.feature[3] = ccci->smem.ccb_data.size;
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_DHL_RAW_SHM:
				shm.addr = ccci->smem.dhl_raw.md_addr;
				shm.size = ccci->smem.dhl_raw.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_DT_NETD_SHM:
				shm.addr = ccci->smem.netd.md_addr;
				shm.size = ccci->smem.netd.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_DT_USB_SHM:
				shm.addr = ccci->smem.usb.md_addr;
				shm.size = ccci->smem.usb.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_AUDIO_RAW_SHM:
				shm.addr = ccci->smem.audio.md_addr;
				shm.size = ccci->smem.audio.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_CCISM_EXP_SHM:
				shm.addr = ccci->smem.ccism_mcu_exp.md_addr;
				shm.size = ccci->smem.ccism_mcu_exp.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_MD_CONSYS_SHM:
				shm.addr = ccci->smem.consys.md_addr;
				shm.size = ccci->smem.consys.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_MD_USIP_SHM:
				shm.addr = ccci->smem.usip.md_addr;
				shm.size = ccci->smem.usip.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_AMMS_DRDI_COPY:
				shm.addr = ccci->smem.md_drdi.md_addr;
				shm.size = ccci->smem.md_drdi.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_MD_DATA_SMEM:
				shm.addr = ccci->smem.md_data.md_addr;
				shm.size = ccci->smem.md_data.size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_MD_IMAGE_START:
				shm.addr = (u32)ccci->md_img_phys;
				shm.size = ccci->md_img_size;
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_LWA_SHM:
				ft.data_len = sizeof(shm);
				payload = &shm;
				break;
			case RT_FEAT_MISC_RANDOM_SEED:
				misc.feature[0] = get_random_u32();
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_MISC_SBP_ID:
				misc.feature[0] = 0;
				misc.feature[1] = CCCI_MD_WMID_DEFAULT;
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_MISC_CCCI:
				misc.feature[0] = BIT(0) | BIT(1);
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_MISC_CLIB_TIME:
				ktime_get_real_ts64(&ts);
				misc.feature[0] = lower_32_bits(ts.tv_sec);
				misc.feature[1] = upper_32_bits(ts.tv_sec);
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_MISC_DMA_REMAP:
			case RT_FEAT_MISC_RTC_32K_LESS:
			case RT_FEAT_MISC_GPS_COCLOCK:
			case RT_FEAT_MISC_C2K:
			case RT_FEAT_EE_AFTER_EPOF:
				ft.data_len = sizeof(misc);
				payload = &misc;
				break;
			case RT_FEAT_AP_CCMNI_MTU:
				u32_val = CCCI_MD_CCMNI_MTU;
				ft.data_len = sizeof(u32_val);
				payload = &u32_val;
				break;
			case RT_FEAT_MD_MTEE_ENABLE:
				u32_val = 0;
				ft.data_len = sizeof(u32_val);
				payload = &u32_val;
				break;
			case RT_FEAT_MULTI_MD_MPU:
				ft.data_len = 0;
				break;
			default:
				ft.support_info = CCCI_FEAT_PACK(CCCI_FEAT_NOT_SUPPORT, 0);
				ft.data_len = 0;
				break;
			}
		}

		ret = mtk_ccci_append_rt(rt_buf, NC_SZ_RUNTIME_AP, &pos, &ft, payload);
		if (ret) {
			dev_err(ccci->dev, "runtime data overflow at feat %u\n", i);
			goto out_free;
		}
	}

	memcpy_toio(ccci->nc_smem_virt + ccci->smem.runtime_ap.ap_off, rt_buf, pos);
	/* Ensure runtime feature payload in SMEM is visible before HS2 SRAM write */
	wmb();

	memset(&up_hdr, 0, sizeof(up_hdr));
	up_hdr.data[0] = 0;
	up_hdr.data[1] = sizeof(up_hdr) + sizeof(ap_q);
	up_hdr.channel = CCCI_CH_CONTROL_TX;
	up_hdr.reserved = CCCI_MD_INIT_CHK_ID;

	memset(&ap_q, 0, sizeof(ap_q));
	ap_q.head_pattern = CCCI_AP_FEATURE_PATTERN;
	ap_q.feature_set[1] = CCCI_FEAT_PACK(0, 1);
	ap_q.share_memory_support = CCCI_SHM_SUPPORT_MULTI_MPU;
	ap_q.ap_runtime_data_addr = ccci->smem.runtime_ap.md_addr;
	ap_q.ap_runtime_data_size = ccci->smem.runtime_ap.size;
	ap_q.md_runtime_data_addr = ccci->smem.runtime_md.md_addr;
	ap_q.md_runtime_data_size = ccci->smem.runtime_md.size;
	ap_q.noncached_mpu_start_addr = MTK_MD_NC_SMEM_MD_BASE;
	ap_q.noncached_mpu_total_size = (u32)ccci->nc_smem_size;
	ap_q.cached_mpu_start_addr = MTK_MD_C_SMEM_MD_BASE;
	ap_q.cached_mpu_total_size = (u32)ccci->c_smem_size;
	ap_q.tail_pattern = CCCI_AP_FEATURE_PATTERN;

	mtk_ccif_write_sram(ccci, offsetof(struct mtk_ccci_sram_layout, up_header),
			    &up_hdr, sizeof(up_hdr));
	mtk_ccif_write_sram(ccci, offsetof(struct mtk_ccci_sram_layout, ap_rt_data),
			    &ap_q, sizeof(ap_q));

	ret = mtk_ccif_ring_doorbell(ccci, MTK_CCIF_RINGQ_SRAM);
	if (ret)
		dev_err(ccci->dev, "failed to ring H2D_SRAM for HS2: %d\n", ret);
	else
		dev_dbg(ccci->dev, "HS2 sent: runtime_data=%zu B nc=0x%08x/0x%zx c=0x%08x/0x%zx\n",
			pos, ap_q.noncached_mpu_start_addr, ccci->nc_smem_size,
			ap_q.cached_mpu_start_addr, ccci->c_smem_size);

out_free:
	kfree(rt_buf);
	return ret;
}

static void mtk_ccci_handle_sram_rx(struct mtk_ccci_dev *ccci)
{
	struct mtk_ccci_header dl_hdr;
	struct mtk_ccci_md_query md_q;

	mtk_ccif_read_sram(ccci, offsetof(struct mtk_ccci_sram_layout, dl_header),
			   &dl_hdr, sizeof(dl_hdr));
	mtk_ccif_read_sram(ccci, offsetof(struct mtk_ccci_sram_layout, md_rt_data),
			   &md_q, sizeof(md_q));

	dev_dbg(ccci->dev,
		"CCIF SRAM RX: ch=%u data[0]=0x%08x data[1]=0x%08x rsv=0x%08x pat=0x%08x/0x%08x\n",
		dl_hdr.channel, dl_hdr.data[0], dl_hdr.data[1],
		dl_hdr.reserved, md_q.head_pattern, md_q.tail_pattern);

	if (dl_hdr.channel == CCCI_CH_CONTROL_RX &&
	    dl_hdr.data[1] == CCCI_MD_INIT_START_BOOT &&
	    dl_hdr.reserved == CCCI_MD_INIT_CHK_ID) {
		atomic_set(&ccci->hs1_done, 1);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_HS1_DONE);
		complete(&ccci->hs1_comp);
		dev_dbg(ccci->dev, "HS1 complete — negotiating runtime features\n");

		if (mtk_ccci_prepare_and_send_hs2(ccci, &md_q))
			mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
	}
}

static void mtk_ccci_sys_rx(struct mtk_ccci_dev *ccci,
			    const struct mtk_ccci_header *hdr)
{
	switch (hdr->data[1]) {
	case CCCI_SYS_MD_WDT_MONITOR:
	case CCCI_SYS_MD_SIM_TYPE:
	case CCCI_SYS_MD_TX_POWER:
	case CCCI_SYS_MD_SW_MD1_TX_POWER_REQ:
	case CCCI_SYS_MD_RF_MAX_TEMP_SUB6:
	case CCCI_SYS_MD_RF_ALL_TEMP_MMW:
	case CCCI_SYS_MD_NR_BAND_ACTIVATE:
		dev_dbg(ccci->dev, "CCCI SYS RX msg=0x%04x rsv=0x%08x\n",
			hdr->data[1], hdr->reserved);
		break;
	default:
		dev_dbg(ccci->dev, "CCCI SYS RX unknown msg=0x%08x rsv=0x%08x\n",
			hdr->data[1], hdr->reserved);
		break;
	}
}

static void mtk_ccci_drain_queue(struct mtk_ccci_dev *ccci, u32 q)
{
	struct mtk_ccci_header hdr;
	int ret;

	while ((ret = mtk_ccci_rb_read(&ccci->rb_normal[q], ccci->rx_buf,
				       MTK_CCCI_RX_BUF_SIZE)) >= 0) {
		int cnt = atomic_inc_return(&ccci->rx_packets);
		u32 copy_len = min_t(u32, ret, MTK_CCCI_RX_BUF_SIZE);

		if (ret > MTK_CCCI_RX_BUF_SIZE) {
			dev_warn(ccci->dev,
				 "CCIF Q%u RX #%d truncated: len=%d > %u\n",
				 q, cnt, ret, MTK_CCCI_RX_BUF_SIZE);
			print_hex_dump_debug("mtk-ccci rx: ",
					     DUMP_PREFIX_OFFSET, 16, 1,
					     ccci->rx_buf,
					     min_t(u32, copy_len, 64), true);
			continue;
		}

		if (ret < sizeof(hdr))
			continue;
		memcpy(&hdr, ccci->rx_buf, sizeof(hdr));

		dev_dbg(ccci->dev,
			"CCIF Q%u RX #%d: ch=%u len=%d d0=0x%08x d1=0x%08x seq=0x%04x rsv=0x%08x\n",
			q, cnt, hdr.channel, ret, hdr.data[0],
			hdr.data[1], hdr.seq_assert, hdr.reserved);

		switch (hdr.channel) {
		case CCCI_CH_CONTROL_RX:
			if (hdr.data[1] == CCCI_MD_INIT_START_BOOT &&
			    hdr.reserved != CCCI_MD_INIT_CHK_ID) {
				atomic_set(&ccci->hs2_done, 1);
				mtk_ccci_set_state(ccci, MTK_CCCI_STATE_READY);
				complete(&ccci->hs2_comp);
				dev_info(ccci->dev, "HS2 complete — MD READY!\n");
			} else if (hdr.data[1] == CCCI_MD_EX ||
				   hdr.data[1] == CCCI_MD_EX_REC_OK ||
				   hdr.data[1] == CCCI_DRV_VER_ERROR) {
				mtk_ccci_set_state(ccci, MTK_CCCI_STATE_EXCEPTION);
				dev_err(ccci->dev, "MD control exception msg=0x%x len=%d rsv=0x%x\n",
					hdr.data[1], ret, hdr.reserved);
				if (ret > sizeof(hdr))
					print_hex_dump(KERN_ERR, "mtk-ccci ex_msg: ",
						       DUMP_PREFIX_OFFSET, 16, 1,
						       ccci->rx_buf + sizeof(hdr),
						       min_t(u32, ret - sizeof(hdr), 128),
						       true);
			} else {
				print_hex_dump_debug("mtk-ccci ctrl: ",
						     DUMP_PREFIX_OFFSET, 16, 1,
						     ccci->rx_buf,
						     min_t(u32, ret, 64), true);
			}
			break;
		case CCCI_CH_SYSTEM_RX:
			mtk_ccci_sys_rx(ccci, &hdr);
			break;
		case CCCI_CH_PCM_RX:
			mtk_ccci_aud_rx(ccci, ccci->rx_buf, ret);
			break;
		case CCCI_CH_RPC_RX:
			mtk_ccci_rpc_handle(ccci, ccci->rx_buf, ret);
			break;
		case CCCI_CH_FS_RX:
			mtk_ccci_fs_rx(ccci, ccci->rx_buf, ret);
			break;
		case CCCI_CH_UART2_RX: {
			const struct mtk_ccci_wwan_ops *ops;

			rcu_read_lock();
			ops = rcu_dereference(ccci->wwan_ops);
			if (ops && ops->at_rx)
				ops->at_rx(ccci, ccci->rx_buf, ret);
			rcu_read_unlock();
			break;
		}
		case CCCI_CH_IPC_RX:
		case CCCI_CH_IPC_UART_RX:
		case CCCI_CH_IMSA_DL:
		case CCCI_CH_IMSDC_DL:
		case CCCI_CH_IMSM_RX:
		case CCCI_CH_WOA_RX:
			dev_dbg(ccci->dev, "CCIF Q%u ch=%u RX len=%d\n",
				q, hdr.channel, ret);
			break;
		default:
			if (__ratelimit(&ccci->unhandled_rs)) {
				dev_warn(ccci->dev,
					 "CCIF Q%u unhandled RX #%d: ch=%u len=%d d0=0x%08x d1=0x%08x seq=0x%04x rsv=0x%08x\n",
					 q, cnt, hdr.channel, ret, hdr.data[0],
					 hdr.data[1], hdr.seq_assert, hdr.reserved);
				print_hex_dump_debug("mtk-ccci unh: ",
						     DUMP_PREFIX_OFFSET, 16, 1,
						     ccci->rx_buf,
						     min_t(u32, ret, 64), true);
			}
			break;
		}
	}
}

static void mtk_ccci_rx_work(struct work_struct *work)
{
	struct mtk_ccci_dev *ccci = container_of(work, struct mtk_ccci_dev, rx_work);
	unsigned long pending;
	u32 q;

	while ((pending = xchg(&ccci->pending_ch, 0)) != 0) {
		if (pending & BIT(MTK_CCIF_RINGQ_SRAM))
			mtk_ccci_handle_sram_rx(ccci);

		for (q = 0; q < MTK_CCIF_RINGQ_SRAM; q++) {
			if ((pending & BIT(q)) && ccci->rb_normal[q].rx_len)
				mtk_ccci_drain_queue(ccci, q);
		}
	}
}

static void mtk_ccci_dump_ee_info(struct mtk_ccci_dev *ccci, const char *stage,
				  unsigned long mask)
{
	struct mtk_ccci_ex_overview_v3 *ov;
	u8 *raw;
	u32 seqerr, dbg0, dbg1, dbg2, dbg3, pl_off;
	bool need_raw = true;
	int i;

	/* Ensure MD writes to non-cached EE SMEM are visible before reading */
	dma_rmb();

	dbg0 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + 0x0);
	dbg1 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + 0x4);
	dbg2 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + 0x8);
	dbg3 = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + 0xc);
	seqerr = readl(ccci->nc_smem_virt + ccci->smem.mdccci_dbg.ap_off + CCCI_SMEM_OFFSET_SEQERR);

	dev_err(ccci->dev,
		"MD EE [%s] mask=0x%08lx mdccci_dbg=%08x %08x %08x %08x seqerr=0x%08x\n",
		stage, mask, dbg0, dbg1, dbg2, dbg3, seqerr);

	raw = kmalloc(512, GFP_KERNEL);
	if (!raw)
		return;

	memcpy_fromio(raw, ccci->nc_smem_virt + ccci->smem.mdss_dbg.ap_off, 512);
	ov = (struct mtk_ccci_ex_overview_v3 *)raw;

	dev_err(ccci->dev,
		"MD EE [%s] overview: ver=0x%08x cores=%u ect=0x%08x cs_core=0x%08x md32=0x%08x\n",
		stage, ov->overview_verno, ov->core_num, ov->ect_status,
		ov->cs_offending_core, ov->md32_offending_status);

	if ((ov->overview_verno & MTK_CCCI_EE_VER_MASK) == MTK_CCCI_EE_VER_MAGIC &&
	    ov->core_num <= MTK_CCCI_EE_CORE_MAX) {
		const struct mtk_ccci_ex_brief_v3 *br = &ov->ex_info;
		char core_str[16] = "unknown";

		for (i = 0; i < ov->core_num; i++) {
			if (ov->main_reason[i].is_offender) {
				memcpy(core_str, ov->main_reason[i].core_name,
				       sizeof(ov->main_reason[i].core_name));
				core_str[sizeof(ov->main_reason[i].core_name)] = '\0';
				break;
			}
		}

		dev_err(ccci->dev,
			"MD EE [%s] core=%s ex_type=0x%04x class=%u elm=0x%02x vpe=%u tc=%u\n",
			stage, core_str, br->ex_type, br->maincontent_type,
			br->elm_status, br->system_info1, br->system_info2);

		if (br->maincontent_type == MTK_CCCI_EE_CLASS_ASSERT) {
			char fpath[257];

			memcpy(fpath, br->info.assert.filepath, 256);
			fpath[256] = '\0';
			dev_err(ccci->dev,
				"MD EE [%s] ASSERT: file='%s' line=%u p1=0x%08x p2=0x%08x p3=0x%08x lr=0x%08x\n",
				stage, fpath, br->info.assert.line_number,
				br->info.assert.para1, br->info.assert.para2,
				br->info.assert.para3, br->info.assert.lr);
			need_raw = (fpath[0] == '\0');
		} else if (br->maincontent_type == MTK_CCCI_EE_CLASS_FATAL ||
			   br->maincontent_type == MTK_CCCI_EE_CLASS_CUSTOM) {
			char off_str[12];
			char fname[225];

			memcpy(off_str, br->info.fatalerr.offender, 8);
			off_str[8] = '\0';
			memcpy(fname, br->info.fatalerr.filename, 224);
			fname[224] = '\0';
			dev_err(ccci->dev,
				"MD EE [%s] FATAL: offender='%s' code=0x%08x/0x%08x/0x%08x sec=%u\n",
				stage, off_str, br->info.fatalerr.code1,
				br->info.fatalerr.code2, br->info.fatalerr.code3,
				br->info.fatalerr.error_section);
			dev_err(ccci->dev,
				"MD EE [%s] FATAL regs: status=0x%08x sp=0x%08x pc=0x%08x lr=0x%08x addr=0x%08x cause=0x%08x\n",
				stage, br->info.fatalerr.error_status,
				br->info.fatalerr.error_sp,
				br->info.fatalerr.error_pc,
				br->info.fatalerr.error_lr,
				br->info.fatalerr.error_address,
				br->info.fatalerr.error_cause);
			if (br->info.fatalerr.is_filename_supported == 1)
				dev_err(ccci->dev, "MD EE [%s] FATAL file='%s'\n",
					stage, fname);
			need_raw = (!br->info.fatalerr.code1 &&
				    !br->info.fatalerr.error_pc);
		}

		pl_off = ov->core_offset[0];
		if (pl_off >= sizeof(*ov) && pl_off + 128 <= ccci->smem.mdss_dbg.size) {
			u8 pl_buf[128];

			memcpy_fromio(pl_buf,
				      ccci->nc_smem_virt + ccci->smem.mdss_dbg.ap_off + pl_off,
				      sizeof(pl_buf));
			dev_err(ccci->dev, "MD EE [%s] core0 ex_pl_info @ +0x%x:\n",
				stage, pl_off);
			print_hex_dump(KERN_ERR, "mtk-ccci pl: ",
				       DUMP_PREFIX_OFFSET, 16, 1,
				       pl_buf, sizeof(pl_buf), true);
		}
	}

	if (need_raw) {
		dev_err(ccci->dev, "MD EE [%s] raw NC_OFF_MDSS_DBG (first 512 B):\n",
			stage);
		print_hex_dump(KERN_ERR, "mtk-ccci mdss: ",
			       DUMP_PREFIX_OFFSET, 16, 1, raw, 512, true);
	}

	kfree(raw);
}

static void mtk_ccci_exp_work(struct work_struct *work)
{
	struct mtk_ccci_dev *ccci = container_of(work, struct mtk_ccci_dev, exp_work);
	unsigned long exp;

	while ((exp = xchg(&ccci->pending_exp, 0)) != 0) {
		if (exp & BIT(MTK_CCIF_AP_MD_SEQ_ERR))
			dev_err(ccci->dev, "MD reported AP->MD CCCI seq error (mask=0x%08lx)\n",
				exp);

		if (exp & BIT(MTK_CCIF_D2H_EX_INIT)) {
			int ack_ret;

			mtk_ccci_set_state(ccci, MTK_CCCI_STATE_EXCEPTION);
			mtk_ccci_dump_ee_info(ccci, "INIT", exp);
			mtk_ccci_dump_timeout_state(ccci);
			ack_ret = mtk_ccif_ring_doorbell(ccci, MTK_CCIF_H2D_EX_ACK);
			dev_err(ccci->dev, "MD EE sent H2D_EXCEPTION_ACK (ret=%d)\n",
				ack_ret);
		}

		if (exp & (BIT(MTK_CCIF_D2H_EX_INIT_DONE) |
			   BIT(MTK_CCIF_D2H_EX_CLEARQ_DONE))) {
			mtk_ccci_dump_ee_info(ccci, "DONE", exp);
		}
	}
}

static irqreturn_t mtk_ccci_ccif_irq0(int irq, void *data)
{
	struct mtk_ccci_dev *ccci = data;
	u32 rch = readl(ccci->ccif_ap_base + APCCIF_RCHNUM);
	u32 ack = rch & 0xffff;

	if (!ack)
		return IRQ_NONE;

	writel(ack, ccci->ccif_ap_base + APCCIF_ACK);
	/* Ensure CCIF ACK completes before scheduling RX worker */
	wmb();

	set_mask_bits(&ccci->pending_ch, 0, ack);
	queue_work(ccci->rx_wq, &ccci->rx_work);
	return IRQ_HANDLED;
}

static irqreturn_t mtk_ccci_ccif_irq1(int irq, void *data)
{
	struct mtk_ccci_dev *ccci = data;
	u32 rch = readl(ccci->ccif_ap_base + APCCIF_RCHNUM);
	u32 ack = rch & (MTK_CCIF_EXP_QUEUE_MASK | BIT(MTK_CCIF_RINGQ_SRAM));

	if (!ack)
		return IRQ_NONE;

	writel(ack, ccci->ccif_ap_base + APCCIF_ACK);
	/* Ensure CCIF ACK completes before scheduling worker */
	wmb();

	if (ack & BIT(MTK_CCIF_RINGQ_SRAM)) {
		set_mask_bits(&ccci->pending_ch, 0, BIT(MTK_CCIF_RINGQ_SRAM));
		queue_work(ccci->rx_wq, &ccci->rx_work);
	}
	if (ack & MTK_CCIF_EXP_QUEUE_MASK) {
		u32 exp = ack & MTK_CCIF_EXP_QUEUE_MASK;

		if (exp & BIT(MTK_CCIF_AP_MD_DATA_NOTIFY)) {
			const struct mtk_ccci_wwan_ops *ops;

			rcu_read_lock();
			ops = rcu_dereference(ccci->wwan_ops);
			if (ops && ops->smem_tx_irq)
				ops->smem_tx_irq(ccci);
			rcu_read_unlock();
			exp &= ~BIT(MTK_CCIF_AP_MD_DATA_NOTIFY);
		}
		if (exp) {
			dev_warn_ratelimited(ccci->dev,
					     "CCIF IRQ1 high ch mask=0x%08x\n",
					     exp);
			set_mask_bits(&ccci->pending_exp, 0, exp);
			schedule_work(&ccci->exp_work);
		}
	}
	return IRQ_HANDLED;
}

static irqreturn_t mtk_ccci_wdt_irq(int irq, void *data)
{
	struct mtk_ccci_dev *ccci = data;
	int cnt = atomic_inc_return(&ccci->wdt_count);

	disable_irq_nosync(irq);
	mtk_ccci_set_state(ccci, MTK_CCCI_STATE_EXCEPTION);
	dev_err(ccci->dev, "MD WDT interrupt #%d asserted!\n", cnt);
	return IRQ_HANDLED;
}

static int mtk_ccci_park_md(struct mtk_ccci_dev *ccci)
{
	struct arm_smccc_res res;
	bool brom_pass = false;
	unsigned int pwr_sta = 0;
	int ret, tries;

	/* Adopt LK's ON MD MTCMOS state */
	ret = pm_runtime_resume_and_get(ccci->dev);
	if (ret) {
		dev_err(ccci->dev, "initial pm_runtime_resume_and_get failed: %d\n", ret);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return ret;
	}

	ret = mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG,
			   MTK_CCCI_PWR_BOOT_STATUS, 0, &res);
	if (ret) {
		dev_err(ccci->dev,
			"EL3 CCCI_CONTROL SMC rejected (%d, a0=0x%lx)\n",
			ret, res.a0);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return ret;
	}
	dev_dbg(ccci->dev, "pre-reset MD boot_status=0x%lx/0x%lx\n",
		res.a1, res.a2);

	/*
	 * When stock LK booted MD into BROM (boot_status != 0), poll BROM
	 * completion and avoid touching EMI-MPU-locked md1img DRAM. When
	 * chainloaded without LK modem load (boot_status == 0), inspect the
	 * md1rom reset vector in DRAM directly.
	 */
	if (res.a1 || res.a2) {
		for (tries = 0; tries < 50; tries++) {
			mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG,
				     MTK_CCCI_PWR_CHECK_DONE, 0, &res);
			if (res.a0 == 0) {
				brom_pass = true;
				break;
			}
			msleep(20);
		}

		mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG,
			     MTK_CCCI_PWR_CHECK_FLAG, 0, &res);
		dev_dbg(ccci->dev, "BROM check=%s flags=0x%lx,0x%lx,0x%lx,0x%lx\n",
			brom_pass ? "PASS" : "TIMEOUT",
			res.a0, res.a1, res.a2, res.a3);
	} else {
		mtk_ccci_peek_md1rom(ccci);
	}

	/*
	 * Guard against forcing MD MTCMOS off if a chainloader already
	 * booted MD past BROM and started CCIF traffic (BL31 has no MD-stop
	 * SMC, so cutting MTCMOS on a running modem hangs TOP_AXI_PROT_EN_MD).
	 */
	if (readl(ccci->ccif_ap_base + APCCIF_RCHNUM)) {
		dev_err(ccci->dev,
			"CCIF0 active before reset (rch=0x%x); refusing unsafe MTCMOS off\n",
			readl(ccci->ccif_ap_base + APCCIF_RCHNUM));
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return -EBUSY;
	}

	/*
	 * Power off MD MTCMOS immediately so MD sits parked in cold reset
	 * until userspace mounts NVRAM overlays, opens /dev/ccci_fs, and
	 * triggers boot via sysfs.
	 */
	ret = pm_runtime_put_sync(ccci->dev);
	if (ccci->scpsys)
		regmap_read(ccci->scpsys, 0x16c, &pwr_sta);
	dev_dbg(ccci->dev, "MD MTCMOS OFF (parked): ret=%d pwr_sta=0x%08x\n",
		ret, pwr_sta);
	mtk_ccci_smc(MTK_CCCI_SMC_FLIGHT_MODE_SET, 0, 0, &res);

	mtk_ccci_set_state(ccci, MTK_CCCI_STATE_PARKED);
	return 0;
}

/*
 * Stock: ccci_fsm_internal.h BOOT_TIMEOUT (30 * 1000) and ccci_fsm.c:432-435
 * freeze the timeout while an NVRAM FS operation is in flight. Extend by
 * another 30 s budget (max 3 extensions, 120 s total) only when the current
 * 30 s budget expires with an FS request still pending or FS RX/TX traffic
 * having progressed during that slice, so a wedged MD cannot stall forever.
 */
#define MTK_CCCI_BOOT_TIMEOUT_MS	30000
#define MTK_CCCI_HS_POLL_MS		100
#define MTK_CCCI_FS_EXTEND_MAX		3

static unsigned long mtk_ccci_wait_hs(struct mtk_ccci_dev *ccci,
				      struct completion *comp)
{
	unsigned long budget = msecs_to_jiffies(MTK_CCCI_BOOT_TIMEOUT_MS);
	unsigned long step = msecs_to_jiffies(MTK_CCCI_HS_POLL_MS);
	unsigned long left = budget;
	int last_rx = atomic_read(&ccci->fs_rx_count);
	int last_tx = atomic_read(&ccci->fs_tx_count);
	int extensions = 0;

	while (left) {
		unsigned long wait = left < step ? left : step;
		unsigned long ret = wait_for_completion_timeout(comp, wait);

		if (ret)
			return ret;
		left -= wait;
		if (!left && extensions < MTK_CCCI_FS_EXTEND_MAX) {
			int cur_rx = atomic_read(&ccci->fs_rx_count);
			int cur_tx = atomic_read(&ccci->fs_tx_count);

			if (atomic_read(&ccci->fs_ongoing) ||
			    cur_rx != last_rx || cur_tx != last_tx) {
				last_rx = cur_rx;
				last_tx = cur_tx;
				left = budget;
				extensions++;
			}
		}
	}
	return 0;
}

static void mtk_ccci_boot_work(struct work_struct *work)
{
	struct mtk_ccci_dev *ccci = container_of(work, struct mtk_ccci_dev, boot_work);
	struct arm_smccc_res res;
	unsigned int pwr_sta = 0;
	int ret;

	atomic_set(&ccci->fs_ongoing, 0);
	mtk_ccci_set_state(ccci, MTK_CCCI_STATE_BOOTING);

	/*
	 * Reset CCIF0 hardware, clear AP+MD SRAM, and install the Gen95
	 * 0x7274626e ("rtbn") + MDSS_DBG footer while MD is powered off
	 * (matches stock ccci_md_hif_start(1) -> ccci_reset_ccif_hw).
	 */
	mtk_ccif_hw_reset(ccci);

	if (ccci->vmodem) {
		ret = regulator_set_voltage(ccci->vmodem, 825000, 825000);
		if (ret)
			dev_warn(ccci->dev, "vmodem set_voltage failed: %d\n", ret);
		ret = regulator_enable(ccci->vmodem);
		if (ret)
			dev_warn(ccci->dev, "vmodem enable failed: %d\n", ret);
	}
	if (ccci->vsram) {
		ret = regulator_set_voltage(ccci->vsram, 825000, 825000);
		if (ret)
			dev_warn(ccci->dev, "vsram set_voltage failed: %d\n", ret);
		ret = regulator_enable(ccci->vsram);
		if (ret)
			dev_warn(ccci->dev, "vsram enable failed: %d\n", ret);
	}

	if (ccci->scpsys && (ccci->power_flow_config & BIT(1)) && ccci->srclken_o1) {
		regmap_write(ccci->scpsys, MTK_SPM_POWERON_CONFIG_EN,
			     MTK_SPM_POWERON_CONFIG_KEY);
		regmap_update_bits(ccci->scpsys, MTK_SPM_SRCLKEN_O1_REG,
				   ccci->srclken_o1, ccci->srclken_o1);
	}

	mtk_ccci_smc(MTK_CCCI_SMC_FLIGHT_MODE_SET, 0, 0, &res);

	/* Fresh MD MTCMOS power-on from cold reset */
	ret = pm_runtime_resume_and_get(ccci->dev);
	if (ccci->scpsys)
		regmap_read(ccci->scpsys, 0x16c, &pwr_sta);
	dev_dbg(ccci->dev, "MD MTCMOS ON: ret=%d pwr_sta=0x%08x\n", ret, pwr_sta);
	if (ret) {
		dev_err(ccci->dev, "MD MTCMOS power-on failed: %d\n", ret);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return;
	}

	/*
	 * Start DPMAIF v1 hardware and SMEM UL rings after MD MTCMOS is ON
	 * (bus protection released) and before releasing MD boot slave.
	 */
	scoped_guard(mutex, &ccci->wwan_lock) {
		const struct mtk_ccci_wwan_ops *ops =
			rcu_dereference_protected(ccci->wwan_ops,
						  lockdep_is_held(&ccci->wwan_lock));

		if (ops && ops->dpmaif_start) {
			ret = ops->dpmaif_start(ccci);
			if (ret)
				dev_warn(ccci->dev,
					 "DPMAIF start failed (%d); continuing without IP data plane\n",
					 ret);
		}
	}

	enable_irq(ccci->ccif_irq0);
	enable_irq(ccci->ccif_irq1);
	enable_irq(ccci->wdt_irq);

	ccci->md_running = true;

	/* Release MD boot slave (EL3 writes 1 to 0x20000024) */
	ret = mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG,
			   MTK_CCCI_PWR_KERNEL_BOOT_UP, 0, &res);
	dev_dbg(ccci->dev,
		"MD_KERNEL_BOOT_UP: ret=%lu status0=0x%lx status1=0x%lx slave=%lu\n",
		res.a0, res.a1, res.a2, res.a3);
	if (ret) {
		dev_err(ccci->dev, "MD_KERNEL_BOOT_UP SMC failed (%d)\n", ret);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return;
	}

	if (!mtk_ccci_wait_hs(ccci, &ccci->hs1_comp)) {
		mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG, MTK_CCCI_PWR_BOOT_STATUS, 0, &res);
		dev_err(ccci->dev,
			"HS1 timeout (30s, FS-extended)! boot_status=0x%lx/0x%lx\n",
			res.a1, res.a2);
		mtk_ccci_dump_timeout_state(ccci);
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return;
	}

	if (!mtk_ccci_wait_hs(ccci, &ccci->hs2_comp)) {
		mtk_ccci_smc(MTK_CCCI_SMC_POWER_CONFIG, MTK_CCCI_PWR_BOOT_STATUS, 0, &res);
		dev_err(ccci->dev,
			"HS2 ACK timeout (30s, FS-extended)! boot_status=0x%lx/0x%lx ccif_rch=0x%x rx=%d rpc=%d fs_rx=%d fs_tx=%d\n",
			res.a1, res.a2,
			readl(ccci->ccif_ap_base + APCCIF_RCHNUM),
			atomic_read(&ccci->rx_packets),
			atomic_read(&ccci->rpc_count),
			atomic_read(&ccci->fs_rx_count),
			atomic_read(&ccci->fs_tx_count));
		mtk_ccci_set_state(ccci, MTK_CCCI_STATE_FAILED);
		return;
	}

	if (READ_ONCE(ccci->state) == MTK_CCCI_STATE_READY) {
		guard(mutex)(&ccci->wwan_lock);
		const struct mtk_ccci_wwan_ops *ops =
			rcu_dereference_protected(ccci->wwan_ops,
						  lockdep_is_held(&ccci->wwan_lock));

		if (ops && ops->register_ports)
			ops->register_ports(ccci);
	}
}

/* Read-only sysfs telemetry attributes for Gate 5.2 verification */
static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", mtk_ccci_state_names[READ_ONCE(ccci->state)]);
}
static DEVICE_ATTR_RO(state);

static ssize_t hs1_done_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->hs1_done));
}
static DEVICE_ATTR_RO(hs1_done);

static ssize_t hs2_done_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->hs2_done));
}
static DEVICE_ATTR_RO(hs2_done);

static ssize_t wdt_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->wdt_count));
}
static DEVICE_ATTR_RO(wdt_count);

static ssize_t rx_packets_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->rx_packets));
}
static DEVICE_ATTR_RO(rx_packets);

static ssize_t lk_verified_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", ccci->lk_verified ? 1 : 0);
}
static DEVICE_ATTR_RO(lk_verified);

static ssize_t rpc_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->rpc_count));
}
static DEVICE_ATTR_RO(rpc_count);

static ssize_t fs_rx_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->fs_rx_count));
}
static DEVICE_ATTR_RO(fs_rx_count);

static ssize_t fs_tx_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->fs_tx_count));
}
static DEVICE_ATTR_RO(fs_tx_count);

static ssize_t at_rx_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->at_rx_count));
}
static DEVICE_ATTR_RO(at_rx_count);

static ssize_t at_tx_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->at_tx_count));
}
static DEVICE_ATTR_RO(at_tx_count);

static ssize_t dpmaif_rx_pkts_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->dpmaif_rx_pkts));
}
static DEVICE_ATTR_RO(dpmaif_rx_pkts);

static ssize_t dpmaif_tx_pkts_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->dpmaif_tx_pkts));
}
static DEVICE_ATTR_RO(dpmaif_tx_pkts);

static ssize_t dpmaif_rx_irqs_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->dpmaif_rx_irqs));
}
static DEVICE_ATTR_RO(dpmaif_rx_irqs);

static ssize_t boot_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&ccci->boot_triggered));
}

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	if (!val)
		return -EINVAL;

	if (READ_ONCE(ccci->state) != MTK_CCCI_STATE_PARKED)
		return -EBUSY;

	if (atomic_cmpxchg(&ccci->boot_triggered, 0, 1) != 0)
		return -EBUSY;

	schedule_work(&ccci->boot_work);
	return count;
}
static DEVICE_ATTR_RW(boot);

static ssize_t wwan0_if_id_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);
	const struct mtk_ccci_wwan_ops *ops;
	int id;

	guard(mutex)(&ccci->wwan_lock);
	ops = rcu_dereference_protected(ccci->wwan_ops,
					lockdep_is_held(&ccci->wwan_lock));
	if (!ops || !ops->get_default_if_id)
		return -ENODEV;

	id = ops->get_default_if_id(ccci);
	if (id < 0)
		return id;

	return sysfs_emit(buf, "%d\n", id);
}

static ssize_t wwan0_if_id_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);
	const struct mtk_ccci_wwan_ops *ops;
	u32 id;
	int ret;

	ret = kstrtou32(buf, 10, &id);
	if (ret)
		return ret;

	guard(mutex)(&ccci->wwan_lock);
	ops = rcu_dereference_protected(ccci->wwan_ops,
					lockdep_is_held(&ccci->wwan_lock));
	if (!ops || !ops->set_default_if_id)
		return -ENODEV;

	ret = ops->set_default_if_id(ccci, id);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(wwan0_if_id);

static struct attribute *mtk_ccci_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_boot.attr,
	&dev_attr_wwan0_if_id.attr,
	&dev_attr_hs1_done.attr,
	&dev_attr_hs2_done.attr,
	&dev_attr_wdt_count.attr,
	&dev_attr_rx_packets.attr,
	&dev_attr_lk_verified.attr,
	&dev_attr_rpc_count.attr,
	&dev_attr_fs_rx_count.attr,
	&dev_attr_fs_tx_count.attr,
	&dev_attr_at_rx_count.attr,
	&dev_attr_at_tx_count.attr,
	&dev_attr_dpmaif_rx_pkts.attr,
	&dev_attr_dpmaif_tx_pkts.attr,
	&dev_attr_dpmaif_rx_irqs.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_ccci);

static int mtk_ccci_find_lk_reserved_mem(const char *compat, bool lowest,
					 phys_addr_t *phys, size_t *size)
{
	struct device_node *rmem, *child;
	struct resource res;
	bool found = false;
	phys_addr_t best_phys = 0;
	size_t best_size = 0;

	rmem = of_find_node_by_path("/reserved-memory");
	if (!rmem)
		return -ENODEV;

	for_each_child_of_node(rmem, child) {
		if (!of_device_is_compatible(child, compat))
			continue;
		if (of_address_to_resource(child, 0, &res))
			continue;
		if (!found || (lowest && res.start < best_phys)) {
			best_phys = res.start;
			best_size = resource_size(&res);
			found = true;
			if (!lowest) {
				of_node_put(child);
				break;
			}
		}
	}
	of_node_put(rmem);

	if (!found)
		return -ENODEV;

	*phys = best_phys;
	*size = best_size;
	return 0;
}

static int mtk_ccci_parse_mem_region(struct device *dev, const char *name,
				     phys_addr_t *phys, size_t *size)
{
	struct device_node *np;
	struct resource res;
	int idx, ret;

	idx = of_property_match_string(dev->of_node, "memory-region-names", name);
	if (idx >= 0) {
		np = of_parse_phandle(dev->of_node, "memory-region", idx);
		if (!np)
			return -ENODEV;

		ret = of_address_to_resource(np, 0, &res);
		of_node_put(np);
		if (ret)
			return ret;

		*phys = res.start;
		*size = resource_size(&res);
		return 0;
	}

	/*
	 * Fallback for stock MediaTek LK boots where /reserved-memory is kept
	 * empty in the static DTB and LK dynamically injects mblock-* regions.
	 */
	if (!strcmp(name, "nc-smem"))
		return mtk_ccci_find_lk_reserved_mem("mediatek,ap_md_nc_smem",
						     false, phys, size);
	if (!strcmp(name, "c-smem"))
		return mtk_ccci_find_lk_reserved_mem("mediatek,ap_md_c_smem",
						     false, phys, size);
	if (!strcmp(name, "ccci-tag")) {
		ret = mtk_ccci_find_lk_reserved_mem("mediatek,ccci_tag_mem",
						    false, phys, size);
		if (!ret)
			return 0;
		np = of_find_compatible_node(NULL, NULL, "mediatek,mddriver");
		if (np) {
			const void *prop;
			int len = 0;

			prop = of_get_property(np, "ccci,modem_info_v2", &len);
			if (prop && len >= 16) {
				__le64 addr_le, sz_le;

				memcpy(&addr_le, prop, 8);
				memcpy(&sz_le, prop + 8, 8);
				*phys = (phys_addr_t)le64_to_cpu(addr_le);
				*size = (size_t)le64_to_cpu(sz_le);
				of_node_put(np);
				return (*phys && *size) ? 0 : -ENODEV;
			}
			of_node_put(np);
		}
		return -ENODEV;
	}
	if (!strcmp(name, "md-mem0"))
		return mtk_ccci_find_lk_reserved_mem("mediatek,md_mem_usage",
						     true, phys, size);

	return -ENODEV;
}

static int mtk_ccci_parse_ccif(struct mtk_ccci_dev *ccci)
{
	struct device_node *ccif_np;
	struct resource res;
	int i, ret;

	ccif_np = of_parse_phandle(ccci->dev->of_node, "mediatek,ccif", 0);
	if (!ccif_np)
		return -ENODEV;

	ret = of_address_to_resource(ccif_np, 0, &res);
	if (ret)
		goto err_put;
	ccci->ccif_ap_base = devm_ioremap_resource(ccci->dev, &res);
	if (IS_ERR(ccci->ccif_ap_base)) {
		ret = PTR_ERR(ccci->ccif_ap_base);
		goto err_put;
	}

	ret = of_address_to_resource(ccif_np, 1, &res);
	if (ret)
		goto err_put;
	ccci->ccif_md_base = devm_ioremap_resource(ccci->dev, &res);
	if (IS_ERR(ccci->ccif_md_base)) {
		ret = PTR_ERR(ccci->ccif_md_base);
		goto err_put;
	}

	ccci->ccif_sram_size = MTK_CCIF_SRAM_SIZE;
	of_property_read_u32(ccif_np, "mediatek,ccif-sram-size",
			     &ccci->ccif_sram_size);
	if (ccci->ccif_sram_size < sizeof(struct mtk_ccci_sram_layout) + 12 ||
	    ccci->ccif_sram_size > 4096 || (ccci->ccif_sram_size & 3)) {
		dev_warn(ccci->dev,
			 "invalid mediatek,ccif-sram-size=%u, using %u\n",
			 ccci->ccif_sram_size, MTK_CCIF_SRAM_SIZE);
		ccci->ccif_sram_size = MTK_CCIF_SRAM_SIZE;
	}

	ccci->ccif_hw_reset_ver = 0;
	of_property_read_u32(ccif_np, "mediatek,ccif-hw-reset-ver",
			     &ccci->ccif_hw_reset_ver);

	ccci->ccif_irq0 = of_irq_get(ccif_np, 0);
	ccci->ccif_irq1 = of_irq_get(ccif_np, 1);
	if (ccci->ccif_irq0 <= 0 || ccci->ccif_irq1 <= 0) {
		ret = -EINVAL;
		goto err_put;
	}

	ccci->num_ccif_clks = of_property_count_strings(ccif_np, "clock-names");
	if (ccci->num_ccif_clks > 0) {
		ccci->ccif_clks = devm_kzalloc_objs(ccci->dev, *ccci->ccif_clks,
						    ccci->num_ccif_clks);
		if (!ccci->ccif_clks) {
			ret = -ENOMEM;
			goto err_put;
		}
		for (i = 0; i < ccci->num_ccif_clks; i++) {
			const char *cname;

			ret = of_property_read_string_index(ccif_np, "clock-names", i, &cname);
			if (ret)
				goto err_put;
			ccci->ccif_clks[i].id = cname;
			ccci->ccif_clks[i].clk = of_clk_get_by_name(ccif_np, cname);
			if (IS_ERR(ccci->ccif_clks[i].clk)) {
				ret = PTR_ERR(ccci->ccif_clks[i].clk);
				goto err_put_clks;
			}
		}
	}

	of_node_put(ccif_np);
	return 0;

err_put_clks:
	while (--i >= 0)
		clk_put(ccci->ccif_clks[i].clk);
err_put:
	of_node_put(ccif_np);
	return ret;
}

static int mtk_ccci_probe(struct platform_device *pdev)
{
	struct mtk_ccci_dev *ccci;
	size_t md_mem0_sz = 0;
	int ret;

	static_assert(sizeof(struct mtk_ccci_header) == 16);
	static_assert(sizeof(struct mtk_ccci_md_query) == 224);
	static_assert(sizeof(struct mtk_ccci_ap_query_v2_1) == 156);
	static_assert(offsetof(struct mtk_ccci_sram_layout, up_header) == 240);
	static_assert(sizeof(struct mtk_ccci_sram_layout) <= MTK_CCIF_SRAM_SIZE);
	static_assert(sizeof(union mtk_ccci_ex_content_v3) == 276);
	static_assert(sizeof(struct mtk_ccci_ex_overview_v3) <= 512);
	static_assert(sizeof(struct mtk_ccci_ccb_hdr) == 64);
	static_assert(ARRAY_SIZE(mtk_ccb_configs) * sizeof(struct mtk_ccci_ccb_hdr) <=
		      NC_SZ_CCB_CTRL);

	ccci = devm_kzalloc_obj(&pdev->dev, *ccci);
	if (!ccci)
		return -ENOMEM;

	ccci->dev = &pdev->dev;
	mutex_init(&ccci->wwan_lock);
	spin_lock_init(&ccci->ccif_lock);
	spin_lock_init(&ccci->tx_lock);
	spin_lock_init(&ccci->at_lock);
	init_completion(&ccci->hs1_comp);
	init_completion(&ccci->hs2_comp);
	INIT_WORK(&ccci->boot_work, mtk_ccci_boot_work);
	INIT_WORK(&ccci->rx_work, mtk_ccci_rx_work);
	INIT_WORK(&ccci->exp_work, mtk_ccci_exp_work);
	ratelimit_state_init(&ccci->unhandled_rs, HZ, 20);
	ratelimit_state_init(&ccci->at_urc_rs, HZ, 10);
	platform_set_drvdata(pdev, ccci);

	ccci->rx_buf = devm_kmalloc(&pdev->dev, MTK_CCCI_RX_BUF_SIZE, GFP_KERNEL);
	if (!ccci->rx_buf)
		return -ENOMEM;

	ccci->md_rgu_base = devm_platform_ioremap_resource_byname(pdev, "md-rgu");
	if (IS_ERR(ccci->md_rgu_base))
		return PTR_ERR(ccci->md_rgu_base);

	ccci->wdt_irq = platform_get_irq_byname(pdev, "md-wdt");
	if (ccci->wdt_irq < 0)
		return ccci->wdt_irq;

	ret = mtk_ccci_parse_ccif(ccci);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to parse CCIF0\n");

	ccci->scpsys = syscon_regmap_lookup_by_phandle_optional(pdev->dev.of_node,
								"mediatek,scpsys");
	ccci->infracfg = syscon_regmap_lookup_by_phandle_optional(pdev->dev.of_node,
								  "mediatek,infracfg");
	of_property_read_u32(pdev->dev.of_node, "mediatek,srclken-o1", &ccci->srclken_o1);
	of_property_read_u32(pdev->dev.of_node, "mediatek,power-flow-config",
			     &ccci->power_flow_config);
	of_property_read_u32(pdev->dev.of_node, "mediatek,sim-eint-debounce-ms",
			     &ccci->sim_eint_debounce_ms);

	ccci->vmodem = devm_regulator_get_optional(&pdev->dev, "vmodem");
	if (IS_ERR(ccci->vmodem)) {
		if (PTR_ERR(ccci->vmodem) == -ENODEV)
			ccci->vmodem = NULL;
		else
			return dev_err_probe(&pdev->dev, PTR_ERR(ccci->vmodem),
					     "failed to get vmodem supply\n");
	}

	ccci->vsram = devm_regulator_get_optional(&pdev->dev, "vsram");
	if (IS_ERR(ccci->vsram)) {
		if (PTR_ERR(ccci->vsram) == -ENODEV)
			ccci->vsram = NULL;
		else
			return dev_err_probe(&pdev->dev, PTR_ERR(ccci->vsram),
					     "failed to get vsram supply\n");
	}

	ret = mtk_ccci_parse_mem_region(&pdev->dev, "nc-smem",
					&ccci->nc_smem_phys, &ccci->nc_smem_size);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "missing nc-smem region\n");

	ret = mtk_ccci_parse_mem_region(&pdev->dev, "c-smem",
					&ccci->c_smem_phys, &ccci->c_smem_size);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "missing c-smem region\n");

	mtk_ccci_parse_mem_region(&pdev->dev, "ccci-tag",
				  &ccci->tag_mem_phys, &ccci->tag_mem_size);
	if (!mtk_ccci_parse_mem_region(&pdev->dev, "md-mem0",
				       &ccci->md_img_phys, &md_mem0_sz) &&
	    md_mem0_sz)
		ccci->md_img_size = min_t(size_t, md_mem0_sz, U32_MAX);
	else
		ccci->md_img_size = CCCI_MD_DEFAULT_IMG_SIZE;

	mtk_ccci_init_smem_defaults(ccci);
	mtk_ccci_verify_lk_tags(ccci);

	ccci->nc_smem_virt = devm_ioremap_wc(&pdev->dev, ccci->nc_smem_phys,
					     ccci->nc_smem_size);
	if (!ccci->nc_smem_virt)
		return -ENOMEM;

	ret = mtk_ccci_init_smem_and_rings(ccci);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ccci->num_ccif_clks, ccci->ccif_clks);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to enable CCIF clocks\n");

	ccci->rx_wq = alloc_workqueue("mtk_ccci_rx", WQ_UNBOUND | WQ_HIGHPRI, 1);
	if (!ccci->rx_wq) {
		ret = -ENOMEM;
		goto err_clks;
	}

	/* Clear pending CCIF0 flags before requesting IRQs */
	writel(0xffffffff, ccci->ccif_ap_base + APCCIF_ACK);

	ret = devm_request_irq(&pdev->dev, ccci->ccif_irq0, mtk_ccci_ccif_irq0,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "mtk-ccif0-data0", ccci);
	if (ret)
		goto err_wq;

	ret = devm_request_irq(&pdev->dev, ccci->ccif_irq1, mtk_ccci_ccif_irq1,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "mtk-ccif0-data1", ccci);
	if (ret)
		goto err_wq;

	ret = devm_request_irq(&pdev->dev, ccci->wdt_irq, mtk_ccci_wdt_irq,
			       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
			       "mtk-md-wdt", ccci);
	if (ret)
		goto err_wq;

	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret)
		goto err_wq;

	ret = mtk_ccci_fs_register(ccci);
	if (ret) {
		dev_err(&pdev->dev, "failed to register /dev/ccci_fs: %d\n", ret);
		goto err_wq;
	}

	ret = mtk_ccci_rpc_register(ccci);
	if (ret) {
		dev_err(&pdev->dev, "failed to register /dev/ccci_rpc: %d\n", ret);
		goto err_fs;
	}

	ret = mtk_ccci_aud_register(ccci);
	if (ret) {
		dev_err(&pdev->dev, "failed to register /dev/ccci_aud: %d\n", ret);
		goto err_rpc;
	}

	device_init_wakeup(&pdev->dev, true);
	scoped_guard(spinlock_irqsave, &mtk_ccci_global_lock)
		mtk_ccci_global_dev = ccci;
	mtk_ccci_park_md(ccci);
	mtk_ccci_wwan_aux_register(ccci);

	dev_info(&pdev->dev, "MT6789 CCCI modem probed (nc=%pa c=%pa md=%pa, state=%s)\n",
		 &ccci->nc_smem_phys, &ccci->c_smem_phys, &ccci->md_img_phys,
		 mtk_ccci_state_names[READ_ONCE(ccci->state)]);
	return 0;

err_rpc:
	mtk_ccci_rpc_unregister(ccci);
err_fs:
	mtk_ccci_fs_unregister(ccci);
err_wq:
	destroy_workqueue(ccci->rx_wq);
err_clks:
	clk_bulk_disable_unprepare(ccci->num_ccif_clks, ccci->ccif_clks);
	return ret;
}

static void mtk_ccci_quiesce(struct mtk_ccci_dev *ccci)
{
	cancel_work_sync(&ccci->boot_work);
	if (ccci->md_running) {
		disable_irq(ccci->ccif_irq0);
		disable_irq(ccci->ccif_irq1);
		if (!atomic_read(&ccci->wdt_count))
			disable_irq(ccci->wdt_irq);
		ccci->md_running = false;
	}
	scoped_guard(mutex, &ccci->wwan_lock) {
		const struct mtk_ccci_wwan_ops *ops =
			rcu_dereference_protected(ccci->wwan_ops,
						  lockdep_is_held(&ccci->wwan_lock));

		if (ops && ops->quiesce)
			ops->quiesce(ccci);
	}
	mtk_ccci_aud_unregister(ccci);
	mtk_ccci_rpc_unregister(ccci);
	mtk_ccci_fs_unregister(ccci);
	cancel_work_sync(&ccci->exp_work);
	cancel_work_sync(&ccci->rx_work);
}

static void mtk_ccci_remove(struct platform_device *pdev)
{
	struct mtk_ccci_dev *ccci = platform_get_drvdata(pdev);
	int i;

	scoped_guard(spinlock_irqsave, &mtk_ccci_global_lock) {
		if (mtk_ccci_global_dev == ccci)
			mtk_ccci_global_dev = NULL;
	}

	mtk_ccci_wwan_aux_unregister(ccci);
	mtk_ccci_quiesce(ccci);
	destroy_workqueue(ccci->rx_wq);

	/*
	 * Do not power off MT6789_POWER_DOMAIN_MD while MD is running: BL31
	 * has no EL3 MD-stop SMC and asserting AXI protection would hang.
	 */
	clk_bulk_disable_unprepare(ccci->num_ccif_clks, ccci->ccif_clks);
	for (i = 0; i < ccci->num_ccif_clks; i++)
		clk_put(ccci->ccif_clks[i].clk);
}

static void mtk_ccci_shutdown(struct platform_device *pdev)
{
	struct mtk_ccci_dev *ccci = platform_get_drvdata(pdev);

	mtk_ccci_quiesce(ccci);
}

static int mtk_ccci_suspend(struct device *dev)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);
	const struct mtk_ccci_wwan_ops *ops;

	if (!ccci->md_running)
		return 0;

	guard(mutex)(&ccci->wwan_lock);
	ops = rcu_dereference_protected(ccci->wwan_ops,
					lockdep_is_held(&ccci->wwan_lock));
	if (ops && ops->suspend)
		ops->suspend(ccci);

	if (!device_may_wakeup(dev))
		return 0;

	enable_irq_wake(ccci->wdt_irq);
	enable_irq_wake(ccci->ccif_irq0);
	enable_irq_wake(ccci->ccif_irq1);
	if (ops && ops->set_irq_wake)
		ops->set_irq_wake(ccci, true);
	ccci->irq_wake_enabled = true;

	return 0;
}

static int mtk_ccci_resume(struct device *dev)
{
	struct mtk_ccci_dev *ccci = dev_get_drvdata(dev);
	const struct mtk_ccci_wwan_ops *ops;

	guard(mutex)(&ccci->wwan_lock);
	ops = rcu_dereference_protected(ccci->wwan_ops,
					lockdep_is_held(&ccci->wwan_lock));
	if (ccci->md_running && ops && ops->resume)
		ops->resume(ccci);

	if (!ccci->irq_wake_enabled)
		return 0;

	if (ops && ops->set_irq_wake)
		ops->set_irq_wake(ccci, false);
	disable_irq_wake(ccci->ccif_irq1);
	disable_irq_wake(ccci->ccif_irq0);
	disable_irq_wake(ccci->wdt_irq);
	ccci->irq_wake_enabled = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_ccci_pm_ops,
				mtk_ccci_suspend, mtk_ccci_resume);

static const struct of_device_id mtk_ccci_of_match[] = {
	{ .compatible = "mediatek,mt6789-ccci" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_ccci_of_match);

static struct platform_driver mtk_ccci_driver = {
	.probe = mtk_ccci_probe,
	.remove = mtk_ccci_remove,
	.shutdown = mtk_ccci_shutdown,
	.driver = {
		.name = "mtk-ccci",
		.of_match_table = mtk_ccci_of_match,
		.dev_groups = mtk_ccci_groups,
		.pm = pm_sleep_ptr(&mtk_ccci_pm_ops),
	},
};
module_platform_driver(mtk_ccci_driver);

MODULE_AUTHOR("sysretq0 <sysretq0@proton.me>");
MODULE_DESCRIPTION("MediaTek MT6789 CCCI Cellular Modem Core Driver");
MODULE_LICENSE("GPL");
