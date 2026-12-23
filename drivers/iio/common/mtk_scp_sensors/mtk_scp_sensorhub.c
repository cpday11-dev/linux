// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 SCP RV55 Sensor Hub IIO driver.
 *
 * Interfaces with the preloaded MT6789 SCP RV55 sensorhub 2.0 firmware over
 * hardware mailboxes (mbox1..3) and the reserved DRAM shared-memory rings,
 * exposing physical sensors (accelerometer, gyroscope, magnetometer, ambient
 * light, and proximity) as standard Linux IIO devices.
 *
 * Based on advan-x1-mainline by sysretq0 <sysretq0@proton.me>, adapted to
 * dynamically resolve LK-injected reserved-memory mblocks and scp-mem-tbl
 * sub-region layouts (e.g. Coolpad CPDAY11 0x6b0000 scp_share_mem).
 */

#include <linux/arm-smccc.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

/* EL3 BL31 SiP SMC ABIs verified against MT6789 TF-A */
#define MTK_SIP_SCP_DVFS_CONTROL \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, 0x232)
#define SCP_DVFS_RESOURCE_REQ		1
#define SCP_REQ_RELEASE			0
#define SCP_REQ_26M			1

#define MTK_SIP_TINYSYS_SCP_CONTROL \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, 0x528)
#define SCP_KERNEL_OP_RESET_RELEASE	3

/* SCP configuration & infracfg_ao awake-lock IPC registers */
#define SCP_TO_SPM_REG			0x0094
#define INFRACFG_SCP_IRQ_SET		0x0b14
#define INFRACFG_SCP_IRQ_CLEAR		0x0b18
#define SCP_AWAKE_KEY			0xa0
#define SCP_AWAKE_LOCK_BIT		BIT(0)
#define SCP_AWAKE_UNLOCK_BIT		BIT(1)
#define SCP_AWAKE_TIMEOUT_US		100000

/* Hardware mailbox offsets (64-slot / 256-byte SRAM window + set/clr IRQ) */
#define MBOX_SET_IRQ_OFF		0x0100
#define MBOX_CLR_IRQ_OFF		0x010c

/* MT6789 mbox1..3 pin bit indices and byte offsets (is64d=1 table) */
#define MBOX1_RECV_READY0_BIT		BIT(15)
#define MBOX1_RECV_READY0_OFF		0x0078

#define MBOX2_SEND_CTRL_BIT		BIT(0)
#define MBOX2_SEND_CTRL_OFF		0x0000
#define MBOX2_SEND_CTRL_MAX_BYTES	64

#define MBOX2_SEND_NOTIFY_BIT		BIT(8)
#define MBOX2_SEND_NOTIFY_OFF		0x0040
#define MBOX2_SEND_NOTIFY_BYTES		28

#define MBOX2_RECV_CTRL_BIT		BIT(13)
#define MBOX2_RECV_CTRL_OFF		0x0068

#define MBOX2_RECV_NOTIFY_BIT		BIT(14)
#define MBOX2_RECV_NOTIFY_OFF		0x0070

#define MBOX3_RECV_READY1_BIT		BIT(15)

/* SCP reserve-mem table IDs for sensorhub 2.0 shared rings */
#define SCP_MEM_ID_SENS_DATA		0x02
#define SCP_MEM_ID_SENS_SUPER		0x08
#define SCP_MEM_ID_SENS_LIST		0x09
#define SCP_MEM_ID_SENS_DEBUG		0x0a
#define SCP_MEM_ID_SENS_CUSTOM_W	0x0b
#define SCP_MEM_ID_SENS_CUSTOM_R	0x0c

/* Default CPDAY11 sub-region layout inside 0x6b0000 scp_share_mem */
#define SCP_DEF_DATA_OFF		0x0ca700
#define SCP_DEF_DATA_SIZE		0x100000
#define SCP_DEF_SUPER_OFF		0x56d800
#define SCP_DEF_SUPER_SIZE		0x010000
#define SCP_DEF_LIST_OFF		0x57d800
#define SCP_DEF_LIST_SIZE		0x001000
#define SCP_DEF_DEBUG_OFF		0x57e800
#define SCP_DEF_DEBUG_SIZE		0x002000
#define SCP_DEF_CUSTOM_W_OFF		0x580800
#define SCP_DEF_CUSTOM_W_SIZE		0x000100
#define SCP_DEF_CUSTOM_R_OFF		0x580900
#define SCP_DEF_CUSTOM_R_SIZE		0x000100

/* Sensorhub 2.0 protocol commands */
enum scp_sens_ctrl_cmd {
	SENS_COMM_CTRL_DISABLE_CMD	= 0,
	SENS_COMM_CTRL_ENABLE_CMD	= 1,
	SENS_COMM_CTRL_ENABLE_RAW_CMD	= 6,
	SENS_COMM_CTRL_DISABLE_RAW_CMD	= 7,
	SENS_COMM_CTRL_MASK_NOTIFY_CMD	= 8,
	SENS_COMM_CTRL_UNMASK_NOTIFY_CMD = 9,
	SENS_COMM_CTRL_SHARE_MEMORY_CMD	= 11,
};

enum scp_sens_notify_cmd {
	SENS_COMM_NOTIFY_DATA_CMD	= 0,
	SENS_COMM_NOTIFY_FULL_CMD	= 1,
	SENS_COMM_NOTIFY_READY_CMD	= 4,
	SENS_COMM_NOTIFY_LIST_CMD	= 5,
};

enum scp_shm_payload_type {
	SHM_TYPE_DATA		= 0,
	SHM_TYPE_SUPER_DATA	= 1,
	SHM_TYPE_LIST		= 2,
	SHM_TYPE_DEBUG		= 3,
	SHM_TYPE_CUSTOM_W	= 4,
	SHM_TYPE_CUSTOM_R	= 5,
	SHM_TYPE_COUNT		= 6,
};

/* Android/HF sensor types exposed by SCP RV55 */
#define SCP_SENSOR_INVALID	0
#define SCP_SENSOR_ACCEL	1
#define SCP_SENSOR_MAGN		2
#define SCP_SENSOR_GYRO		4
#define SCP_SENSOR_LIGHT	5
#define SCP_SENSOR_PROXIMITY	8
#define SCP_SENSOR_MAX_TYPE	72

#define SCP_ACTION_DATA		0

#define SCP_MAX_IIO_SENSORS	5
#define SCP_IDLE_DISABLE_MS	10000

/* Wire-format structs matching MT6789 SCP sensorhub 2.0 ABI */
struct scp_sens_batch {
	s64 delay_ns;
	s64 latency_ns;
} __packed __aligned(4);

struct scp_sens_shm_entry {
	u8 payload_type;
	u8 pad[3];
	u32 payload_base;
} __packed;

struct scp_sens_share_mem {
	u8 available_num;
	struct scp_sens_shm_entry base_info[4];
	u8 tail_pad[3];
} __packed __aligned(4);

struct scp_sens_ctrl {
	u8 sequence;
	u8 sensor_type;
	u8 command;
	u8 length;
	u8 crc8;
	u8 pad[3];
	u8 data[] __aligned(4);
} __packed __aligned(4);

struct scp_sens_ack {
	u8 sequence;
	u8 sensor_type;
	u8 command;
	s8 ret_val;
	u8 crc8;
	u8 pad[3];
} __packed __aligned(4);

struct scp_sens_notify {
	u8 sequence;
	u8 sensor_type;
	u8 command;
	u8 length;
	u8 crc8;
	u8 pad[3];
	s32 value[5];
} __packed __aligned(4);

struct scp_shm_base {
	u32 rp;
	u32 wp;
	u32 buffer_size;
	u32 item_size;
	u8 data[];
} __packed __aligned(4);

struct scp_shm_data {
	u8 sensor_type;
	u8 action;
	u8 accuracy;
	u8 pad;
	s64 timestamp;
	s32 value[6] __aligned(4);
} __packed __aligned(4);

struct scp_shm_info {
	u8 sensor_type;
	u8 pad[3];
	u32 gain;
	u8 name[16];
	u8 vendor[16];
} __packed __aligned(4);

static_assert(offsetof(struct scp_sens_ctrl, crc8) == 4);
static_assert(offsetof(struct scp_sens_ctrl, data) == 8);
static_assert(sizeof(struct scp_sens_ctrl) == 8);
static_assert(sizeof(struct scp_sens_ack) == 8);
static_assert(offsetof(struct scp_sens_ack, crc8) == 4);
static_assert(sizeof(struct scp_sens_notify) == 28);
static_assert(offsetof(struct scp_sens_notify, crc8) == 4);
static_assert(offsetof(struct scp_sens_notify, value) == 8);
static_assert(sizeof(struct scp_sens_share_mem) == 36);
static_assert(offsetof(struct scp_sens_share_mem, base_info) == 1);
static_assert(offsetof(struct scp_sens_share_mem, base_info[0].payload_base) == 5);
static_assert(sizeof(struct scp_sens_batch) == 16);
static_assert(sizeof(struct scp_shm_base) == 16);
static_assert(sizeof(struct scp_shm_data) == 36);
static_assert(sizeof(struct scp_shm_info) == 40);

struct scp_shm_region_cfg {
	u8 type;
	u32 off;
	u32 size;
	u32 item_size;
};

struct mtk_scp_hub;

struct mtk_scp_sensor {
	struct mtk_scp_hub *hub;
	struct iio_dev *indio_dev;
	struct delayed_work idle_work;
	struct completion sample_done;
	struct mutex lock;
	u8 sensor_type;
	u32 gain;
	char name[24];
	bool enabled;
	bool have_sample;
	s32 val[3];
};

struct mtk_scp_hub {
	struct device *dev;
	void __iomem *cfg_base;
	void __iomem *mbox1_base;
	void __iomem *mbox2_base;
	void __iomem *mbox3_base;
	struct regmap *infracfg;
	struct clk *scp_clk;

	phys_addr_t shm_phys;
	size_t shm_size;
	void __iomem *shm_virt;
	struct scp_shm_region_cfg shm_regions[SHM_TYPE_COUNT];
	struct scp_shm_base __iomem *data_shm;
	struct scp_shm_base __iomem *list_shm;

	struct mutex tx_lock;
	struct mutex ctrl_lock;
	struct mutex shm_read_lock;
	spinlock_t rx_lock;

	u8 tx_seq;

	struct completion scp_ready_done;
	struct completion sens_ready_done;
	struct completion ctrl_ack_done;
	struct completion list_done;

	struct scp_sens_ack last_ack;
	u32 list_wp;
	u8 list_rx_seq;
	u32 data_wp;

	struct work_struct init_work;
	struct work_struct data_work;

	bool ready;
	struct iio_mount_matrix mount_matrix;
	struct mtk_scp_sensor *sensors[SCP_MAX_IIO_SENSORS];
	unsigned int num_sensors;
	struct mtk_scp_sensor *by_type[SCP_SENSOR_MAX_TYPE];
};

/* MediaTek sensorhub 2.0 reflected CRC-8 (polynomial 0x8c, init 0) */
static const u8 scp_crc8_table[32] = {
	0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83,
	0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,
	0x00, 0x9d, 0x23, 0xbe, 0x46, 0xdb, 0x65, 0xf8,
	0x8c, 0x11, 0xaf, 0x32, 0xca, 0x57, 0xe9, 0x74,
};

static u8 scp_tiny_crc8(const void *buf, size_t len)
{
	const u8 *p = buf;
	u8 crc = 0;

	while (len--) {
		crc ^= *p++;
		crc = scp_crc8_table[crc & 0x0f] ^
		      scp_crc8_table[16 + ((crc >> 4) & 0x0f)];
	}
	return crc;
}

static void mbox_write_words(void __iomem *dst, const void *src, size_t bytes)
{
	const u32 *s = src;
	size_t i, words = DIV_ROUND_UP(bytes, 4);

	for (i = 0; i < words; i++)
		writel(s[i], dst + i * 4);
}

static void mbox_read_words(void *dst, void __iomem *src, size_t bytes)
{
	u32 *d = dst;
	size_t i, words = DIV_ROUND_UP(bytes, 4);

	for (i = 0; i < words; i++)
		d[i] = readl(src + i * 4);
}

static void scp_dvfs_req(u32 req_type)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_SCP_DVFS_CONTROL, SCP_DVFS_RESOURCE_REQ,
		      req_type, 0, 0, 0, 0, 0, &res);
}

static int scp_awake_ipc(struct mtk_scp_hub *hub, u32 bit)
{
	u32 val = 0;
	int tries;
	int ret = -ETIMEDOUT;

	regmap_write(hub->infracfg, INFRACFG_SCP_IRQ_SET, SCP_AWAKE_KEY | bit);
	for (tries = 0; tries < SCP_AWAKE_TIMEOUT_US / 10; tries++) {
		regmap_read(hub->infracfg, INFRACFG_SCP_IRQ_SET, &val);
		if ((val & SCP_AWAKE_KEY) != SCP_AWAKE_KEY)
			break;
		if (!(val & bit)) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	regmap_write(hub->infracfg, INFRACFG_SCP_IRQ_CLEAR, SCP_AWAKE_KEY | bit);
	return ret;
}

static int scp_mbox2_send(struct mtk_scp_hub *hub, u32 offset, u32 irq_bit,
			  const void *buf, size_t len)
{
	int tries, ret;

	guard(mutex)(&hub->tx_lock);

	ret = scp_awake_ipc(hub, SCP_AWAKE_LOCK_BIT);
	if (ret)
		return ret;

	for (tries = 0; tries < 200; tries++) {
		if (!(readl(hub->mbox2_base + MBOX_SET_IRQ_OFF) & irq_bit))
			break;
		usleep_range(500, 1000);
	}
	if (readl(hub->mbox2_base + MBOX_SET_IRQ_OFF) & irq_bit) {
		scp_awake_ipc(hub, SCP_AWAKE_UNLOCK_BIT);
		return -EBUSY;
	}

	mbox_write_words(hub->mbox2_base + offset, buf, len);
	mb();
	writel(irq_bit, hub->mbox2_base + MBOX_SET_IRQ_OFF);

	scp_awake_ipc(hub, SCP_AWAKE_UNLOCK_BIT);
	return 0;
}

static int scp_send_notify(struct mtk_scp_hub *hub, struct scp_sens_notify *n)
{
	int ret;

	guard(mutex)(&hub->ctrl_lock);

	n->sequence = hub->tx_seq;
	n->crc8 = scp_tiny_crc8(n, offsetof(struct scp_sens_notify, crc8));
	ret = scp_mbox2_send(hub, MBOX2_SEND_NOTIFY_OFF, MBOX2_SEND_NOTIFY_BIT,
			     n, sizeof(*n));
	if (!ret)
		hub->tx_seq++;
	return ret;
}

static int scp_send_ctrl(struct mtk_scp_hub *hub, u8 sensor_type, u8 cmd,
			 const void *payload, u8 len)
{
	u8 buf[MBOX2_SEND_CTRL_MAX_BYTES] = {};
	struct scp_sens_ctrl *ctrl = (struct scp_sens_ctrl *)buf;
	struct scp_sens_ack ack;
	unsigned long flags;
	size_t tx_len;
	int attempt, ret;

	tx_len = round_up(sizeof(*ctrl) + len, 4);
	if (tx_len > sizeof(buf))
		return -EINVAL;

	guard(mutex)(&hub->ctrl_lock);

	for (attempt = 0; attempt < 5; attempt++) {
		ctrl->sequence = hub->tx_seq;
		ctrl->sensor_type = sensor_type;
		ctrl->command = cmd;
		ctrl->length = len;
		ctrl->crc8 = scp_tiny_crc8(ctrl, offsetof(struct scp_sens_ctrl, crc8));
		if (len && payload)
			memcpy(ctrl->data, payload, len);

		reinit_completion(&hub->ctrl_ack_done);
		ret = scp_mbox2_send(hub, MBOX2_SEND_CTRL_OFF, MBOX2_SEND_CTRL_BIT,
				     buf, tx_len);
		if (ret)
			continue;

		hub->tx_seq++;

		if (!wait_for_completion_timeout(&hub->ctrl_ack_done,
						 msecs_to_jiffies(250))) {
			ret = -ETIMEDOUT;
			continue;
		}

		spin_lock_irqsave(&hub->rx_lock, flags);
		ack = hub->last_ack;
		spin_unlock_irqrestore(&hub->rx_lock, flags);

		if (ack.crc8 != scp_tiny_crc8(&ack, offsetof(struct scp_sens_ack, crc8))) {
			ret = -EBADMSG;
			continue;
		}
		if (ack.sequence != ctrl->sequence ||
		    ack.sensor_type != ctrl->sensor_type ||
		    ack.command != ctrl->command) {
			ret = -EPROTO;
			continue;
		}
		if (ack.ret_val < 0)
			return -EREMOTEIO;
		return 0;
	}

	return ret;
}

static void scp_shm_ring_init(struct scp_shm_base __iomem *base,
			      u32 total_bytes, u32 item_size)
{
	u32 usable = ((total_bytes - offsetof(struct scp_shm_base, data)) /
		      item_size) * item_size;

	writel(0, &base->rp);
	writel(0, &base->wp);
	writel(usable, &base->buffer_size);
	writel(item_size, &base->item_size);
	wmb();
}

static int scp_shm_ring_read(struct scp_shm_base __iomem *base, u32 wp,
			     void *dst, u32 max_bytes, u32 expected_item)
{
	u32 rp = readl(&base->rp);
	u32 buf_size = readl(&base->buffer_size);
	u32 item_size = readl(&base->item_size);
	u32 first, second, count;
	u8 __iomem *src = base->data;

	if (!buf_size || item_size != expected_item || wp >= buf_size || rp >= buf_size)
		return -EIO;
	if (wp == rp)
		return 0;

	if (wp > rp) {
		first = wp - rp;
		second = 0;
	} else {
		first = buf_size - rp;
		second = wp;
	}

	first = min(first, max_bytes);
	first -= first % item_size;
	second = min(max_bytes - first, second);
	second -= second % item_size;

	if (first)
		memcpy_fromio(dst, src + rp, first);
	if (second)
		memcpy_fromio((u8 *)dst + first, src, second);

	count = first + second;
	rp = (rp + count) % buf_size;
	wmb();
	writel(rp, &base->rp);

	return count;
}

static void scp_data_work_fn(struct work_struct *work)
{
	struct mtk_scp_hub *hub = container_of(work, struct mtk_scp_hub, data_work);
	struct scp_shm_data batch[16];
	unsigned long flags;
	u32 wp;
	int bytes, i, n;

	guard(mutex)(&hub->shm_read_lock);

	for (;;) {
		spin_lock_irqsave(&hub->rx_lock, flags);
		wp = hub->data_wp;
		spin_unlock_irqrestore(&hub->rx_lock, flags);

		bytes = scp_shm_ring_read(hub->data_shm, wp, batch, sizeof(batch),
					  sizeof(batch[0]));
		if (bytes <= 0)
			break;

		n = bytes / sizeof(batch[0]);
		for (i = 0; i < n; i++) {
			struct scp_shm_data *d = &batch[i];
			struct mtk_scp_sensor *s;

			if (d->action != SCP_ACTION_DATA ||
			    d->sensor_type >= SCP_SENSOR_MAX_TYPE)
				continue;

			s = hub->by_type[d->sensor_type];
			if (!s)
				continue;

			spin_lock_irqsave(&hub->rx_lock, flags);
			s->val[0] = d->value[0];
			s->val[1] = d->value[1];
			s->val[2] = d->value[2];
			s->have_sample = true;
			spin_unlock_irqrestore(&hub->rx_lock, flags);

			complete_all(&s->sample_done);
		}
	}
}

static irqreturn_t scp_mbox1_isr(int irq, void *data)
{
	struct mtk_scp_hub *hub = data;
	u32 status = readl(hub->mbox1_base + MBOX_CLR_IRQ_OFF);

	if (status & MBOX1_RECV_READY0_BIT)
		complete(&hub->scp_ready_done);

	writel(1, hub->cfg_base + SCP_TO_SPM_REG);
	if (status)
		writel(status, hub->mbox1_base + MBOX_CLR_IRQ_OFF);

	return IRQ_HANDLED;
}

static irqreturn_t scp_mbox2_isr(int irq, void *data)
{
	struct mtk_scp_hub *hub = data;
	u32 status = readl(hub->mbox2_base + MBOX_CLR_IRQ_OFF);
	unsigned long flags;

	if (status & MBOX2_RECV_CTRL_BIT) {
		struct scp_sens_ack ack;

		mbox_read_words(&ack, hub->mbox2_base + MBOX2_RECV_CTRL_OFF,
				sizeof(ack));
		spin_lock_irqsave(&hub->rx_lock, flags);
		hub->last_ack = ack;
		spin_unlock_irqrestore(&hub->rx_lock, flags);
		complete(&hub->ctrl_ack_done);
	}

	if (status & MBOX2_RECV_NOTIFY_BIT) {
		struct scp_sens_notify n;

		mbox_read_words(&n, hub->mbox2_base + MBOX2_RECV_NOTIFY_OFF,
				sizeof(n));
		if (n.crc8 == scp_tiny_crc8(&n, offsetof(struct scp_sens_notify, crc8))) {
			switch (n.command) {
			case SENS_COMM_NOTIFY_READY_CMD:
				complete(&hub->sens_ready_done);
				break;
			case SENS_COMM_NOTIFY_LIST_CMD:
				spin_lock_irqsave(&hub->rx_lock, flags);
				hub->list_wp = (u32)n.value[0];
				hub->list_rx_seq = n.sequence;
				spin_unlock_irqrestore(&hub->rx_lock, flags);
				complete(&hub->list_done);
				break;
			case SENS_COMM_NOTIFY_DATA_CMD:
			case SENS_COMM_NOTIFY_FULL_CMD:
				spin_lock_irqsave(&hub->rx_lock, flags);
				hub->data_wp = (u32)n.value[0];
				spin_unlock_irqrestore(&hub->rx_lock, flags);
				schedule_work(&hub->data_work);
				break;
			default:
				break;
			}
		}
	}

	writel(1, hub->cfg_base + SCP_TO_SPM_REG);
	if (status)
		writel(status, hub->mbox2_base + MBOX_CLR_IRQ_OFF);

	return IRQ_HANDLED;
}

static irqreturn_t scp_mbox3_isr(int irq, void *data)
{
	struct mtk_scp_hub *hub = data;
	u32 status = readl(hub->mbox3_base + MBOX_CLR_IRQ_OFF);

	if (status & MBOX3_RECV_READY1_BIT)
		complete(&hub->scp_ready_done);

	writel(1, hub->cfg_base + SCP_TO_SPM_REG);
	if (status)
		writel(status, hub->mbox3_base + MBOX_CLR_IRQ_OFF);

	return IRQ_HANDLED;
}

static int scp_sensor_set_enable(struct mtk_scp_sensor *s, bool enable)
{
	struct scp_sens_batch batch;
	int ret;

	if (enable == s->enabled)
		return 0;

	if (enable) {
		batch.delay_ns = (s->sensor_type == SCP_SENSOR_LIGHT ||
				  s->sensor_type == SCP_SENSOR_PROXIMITY) ?
				  100000000LL : 50000000LL;
		batch.latency_ns = 0;
		reinit_completion(&s->sample_done);
		ret = scp_send_ctrl(s->hub, s->sensor_type,
				    SENS_COMM_CTRL_ENABLE_CMD,
				    &batch, sizeof(batch));
		if (!ret) {
			s->enabled = true;
			/*
			 * Interrupt-driven proximity sensors (e.g. stk6a7x) do
			 * not emit an initial FAR event unless raw sampling is
			 * also enabled (which starts the 20 ms PS poll timer).
			 */
			if (s->sensor_type == SCP_SENSOR_PROXIMITY)
				scp_send_ctrl(s->hub, s->sensor_type,
					      SENS_COMM_CTRL_ENABLE_RAW_CMD,
					      NULL, 0);
		}
		return ret;
	}

	if (s->sensor_type == SCP_SENSOR_PROXIMITY)
		scp_send_ctrl(s->hub, s->sensor_type,
			      SENS_COMM_CTRL_DISABLE_RAW_CMD, NULL, 0);
	ret = scp_send_ctrl(s->hub, s->sensor_type,
			    SENS_COMM_CTRL_DISABLE_CMD, NULL, 0);
	s->enabled = false;
	s->have_sample = false;
	return ret;
}

static void scp_sensor_idle_fn(struct work_struct *work)
{
	struct mtk_scp_sensor *s =
		container_of(to_delayed_work(work), struct mtk_scp_sensor, idle_work);

	guard(mutex)(&s->lock);
	if (s->enabled)
		scp_sensor_set_enable(s, false);
}

static int scp_sensor_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int *val, int *val2, long mask)
{
	struct mtk_scp_sensor *s = iio_priv(indio_dev);
	unsigned long flags;
	bool fresh;
	s32 v;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		*val = 1;
		if (s->sensor_type == SCP_SENSOR_MAGN)
			/* Android reports uT * gain; Linux IIO expects Gauss (1 G = 100 uT) */
			*val2 = s->gain * 100;
		else
			*val2 = s->gain;
		return IIO_VAL_FRACTIONAL;

	case IIO_CHAN_INFO_RAW: {
		guard(mutex)(&s->lock);
		if (!s->hub->ready)
			return -EAGAIN;

		if (!s->enabled) {
			ret = scp_sensor_set_enable(s, true);
			if (ret)
				return ret;
		}
		mod_delayed_work(system_dfl_wq, &s->idle_work,
				 msecs_to_jiffies(SCP_IDLE_DISABLE_MS));

		spin_lock_irqsave(&s->hub->rx_lock, flags);
		fresh = s->have_sample;
		spin_unlock_irqrestore(&s->hub->rx_lock, flags);

		if (!fresh) {
			if (!wait_for_completion_timeout(&s->sample_done,
							 msecs_to_jiffies(500)))
				return -ETIMEDOUT;
		}

		spin_lock_irqsave(&s->hub->rx_lock, flags);
		v = s->val[chan->scan_index];
		spin_unlock_irqrestore(&s->hub->rx_lock, flags);

		if (s->sensor_type == SCP_SENSOR_PROXIMITY)
			/* SCP reports distance in cm (0=near, >0=far); IIO near = higher */
			*val = (v == 0) ? 1 : 0;
		else
			*val = v;
		return IIO_VAL_INT;
	}

	default:
		return -EINVAL;
	}
}

static ssize_t in_proximity_nearlevel_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	return sysfs_emit(buf, "1\n");
}

static IIO_DEVICE_ATTR_RO(in_proximity_nearlevel, 0);

static struct attribute *scp_prox_attrs[] = {
	&iio_dev_attr_in_proximity_nearlevel.dev_attr.attr,
	NULL,
};

static const struct attribute_group scp_prox_attr_group = {
	.attrs = scp_prox_attrs,
};

static const struct iio_info scp_sensor_iio_info = {
	.read_raw = scp_sensor_read_raw,
};

static const struct iio_info scp_prox_iio_info = {
	.read_raw = scp_sensor_read_raw,
	.attrs = &scp_prox_attr_group,
};

static const struct iio_mount_matrix *
scp_get_mount_matrix(const struct iio_dev *indio_dev,
		     const struct iio_chan_spec *chan)
{
	struct mtk_scp_sensor *s = iio_priv(indio_dev);

	return &s->hub->mount_matrix;
}

static const struct iio_chan_spec_ext_info scp_mount_matrix_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, scp_get_mount_matrix),
	{ }
};

#define SCP_3AXIS_CHAN(_type, _mod, _idx) {			\
	.type = (_type),					\
	.modified = 1,						\
	.channel2 = (_mod),					\
	.scan_index = (_idx),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	.ext_info = scp_mount_matrix_ext_info,			\
}

static const struct iio_chan_spec scp_accel_chans[] = {
	SCP_3AXIS_CHAN(IIO_ACCEL, IIO_MOD_X, 0),
	SCP_3AXIS_CHAN(IIO_ACCEL, IIO_MOD_Y, 1),
	SCP_3AXIS_CHAN(IIO_ACCEL, IIO_MOD_Z, 2),
};

static const struct iio_chan_spec scp_gyro_chans[] = {
	SCP_3AXIS_CHAN(IIO_ANGL_VEL, IIO_MOD_X, 0),
	SCP_3AXIS_CHAN(IIO_ANGL_VEL, IIO_MOD_Y, 1),
	SCP_3AXIS_CHAN(IIO_ANGL_VEL, IIO_MOD_Z, 2),
};

static const struct iio_chan_spec scp_magn_chans[] = {
	SCP_3AXIS_CHAN(IIO_MAGN, IIO_MOD_X, 0),
	SCP_3AXIS_CHAN(IIO_MAGN, IIO_MOD_Y, 1),
	SCP_3AXIS_CHAN(IIO_MAGN, IIO_MOD_Z, 2),
};

static const struct iio_chan_spec scp_light_chans[] = {
	{
		.type = IIO_LIGHT,
		.scan_index = 0,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static const struct iio_chan_spec scp_prox_chans[] = {
	{
		.type = IIO_PROXIMITY,
		.scan_index = 0,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static void scp_register_one_iio(struct mtk_scp_hub *hub,
				 const struct scp_shm_info *info)
{
	const struct iio_chan_spec *chans;
	const struct iio_info *iio_info = &scp_sensor_iio_info;
	struct iio_dev *indio_dev;
	struct mtk_scp_sensor *s;
	const char *iio_name;
	int num_chans, ret;

	dev_info(hub->dev, "discovered SCP sensor type=%u hw=%.16s vendor=%.16s gain=%u\n",
		 info->sensor_type, info->name, info->vendor, info->gain);

	if (hub->num_sensors >= SCP_MAX_IIO_SENSORS ||
	    info->sensor_type >= SCP_SENSOR_MAX_TYPE ||
	    hub->by_type[info->sensor_type] || !info->gain)
		return;

	switch (info->sensor_type) {
	case SCP_SENSOR_ACCEL:
		chans = scp_accel_chans;
		num_chans = ARRAY_SIZE(scp_accel_chans);
		iio_name = "mtk-scp-accel";
		break;
	case SCP_SENSOR_GYRO:
		chans = scp_gyro_chans;
		num_chans = ARRAY_SIZE(scp_gyro_chans);
		iio_name = "mtk-scp-gyro";
		break;
	case SCP_SENSOR_MAGN:
		chans = scp_magn_chans;
		num_chans = ARRAY_SIZE(scp_magn_chans);
		iio_name = "mtk-scp-magn";
		break;
	case SCP_SENSOR_LIGHT:
		chans = scp_light_chans;
		num_chans = ARRAY_SIZE(scp_light_chans);
		iio_name = "mtk-scp-light";
		break;
	case SCP_SENSOR_PROXIMITY:
		chans = scp_prox_chans;
		num_chans = ARRAY_SIZE(scp_prox_chans);
		iio_name = "mtk-scp-proximity";
		iio_info = &scp_prox_iio_info;
		break;
	default:
		return;
	}

	indio_dev = iio_device_alloc(hub->dev, sizeof(*s));
	if (!indio_dev)
		return;

	s = iio_priv(indio_dev);
	s->hub = hub;
	s->indio_dev = indio_dev;
	s->sensor_type = info->sensor_type;
	s->gain = info->gain;
	strscpy(s->name, iio_name, sizeof(s->name));
	mutex_init(&s->lock);
	init_completion(&s->sample_done);
	INIT_DELAYED_WORK(&s->idle_work, scp_sensor_idle_fn);

	indio_dev->name = s->name;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = iio_info;
	indio_dev->channels = chans;
	indio_dev->num_channels = num_chans;

	hub->by_type[info->sensor_type] = s;
	ret = iio_device_register(indio_dev);
	if (ret) {
		hub->by_type[info->sensor_type] = NULL;
		iio_device_free(indio_dev);
		dev_warn(hub->dev, "failed to register %s: %d\n", s->name, ret);
		return;
	}

	hub->sensors[hub->num_sensors++] = s;
	dev_info(hub->dev, "registered %s (hw=%.16s vendor=%.16s gain=%u)\n",
		 s->name, info->name, info->vendor, info->gain);
}

static void scp_init_shm_layout(struct mtk_scp_hub *hub)
{
	struct device_node *scp_np;
	int count, i;
	u32 off = 0;

	hub->shm_regions[SHM_TYPE_DATA] = (struct scp_shm_region_cfg){
		SHM_TYPE_DATA, SCP_DEF_DATA_OFF, SCP_DEF_DATA_SIZE,
		sizeof(struct scp_shm_data)
	};
	hub->shm_regions[SHM_TYPE_SUPER_DATA] = (struct scp_shm_region_cfg){
		SHM_TYPE_SUPER_DATA, SCP_DEF_SUPER_OFF, SCP_DEF_SUPER_SIZE, 76
	};
	hub->shm_regions[SHM_TYPE_LIST] = (struct scp_shm_region_cfg){
		SHM_TYPE_LIST, SCP_DEF_LIST_OFF, SCP_DEF_LIST_SIZE,
		sizeof(struct scp_shm_info)
	};
	hub->shm_regions[SHM_TYPE_DEBUG] = (struct scp_shm_region_cfg){
		SHM_TYPE_DEBUG, SCP_DEF_DEBUG_OFF, SCP_DEF_DEBUG_SIZE, 4040
	};
	hub->shm_regions[SHM_TYPE_CUSTOM_W] = (struct scp_shm_region_cfg){
		SHM_TYPE_CUSTOM_W, SCP_DEF_CUSTOM_W_OFF, SCP_DEF_CUSTOM_W_SIZE, 64
	};
	hub->shm_regions[SHM_TYPE_CUSTOM_R] = (struct scp_shm_region_cfg){
		SHM_TYPE_CUSTOM_R, SCP_DEF_CUSTOM_R_OFF, SCP_DEF_CUSTOM_R_SIZE, 64
	};

	scp_np = of_find_compatible_node(NULL, NULL, "mediatek,scp");
	if (!scp_np)
		return;

	count = of_property_count_u32_elems(scp_np, "scp-mem-tbl");
	if (count < 3 || (count % 3) != 0) {
		of_node_put(scp_np);
		return;
	}

	for (i = 0; i < count; i += 3) {
		u32 id = 0, sz = 0;

		if (of_property_read_u32_index(scp_np, "scp-mem-tbl", i, &id) ||
		    of_property_read_u32_index(scp_np, "scp-mem-tbl", i + 1, &sz))
			break;

		switch (id) {
		case SCP_MEM_ID_SENS_DATA:
			hub->shm_regions[SHM_TYPE_DATA].off = off;
			hub->shm_regions[SHM_TYPE_DATA].size = sz;
			break;
		case SCP_MEM_ID_SENS_SUPER:
			hub->shm_regions[SHM_TYPE_SUPER_DATA].off = off;
			hub->shm_regions[SHM_TYPE_SUPER_DATA].size = sz;
			break;
		case SCP_MEM_ID_SENS_LIST:
			hub->shm_regions[SHM_TYPE_LIST].off = off;
			hub->shm_regions[SHM_TYPE_LIST].size = sz;
			break;
		case SCP_MEM_ID_SENS_DEBUG:
			hub->shm_regions[SHM_TYPE_DEBUG].off = off;
			hub->shm_regions[SHM_TYPE_DEBUG].size = sz;
			break;
		case SCP_MEM_ID_SENS_CUSTOM_W:
			hub->shm_regions[SHM_TYPE_CUSTOM_W].off = off;
			hub->shm_regions[SHM_TYPE_CUSTOM_W].size = sz;
			break;
		case SCP_MEM_ID_SENS_CUSTOM_R:
			hub->shm_regions[SHM_TYPE_CUSTOM_R].off = off;
			hub->shm_regions[SHM_TYPE_CUSTOM_R].size = sz;
			break;
		default:
			break;
		}
		off += sz;
	}
	of_node_put(scp_np);

	dev_info(hub->dev, "scp-mem-tbl parsed: data=%#x(%#x) list=%#x(%#x) total=%#x\n",
		 hub->shm_regions[SHM_TYPE_DATA].off,
		 hub->shm_regions[SHM_TYPE_DATA].size,
		 hub->shm_regions[SHM_TYPE_LIST].off,
		 hub->shm_regions[SHM_TYPE_LIST].size,
		 off);
}

static int scp_configure_share_mem(struct mtk_scp_hub *hub)
{
	struct scp_sens_share_mem msg = {};
	int i, idx = 0, ret;

	for (i = 0; i < SHM_TYPE_COUNT; i++) {
		const struct scp_shm_region_cfg *r = &hub->shm_regions[i];
		struct scp_shm_base __iomem *b = hub->shm_virt + r->off;

		scp_shm_ring_init(b, r->size, r->item_size);
		if (r->type == SHM_TYPE_DATA)
			hub->data_shm = b;
		else if (r->type == SHM_TYPE_LIST)
			hub->list_shm = b;

		msg.base_info[idx].payload_type = r->type;
		msg.base_info[idx].payload_base = (u32)(hub->shm_phys + r->off);
		msg.available_num = ++idx;

		if (idx == ARRAY_SIZE(msg.base_info) || i == SHM_TYPE_COUNT - 1) {
			ret = scp_send_ctrl(hub, SCP_SENSOR_INVALID,
					    SENS_COMM_CTRL_SHARE_MEMORY_CMD,
					    &msg, sizeof(msg));
			if (ret)
				return ret;
			idx = 0;
			memset(&msg, 0, sizeof(msg));
		}
	}

	return 0;
}

static int scp_discover_sensors(struct mtk_scp_hub *hub)
{
	struct scp_sens_notify n = {};
	struct scp_shm_info list[32];
	unsigned long flags;
	u32 wp;
	int bytes, i, count, ret;

	for (i = 0; i < 3; i++) {
		writel(0, &hub->list_shm->rp);
		wmb();
		reinit_completion(&hub->list_done);

		memset(&n, 0, sizeof(n));
		n.sensor_type = SCP_SENSOR_INVALID;
		n.command = SENS_COMM_NOTIFY_LIST_CMD;
		n.length = 0;

		ret = scp_send_notify(hub, &n);
		if (ret)
			return ret;

		if (wait_for_completion_timeout(&hub->list_done, msecs_to_jiffies(1000)))
			break;
		ret = -ETIMEDOUT;
	}
	if (i == 3)
		return ret;

	spin_lock_irqsave(&hub->rx_lock, flags);
	wp = hub->list_wp;
	spin_unlock_irqrestore(&hub->rx_lock, flags);

	bytes = scp_shm_ring_read(hub->list_shm, wp, list, sizeof(list),
				  sizeof(list[0]));
	if (bytes <= 0)
		return bytes < 0 ? bytes : -ENODEV;

	count = bytes / sizeof(list[0]);
	for (i = 0; i < count; i++)
		scp_register_one_iio(hub, &list[i]);

	return 0;
}

static void scp_init_work_fn(struct work_struct *work)
{
	struct mtk_scp_hub *hub = container_of(work, struct mtk_scp_hub, init_work);
	struct scp_sens_notify ready_msg = {};
	struct arm_smccc_res res;
	int ret;

	/* Request 26M resource and release SCP Core 0 reset via EL3 BL31 */
	scp_dvfs_req(SCP_REQ_26M);
	arm_smccc_smc(MTK_SIP_TINYSYS_SCP_CONTROL, SCP_KERNEL_OP_RESET_RELEASE,
		      0, 0, 0, 0, 0, 0, &res);

	if (!wait_for_completion_timeout(&hub->scp_ready_done,
					 msecs_to_jiffies(5000))) {
		dev_warn(hub->dev, "SCP RV55 boot ready timeout (firmware preloaded by bootloader?)\n");
		scp_dvfs_req(SCP_REQ_RELEASE);
		return;
	}

	/* Clear pending SPM IPC bit after boot ready */
	writel(0xff, hub->cfg_base + SCP_TO_SPM_REG);
	scp_dvfs_req(SCP_REQ_RELEASE);

	/* Handshake with SCP sensorhub 2.0 task */
	reinit_completion(&hub->sens_ready_done);
	ready_msg.sequence = 0;
	ready_msg.sensor_type = SCP_SENSOR_INVALID;
	ready_msg.command = SENS_COMM_NOTIFY_READY_CMD;
	ready_msg.length = 0;

	ret = scp_send_notify(hub, &ready_msg);
	if (ret) {
		dev_err(hub->dev, "failed to send sensorhub ready notify: %d\n", ret);
		return;
	}

	if (!wait_for_completion_timeout(&hub->sens_ready_done,
					 msecs_to_jiffies(10000))) {
		dev_warn(hub->dev, "SCP sensorhub ready handshake timeout\n");
		return;
	}

	ret = scp_configure_share_mem(hub);
	if (ret) {
		dev_err(hub->dev, "failed to configure SCP shared memory: %d\n", ret);
		return;
	}

	hub->ready = true;
	ret = scp_discover_sensors(hub);
	if (ret) {
		dev_warn(hub->dev, "failed to query SCP sensor list: %d\n", ret);
		return;
	}

	dev_info(hub->dev, "MT6789 SCP RV55 sensorhub online (%u IIO sensors)\n",
		 hub->num_sensors);
}

static int scp_resolve_share_mem(struct mtk_scp_hub *hub)
{
	struct device *dev = hub->dev;
	struct device_node *rmem_np, *resv_root, *child;
	struct reserved_mem *rmem;
	struct resource res;
	int i;

	rmem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!rmem_np) {
		resv_root = of_find_node_by_path("/reserved-memory");
		if (resv_root) {
			for_each_child_of_node(resv_root, child) {
				if (strstr(child->name, "scp_share")) {
					rmem_np = child;
					break;
				}
			}
			of_node_put(resv_root);
		}
	}

	if (!rmem_np)
		return dev_err_probe(dev, -ENODEV,
				     "missing memory-region / LK scp_share mblock\n");

	rmem = of_reserved_mem_lookup(rmem_np);
	if (rmem) {
		hub->shm_phys = rmem->base;
		hub->shm_size = rmem->size;
	} else if (of_address_to_resource(rmem_np, 0, &res) == 0) {
		hub->shm_phys = res.start;
		hub->shm_size = resource_size(&res);
	} else {
		of_node_put(rmem_np);
		return dev_err_probe(dev, -EINVAL, "unreadable scp_share_mem region\n");
	}
	of_node_put(rmem_np);

	scp_init_shm_layout(hub);

	for (i = 0; i < SHM_TYPE_COUNT; i++) {
		const struct scp_shm_region_cfg *r = &hub->shm_regions[i];

		if (r->size <= offsetof(struct scp_shm_base, data) ||
		    (u64)r->off + r->size > hub->shm_size)
			return dev_err_probe(dev, -EINVAL,
					     "scp_share_mem too small (%#zx) for region %u (%#x+%#x)\n",
					     hub->shm_size, r->type, r->off, r->size);
	}

	dev_info(dev, "using scp_share_mem %pa size %#zx\n",
		 &hub->shm_phys, hub->shm_size);
	return 0;
}

static int mtk_scp_sensorhub_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_scp_hub *hub;
	int irq1, irq2, irq3, ret;

	hub = devm_kzalloc(dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;

	hub->dev = dev;
	platform_set_drvdata(pdev, hub);

	ret = iio_read_mount_matrix(dev, &hub->mount_matrix);
	if (ret)
		return ret;

	mutex_init(&hub->tx_lock);
	mutex_init(&hub->ctrl_lock);
	mutex_init(&hub->shm_read_lock);
	spin_lock_init(&hub->rx_lock);
	init_completion(&hub->scp_ready_done);
	init_completion(&hub->sens_ready_done);
	init_completion(&hub->ctrl_ack_done);
	init_completion(&hub->list_done);
	INIT_WORK(&hub->init_work, scp_init_work_fn);
	INIT_WORK(&hub->data_work, scp_data_work_fn);

	hub->cfg_base = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(hub->cfg_base))
		return PTR_ERR(hub->cfg_base);

	hub->mbox1_base = devm_platform_ioremap_resource_byname(pdev, "mbox1");
	if (IS_ERR(hub->mbox1_base))
		return PTR_ERR(hub->mbox1_base);

	hub->mbox2_base = devm_platform_ioremap_resource_byname(pdev, "mbox2");
	if (IS_ERR(hub->mbox2_base))
		return PTR_ERR(hub->mbox2_base);

	hub->mbox3_base = devm_platform_ioremap_resource_byname(pdev, "mbox3");
	if (IS_ERR(hub->mbox3_base))
		return PTR_ERR(hub->mbox3_base);

	hub->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(hub->infracfg))
		return dev_err_probe(dev, PTR_ERR(hub->infracfg),
				     "failed to lookup infracfg regmap\n");

	hub->scp_clk = devm_clk_get_enabled(dev, "scp");
	if (IS_ERR(hub->scp_clk))
		return dev_err_probe(dev, PTR_ERR(hub->scp_clk),
				     "failed to enable scp clock\n");

	ret = scp_resolve_share_mem(hub);
	if (ret)
		return ret;

	hub->shm_virt = devm_ioremap_wc(dev, hub->shm_phys, hub->shm_size);
	if (!hub->shm_virt)
		return -ENOMEM;

	irq1 = platform_get_irq_byname(pdev, "mbox1");
	if (irq1 < 0)
		return irq1;
	irq2 = platform_get_irq_byname(pdev, "mbox2");
	if (irq2 < 0)
		return irq2;
	irq3 = platform_get_irq_byname(pdev, "mbox3");
	if (irq3 < 0)
		return irq3;

	ret = devm_request_irq(dev, irq1, scp_mbox1_isr, 0, "scp-mbox1", hub);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq2, scp_mbox2_isr, 0, "scp-mbox2", hub);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq3, scp_mbox3_isr, 0, "scp-mbox3", hub);
	if (ret)
		return ret;

	schedule_work(&hub->init_work);
	return 0;
}

static void mtk_scp_sensorhub_remove(struct platform_device *pdev)
{
	struct mtk_scp_hub *hub = platform_get_drvdata(pdev);
	unsigned int i;

	cancel_work_sync(&hub->init_work);
	hub->ready = false;

	for (i = 0; i < hub->num_sensors; i++) {
		struct mtk_scp_sensor *s = hub->sensors[i];

		cancel_delayed_work_sync(&s->idle_work);
		iio_device_unregister(s->indio_dev);
		if (s->enabled)
			scp_sensor_set_enable(s, false);
		iio_device_free(s->indio_dev);
	}

	cancel_work_sync(&hub->data_work);
}

static int mtk_scp_sensorhub_suspend(struct device *dev)
{
	struct mtk_scp_hub *hub = dev_get_drvdata(dev);

	if (hub->ready)
		scp_send_ctrl(hub, SCP_SENSOR_INVALID,
			      SENS_COMM_CTRL_MASK_NOTIFY_CMD, NULL, 0);
	return 0;
}

static int mtk_scp_sensorhub_resume(struct device *dev)
{
	struct mtk_scp_hub *hub = dev_get_drvdata(dev);

	if (hub->ready)
		scp_send_ctrl(hub, SCP_SENSOR_INVALID,
			      SENS_COMM_CTRL_UNMASK_NOTIFY_CMD, NULL, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_scp_sensorhub_pm_ops,
				mtk_scp_sensorhub_suspend,
				mtk_scp_sensorhub_resume);

static const struct of_device_id mtk_scp_sensorhub_of_match[] = {
	{ .compatible = "mediatek,mt6789-scp-sensorhub" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_scp_sensorhub_of_match);

static struct platform_driver mtk_scp_sensorhub_driver = {
	.probe = mtk_scp_sensorhub_probe,
	.remove = mtk_scp_sensorhub_remove,
	.driver = {
		.name = "mtk-scp-sensorhub",
		.of_match_table = mtk_scp_sensorhub_of_match,
		.pm = pm_sleep_ptr(&mtk_scp_sensorhub_pm_ops),
	},
};
module_platform_driver(mtk_scp_sensorhub_driver);

MODULE_AUTHOR("sysretq0 <sysretq0@proton.me>");
MODULE_DESCRIPTION("MediaTek MT6789 SCP RV55 Sensor Hub IIO driver");
MODULE_LICENSE("GPL");
