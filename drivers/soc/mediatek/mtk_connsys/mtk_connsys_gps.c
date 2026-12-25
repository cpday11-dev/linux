// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CONNSYS GPS (STP L1/L5, External LNA, EMI & FW Log) Driver
 *
 * Bridges the MT6789 CONNSYS core (WMT/STP/VCN28/EMI) to Linux userspace GNSS
 * engines (e.g. opengps-mtk / MediaTek MNL) via the standard MTK STP GPS
 * character interfaces:
 *   - /dev/stpgps     : GPS L1 STP channel 2 + COMBO_IOC_GPS_* ioctl ABI
 *   - /dev/stpgps2    : GPS L5 STP channel 6 (registered on MT6635 A-die)
 *   - /dev/gps_emi    : CONNSYS shared EMI slice (+0x400000) accessor
 *   - /dev/fw_log_gps : GPS firmware log control (WMT_OP_GPS_MCU_CTRL 0x32)
 *
 * Also manages external GPS LNA pinctrl states (disable / dsp_ctrl / enable)
 * and CONNSYS whole-chip reset notifications.
 */

#include <linux/atomic.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#ifdef CONFIG_ARM64
#include <asm/arch_timer.h>
#endif

#include <linux/soc/mediatek/mtk_connsys.h>

#define MTK_GPS_MAX_IO_SIZE		16384
#define MTK_GPS_RX_FIFO_SIZE		32768
#define MTK_GPS_STP_TX_CHUNK		1984
#define MTK_GPS_WAIT_READY_MS		35000

#define MTK_GPS_DEFAULT_EMI_OFFSET	0x400000U
#define MTK_GPS_DEFAULT_EMI_SIZE	0x100000U
#define MTK_GPS_EMI_MAX_READ		0x050000U

/* MediaTek /dev/stpgps & /dev/stpgps2 ioctl ABI */
#define COMBO_IOC_GPS_HWVER		7
#define COMBO_IOC_GPS_FWVER		8
#define COMBO_IOC_GPS_READ_EFUSE	9
#define COMBO_IOC_GPS_SET_ACTIVE_FLAG	10
#define COMBO_IOC_GPS_CO_CLOCK_FLAG_GET	11
#define COMBO_IOC_GPS_TRIGGER_ASSERT	12
#define COMBO_IOC_GPS_QUERY_RST_STATUS	13
#define COMBO_IOC_GPS_HOLD_WAKELOCK	14
#define COMBO_IOC_GPS_RELEASE_WAKELOCK	15
#define COMBO_IOC_GET_GPS_LNA_PIN	16
#define COMBO_IOC_GPS_HW_SUSPEND	18
#define COMBO_IOC_GPS_HW_RESUME		19
#define COMBO_IOC_GPS_LISTEN_RST_EVT	20
#define COMBO_IOC_GPS_GET_MD_STATUS	21
#define COMBO_IOC_GPS_L5_LNA_CTRL	27
#define COMBO_IOC_GPS_GET_BOOT_TIME	28
#define COMBO_IOC_GPS_GET_PMIC_STATUS	29

#define MTK_GPS_RST_RET_RESETTING	(-888)
#define MTK_GPS_RST_RET_DONE		(-889)

/* MediaTek /dev/gps_emi ioctl ABI */
#define IOCTL_EMI_MEMORY_INIT		1
#define IOCTL_MNL_NVRAM_FILE_TO_MEM	2
#define IOCTL_MNL_NVRAM_MEM_TO_FILE	3
#define IOCTL_ADC_CAPTURE_ADDR_GET	4

/* MediaTek /dev/fw_log_gps ioctl ABI */
#define GPS_FW_LOG_IOCTL_ON_OFF		_IOW(0xfc, 0, int)
#define GPS_FW_LOG_IOCTL_SET_LEVEL	_IOW(0xfc, 1, int)
#define GPS_FW_LOG_IOCTL_GET_LEVEL	_IOW(0xfc, 2, int)

/* WMT_OP_GPS_MCU_CTRL (0x32) sub-opcodes */
#define GPS_MCU_OP_HW_SUSPEND		0x04
#define GPS_MCU_OP_HW_RESUME		0x05
#define GPS_MCU_OP_FWLOG_CTRL		0x06

struct mtk_gps_boot_time {
	s64 boottime_ns;
	u64 arch_counter;
};

enum mtk_gps_link_id {
	MTK_GPS_LINK_L1 = 0,
	MTK_GPS_LINK_L5 = 1,
	MTK_GPS_LINK_MAX
};

enum mtk_gps_ctrl_status {
	MTK_GPS_CLOSED = 0,
	MTK_GPS_OPENED = 1,
	MTK_GPS_SUSPENDED = 2,
};

enum mtk_gps_rst_status {
	MTK_GPS_RST_NONE = 0,
	MTK_GPS_RST_RESETTING = 1,
	MTK_GPS_RST_DONE = 2,
};

enum mtk_gps_lna_state {
	MTK_GPS_LNA_DISABLE = 0,
	MTK_GPS_LNA_DSP_CTRL = 1,
	MTK_GPS_LNA_ENABLE = 2,
	MTK_GPS_LNA_MAX
};

struct mtk_connsys_gps;

struct mtk_gps_link {
	struct mtk_connsys_gps *gps;
	enum mtk_gps_link_id id;
	enum mtk_connsys_func func;
	enum mtk_connsys_stp_ch stp_ch;
	const char *name;

	struct miscdevice miscdev;
	bool misc_registered;

	struct mutex lock;		/* serializes open/close/suspend/resume */
	struct mutex rx_read_lock;	/* protects rx_bounce during read() */
	struct mutex tx_lock;		/* protects tx_buf during write() */

	unsigned int open_cnt;
	enum mtk_gps_ctrl_status status;
	bool active_flag;

	struct wakeup_source *ws;
	bool ws_held;

	spinlock_t rx_lock;		/* protects rx_fifo producer/consumer */
	struct kfifo rx_fifo;
	wait_queue_head_t rx_wq;
	u8 *rx_bounce;
	u8 *tx_buf;

	atomic_t rst_status;
	bool rst_evt_pending;
	wait_queue_head_t rst_wq;

	struct pinctrl_state *lna_states[MTK_GPS_LNA_MAX];
	enum mtk_gps_lna_state lna_cur;

	atomic64_t rx_bytes;
	atomic64_t tx_bytes;
	atomic64_t rx_pkts;
	atomic64_t tx_pkts;
	atomic64_t rx_drops;
};

struct mtk_connsys_gps {
	struct device *dev;
	struct mtk_connsys_dev *connsys;

	struct pinctrl *pinctrl;
	struct mutex lna_lock;		/* serializes LNA pinctrl transitions */

	struct mtk_gps_link links[MTK_GPS_LINK_MAX];

	/* Shared CONNSYS EMI slice */
	u32 emi_offset;
	u32 emi_size;
	phys_addr_t gps_emi_phys;
	bool emi_inited;
	struct mutex emi_lock;		/* serializes EMI init and reads */
	struct miscdevice emi_miscdev;
	bool emi_registered;

	/* Firmware log control chardev */
	struct mutex fwlog_lock;	/* protects fwlog state & WMT ctrl */
	bool fwlog_enabled;
	u32 fwlog_level;
	struct miscdevice fwlog_miscdev;
	bool fwlog_registered;

	struct notifier_block reset_nb;
	struct delayed_work l5_probe_work;
	unsigned int l5_probe_retries;
};

static inline u64 mtk_gps_read_arch_counter(void)
{
#ifdef CONFIG_ARM64
	return __arch_counter_get_cntvct();
#else
	return (u64)ktime_get_raw_ns();
#endif
}

/*
 * External GPS LNA Pinctrl Control
 */
static const char *mtk_gps_lna_state_name(enum mtk_gps_lna_state st)
{
	switch (st) {
	case MTK_GPS_LNA_DISABLE:
		return "disable";
	case MTK_GPS_LNA_DSP_CTRL:
		return "dsp_ctrl";
	case MTK_GPS_LNA_ENABLE:
		return "enable";
	default:
		return "unknown";
	}
}

static const char *mtk_gps_status_name(enum mtk_gps_ctrl_status st)
{
	switch (st) {
	case MTK_GPS_CLOSED:
		return "closed";
	case MTK_GPS_OPENED:
		return "opened";
	case MTK_GPS_SUSPENDED:
		return "suspended";
	default:
		return "unknown";
	}
}

static void mtk_gps_lna_ctrl(struct mtk_gps_link *link, bool on, bool force)
{
	struct mtk_connsys_gps *gps = link->gps;
	enum mtk_gps_lna_state target;
	struct pinctrl_state *st;
	int ret;

	if (!gps->pinctrl)
		return;

	if (!on)
		target = MTK_GPS_LNA_DISABLE;
	else if (force)
		target = MTK_GPS_LNA_ENABLE;
	else
		target = MTK_GPS_LNA_DSP_CTRL;

	st = link->lna_states[target];
	if (!st)
		return;

	guard(mutex)(&gps->lna_lock);
	if (link->lna_cur == target)
		return;

	ret = pinctrl_select_state(gps->pinctrl, st);
	if (ret) {
		dev_warn(gps->dev, "%s: failed to select LNA state %s: %d\n",
			 link->name, mtk_gps_lna_state_name(target), ret);
		return;
	}

	link->lna_cur = target;
	dev_dbg(gps->dev, "%s: LNA -> %s\n",
		link->name, mtk_gps_lna_state_name(target));
}

static void mtk_gps_wakelock_ctrl(struct mtk_gps_link *link, bool hold)
{
	if (!link->ws)
		return;

	if (hold && !link->ws_held) {
		__pm_stay_awake(link->ws);
		link->ws_held = true;
	} else if (!hold && link->ws_held) {
		__pm_relax(link->ws);
		link->ws_held = false;
	}
}

/*
 * STP RX Callback & WMT Reset Notifier
 */
static void mtk_gps_stp_rx_cb(void *ctx, const u8 *buf, size_t len)
{
	struct mtk_gps_link *link = ctx;
	unsigned long flags;
	unsigned int pushed;

	if (!buf || !len)
		return;

	spin_lock_irqsave(&link->rx_lock, flags);
	pushed = kfifo_in(&link->rx_fifo, buf, len);
	spin_unlock_irqrestore(&link->rx_lock, flags);

	atomic64_add(pushed, &link->rx_bytes);
	atomic64_inc(&link->rx_pkts);
	if (pushed < len) {
		atomic64_add(len - pushed, &link->rx_drops);
		dev_warn_ratelimited(link->gps->dev,
				     "%s: RX FIFO overflow, dropped %zu bytes\n",
				     link->name, len - pushed);
	}

	wake_up_interruptible(&link->rx_wq);
}

static int mtk_gps_reset_notifier(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct mtk_connsys_gps *gps =
		container_of(nb, struct mtk_connsys_gps, reset_nb);
	int i;

	for (i = 0; i < MTK_GPS_LINK_MAX; i++) {
		struct mtk_gps_link *link = &gps->links[i];

		if (event == MTK_CONNSYS_RESET_START) {
			atomic_set(&link->rst_status, MTK_GPS_RST_RESETTING);
		} else if (event == MTK_CONNSYS_RESET_END ||
			   event == MTK_CONNSYS_RESET_FAILED) {
			atomic_set(&link->rst_status, MTK_GPS_RST_DONE);
		} else {
			continue;
		}

		WRITE_ONCE(link->rst_evt_pending, true);
		wake_up_interruptible_all(&link->rx_wq);
		wake_up_interruptible_all(&link->rst_wq);
	}

	return NOTIFY_OK;
}

/*
 * GPS Hardware Suspend / Resume & FW Log Control (WMT_OP_GPS_MCU_CTRL 0x32)
 */
static int mtk_gps_hw_suspend_mcu_ctrl(struct mtk_gps_link *link,
				       bool suspend, unsigned long mode)
{
	u8 tx[2] = {
		suspend ? GPS_MCU_OP_HW_SUSPEND : GPS_MCU_OP_HW_RESUME,
		(u8)mode,
	};
	u8 rx[3] = { 0 };
	size_t rx_len = 0;
	int ret;

	ret = mtk_connsys_gps_mcu_ctrl(link->gps->connsys, tx, sizeof(tx),
				       rx, sizeof(rx), &rx_len);
	if (ret) {
		dev_warn(link->gps->dev,
			 "%s: GPS MCU %s(mode=%lu) failed: %d\n",
			 link->name, suspend ? "suspend" : "resume", mode, ret);
		return ret;
	}

	if (rx_len >= 1 && rx[0] == 0)
		return 0;

	/*
	 * Stock protocol: resume with mode=2 returning rx[0]==6 means DSP
	 * requested a force code reload while leaving stop mode.
	 */
	if (!suspend && mode == 2 && rx_len >= 1 && rx[0] == 6) {
		dev_info(link->gps->dev,
			 "%s: GPS MCU resume requested force code move (rx[0]=6)\n",
			 link->name);
		if (link->status == MTK_GPS_SUSPENDED)
			WRITE_ONCE(link->status, MTK_GPS_OPENED);
		return -EIO;
	}

	dev_warn(link->gps->dev,
		 "%s: GPS MCU %s(mode=%lu) unexpected rx_len=%zu rx[0]=%u\n",
		 link->name, suspend ? "suspend" : "resume", mode,
		 rx_len, rx_len ? rx[0] : 0xff);
	return -EIO;
}

static int mtk_gps_hw_suspend(struct mtk_gps_link *link, unsigned long mode)
{
	struct mtk_connsys_gps *gps = link->gps;
	int ret;

	guard(mutex)(&link->lock);
	if (link->status != MTK_GPS_OPENED) {
		dev_warn(gps->dev, "%s: hw_suspend in invalid status %s\n",
			 link->name, mtk_gps_status_name(link->status));
		return -EINVAL;
	}

	ret = mtk_gps_hw_suspend_mcu_ctrl(link, true, mode);
	if (ret)
		return -EINVAL;

	ret = mtk_connsys_gps_suspend_ctrl(gps->connsys, link->func, true);
	if (ret)
		dev_warn(gps->dev, "%s: connsys gps suspend ctrl failed: %d\n",
			 link->name, ret);

	mtk_connsys_stp_unregister_rx(gps->connsys, link->stp_ch);
	mtk_gps_wakelock_ctrl(link, false);
	WRITE_ONCE(link->status, MTK_GPS_SUSPENDED);
	return 0;
}

static int mtk_gps_hw_resume(struct mtk_gps_link *link, unsigned long mode)
{
	struct mtk_connsys_gps *gps = link->gps;
	int ret;

	guard(mutex)(&link->lock);
	if (link->status != MTK_GPS_SUSPENDED) {
		dev_warn(gps->dev, "%s: hw_resume in invalid status %s\n",
			 link->name, mtk_gps_status_name(link->status));
		return -EINVAL;
	}

	mtk_gps_wakelock_ctrl(link, true);

	ret = mtk_connsys_gps_suspend_ctrl(gps->connsys, link->func, false);
	if (ret)
		dev_warn(gps->dev, "%s: connsys gps resume ctrl failed: %d\n",
			 link->name, ret);

	mtk_connsys_stp_register_rx(gps->connsys, link->stp_ch,
				    mtk_gps_stp_rx_cb, link);

	ret = mtk_gps_hw_suspend_mcu_ctrl(link, false, mode);
	if (ret)
		return -EINVAL;

	WRITE_ONCE(link->status, MTK_GPS_OPENED);
	return 0;
}

static int mtk_gps_fwlog_ctrl(struct mtk_connsys_gps *gps, bool on)
{
	u8 tx[17] = { 0 };
	u8 rx[20] = { 0 };
	size_t rx_len = 0;
	u64 now_ns;
	u32 ms0;
	int ret;

	guard(mutex)(&gps->fwlog_lock);
	gps->fwlog_enabled = on;

	if (!mtk_connsys_is_ready(gps->connsys))
		return 0;

	now_ns = ktime_get_ns();
	ms0 = (u32)div_u64(now_ns, NSEC_PER_MSEC);

	tx[0] = GPS_MCU_OP_FWLOG_CTRL;
	tx[1] = on ? 1 : 0;
	put_unaligned_le32(ms0, &tx[5]);
	put_unaligned_le64(now_ns, &tx[9]);

	ret = mtk_connsys_gps_mcu_ctrl(gps->connsys, tx, sizeof(tx),
				       rx, sizeof(rx), &rx_len);
	dev_dbg(gps->dev, "GPS fwlog(%u): ret=%d rx_len=%zu rx[0]=%u\n",
		on, ret, rx_len, rx_len ? rx[0] : 0);
	return ret;
}

/*
 * /dev/stpgps & /dev/stpgps2 File Operations
 */
static struct mtk_gps_link *file_to_gps_link(struct file *file)
{
	struct miscdevice *mdev = file->private_data;

	return container_of(mdev, struct mtk_gps_link, miscdev);
}

static int mtk_gps_open(struct inode *inode, struct file *file)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	struct mtk_connsys_gps *gps = link->gps;
	unsigned long flags;
	int ret;

	if (mtk_connsys_is_resetting(gps->connsys))
		return -EAGAIN;

	if (!mtk_connsys_is_ready(gps->connsys)) {
		ret = mtk_connsys_wait_ready(gps->connsys,
					     MTK_GPS_WAIT_READY_MS);
		if (ret) {
			dev_err(gps->dev, "%s: CONNSYS not ready: %d\n",
				link->name, ret);
			return ret;
		}
	}

	if (link->id == MTK_GPS_LINK_L5 &&
	    mtk_connsys_get_adie_id(gps->connsys) != MTK_CONNSYS_ADIE_MT6635)
		return -ENODEV;

	ret = mutex_lock_interruptible(&link->lock);
	if (ret)
		return ret;

	if (link->open_cnt > 0) {
		link->open_cnt++;
		mutex_unlock(&link->lock);
		return 0;
	}

	if (mtk_connsys_is_resetting(gps->connsys)) {
		mutex_unlock(&link->lock);
		return -EAGAIN;
	}

	spin_lock_irqsave(&link->rx_lock, flags);
	kfifo_reset(&link->rx_fifo);
	spin_unlock_irqrestore(&link->rx_lock, flags);

	mtk_gps_lna_ctrl(link, true, false);

	ret = mtk_connsys_stp_register_rx(gps->connsys, link->stp_ch,
					  mtk_gps_stp_rx_cb, link);
	if (ret) {
		mtk_gps_lna_ctrl(link, false, false);
		mutex_unlock(&link->lock);
		return ret;
	}

	ret = mtk_connsys_func_on(gps->connsys, link->func);
	if (ret) {
		dev_err(gps->dev, "%s: WMT turn on GPS failed: %d\n",
			link->name, ret);
		mtk_connsys_stp_unregister_rx(gps->connsys, link->stp_ch);
		mtk_gps_lna_ctrl(link, false, false);
		mutex_unlock(&link->lock);
		return ret;
	}

	atomic_set(&link->rst_status, MTK_GPS_RST_NONE);
	WRITE_ONCE(link->rst_evt_pending, false);
	WRITE_ONCE(link->status, MTK_GPS_OPENED);
	link->open_cnt = 1;
	mtk_gps_wakelock_ctrl(link, true);

	mutex_unlock(&link->lock);

	if (gps->fwlog_enabled)
		mtk_gps_fwlog_ctrl(gps, true);

	dev_info(gps->dev, "%s: opened (adie=0x%04x, stp_ch=%u)\n",
		 link->name, mtk_connsys_get_adie_id(gps->connsys),
		 link->stp_ch);
	return 0;
}

static int mtk_gps_release(struct inode *inode, struct file *file)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	struct mtk_connsys_gps *gps = link->gps;
	int ret = 0;

	guard(mutex)(&link->lock);
	if (link->open_cnt == 0)
		return 0;
	if (--link->open_cnt > 0)
		return 0;

	mtk_connsys_stp_unregister_rx(gps->connsys, link->stp_ch);

	ret = mtk_connsys_func_off(gps->connsys, link->func);
	if (ret)
		dev_warn(gps->dev, "%s: WMT turn off GPS returned %d\n",
			 link->name, ret);

	mtk_gps_lna_ctrl(link, false, false);
	mtk_gps_wakelock_ctrl(link, false);

	link->active_flag = false;
	WRITE_ONCE(link->status, MTK_GPS_CLOSED);
	WRITE_ONCE(link->rst_evt_pending, true);
	wake_up_interruptible_all(&link->rx_wq);
	wake_up_interruptible_all(&link->rst_wq);

	dev_info(gps->dev, "%s: closed\n", link->name);
	return 0;
}

static ssize_t mtk_gps_read(struct file *file, char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	unsigned long flags;
	unsigned int copied;
	int ret;

	if (count == 0)
		return 0;
	if (count > MTK_GPS_MAX_IO_SIZE)
		count = MTK_GPS_MAX_IO_SIZE;

	ret = mutex_lock_interruptible(&link->rx_read_lock);
	if (ret)
		return ret;

	for (;;) {
		spin_lock_irqsave(&link->rx_lock, flags);
		copied = kfifo_out(&link->rx_fifo, link->rx_bounce, count);
		spin_unlock_irqrestore(&link->rx_lock, flags);

		if (copied > 0)
			break;

		if (atomic_read(&link->rst_status) != MTK_GPS_RST_NONE ||
		    READ_ONCE(link->status) == MTK_GPS_CLOSED) {
			mutex_unlock(&link->rx_read_lock);
			return -EIO;
		}

		if (file->f_flags & O_NONBLOCK) {
			mutex_unlock(&link->rx_read_lock);
			return -EAGAIN;
		}

		ret = wait_event_interruptible(link->rx_wq,
					       !kfifo_is_empty(&link->rx_fifo) ||
					       atomic_read(&link->rst_status) != MTK_GPS_RST_NONE ||
					       READ_ONCE(link->status) == MTK_GPS_CLOSED);
		if (ret) {
			mutex_unlock(&link->rx_read_lock);
			return ret;
		}
	}

	if (copy_to_user(buf, link->rx_bounce, copied)) {
		mutex_unlock(&link->rx_read_lock);
		return -EFAULT;
	}

	mutex_unlock(&link->rx_read_lock);
	return copied;
}

static ssize_t mtk_gps_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	struct mtk_connsys_gps *gps = link->gps;
	size_t sent = 0;
	int ret;

	if (count == 0)
		return -EINVAL;
	if (count > MTK_GPS_MAX_IO_SIZE)
		count = MTK_GPS_MAX_IO_SIZE;

	ret = mutex_lock_interruptible(&link->tx_lock);
	if (ret)
		return ret;

	if (READ_ONCE(link->status) != MTK_GPS_OPENED ||
	    !mtk_connsys_is_ready(gps->connsys)) {
		mutex_unlock(&link->tx_lock);
		return -EIO;
	}

	if (copy_from_user(link->tx_buf, buf, count)) {
		mutex_unlock(&link->tx_lock);
		return -EFAULT;
	}

	while (sent < count) {
		size_t chunk = min_t(size_t, count - sent,
				     MTK_GPS_STP_TX_CHUNK);

		ret = mtk_connsys_stp_send(gps->connsys, link->stp_ch,
					   link->tx_buf + sent, chunk);
		if (ret < 0) {
			mutex_unlock(&link->tx_lock);
			return sent ? (ssize_t)sent : ret;
		}
		sent += chunk;
		atomic64_add(chunk, &link->tx_bytes);
		atomic64_inc(&link->tx_pkts);
	}

	mutex_unlock(&link->tx_lock);
	return sent;
}

static __poll_t mtk_gps_poll(struct file *file, poll_table *wait)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	__poll_t mask = 0;

	poll_wait(file, &link->rx_wq, wait);

	if (atomic_read(&link->rst_status) != MTK_GPS_RST_NONE ||
	    READ_ONCE(link->status) == MTK_GPS_CLOSED)
		mask |= EPOLLERR | EPOLLHUP;
	else
		mask |= EPOLLOUT | EPOLLWRNORM;

	if (!kfifo_is_empty(&link->rx_fifo))
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static long mtk_gps_listen_rst_evt(struct mtk_gps_link *link)
{
	int ret;

	ret = wait_event_interruptible(link->rst_wq,
				       READ_ONCE(link->rst_evt_pending) ||
				       atomic_read(&link->rst_status) != MTK_GPS_RST_NONE ||
				       READ_ONCE(link->status) == MTK_GPS_CLOSED);
	if (ret)
		return ret;

	WRITE_ONCE(link->rst_evt_pending, false);
	return 0;
}

static long mtk_gps_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	struct mtk_gps_link *link = file_to_gps_link(file);
	struct mtk_connsys_gps *gps = link->gps;
	void __user *uarg = (void __user *)arg;
	u32 val;

	switch (cmd) {
	case 0:
	case 1:
		return -EINVAL;

	case COMBO_IOC_GPS_HWVER:
		val = mtk_connsys_get_hw_ver(gps->connsys);
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;

	case COMBO_IOC_GPS_FWVER:
		val = mtk_connsys_get_fw_ver(gps->connsys);
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;

	case COMBO_IOC_GPS_READ_EFUSE:
		return 0;

	case COMBO_IOC_GPS_SET_ACTIVE_FLAG:
		link->active_flag = true;
		return 0;

	case COMBO_IOC_GPS_CO_CLOCK_FLAG_GET:
		return (s8)mtk_connsys_get_co_clock_flag(gps->connsys);

	case COMBO_IOC_GPS_TRIGGER_ASSERT:
		dev_warn(gps->dev, "%s: userspace triggered CONNSYS assert (reason=%lu)\n",
			 link->name, arg);
		return mtk_connsys_trigger_reset(gps->connsys) ? -EBUSY : 0;

	case COMBO_IOC_GPS_QUERY_RST_STATUS:
		switch (atomic_read(&link->rst_status)) {
		case MTK_GPS_RST_RESETTING:
			return MTK_GPS_RST_RET_RESETTING;
		case MTK_GPS_RST_DONE:
			return MTK_GPS_RST_RET_DONE;
		default:
			return 0;
		}

	case COMBO_IOC_GPS_HOLD_WAKELOCK:
		scoped_guard(mutex, &link->lock)
			mtk_gps_wakelock_ctrl(link, true);
		return 0;

	case COMBO_IOC_GPS_RELEASE_WAKELOCK:
		scoped_guard(mutex, &link->lock)
			mtk_gps_wakelock_ctrl(link, false);
		return 0;

	case COMBO_IOC_GET_GPS_LNA_PIN:
		val = mtk_connsys_get_gps_lna_pin(gps->connsys);
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;

	case COMBO_IOC_GPS_HW_SUSPEND:
		return mtk_gps_hw_suspend(link, arg);

	case COMBO_IOC_GPS_HW_RESUME:
		return mtk_gps_hw_resume(link, arg);

	case COMBO_IOC_GPS_LISTEN_RST_EVT:
		return mtk_gps_listen_rst_evt(link);

	case COMBO_IOC_GPS_L5_LNA_CTRL:
		if (link->id != MTK_GPS_LINK_L1)
			return -EFAULT;
		mtk_gps_lna_ctrl(&gps->links[MTK_GPS_LINK_L5], arg == 1, false);
		return 0;

	case COMBO_IOC_GPS_GET_BOOT_TIME: {
		struct mtk_gps_boot_time bt;
		unsigned long flags;

		if (link->id != MTK_GPS_LINK_L1)
			return -EFAULT;
		if (!uarg)
			return -EINVAL;

		local_irq_save(flags);
		bt.boottime_ns = ktime_get_boottime_ns();
		bt.arch_counter = mtk_gps_read_arch_counter();
		local_irq_restore(flags);

		return copy_to_user(uarg, &bt, sizeof(bt)) ? -EFAULT : 0;
	}

	case COMBO_IOC_GPS_GET_MD_STATUS:
	case COMBO_IOC_GPS_GET_PMIC_STATUS:
	default:
		return -EFAULT;
	}
}

static const struct file_operations mtk_gps_fops = {
	.owner = THIS_MODULE,
	.open = mtk_gps_open,
	.release = mtk_gps_release,
	.read = mtk_gps_read,
	.write = mtk_gps_write,
	.poll = mtk_gps_poll,
	.unlocked_ioctl = mtk_gps_unlocked_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/*
 * /dev/gps_emi File Operations
 */
static struct mtk_connsys_gps *emi_file_to_gps(struct file *file)
{
	struct miscdevice *mdev = file->private_data;

	return container_of(mdev, struct mtk_connsys_gps, emi_miscdev);
}

static int mtk_gps_emi_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static int mtk_gps_emi_release(struct inode *inode, struct file *file)
{
	return 0;
}

static int mtk_gps_emi_init_locked(struct mtk_connsys_gps *gps)
{
	phys_addr_t connsys_phys;
	size_t connsys_size = 0;

	connsys_phys = mtk_connsys_get_emi_phys(gps->connsys, &connsys_size);
	if (!connsys_phys || !connsys_size)
		return -ENODEV;

	if ((size_t)gps->emi_offset + gps->emi_size > connsys_size) {
		dev_err(gps->dev,
			"GPS EMI slice (0x%x + 0x%x) exceeds CONNSYS EMI (%zu)\n",
			gps->emi_offset, gps->emi_size, connsys_size);
		return -ENOSPC;
	}

	gps->gps_emi_phys = connsys_phys + gps->emi_offset;
	gps->emi_inited = true;
	dev_info(gps->dev, "GPS EMI initialized: %pa (offset 0x%x size 0x%x)\n",
		 &gps->gps_emi_phys, gps->emi_offset, gps->emi_size);
	return 0;
}

static ssize_t mtk_gps_emi_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	struct mtk_connsys_gps *gps = emi_file_to_gps(file);
	size_t max_len, len;
	u8 *kbuf;
	int ret;

	guard(mutex)(&gps->emi_lock);
	if (!gps->emi_inited) {
		ret = mtk_gps_emi_init_locked(gps);
		if (ret)
			return ret;
	}

	max_len = min_t(size_t, MTK_GPS_EMI_MAX_READ, gps->emi_size);
	len = min(count, max_len);
	if (!len)
		return 0;

	kbuf = kvzalloc(len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	ret = mtk_connsys_emi_read(gps->connsys, gps->emi_offset, kbuf, len);
	if (ret) {
		kvfree(kbuf);
		return ret;
	}

	if (copy_to_user(buf, kbuf, len)) {
		kvfree(kbuf);
		return -EFAULT;
	}

	kvfree(kbuf);
	return len;
}

static long mtk_gps_emi_unlocked_ioctl(struct file *file, unsigned int cmd,
				       unsigned long arg)
{
	struct mtk_connsys_gps *gps = emi_file_to_gps(file);
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case IOCTL_EMI_MEMORY_INIT: {
		guard(mutex)(&gps->emi_lock);
		/* Stock ABI returns 1 on success, -1 on failure */
		return mtk_gps_emi_init_locked(gps) ? -1 : 1;
	}

	case IOCTL_MNL_NVRAM_FILE_TO_MEM:
	case IOCTL_MNL_NVRAM_MEM_TO_FILE:
		return 0;

	case IOCTL_ADC_CAPTURE_ADDR_GET: {
		u32 addr32;

		guard(mutex)(&gps->emi_lock);
		if (!gps->emi_inited && mtk_gps_emi_init_locked(gps))
			return -ENODEV;
		addr32 = (u32)gps->gps_emi_phys;
		return copy_to_user(uarg, &addr32, sizeof(addr32)) ?
			-EFAULT : 0;
	}

	default:
		return -EINVAL;
	}
}

static const struct file_operations mtk_gps_emi_fops = {
	.owner = THIS_MODULE,
	.open = mtk_gps_emi_open,
	.release = mtk_gps_emi_release,
	.read = mtk_gps_emi_read,
	.unlocked_ioctl = mtk_gps_emi_unlocked_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/*
 * /dev/fw_log_gps File Operations
 */
static struct mtk_connsys_gps *fwlog_file_to_gps(struct file *file)
{
	struct miscdevice *mdev = file->private_data;

	return container_of(mdev, struct mtk_connsys_gps, fwlog_miscdev);
}

static int mtk_gps_fwlog_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static int mtk_gps_fwlog_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t mtk_gps_fwlog_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	return (file->f_flags & O_NONBLOCK) ? -EAGAIN : 0;
}

static __poll_t mtk_gps_fwlog_poll(struct file *file, poll_table *wait)
{
	return 0;
}

static long mtk_gps_fwlog_unlocked_ioctl(struct file *file, unsigned int cmd,
					 unsigned long arg)
{
	struct mtk_connsys_gps *gps = fwlog_file_to_gps(file);

	switch (cmd) {
	case GPS_FW_LOG_IOCTL_ON_OFF:
		mtk_gps_fwlog_ctrl(gps, arg != 0);
		return 0;

	case GPS_FW_LOG_IOCTL_SET_LEVEL:
		scoped_guard(mutex, &gps->fwlog_lock)
			gps->fwlog_level = (u32)arg;
		return 0;

	case GPS_FW_LOG_IOCTL_GET_LEVEL:
		scoped_guard(mutex, &gps->fwlog_lock)
			return gps->fwlog_level;

	default:
		return -EINVAL;
	}
}

static const struct file_operations mtk_gps_fwlog_fops = {
	.owner = THIS_MODULE,
	.open = mtk_gps_fwlog_open,
	.release = mtk_gps_fwlog_release,
	.read = mtk_gps_fwlog_read,
	.poll = mtk_gps_fwlog_poll,
	.unlocked_ioctl = mtk_gps_fwlog_unlocked_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/*
 * Deferred MT6635 GPS L5 (/dev/stpgps2) Registration
 */
static void mtk_gps_l5_probe_work(struct work_struct *work)
{
	struct mtk_connsys_gps *gps =
		container_of(work, struct mtk_connsys_gps, l5_probe_work.work);
	struct mtk_gps_link *l5 = &gps->links[MTK_GPS_LINK_L5];
	int ret;

	if (!mtk_connsys_is_ready(gps->connsys)) {
		if (++gps->l5_probe_retries < 80)
			schedule_delayed_work(&gps->l5_probe_work,
					      msecs_to_jiffies(500));
		return;
	}

	if (mtk_connsys_get_adie_id(gps->connsys) != MTK_CONNSYS_ADIE_MT6635)
		return;

	if (l5->misc_registered)
		return;

	ret = misc_register(&l5->miscdev);
	if (ret) {
		dev_err(gps->dev, "Failed to register /dev/%s: %d\n",
			l5->name, ret);
		return;
	}

	l5->misc_registered = true;
	dev_info(gps->dev, "Registered MT6635 GPS L5 device /dev/%s\n",
		 l5->name);
}

/*
 * Read-Only Diagnostics Sysfs
 */
static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct mtk_connsys_gps *gps = dev_get_drvdata(dev);
	struct mtk_gps_link *l1 = &gps->links[MTK_GPS_LINK_L1];
	struct mtk_gps_link *l5 = &gps->links[MTK_GPS_LINK_L5];

	return sysfs_emit(buf,
			  "connsys: %s\n"
			  "chip_id: 0x%04x\n"
			  "adie_id: 0x%04x\n"
			  "co_clock: %u\n"
			  "l1: %s (lna=%s, open_cnt=%u)\n"
			  "l5: %s (registered=%u, lna=%s, open_cnt=%u)\n"
			  "emi: phys=%pa offset=0x%x size=0x%x inited=%u\n"
			  "fwlog: %s\n",
			  mtk_connsys_is_ready(gps->connsys) ? "ready" : "not_ready",
			  mtk_connsys_get_chip_id(gps->connsys),
			  mtk_connsys_get_adie_id(gps->connsys),
			  mtk_connsys_get_co_clock_flag(gps->connsys),
			  mtk_gps_status_name(READ_ONCE(l1->status)),
			  mtk_gps_lna_state_name(l1->lna_cur),
			  l1->open_cnt,
			  mtk_gps_status_name(READ_ONCE(l5->status)),
			  l5->misc_registered,
			  mtk_gps_lna_state_name(l5->lna_cur),
			  l5->open_cnt,
			  &gps->gps_emi_phys, gps->emi_offset, gps->emi_size,
			  gps->emi_inited,
			  gps->fwlog_enabled ? "on" : "off");
}
static DEVICE_ATTR_RO(status);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mtk_connsys_gps *gps = dev_get_drvdata(dev);
	struct mtk_gps_link *l1 = &gps->links[MTK_GPS_LINK_L1];
	struct mtk_gps_link *l5 = &gps->links[MTK_GPS_LINK_L5];

	return sysfs_emit(buf,
			  "l1: rx_bytes=%lld rx_pkts=%lld rx_drops=%lld tx_bytes=%lld tx_pkts=%lld\n"
			  "l5: rx_bytes=%lld rx_pkts=%lld rx_drops=%lld tx_bytes=%lld tx_pkts=%lld\n",
			  atomic64_read(&l1->rx_bytes),
			  atomic64_read(&l1->rx_pkts),
			  atomic64_read(&l1->rx_drops),
			  atomic64_read(&l1->tx_bytes),
			  atomic64_read(&l1->tx_pkts),
			  atomic64_read(&l5->rx_bytes),
			  atomic64_read(&l5->rx_pkts),
			  atomic64_read(&l5->rx_drops),
			  atomic64_read(&l5->tx_bytes),
			  atomic64_read(&l5->tx_pkts));
}
static DEVICE_ATTR_RO(stats);

static struct attribute *mtk_connsys_gps_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_connsys_gps);

/*
 * Platform Driver Probe / Remove
 */
static void mtk_gps_kfifo_free_action(void *data)
{
	struct kfifo *fifo = data;

	kfifo_free(fifo);
}

static void mtk_gps_ws_unregister_action(void *data)
{
	struct wakeup_source *ws = data;

	wakeup_source_unregister(ws);
}

static int mtk_gps_init_link(struct mtk_connsys_gps *gps,
			     enum mtk_gps_link_id id,
			     enum mtk_connsys_func func,
			     enum mtk_connsys_stp_ch stp_ch,
			     const char *name,
			     const char *ws_name,
			     const char *lna_dis,
			     const char *lna_dsp,
			     const char *lna_en)
{
	struct mtk_gps_link *link = &gps->links[id];
	int ret;

	link->gps = gps;
	link->id = id;
	link->func = func;
	link->stp_ch = stp_ch;
	link->name = name;
	link->lna_cur = MTK_GPS_LNA_MAX;

	mutex_init(&link->lock);
	mutex_init(&link->rx_read_lock);
	mutex_init(&link->tx_lock);
	spin_lock_init(&link->rx_lock);
	init_waitqueue_head(&link->rx_wq);
	init_waitqueue_head(&link->rst_wq);

	link->rx_bounce = devm_kzalloc(gps->dev, MTK_GPS_MAX_IO_SIZE,
				       GFP_KERNEL);
	link->tx_buf = devm_kzalloc(gps->dev, MTK_GPS_MAX_IO_SIZE, GFP_KERNEL);
	if (!link->rx_bounce || !link->tx_buf)
		return -ENOMEM;

	ret = kfifo_alloc(&link->rx_fifo, MTK_GPS_RX_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(gps->dev, mtk_gps_kfifo_free_action,
				       &link->rx_fifo);
	if (ret)
		return ret;

	link->ws = wakeup_source_register(gps->dev, ws_name);
	if (!link->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(gps->dev, mtk_gps_ws_unregister_action,
				       link->ws);
	if (ret)
		return ret;

	if (gps->pinctrl) {
		struct pinctrl_state *st;

		st = pinctrl_lookup_state(gps->pinctrl, lna_dis);
		link->lna_states[MTK_GPS_LNA_DISABLE] = IS_ERR(st) ? NULL : st;
		st = pinctrl_lookup_state(gps->pinctrl, lna_dsp);
		link->lna_states[MTK_GPS_LNA_DSP_CTRL] = IS_ERR(st) ? NULL : st;
		st = pinctrl_lookup_state(gps->pinctrl, lna_en);
		link->lna_states[MTK_GPS_LNA_ENABLE] = IS_ERR(st) ? NULL : st;
	}

	link->miscdev.minor = MISC_DYNAMIC_MINOR;
	link->miscdev.name = name;
	link->miscdev.fops = &mtk_gps_fops;
	link->miscdev.parent = gps->dev;

	return 0;
}

static int mtk_connsys_gps_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_connsys_gps *gps;
	int ret;

	gps = devm_kzalloc(dev, sizeof(*gps), GFP_KERNEL);
	if (!gps)
		return -ENOMEM;

	gps->dev = dev;
	mutex_init(&gps->lna_lock);
	mutex_init(&gps->emi_lock);
	mutex_init(&gps->fwlog_lock);
	INIT_DELAYED_WORK(&gps->l5_probe_work, mtk_gps_l5_probe_work);

	gps->connsys = mtk_connsys_get(dev);
	if (!gps->connsys)
		return -EPROBE_DEFER;

	gps->emi_offset = MTK_GPS_DEFAULT_EMI_OFFSET;
	gps->emi_size = MTK_GPS_DEFAULT_EMI_SIZE;
	of_property_read_u32(dev->of_node, "emi-offset", &gps->emi_offset);
	of_property_read_u32(dev->of_node, "emi-size", &gps->emi_size);

	gps->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(gps->pinctrl)) {
		ret = PTR_ERR(gps->pinctrl);
		if (ret == -EPROBE_DEFER)
			goto err_put_connsys;
		dev_dbg(dev, "No GPS LNA pinctrl configured (%d)\n", ret);
		gps->pinctrl = NULL;
	}

	ret = mtk_gps_init_link(gps, MTK_GPS_LINK_L1,
				MTK_CONNSYS_FUNC_GPS, MTK_STP_CH_GPS,
				"stpgps", "mtk-connsys-gps-l1",
				"gps_l1_lna_disable",
				"gps_l1_lna_dsp_ctrl",
				"gps_l1_lna_enable");
	if (ret)
		goto err_put_connsys;

	ret = mtk_gps_init_link(gps, MTK_GPS_LINK_L5,
				MTK_CONNSYS_FUNC_GPSL5, MTK_STP_CH_GPSL5,
				"stpgps2", "mtk-connsys-gps-l5",
				"gps_l5_lna_disable",
				"gps_l5_lna_dsp_ctrl",
				"gps_l5_lna_enable");
	if (ret)
		goto err_put_connsys;

	/* Park external LNA in disabled state until GPS is opened */
	mtk_gps_lna_ctrl(&gps->links[MTK_GPS_LINK_L1], false, false);
	mtk_gps_lna_ctrl(&gps->links[MTK_GPS_LINK_L5], false, false);

	gps->reset_nb.notifier_call = mtk_gps_reset_notifier;
	ret = mtk_connsys_register_reset_notifier(gps->connsys, &gps->reset_nb);
	if (ret)
		goto err_put_connsys;

	ret = misc_register(&gps->links[MTK_GPS_LINK_L1].miscdev);
	if (ret) {
		dev_err(dev, "Failed to register /dev/stpgps: %d\n", ret);
		goto err_unreg_nb;
	}
	gps->links[MTK_GPS_LINK_L1].misc_registered = true;

	gps->emi_miscdev.minor = MISC_DYNAMIC_MINOR;
	gps->emi_miscdev.name = "gps_emi";
	gps->emi_miscdev.fops = &mtk_gps_emi_fops;
	gps->emi_miscdev.parent = dev;
	ret = misc_register(&gps->emi_miscdev);
	if (ret) {
		dev_err(dev, "Failed to register /dev/gps_emi: %d\n", ret);
		goto err_unreg_l1;
	}
	gps->emi_registered = true;

	gps->fwlog_miscdev.minor = MISC_DYNAMIC_MINOR;
	gps->fwlog_miscdev.name = "fw_log_gps";
	gps->fwlog_miscdev.fops = &mtk_gps_fwlog_fops;
	gps->fwlog_miscdev.parent = dev;
	ret = misc_register(&gps->fwlog_miscdev);
	if (ret) {
		dev_err(dev, "Failed to register /dev/fw_log_gps: %d\n", ret);
		goto err_unreg_emi;
	}
	gps->fwlog_registered = true;

	platform_set_drvdata(pdev, gps);

	/* Defer /dev/stpgps2 registration until CONNSYS reports A-die ID */
	schedule_delayed_work(&gps->l5_probe_work, 0);

	dev_info(dev, "MediaTek CONNSYS GPS driver ready (emi_off=0x%x size=0x%x)\n",
		 gps->emi_offset, gps->emi_size);
	return 0;

err_unreg_emi:
	misc_deregister(&gps->emi_miscdev);
err_unreg_l1:
	misc_deregister(&gps->links[MTK_GPS_LINK_L1].miscdev);
err_unreg_nb:
	mtk_connsys_unregister_reset_notifier(gps->connsys, &gps->reset_nb);
err_put_connsys:
	mtk_connsys_put(gps->connsys);
	return ret;
}

static void mtk_connsys_gps_remove(struct platform_device *pdev)
{
	struct mtk_connsys_gps *gps = platform_get_drvdata(pdev);
	int i;

	cancel_delayed_work_sync(&gps->l5_probe_work);

	if (gps->fwlog_registered)
		misc_deregister(&gps->fwlog_miscdev);
	if (gps->emi_registered)
		misc_deregister(&gps->emi_miscdev);

	for (i = MTK_GPS_LINK_MAX - 1; i >= 0; i--) {
		struct mtk_gps_link *link = &gps->links[i];

		if (link->misc_registered)
			misc_deregister(&link->miscdev);

		scoped_guard(mutex, &link->lock) {
			if (link->status != MTK_GPS_CLOSED) {
				mtk_connsys_stp_unregister_rx(gps->connsys,
							      link->stp_ch);
				mtk_connsys_func_off(gps->connsys, link->func);
				WRITE_ONCE(link->status, MTK_GPS_CLOSED);
			}
			mtk_gps_lna_ctrl(link, false, false);
			mtk_gps_wakelock_ctrl(link, false);
		}
	}

	mtk_connsys_unregister_reset_notifier(gps->connsys, &gps->reset_nb);
	mtk_connsys_put(gps->connsys);
}

static const struct of_device_id mtk_connsys_gps_of_match[] = {
	{ .compatible = "mediatek,mt6789-gps" },
	{ .compatible = "mediatek,gps" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_connsys_gps_of_match);

static struct platform_driver mtk_connsys_gps_driver = {
	.probe = mtk_connsys_gps_probe,
	.remove = mtk_connsys_gps_remove,
	.driver = {
		.name = "mtk-connsys-gps",
		.of_match_table = mtk_connsys_gps_of_match,
		.dev_groups = mtk_connsys_gps_groups,
	},
};
module_platform_driver(mtk_connsys_gps_driver);

MODULE_AUTHOR("cpday11-dev <dev@cpday11-dev.github.io>");
MODULE_DESCRIPTION("MediaTek MT6789 CONNSYS GPS (STP L1/L5, LNA, EMI) Driver");
MODULE_LICENSE("GPL");
