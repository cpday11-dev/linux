// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CONNSYS Core Driver
 *
 * Orchestrates automatic in-kernel CONNSYS bring-up (with MT6789 CCCI modem
 * MCIF readiness interlock), Bluetooth auxiliary device registration, Wi-Fi
 * power/EMI/reset coordination, thermal zone readback, and s2idle PM hooks.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/thermal.h>

#include <linux/soc/mediatek/mtk_ccci.h>

#include "mtk_connsys_internal.h"

bool mtk_connsys_enable_psm = true;
module_param_named(enable_psm, mtk_connsys_enable_psm, bool, 0644);
MODULE_PARM_DESC(enable_psm, "Enable CONNSYS STP/BTIF autonomous deep-idle PSM (default: true)");

static unsigned int modem_wait_timeout_ms = 30000;
module_param(modem_wait_timeout_ms, uint, 0644);
MODULE_PARM_DESC(modem_wait_timeout_ms, "Max ms to wait for MT6789 CCCI modem HS2 ready before CONNSYS boot");

static DEFINE_SPINLOCK(mtk_connsys_global_lock);
static struct mtk_connsys_dev *mtk_connsys_global_dev;

/* =========================================================================
 * Public Consumer API
 * ========================================================================= */
struct mtk_connsys_dev *mtk_connsys_get(struct device *consumer)
{
	struct mtk_connsys_dev *connsys;
	unsigned long flags;

	spin_lock_irqsave(&mtk_connsys_global_lock, flags);
	connsys = mtk_connsys_global_dev;
	if (connsys)
		get_device(connsys->dev);
	spin_unlock_irqrestore(&mtk_connsys_global_lock, flags);

	return connsys;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get);

void mtk_connsys_put(struct mtk_connsys_dev *connsys)
{
	if (connsys)
		put_device(connsys->dev);
}
EXPORT_SYMBOL_GPL(mtk_connsys_put);

bool mtk_connsys_is_ready(struct mtk_connsys_dev *connsys)
{
	return connsys && READ_ONCE(connsys->sw_ready) &&
	       !READ_ONCE(connsys->resetting);
}
EXPORT_SYMBOL_GPL(mtk_connsys_is_ready);

int mtk_connsys_wait_ready(struct mtk_connsys_dev *connsys,
			   unsigned long timeout_ms)
{
	if (!connsys)
		return -ENODEV;
	if (mtk_connsys_is_ready(connsys))
		return 0;

	if (!wait_for_completion_timeout(&connsys->ready_comp,
					 msecs_to_jiffies(timeout_ms)))
		return -ETIMEDOUT;

	return connsys->init_err;
}
EXPORT_SYMBOL_GPL(mtk_connsys_wait_ready);

static bool mtk_connsys_vcn28_needed_locked(struct mtk_connsys_dev *connsys)
{
	unsigned long mask = BIT(MTK_CONNSYS_FUNC_GPS) |
			     BIT(MTK_CONNSYS_FUNC_GPSL5) |
			     BIT(MTK_CONNSYS_FUNC_FM);

	return ((connsys->active_funcs | connsys->suspended_funcs) & mask) != 0;
}

static void mtk_connsys_vcn28_gps_sync_locked(struct mtk_connsys_dev *connsys,
					      bool need_on)
{
	/*
	 * In non-co-clock mode VCN28 is kept on in HW mode for the entire
	 * CONNSYS power cycle; on MT6635 A-die VCN28 is unused.
	 */
	if (!connsys->cfg.co_clock_flag ||
	    connsys->adie_id == MTK_CONNSYS_ADIE_MT6635)
		return;

	if (need_on && !connsys->vcn28_gps_on) {
		mtk_connsys_hw_vcn28_ctrl(connsys, true);
		connsys->vcn28_gps_on = true;
	} else if (!need_on && connsys->vcn28_gps_on) {
		mtk_connsys_hw_vcn28_ctrl(connsys, false);
		connsys->vcn28_gps_on = false;
	}
}

int mtk_connsys_func_on(struct mtk_connsys_dev *connsys,
			enum mtk_connsys_func func)
{
	int ret = 0;

	if (!connsys || func >= MTK_CONNSYS_FUNC_MAX)
		return -EINVAL;

	guard(mutex)(&connsys->state_lock);
	if (!connsys->sw_ready || connsys->resetting)
		return -EAGAIN;

	if (test_bit(func, &connsys->active_funcs))
		return 0;

	switch (func) {
	case MTK_CONNSYS_FUNC_BT:
		ret = mtk_wmt_bt_func_ctrl(connsys, true);
		break;
	case MTK_CONNSYS_FUNC_GPSL5:
		if (connsys->adie_id != MTK_CONNSYS_ADIE_MT6635)
			return -EOPNOTSUPP;
		fallthrough;
	case MTK_CONNSYS_FUNC_GPS:
		mtk_connsys_vcn28_gps_sync_locked(connsys, true);
		ret = mtk_wmt_gps_func_ctrl(connsys, func, true);
		if (ret)
			mtk_connsys_vcn28_gps_sync_locked(
				connsys,
				mtk_connsys_vcn28_needed_locked(connsys));
		break;
	case MTK_CONNSYS_FUNC_WIFI:
		/* MT6789 Wi-Fi sends zero WMT_FUNC_CTRL; only MT6635 PALDO */
		mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_WIFI, true);
		ret = 0;
		break;
	default:
		return -EOPNOTSUPP;
	}

	if (!ret) {
		set_bit(func, &connsys->active_funcs);
		clear_bit(func, &connsys->suspended_funcs);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_connsys_func_on);

int mtk_connsys_func_off(struct mtk_connsys_dev *connsys,
			 enum mtk_connsys_func func)
{
	int ret = 0;

	if (!connsys || func >= MTK_CONNSYS_FUNC_MAX)
		return -EINVAL;

	guard(mutex)(&connsys->state_lock);
	if (!test_bit(func, &connsys->active_funcs) &&
	    !test_bit(func, &connsys->suspended_funcs))
		return 0;

	switch (func) {
	case MTK_CONNSYS_FUNC_BT:
		if (connsys->sw_ready && !connsys->resetting)
			ret = mtk_wmt_bt_func_ctrl(connsys, false);
		break;
	case MTK_CONNSYS_FUNC_GPS:
	case MTK_CONNSYS_FUNC_GPSL5:
		if (connsys->sw_ready && !connsys->resetting)
			ret = mtk_wmt_gps_func_ctrl(connsys, func, false);
		clear_bit(func, &connsys->active_funcs);
		clear_bit(func, &connsys->suspended_funcs);
		mtk_connsys_vcn28_gps_sync_locked(
			connsys, mtk_connsys_vcn28_needed_locked(connsys));
		return ret;
	case MTK_CONNSYS_FUNC_WIFI:
		mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_WIFI, false);
		ret = 0;
		break;
	default:
		return -EOPNOTSUPP;
	}

	clear_bit(func, &connsys->active_funcs);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_connsys_func_off);

int mtk_connsys_gps_suspend_ctrl(struct mtk_connsys_dev *connsys,
				 enum mtk_connsys_func func, bool suspend)
{
	if (!connsys || (func != MTK_CONNSYS_FUNC_GPS &&
			 func != MTK_CONNSYS_FUNC_GPSL5))
		return -EINVAL;

	guard(mutex)(&connsys->state_lock);
	if (!connsys->sw_ready || connsys->resetting)
		return -EAGAIN;

	if (suspend) {
		if (!test_bit(func, &connsys->active_funcs))
			return -EINVAL;
		/*
		 * Hardware stop-mode suspend keeps GPS DSP powered and VCN28
		 * enabled while skipping WMT_OP_FUNC_CTRL(off).
		 */
		clear_bit(func, &connsys->active_funcs);
		set_bit(func, &connsys->suspended_funcs);
	} else {
		if (!test_bit(func, &connsys->suspended_funcs))
			return -EINVAL;
		mtk_connsys_vcn28_gps_sync_locked(connsys, true);
		mtk_wmt_utc_sync(connsys);
		clear_bit(func, &connsys->suspended_funcs);
		set_bit(func, &connsys->active_funcs);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_gps_suspend_ctrl);

int mtk_connsys_gps_mcu_ctrl(struct mtk_connsys_dev *connsys,
			     const u8 *tx_buf, size_t tx_len,
			     u8 *rx_buf, size_t rx_max, size_t *rx_len)
{
	if (!connsys)
		return -ENODEV;
	if (!mtk_connsys_is_ready(connsys))
		return -EAGAIN;

	return mtk_wmt_gps_mcu_ctrl(connsys, tx_buf, tx_len,
				    rx_buf, rx_max, rx_len);
}
EXPORT_SYMBOL_GPL(mtk_connsys_gps_mcu_ctrl);

int mtk_connsys_stp_send(struct mtk_connsys_dev *connsys,
			 enum mtk_connsys_stp_ch ch,
			 const u8 *buf, size_t len)
{
	int ret;

	if (!connsys || !connsys->stp.ready)
		return -ENODEV;

	ret = mtk_stp_psm_wake(connsys);
	if (ret)
		return ret;

	return mtk_stp_send_raw(connsys, ch, buf, len);
}
EXPORT_SYMBOL_GPL(mtk_connsys_stp_send);

int mtk_connsys_stp_register_rx(struct mtk_connsys_dev *connsys,
				enum mtk_connsys_stp_ch ch,
				mtk_stp_rx_cb_t cb, void *ctx)
{
	unsigned long flags;

	if (!connsys || ch >= MTK_STP_CH_MAX)
		return -EINVAL;

	spin_lock_irqsave(&connsys->stp.cb_lock, flags);
	connsys->stp.rx_cb[ch] = cb;
	connsys->stp.rx_ctx[ch] = ctx;
	spin_unlock_irqrestore(&connsys->stp.cb_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_stp_register_rx);

void mtk_connsys_stp_unregister_rx(struct mtk_connsys_dev *connsys,
				   enum mtk_connsys_stp_ch ch)
{
	unsigned long flags;

	if (!connsys || ch >= MTK_STP_CH_MAX)
		return;

	spin_lock_irqsave(&connsys->stp.cb_lock, flags);
	connsys->stp.rx_cb[ch] = NULL;
	connsys->stp.rx_ctx[ch] = NULL;
	spin_unlock_irqrestore(&connsys->stp.cb_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_connsys_stp_unregister_rx);

int mtk_connsys_register_reset_notifier(struct mtk_connsys_dev *connsys,
					struct notifier_block *nb)
{
	if (!connsys || !nb)
		return -EINVAL;
	return blocking_notifier_chain_register(&connsys->reset_notifiers, nb);
}
EXPORT_SYMBOL_GPL(mtk_connsys_register_reset_notifier);

int mtk_connsys_unregister_reset_notifier(struct mtk_connsys_dev *connsys,
					  struct notifier_block *nb)
{
	if (!connsys || !nb)
		return -EINVAL;
	return blocking_notifier_chain_unregister(&connsys->reset_notifiers, nb);
}
EXPORT_SYMBOL_GPL(mtk_connsys_unregister_reset_notifier);

int mtk_connsys_trigger_reset(struct mtk_connsys_dev *connsys)
{
	if (!connsys)
		return -ENODEV;
	queue_work(connsys->wq, &connsys->reset_work);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_trigger_reset);

u32 mtk_connsys_get_chip_id(struct mtk_connsys_dev *connsys)
{
	return connsys ? MT6789_SOC_CHIP_ID : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_chip_id);

u32 mtk_connsys_get_hw_ver(struct mtk_connsys_dev *connsys)
{
	return connsys ? connsys->hw_ver : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_hw_ver);

u32 mtk_connsys_get_fw_ver(struct mtk_connsys_dev *connsys)
{
	return connsys ? connsys->fw_ver : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_fw_ver);

u32 mtk_connsys_get_adie_id(struct mtk_connsys_dev *connsys)
{
	return connsys ? connsys->adie_id : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_adie_id);

u8 mtk_connsys_get_co_clock_flag(struct mtk_connsys_dev *connsys)
{
	return connsys ? connsys->cfg.co_clock_flag : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_co_clock_flag);

u32 mtk_connsys_get_gps_lna_pin(struct mtk_connsys_dev *connsys)
{
	return connsys ? connsys->cfg.gps_lna_pin : 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_gps_lna_pin);

bool mtk_connsys_is_resetting(struct mtk_connsys_dev *connsys)
{
	return connsys && READ_ONCE(connsys->resetting);
}
EXPORT_SYMBOL_GPL(mtk_connsys_is_resetting);

char mtk_connsys_get_fw_flavor(struct mtk_connsys_dev *connsys)
{
	if (connsys && connsys->adie_id == MTK_CONNSYS_ADIE_MT6635)
		return 'e';
	return 'd';
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_fw_flavor);

phys_addr_t mtk_connsys_get_emi_phys(struct mtk_connsys_dev *connsys,
				     size_t *size)
{
	if (!connsys)
		return 0;
	if (size)
		*size = connsys->emi_size;
	return connsys->emi_phys;
}
EXPORT_SYMBOL_GPL(mtk_connsys_get_emi_phys);

int mtk_connsys_emi_read(struct mtk_connsys_dev *connsys, u32 offset,
			 void *buf, size_t len)
{
	if (!connsys || !connsys->emi_virt || !buf)
		return -EINVAL;
	if ((size_t)offset + len > connsys->emi_size)
		return -ENOSPC;

	memcpy_fromio(buf, connsys->emi_virt + offset, len);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_read);

int mtk_connsys_emi_write(struct mtk_connsys_dev *connsys, u32 offset,
			  const void *buf, size_t len)
{
	if (!connsys || !connsys->emi_virt || !buf)
		return -EINVAL;
	if ((size_t)offset + len > connsys->emi_size)
		return -ENOSPC;

	memcpy_toio(connsys->emi_virt + offset, buf, len);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_write);

int mtk_connsys_emi_write_u32(struct mtk_connsys_dev *connsys, u32 offset,
			      u32 val)
{
	if (!connsys || !connsys->emi_virt)
		return -EINVAL;
	if ((size_t)offset + sizeof(u32) > connsys->emi_size)
		return -ENOSPC;

	writel(val, connsys->emi_virt + offset);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_write_u32);

/* =========================================================================
 * Auxiliary Bus Registration (BlueZ BT Child Device)
 * ========================================================================= */
static void mtk_connsys_aux_release(struct device *dev)
{
	struct auxiliary_device *adev = to_auxiliary_dev(dev);
	struct mtk_connsys_aux_dev *caux =
		container_of(adev, struct mtk_connsys_aux_dev, adev);

	kfree(caux);
}

static void mtk_connsys_register_bt_aux(struct mtk_connsys_dev *connsys)
{
	struct mtk_connsys_aux_dev *caux;
	int ret;

	if (connsys->bt_aux)
		return;

	caux = kzalloc(sizeof(*caux), GFP_KERNEL);
	if (!caux)
		return;

	caux->connsys = connsys;
	caux->adev.name = "bt";
	caux->adev.id = 0;
	caux->adev.dev.parent = connsys->dev;
	caux->adev.dev.release = mtk_connsys_aux_release;

	ret = auxiliary_device_init(&caux->adev);
	if (ret) {
		kfree(caux);
		return;
	}

	ret = auxiliary_device_add(&caux->adev);
	if (ret) {
		auxiliary_device_uninit(&caux->adev);
		return;
	}

	connsys->bt_aux = caux;
}

static void mtk_connsys_unregister_bt_aux(struct mtk_connsys_dev *connsys)
{
	if (!connsys->bt_aux)
		return;

	auxiliary_device_delete(&connsys->bt_aux->adev);
	auxiliary_device_uninit(&connsys->bt_aux->adev);
	connsys->bt_aux = NULL;
}

/* =========================================================================
 * Boot Bring-Up, Whole-Chip Reset, Modem Interlock, Thermal & PM
 * ========================================================================= */
static int mtk_connsys_bringup_locked(struct mtk_connsys_dev *connsys,
				      bool is_warm_reset)
{
	int ret;

	mtk_connsys_hw_set_md_consys_emi(connsys);

	if (!connsys->adie_id) {
		ret = mtk_connsys_hw_detect_adie(connsys);
		if (ret)
			return ret;
	}

	/* On warm reset, restore backed-up Wi-Fi RF cal into EMI before power-on */
	if (is_warm_reset && connsys->wifi_cal_buf && connsys->wifi_cal_len)
		mtk_connsys_emi_write(connsys, connsys->wifi_cal_emi_off,
				      connsys->wifi_cal_buf,
				      connsys->wifi_cal_len);

	ret = mtk_connsys_hw_power_on(connsys);
	if (ret)
		return ret;

	ret = mtk_btif_open(connsys->btif, mtk_stp_rx_bytes, connsys);
	if (ret) {
		dev_err(connsys->dev, "BTIF open failed: %d\n", ret);
		mtk_connsys_hw_power_off(connsys);
		return ret;
	}

	ret = mtk_wmt_sw_init(connsys, is_warm_reset);
	if (ret) {
		dev_err(connsys->dev, "WMT software init failed: %d\n", ret);
		mtk_stp_deinit(connsys);
		mtk_btif_close(connsys->btif);
		mtk_connsys_hw_power_off(connsys);
		return ret;
	}

	WRITE_ONCE(connsys->sw_ready, true);
	return 0;
}

static void mtk_connsys_init_work(struct work_struct *work)
{
	struct mtk_connsys_dev *connsys =
		container_of(work, struct mtk_connsys_dev, init_work.work);
	int ret;

	if (READ_ONCE(connsys->sw_ready))
		return;

	mtk_wmt_load_cfg(connsys);

	scoped_guard(mutex, &connsys->state_lock)
		ret = mtk_connsys_bringup_locked(connsys, false);

	connsys->init_err = ret;
	complete_all(&connsys->ready_comp);

	if (ret) {
		dev_err(connsys->dev, "Automatic CONNSYS bring-up failed: %d\n",
			ret);
		return;
	}

	mtk_connsys_register_bt_aux(connsys);
}

static void mtk_connsys_reset_work(struct work_struct *work)
{
	struct mtk_connsys_dev *connsys =
		container_of(work, struct mtk_connsys_dev, reset_work);
	int ret;

	scoped_guard(mutex, &connsys->state_lock) {
		if (connsys->resetting)
			return;
		connsys->resetting = true;
		WRITE_ONCE(connsys->sw_ready, false);
	}

	mtk_stp_set_ready(connsys, false);
	blocking_notifier_call_chain(&connsys->reset_notifiers,
				     MTK_CONNSYS_RESET_START, connsys);

	scoped_guard(mutex, &connsys->state_lock) {
		mtk_stp_psm_enable(connsys, false);
		mtk_stp_reset_state(connsys, MTK_STP_MODE_DISABLED);

		/* Prevent wedged PDMA from hanging INFRA bus protect on power-off */
		mtk_connsys_hw_force_pdma_rready(connsys, true);
		mtk_connsys_hw_power_off(connsys);
		mtk_btif_close(connsys->btif);
		connsys->active_funcs = 0;
		connsys->suspended_funcs = 0;

		ret = mtk_connsys_bringup_locked(connsys, true);
		mtk_connsys_hw_force_pdma_rready(connsys, false);
		connsys->resetting = false;
	}

	blocking_notifier_call_chain(&connsys->reset_notifiers,
				     ret ? MTK_CONNSYS_RESET_FAILED :
					   MTK_CONNSYS_RESET_END,
				     connsys);
}

static int mtk_connsys_md_notifier(struct notifier_block *nb,
				   unsigned long state, void *data)
{
	struct mtk_connsys_dev *connsys =
		container_of(nb, struct mtk_connsys_dev, md_nb);

	if (state == MTK_CCCI_STATE_READY) {
		/*
		 * Wait 2s after MD1 HS2 completion so MCIF initialization
		 * settles completely before CONNSYS powers up.
		 */
		if (!READ_ONCE(connsys->sw_ready))
			mod_delayed_work(connsys->wq, &connsys->init_work,
					 msecs_to_jiffies(2000));
	} else if (state == MTK_CCCI_STATE_EXCEPTION) {
		mtk_connsys_hw_clear_con_sta(connsys);
		if (!READ_ONCE(connsys->sw_ready))
			mod_delayed_work(connsys->wq, &connsys->init_work, 0);
	} else if (state == MTK_CCCI_STATE_FAILED) {
		if (!READ_ONCE(connsys->sw_ready))
			mod_delayed_work(connsys->wq, &connsys->init_work, 0);
	}

	return NOTIFY_OK;
}

static int mtk_connsys_pm_notifier(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct mtk_connsys_dev *connsys =
		container_of(nb, struct mtk_connsys_dev, pm_nb);

	if (!atomic_read(&connsys->powered))
		return NOTIFY_DONE;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		mtk_connsys_hw_sleep_info_clear(connsys);
		mtk_connsys_hw_set_log_ap_state(connsys, 0);
		break;
	case PM_POST_SUSPEND:
		mtk_connsys_hw_set_log_ap_state(connsys, 1);
		break;
	default:
		break;
	}

	return NOTIFY_OK;
}

static int mtk_connsys_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct mtk_connsys_dev *connsys = thermal_zone_device_priv(tz);

	return mtk_wmt_read_temp_mc(connsys, temp);
}

static const struct thermal_zone_device_ops mtk_connsys_tz_ops = {
	.get_temp = mtk_connsys_get_temp,
};

/* =========================================================================
 * Read-Only Diagnostics Sysfs
 * ========================================================================= */
static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mtk_connsys_dev *connsys = dev_get_drvdata(dev);
	const char *st = "init";

	if (READ_ONCE(connsys->resetting))
		st = "resetting";
	else if (READ_ONCE(connsys->sw_ready))
		st = "ready";
	else if (connsys->init_err)
		st = "failed";

	return sysfs_emit(buf, "%s\n", st);
}
static DEVICE_ATTR_RO(state);

static ssize_t adie_id_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct mtk_connsys_dev *connsys = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%04x\n", connsys->adie_id);
}
static DEVICE_ATTR_RO(adie_id);

static ssize_t sleep_stats_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct mtk_connsys_dev *connsys = dev_get_drvdata(dev);
	static const char * const names[5] = { "top", "mcu", "bt", "wf", "gps" };
	u64 cnt = 0, timer = 0;
	int i, len = 0;

	if (!atomic_read(&connsys->powered))
		return sysfs_emit(buf, "powered_off\n");

	for (i = 0; i < 5; i++) {
		if (!mtk_connsys_hw_sleep_info_read(connsys, i, &cnt, &timer))
			len += sysfs_emit_at(buf, len, "%s: cnt=%llu timer=%llu\n",
					     names[i], cnt, timer);
	}
	return len;
}
static DEVICE_ATTR_RO(sleep_stats);

static struct attribute *mtk_connsys_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_adie_id.attr,
	&dev_attr_sleep_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_connsys);

/* =========================================================================
 * Platform Driver Probe / Remove
 * ========================================================================= */
static int mtk_connsys_probe(struct platform_device *pdev)
{
	struct mtk_connsys_dev *connsys;
	struct device_node *md_np;
	unsigned long delay_ms = 0;
	int ret;

	connsys = devm_kzalloc(&pdev->dev, sizeof(*connsys), GFP_KERNEL);
	if (!connsys)
		return -ENOMEM;

	connsys->dev = &pdev->dev;
	connsys->pdev = pdev;
	mutex_init(&connsys->state_lock);
	mutex_init(&connsys->wmt_cmd_lock);
	spin_lock_init(&connsys->pwr_off_lock);
	init_completion(&connsys->wmt_evt_comp);
	init_completion(&connsys->ready_comp);
	BLOCKING_INIT_NOTIFIER_HEAD(&connsys->reset_notifiers);

	connsys->btif = mtk_btif_get();
	if (!connsys->btif)
		return -EPROBE_DEFER;

	connsys->wq = alloc_ordered_workqueue("mtk-connsys", WQ_MEM_RECLAIM);
	if (!connsys->wq) {
		ret = -ENOMEM;
		goto err_btif;
	}

	INIT_DELAYED_WORK(&connsys->init_work, mtk_connsys_init_work);
	INIT_WORK(&connsys->reset_work, mtk_connsys_reset_work);

	ret = mtk_connsys_hw_init_resources(connsys);
	if (ret)
		goto err_wq;

	mtk_stp_init(connsys);
	mtk_connsys_stp_register_rx(connsys, MTK_STP_CH_WMT,
				    mtk_wmt_rx_handler, connsys);

	connsys->tz = devm_thermal_of_zone_register(&pdev->dev, 0, connsys,
						    &mtk_connsys_tz_ops);
	if (IS_ERR(connsys->tz)) {
		dev_dbg(&pdev->dev, "OF thermal zone registration skipped (%ld)\n",
			PTR_ERR(connsys->tz));
		connsys->tz = NULL;
	}

	connsys->pm_nb.notifier_call = mtk_connsys_pm_notifier;
	register_pm_notifier(&connsys->pm_nb);

	platform_set_drvdata(pdev, connsys);
	scoped_guard(spinlock_irqsave, &mtk_connsys_global_lock)
		mtk_connsys_global_dev = connsys;

	/*
	 * Coordinate with MT6789 CCCI modem if present and enabled in DT so
	 * CONNSYS boots after MD1 HS2 + MCIF settle (with fallback timeout if
	 * userspace does not boot the modem).
	 */
	md_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6789-ccci");
	if (md_np) {
		connsys->modem_present = of_device_is_available(md_np);
		of_node_put(md_np);
	}

	if (connsys->modem_present && IS_REACHABLE(CONFIG_MTK_CCCI_SOC)) {
		enum mtk_ccci_state md_st;

		connsys->md_nb.notifier_call = mtk_connsys_md_notifier;
		mtk_ccci_register_state_notifier(&connsys->md_nb);
		md_st = mtk_ccci_get_md_state();
		if (md_st == MTK_CCCI_STATE_READY) {
			delay_ms = 2000;
		} else if (md_st == MTK_CCCI_STATE_FAILED ||
			   md_st == MTK_CCCI_STATE_EXCEPTION) {
			delay_ms = 0;
		} else {
			delay_ms = modem_wait_timeout_ms;
			dev_info(&pdev->dev,
				 "Deferring CONNSYS bring-up for MT6789 modem ready (max %ums)\n",
				 modem_wait_timeout_ms);
		}
	}

	queue_delayed_work(connsys->wq, &connsys->init_work,
			   msecs_to_jiffies(delay_ms));
	return 0;

err_wq:
	destroy_workqueue(connsys->wq);
err_btif:
	mtk_btif_put(connsys->btif);
	return ret;
}

static void mtk_connsys_remove(struct platform_device *pdev)
{
	struct mtk_connsys_dev *connsys = platform_get_drvdata(pdev);

	if (connsys->modem_present && IS_REACHABLE(CONFIG_MTK_CCCI_SOC))
		mtk_ccci_unregister_state_notifier(&connsys->md_nb);

	cancel_delayed_work_sync(&connsys->init_work);
	cancel_work_sync(&connsys->reset_work);

	mtk_connsys_unregister_bt_aux(connsys);

	scoped_guard(spinlock_irqsave, &mtk_connsys_global_lock) {
		if (mtk_connsys_global_dev == connsys)
			mtk_connsys_global_dev = NULL;
	}

	unregister_pm_notifier(&connsys->pm_nb);
	mtk_stp_deinit(connsys);
	mtk_btif_close(connsys->btif);
	mtk_connsys_hw_power_off(connsys);
	mtk_connsys_hw_deinit_resources(connsys);

	destroy_workqueue(connsys->wq);
	kfree(connsys->bt_cal_buf);
	kfree(connsys->wifi_cal_buf);
	mtk_btif_put(connsys->btif);
}

static const struct of_device_id mtk_connsys_of_match[] = {
	{ .compatible = "mediatek,mt6789-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_connsys_of_match);

static struct platform_driver mtk_connsys_driver = {
	.probe = mtk_connsys_probe,
	.remove = mtk_connsys_remove,
	.driver = {
		.name = "mtk-connsys",
		.of_match_table = mtk_connsys_of_match,
		.dev_groups = mtk_connsys_groups,
	},
};

static int __init mtk_connsys_module_init(void)
{
	int ret;

	ret = platform_driver_register(&mtk_btif_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&mtk_connsys_driver);
	if (ret) {
		platform_driver_unregister(&mtk_btif_driver);
		return ret;
	}

	return 0;
}

static void __exit mtk_connsys_module_exit(void)
{
	platform_driver_unregister(&mtk_connsys_driver);
	platform_driver_unregister(&mtk_btif_driver);
}

module_init(mtk_connsys_module_init);
module_exit(mtk_connsys_module_exit);

MODULE_AUTHOR("cpday11-dev <dev@cpday11-dev.github.io>");
MODULE_DESCRIPTION("MediaTek MT6789 CONNSYS Core (BTIF, EMI, STP, WMT) Driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("WMT_SOC.cfg");
MODULE_FIRMWARE("soc2_2_ram_bt_1d_1_hdr.bin");
MODULE_FIRMWARE("soc2_2_ram_wifi_1d_1_hdr.bin");
MODULE_FIRMWARE("soc2_2_ram_mcu_1d_1_hdr.bin");
MODULE_FIRMWARE("soc2_2_ram_bt_1e_1_hdr.bin");
MODULE_FIRMWARE("soc2_2_ram_wifi_1e_1_hdr.bin");
MODULE_FIRMWARE("soc2_2_ram_mcu_1e_1_hdr.bin");
