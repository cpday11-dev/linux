// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CONNSYS WMT (Wireless Management Task) Protocol Engine
 *
 * Implements WMT_SOC.cfg parsing via request_firmware(), Phase 1 (STP Mandatory)
 * and Phase 2 (STP Full) MT6789 initialization scripts, RF calibration backup &
 * warm-reset restore, Bluetooth subsystem func_ctrl, and thermal zone query.
 */

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/ktime.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtk_connsys_internal.h"

/* =========================================================================
 * WMT_SOC.cfg Loader (with CPDAY11 MT6789+MT6631 Defaults)
 * ========================================================================= */
static void mtk_wmt_set_default_cfg(struct mtk_wmt_cfg *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
	cfg->co_clock_flag = 1;
	cfg->bt_tssi_from_wifi = 3;
	cfg->bt_tssi_target = 3776;
	cfg->wifi_ant_swap_mode = 1;
	cfg->wifi_main_ant_polarity = 0;
	cfg->wifi_ant_swap_ant_sel_gpio = 2;
	cfg->vcn33_uv = 3300000;
}

static void mtk_wmt_parse_cfg_line(struct mtk_wmt_cfg *cfg, char *line)
{
	char *eq, *key, *val_str;
	unsigned long val;

	line = strim(line);
	if (!line[0] || line[0] == '#')
		return;

	eq = strchr(line, '=');
	if (!eq)
		return;
	*eq = '\0';

	key = strim(line);
	val_str = strim(eq + 1);
	if (kstrtoul(val_str, 0, &val))
		return;

	if (!strcmp(key, "co_clock_flag"))
		cfg->co_clock_flag = val;
	else if (!strcmp(key, "bt_tssi_from_wifi"))
		cfg->bt_tssi_from_wifi = val;
	else if (!strcmp(key, "bt_tssi_target"))
		cfg->bt_tssi_target = val;
	else if (!strcmp(key, "wifi_ant_swap_mode"))
		cfg->wifi_ant_swap_mode = val;
	else if (!strcmp(key, "wifi_main_ant_polarity"))
		cfg->wifi_main_ant_polarity = val;
	else if (!strcmp(key, "wifi_ant_swap_ant_sel_gpio"))
		cfg->wifi_ant_swap_ant_sel_gpio = val;
	else if (!strcmp(key, "coex_config_bt_ctrl"))
		cfg->coex_bt_ctrl[0] = val;
	else if (!strcmp(key, "coex_config_bt_ctrl_mode"))
		cfg->coex_bt_ctrl[1] = val;
	else if (!strcmp(key, "coex_config_bt_ctrl_rw"))
		cfg->coex_bt_ctrl[2] = val;
	else if (!strcmp(key, "coex_config_addjust_opp_time_ratio"))
		cfg->coex_opp_ratio[0] = val;
	else if (!strcmp(key, "coex_config_addjust_opp_time_ratio_bt_slot"))
		cfg->coex_opp_ratio[1] = val;
	else if (!strcmp(key, "coex_config_addjust_opp_time_ratio_wifi_slot"))
		cfg->coex_opp_ratio[2] = val;
	else if (!strcmp(key, "coex_config_addjust_ble_scan_time_ratio"))
		cfg->coex_ble_ratio[0] = val;
	else if (!strcmp(key, "coex_config_addjust_ble_scan_time_ratio_bt_slot"))
		cfg->coex_ble_ratio[1] = val;
	else if (!strcmp(key, "coex_config_addjust_ble_scan_time_ratio_wifi_slot"))
		cfg->coex_ble_ratio[2] = val;
	else if (!strcmp(key, "vcn33_1_voltage"))
		cfg->vcn33_uv = val * 1000;
	else if (!strcmp(key, "wmt_gps_lna_pin"))
		cfg->gps_lna_pin = val;
	else if (!strcmp(key, "disable_deep_sleep_cfg"))
		cfg->disable_deep_sleep = (val != 0);
}

void mtk_wmt_load_cfg(struct mtk_connsys_dev *connsys)
{
	const struct firmware *fw = NULL;
	char *buf, *p, *line;

	mtk_wmt_set_default_cfg(&connsys->cfg);

	if (firmware_request_nowarn(&fw, "WMT_SOC.cfg", connsys->dev) &&
	    firmware_request_nowarn(&fw, "mediatek/mt6789/WMT_SOC.cfg",
				    connsys->dev)) {
		dev_info(connsys->dev,
			 "WMT_SOC.cfg not found, using built-in MT6789 defaults\n");
		return;
	}

	buf = kmemdup_nul(fw->data, fw->size, GFP_KERNEL);
	release_firmware(fw);
	if (!buf)
		return;

	p = buf;
	while ((line = strsep(&p, "\r\n")) != NULL)
		mtk_wmt_parse_cfg_line(&connsys->cfg, line);

	kfree(buf);
	dev_info(connsys->dev,
		 "Loaded WMT_SOC.cfg: co_clock=%u tssi=%u/%u ant_swap=%u/%u/%u\n",
		 connsys->cfg.co_clock_flag, connsys->cfg.bt_tssi_from_wifi,
		 connsys->cfg.bt_tssi_target, connsys->cfg.wifi_ant_swap_mode,
		 connsys->cfg.wifi_main_ant_polarity,
		 connsys->cfg.wifi_ant_swap_ant_sel_gpio);
}

/* =========================================================================
 * WMT Command / Event Core Transport
 * ========================================================================= */
void mtk_wmt_rx_handler(void *ctx, const u8 *buf, size_t len)
{
	struct mtk_connsys_dev *connsys = ctx;

	if (len < 4 || buf[0] != WMT_PKT_TYPE_EVT)
		return;

	/* Unsolicited WMT_WAKEUP_EVT: 02 03 02 00 00 03 */
	if (buf[1] == WMT_OP_WAKEUP && len >= 6 && buf[4] == 0x00 &&
	    buf[5] == 0x03) {
		mtk_stp_psm_notify_wakeup_evt(connsys);
		return;
	}

	if (READ_ONCE(connsys->wmt_waiting) &&
	    buf[1] == READ_ONCE(connsys->wmt_wait_opcode)) {
		size_t copy = min(len, sizeof(connsys->wmt_evt_buf));

		memcpy(connsys->wmt_evt_buf, buf, copy);
		connsys->wmt_evt_len = copy;
		WRITE_ONCE(connsys->wmt_waiting, false);
		complete(&connsys->wmt_evt_comp);
	}
}

int mtk_wmt_cmd(struct mtk_connsys_dev *connsys, u8 opcode,
		const void *param, size_t param_len,
		u8 *evt_buf, size_t evt_buf_sz, size_t *evt_len_out)
{
	u8 *tx_buf;
	size_t tx_len = 4 + param_len;
	int ret;

	if (tx_len > MTK_STP_MAX_PKT_LEN)
		return -EMSGSIZE;

	/* Wake CONNSYS before normal WMT commands (avoid recursion on WAKEUP) */
	if (opcode != WMT_OP_WAKEUP && connsys->stp.psm_enabled) {
		ret = mtk_stp_psm_wake(connsys);
		if (ret)
			return ret;
	}

	tx_buf = kmalloc(tx_len, GFP_KERNEL);
	if (!tx_buf)
		return -ENOMEM;

	tx_buf[0] = WMT_PKT_TYPE_CMD;
	tx_buf[1] = opcode;
	put_unaligned_le16(param_len, &tx_buf[2]);
	if (param_len && param)
		memcpy(tx_buf + 4, param, param_len);

	guard(mutex)(&connsys->wmt_cmd_lock);

	reinit_completion(&connsys->wmt_evt_comp);
	WRITE_ONCE(connsys->wmt_wait_opcode, opcode);
	WRITE_ONCE(connsys->wmt_waiting, true);

	ret = mtk_stp_send_raw(connsys, MTK_STP_CH_WMT, tx_buf, tx_len);
	kfree(tx_buf);
	if (ret < 0) {
		WRITE_ONCE(connsys->wmt_waiting, false);
		return ret;
	}

	if (!wait_for_completion_timeout(&connsys->wmt_evt_comp,
					 msecs_to_jiffies(WMT_CMD_TIMEOUT_MS))) {
		WRITE_ONCE(connsys->wmt_waiting, false);
		dev_err(connsys->dev, "WMT cmd 0x%02x timed out\n", opcode);
		return -ETIMEDOUT;
	}

	if (evt_buf && evt_buf_sz) {
		size_t copy = min(connsys->wmt_evt_len, evt_buf_sz);

		memcpy(evt_buf, connsys->wmt_evt_buf, copy);
	}
	if (evt_len_out)
		*evt_len_out = connsys->wmt_evt_len;

	return 0;
}

static int mtk_wmt_reg_read(struct mtk_connsys_dev *connsys, u32 addr,
			    u32 mask, u32 *val_out)
{
	u8 param[16] = {
		0x02, 0x01, 0x00, 0x01,
		0, 0, 0, 0,
		0, 0, 0, 0,
		0, 0, 0, 0,
	};
	u8 evt[32];
	size_t evt_len = 0;
	int ret;

	put_unaligned_le32(addr, &param[4]);
	put_unaligned_le32(mask, &param[12]);

	ret = mtk_wmt_cmd(connsys, WMT_OP_REG_RW, param, sizeof(param),
			  evt, sizeof(evt), &evt_len);
	if (ret)
		return ret;
	if (evt_len < 16 || evt[4] != 0x00)
		return -EIO;

	*val_out = get_unaligned_le32(&evt[12]);
	return 0;
}

/* =========================================================================
 * RF Calibration Cold Start / Backup / Warm Restore (Opcode 0x14)
 * ========================================================================= */
static int mtk_wmt_rf_calibration(struct mtk_connsys_dev *connsys,
				  bool is_warm_reset)
{
	u8 evt[512];
	size_t evt_len = 0;
	int ret;
	bool need_cold_cal = true;

	mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_BT, true);
	mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_WIFI, true);

	/* On warm reset, try restoring cached BT RF calibration first */
	if (is_warm_reset && connsys->bt_cal_buf && connsys->bt_cal_len > 0 &&
	    connsys->bt_cal_len <= 480) {
		size_t plen = 3 + connsys->bt_cal_len;
		u8 *p = kmalloc(plen, GFP_KERNEL);

		if (p) {
			p[0] = 0x02; /* WMT_CORE_SEND_RF_CALIBRATION_CMD */
			put_unaligned_le16(connsys->bt_cal_len, &p[1]);
			memcpy(p + 3, connsys->bt_cal_buf, connsys->bt_cal_len);
			ret = mtk_wmt_cmd(connsys, WMT_OP_RF_CAL, p, plen,
					  evt, sizeof(evt), &evt_len);
			kfree(p);
			if (!ret && evt_len >= 6 && evt[4] == 0x00 &&
			    evt[5] == 0x02)
				need_cold_cal = false;
		}
	}

	if (need_cold_cal) {
		static const u8 start_cal = 0x01;
		static const u8 get_cal = 0x03;

		ret = mtk_wmt_cmd(connsys, WMT_OP_RF_CAL, &start_cal, 1,
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 6) {
			dev_err(connsys->dev, "WMT RF calibration failed (%d, len=%zu)\n",
				ret, evt_len);
			goto out_paldo;
		}

		/* Back up BT & Wi-Fi calibration data for future warm resets */
		ret = mtk_wmt_cmd(connsys, WMT_OP_RF_CAL, &get_cal, 1,
				  evt, sizeof(evt), &evt_len);
		if (!ret && evt_len >= 8 && evt[4] == 0x00 && evt[5] == 0x03) {
			u16 bt_len = get_unaligned_le16(&evt[6]);
			size_t wf_pos = 8 + bt_len;

			if (bt_len > 0 && wf_pos <= evt_len) {
				kfree(connsys->bt_cal_buf);
				connsys->bt_cal_buf = kmemdup(&evt[8], bt_len,
							      GFP_KERNEL);
				connsys->bt_cal_len = connsys->bt_cal_buf ?
					bt_len : 0;
			}
			if (wf_pos + 10 <= evt_len) {
				u32 wf_off = get_unaligned_le32(&evt[wf_pos + 2]);
				u32 wf_len = get_unaligned_le32(&evt[wf_pos + 6]);

				if (wf_len > 0 &&
				    wf_off + wf_len <= connsys->emi_size) {
					kfree(connsys->wifi_cal_buf);
					connsys->wifi_cal_buf = kmalloc(wf_len,
									GFP_KERNEL);
					if (connsys->wifi_cal_buf) {
						memcpy_fromio(connsys->wifi_cal_buf,
							      connsys->emi_virt + wf_off,
							      wf_len);
						connsys->wifi_cal_emi_off = wf_off;
						connsys->wifi_cal_len = wf_len;
					}
				}
			}
		}
		ret = 0;
	}

out_paldo:
	mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_WIFI, false);
	mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_BT, false);

	/* Turn off transient VCN28 efuse rail after calibration in co-clock mode */
	if (connsys->vcn28_efuse_on) {
		mtk_connsys_hw_vcn28_ctrl(connsys, false);
		connsys->vcn28_efuse_on = false;
	}

	return ret;
}

/* =========================================================================
 * Complete MT6789 WMT Software Bringup (Phase 1 Mandatory -> Phase 2 Full)
 * ========================================================================= */
int mtk_wmt_sw_init(struct mtk_connsys_dev *connsys, bool is_warm_reset)
{
	u8 evt[64];
	size_t evt_len = 0;
	u32 reg_val = 0;
	int ret;

	/* ---- Phase 1: STP Mandatory Mode ---- */
	mtk_stp_reset_state(connsys, MTK_STP_MODE_MANDATORY);

	ret = mtk_wmt_reg_read(connsys, 0x80000008, 0x0000FFFF, &reg_val);
	if (ret)
		return ret;
	ret = mtk_wmt_reg_read(connsys, 0x80000000, 0x0000FFFF, &connsys->hw_ver);
	if (ret)
		return ret;
	ret = mtk_wmt_reg_read(connsys, 0x80000004, 0x0000FFFF, &connsys->fw_ver);
	if (ret)
		return ret;

	/* WMT_QUERY_STP_CMD (mandatory) */
	{
		static const u8 p = 0x04;

		ret = mtk_wmt_cmd(connsys, WMT_OP_HIF, &p, 1,
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 10 || evt[4] != 0x00)
			return ret ?: -EIO;
	}

	/* WMT_SET_STP_CMD: switch to STP Full Mode (0x01680EDB) */
	{
		static const u8 p[5] = { 0x03, 0xDB, 0x0E, 0x68, 0x01 };

		ret = mtk_wmt_cmd(connsys, WMT_OP_HIF, p, sizeof(p),
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 6 || evt[4] != 0x00 || evt[5] != 0x03)
			return ret ?: -EIO;
	}

	/* Switch host to STP Full Mode and settle 10 ms */
	mtk_stp_reset_state(connsys, MTK_STP_MODE_FULL);
	msleep(10);

	/* ---- Phase 2: STP Full Mode ---- */
	/* Confirm Full Mode (expect 02 04 06 00 00 04 DB 0E 68 01) */
	{
		static const u8 p = 0x04;

		ret = mtk_wmt_cmd(connsys, WMT_OP_HIF, &p, 1,
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 10 || evt[4] != 0x00 ||
		    get_unaligned_le32(&evt[6]) != 0x01680EDBU) {
			dev_err(connsys->dev, "STP Full Mode confirm failed\n");
			return ret ?: -EIO;
		}
	}

	/* WMT_SET_CHIP_ID_CMD (0x6789) */
	{
		static const u8 p[5] = { 0x11, 0x89, 0x67, 0x00, 0x00 };

		ret = mtk_wmt_cmd(connsys, WMT_OP_TEST, p, sizeof(p),
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 5 || evt[4] != 0x00)
			return ret ?: -EIO;
	}

	/* WMT_QUERY_A_DIE_CMD (note: evt is 5B "02 02 05 00 00") */
	{
		static const u8 p = 0x12;

		ret = mtk_wmt_cmd(connsys, WMT_OP_TEST, &p, 1,
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 5 || evt[4] != 0x00) {
			dev_err(connsys->dev, "WMT_QUERY_A_DIE failed\n");
			return ret ?: -EIO;
		}
	}

	/* WMT_BT_TSSI_FROM_WIFI_CONFIG_CMD (sub-op 0x10) */
	{
		u8 p[4] = { 0x10, connsys->cfg.bt_tssi_from_wifi, 0, 0 };

		put_unaligned_le16(connsys->cfg.bt_tssi_target, &p[2]);
		ret = mtk_wmt_cmd(connsys, WMT_OP_TEST, p, sizeof(p),
				  evt, sizeof(evt), &evt_len);
		if (ret || evt_len < 5 || evt[4] != 0x00)
			dev_warn(connsys->dev, "BT TSSI config returned %d\n", ret);
	}

	/* WMT_WIFI_ANT_SWAP_CMD (if mode enabled) */
	if (connsys->cfg.wifi_ant_swap_mode) {
		if (connsys->cfg.wifi_ant_swap_ant_sel_gpio) {
			u8 p[4] = {
				0x07, 0x02,
				connsys->cfg.wifi_main_ant_polarity,
				connsys->cfg.wifi_ant_swap_ant_sel_gpio,
			};

			mtk_wmt_cmd(connsys, WMT_OP_RF_CAL, p, sizeof(p),
				    evt, sizeof(evt), &evt_len);
		} else {
			u8 p[3] = {
				0x06, 0x02,
				connsys->cfg.wifi_main_ant_polarity,
			};

			mtk_wmt_cmd(connsys, WMT_OP_RF_CAL, p, sizeof(p),
				    evt, sizeof(evt), &evt_len);
		}
	}

	/* RF Calibration (or warm-reset restore) + turn off VCN28 efuse rail */
	ret = mtk_wmt_rf_calibration(connsys, is_warm_reset);
	if (ret)
		return ret;

	/* Coex adjust commands 0x1E / 0x1F / 0x20 */
	{
		u8 p1[4] = { 0x1E, connsys->cfg.coex_bt_ctrl[0],
			     connsys->cfg.coex_bt_ctrl[1],
			     connsys->cfg.coex_bt_ctrl[2] };
		u8 p2[4] = { 0x1F, connsys->cfg.coex_opp_ratio[0],
			     connsys->cfg.coex_opp_ratio[1],
			     connsys->cfg.coex_opp_ratio[2] };
		u8 p3[4] = { 0x20, connsys->cfg.coex_ble_ratio[0],
			     connsys->cfg.coex_ble_ratio[1],
			     connsys->cfg.coex_ble_ratio[2] };

		mtk_wmt_cmd(connsys, WMT_OP_COEX, p1, sizeof(p1),
			    evt, sizeof(evt), &evt_len);
		mtk_wmt_cmd(connsys, WMT_OP_COEX, p2, sizeof(p2),
			    evt, sizeof(evt), &evt_len);
		mtk_wmt_cmd(connsys, WMT_OP_COEX, p3, sizeof(p3),
			    evt, sizeof(evt), &evt_len);
	}

	/* WMT_STRAP_CONF_CMD_FM_COMM (02 02) */
	{
		static const u8 p[2] = { 0x02, 0x02 };

		mtk_wmt_cmd(connsys, WMT_OP_STRAP_CONF, p, sizeof(p),
			    evt, sizeof(evt), &evt_len);
	}

	/* WMT_UTC_SYNC_CMD for dedicated FW log timestamps */
	mtk_wmt_utc_sync(connsys);

	mtk_stp_set_ready(connsys, true);
	mtk_stp_psm_enable(connsys, true);

	dev_info(connsys->dev,
		 "WMT STP Full Mode ready (hw=0x%04x fw=0x%04x adie=0x%04x psm=%s)\n",
		 connsys->hw_ver, connsys->fw_ver, connsys->adie_id,
		 connsys->stp.psm_enabled ? "on" : "off");
	return 0;
}

int mtk_wmt_utc_sync(struct mtk_connsys_dev *connsys)
{
	struct timespec64 ts;
	u8 p[9];
	u8 evt[16];
	size_t evt_len = 0;

	ktime_get_real_ts64(&ts);
	p[0] = 0x02;
	put_unaligned_le32((u32)ts.tv_sec, &p[1]);
	put_unaligned_le32((u32)(ts.tv_nsec / NSEC_PER_USEC), &p[5]);

	return mtk_wmt_cmd(connsys, WMT_OP_DEDICATED_LOG, p, sizeof(p),
			   evt, sizeof(evt), &evt_len);
}

int mtk_wmt_bt_func_ctrl(struct mtk_connsys_dev *connsys, bool on)
{
	u8 p[2] = { MTK_CONNSYS_FUNC_BT, on ? 1 : 0 };
	u8 evt[16];
	size_t evt_len = 0;
	int ret;

	if (on)
		mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_BT, true);

	ret = mtk_wmt_cmd(connsys, WMT_OP_FUNC_CTRL, p, sizeof(p),
			  evt, sizeof(evt), &evt_len);
	if (ret || evt_len < 5 || evt[4] != 0x00) {
		if (on)
			mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_BT,
						  false);
		return ret ?: -EIO;
	}

	if (!on)
		mtk_connsys_hw_paldo_ctrl(connsys, MTK_CONNSYS_FUNC_BT, false);

	return 0;
}

int mtk_wmt_gps_func_ctrl(struct mtk_connsys_dev *connsys,
			  enum mtk_connsys_func func, bool on)
{
	u8 p[2];
	u8 evt[16];
	size_t evt_len = 0;
	int ret;

	if (func == MTK_CONNSYS_FUNC_GPS)
		p[0] = WMT_FUNC_ID_GPS;
	else if (func == MTK_CONNSYS_FUNC_GPSL5)
		p[0] = WMT_FUNC_ID_GPSL5;
	else
		return -EINVAL;

	p[1] = on ? 1 : 0;

	ret = mtk_wmt_cmd(connsys, WMT_OP_FUNC_CTRL, p, sizeof(p),
			  evt, sizeof(evt), &evt_len);
	if (ret || evt_len < 5 || evt[4] != 0x00) {
		dev_err(connsys->dev,
			"WMT GPS func %u ctrl(%u) failed (ret=%d len=%zu st=0x%02x)\n",
			p[0], on, ret, evt_len, evt_len >= 5 ? evt[4] : 0xff);
		return ret ?: -EIO;
	}

	return 0;
}

int mtk_wmt_gps_mcu_ctrl(struct mtk_connsys_dev *connsys,
			 const u8 *tx_buf, size_t tx_len,
			 u8 *rx_buf, size_t rx_max, size_t *rx_len)
{
	u8 evt[256];
	size_t evt_len = 0;
	size_t payload_len, copy;
	int ret;

	if (!tx_buf || !tx_len || tx_len > MTK_STP_MAX_PKT_LEN - 4)
		return -EINVAL;

	ret = mtk_wmt_cmd(connsys, WMT_OP_GPS_MCU_CTRL, tx_buf, tx_len,
			  evt, sizeof(evt), &evt_len);
	if (ret)
		return ret;
	if (evt_len < 4)
		return -EIO;

	payload_len = min_t(size_t, get_unaligned_le16(&evt[2]), evt_len - 4);
	copy = rx_buf && rx_max ? min(payload_len, rx_max) : 0;
	if (copy)
		memcpy(rx_buf, evt + 4, copy);
	if (rx_len)
		*rx_len = copy;

	return 0;
}

int mtk_wmt_read_temp_mc(struct mtk_connsys_dev *connsys, int *temp_mc)
{
	static const u8 op_en = 0x01;
	static const u8 op_rd = 0x02;
	static const u8 op_dis = 0x03;
	u8 evt[16];
	size_t evt_len = 0;
	int ret, temp_c;
	u8 raw;

	if (!connsys->sw_ready || !atomic_read(&connsys->powered))
		return -EAGAIN;

	ret = mtk_wmt_cmd(connsys, WMT_OP_THERM, &op_en, 1,
			  evt, sizeof(evt), &evt_len);
	if (ret)
		return ret;

	ret = mtk_wmt_cmd(connsys, WMT_OP_THERM, &op_rd, 1,
			  evt, sizeof(evt), &evt_len);
	mtk_wmt_cmd(connsys, WMT_OP_THERM, &op_dis, 1, NULL, 0, NULL);
	if (ret || evt_len < 6 || evt[4] != 0x00)
		return ret ?: -EIO;

	raw = evt[5];
	if (raw & 0x80)
		temp_c = -(int)(raw & 0x7F);
	else
		temp_c = (int)(raw & 0x7F);

	if (temp_c > 105)
		return -EINVAL;

	*temp_mc = temp_c * 1000;
	return 0;
}
