// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (SOC2_2) Wi-Fi RAM Code Downloader
 *
 * Loads WIFI_RAM_CODE_soc2_2_1{d|e}_1.bin (selected from CONNSYS A-die ID)
 * over AXI PDMA HW TX Ring 3 and CONNSYS EMI, then waits for N9 firmware
 * ready status in CONN_ON_MISC (0xC1140).
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/slab.h>

#include "mtk_wifi.h"

static int mtk_wifi_fwdl_send_init_cmd(struct mtk_wifi_dev *wf, u8 cid,
				       u8 seq, const void *payload,
				       size_t payload_len, bool wait_ack)
{
	u8 buf[128];
	struct mtk_init_tx_hdr *hdr = (struct mtk_init_tx_hdr *)buf;
	size_t total = ALIGN(sizeof(*hdr) + payload_len, 4);
	int ret;

	if (total > sizeof(buf))
		return -EMSGSIZE;

	memset(buf, 0, total);
	hdr->hw_tx_byte_count = cpu_to_le16(total);
	hdr->hw_pq_id = cpu_to_le16(INIT_CMD_PQ_ID);
	hdr->hw_hdr_fmt = INIT_CMD_PKT_TYPE_ID;
	hdr->hw_pkt_ft = INIT_PKT_FT_CMD;
	hdr->cmd_tx_byte_count = cpu_to_le16(total - 32);
	hdr->cid = cid;
	hdr->pkt_type_id = INIT_CMD_PKT_TYPE_ID;
	hdr->seq_num = seq;
	if (payload_len && payload)
		memcpy(buf + sizeof(*hdr), payload, payload_len);

	ret = mtk_wifi_tx_ring_submit_raw(wf, MTK_TXQ_FWDL, buf, total);
	if (ret)
		return ret;

	if (!wait_ack)
		return 0;

	/* Poll RX Ring 1 for INIT_EVT_ID_CMD_RESULT */
	{
		u8 rx[128];
		size_t rx_len = 0;
		const struct mtk_init_evt_hdr *eh;
		const struct mtk_init_evt_cmd_result *res;

		ret = mtk_wifi_rx1_poll_once(wf, rx, sizeof(rx), &rx_len, 2000);
		if (ret) {
			dev_err(wf->dev, "FWDL INIT cmd %u ACK timeout\n", cid);
			return ret;
		}
		if (rx_len < sizeof(struct mtk_mac_rxd) + sizeof(*eh) + sizeof(*res)) {
			dev_err(wf->dev, "FWDL INIT ACK too short (%zuB)\n", rx_len);
			return -EIO;
		}
		eh = (const struct mtk_init_evt_hdr *)(rx + sizeof(struct mtk_mac_rxd));
		res = (const struct mtk_init_evt_cmd_result *)(eh + 1);
		if (eh->eid != INIT_EVT_ID_CMD_RESULT || eh->seq_num != seq ||
		    res->status != 0) {
			dev_err(wf->dev,
				"FWDL INIT cmd %u failed (eid=%u seq=%u/%u status=%u)\n",
				cid, eh->eid, eh->seq_num, seq, res->status);
			return -EIO;
		}
	}

	return 0;
}

static int mtk_wifi_fwdl_stream_region(struct mtk_wifi_dev *wf,
				       const u8 *data, size_t len, u8 *seq)
{
	u8 *chunk_buf;
	size_t off = 0;
	int ret = 0;

	chunk_buf = kmalloc(sizeof(struct mtk_init_tx_hdr) + MTK_FW_SCATTER_CHUNK + 4,
			    GFP_KERNEL);
	if (!chunk_buf)
		return -ENOMEM;

	while (off < len) {
		struct mtk_init_tx_hdr *hdr = (struct mtk_init_tx_hdr *)chunk_buf;
		size_t chunk = min_t(size_t, len - off, MTK_FW_SCATTER_CHUNK);
		size_t total = ALIGN(sizeof(*hdr) + chunk, 4);
		int tries = 0;

		memset(hdr, 0, sizeof(*hdr));
		hdr->hw_tx_byte_count = cpu_to_le16(total);
		hdr->hw_pq_id = cpu_to_le16(INIT_CMD_PDA_PQ_ID);
		hdr->hw_hdr_fmt = INIT_CMD_PKT_TYPE_ID;
		hdr->hw_pkt_ft = INIT_PKT_FT_PDA_FWDL;
		hdr->cmd_tx_byte_count = cpu_to_le16(total - 32);
		hdr->cid = 0;
		hdr->pkt_type_id = INIT_CMD_PKT_TYPE_ID;
		hdr->seq_num = (*seq)++;

		memcpy(chunk_buf + sizeof(*hdr), data + off, chunk);
		if (total > sizeof(*hdr) + chunk)
			memset(chunk_buf + sizeof(*hdr) + chunk, 0,
			       total - (sizeof(*hdr) + chunk));

		do {
			ret = mtk_wifi_tx_ring_submit_raw(wf, MTK_TXQ_FWDL,
							  chunk_buf, total);
			if (ret == -EBUSY)
				usleep_range(50, 150);
		} while (ret == -EBUSY && ++tries < 2000);

		if (ret)
			break;
		off += chunk;
	}

	kfree(chunk_buf);
	return ret;
}

static u32 mtk_wifi_fwdl_data_mode(u8 feat)
{
	u32 mode = DL_MODE_NEED_ACK;

	if (feat & FW_FEAT_ENCRY) {
		mode |= DL_MODE_ENCRY | (feat & FW_FEAT_KEY_MASK) |
			DL_MODE_RESET_SEC_IV;
		if (feat & FW_FEAT_ENCRY_SCRAMBLE)
			mode |= DL_MODE_ENCRY_SCRAMBLE;
	}
	return mode;
}

static int mtk_wifi_request_ram_fw(struct mtk_wifi_dev *wf,
				   const struct firmware **fw_out)
{
	char flavor = mtk_connsys_get_fw_flavor(wf->connsys);
	char candidates[4][64];
	int i, ret = -ENOENT;

	snprintf(candidates[0], sizeof(candidates[0]),
		 "WIFI_RAM_CODE_soc2_2_1%c_1.bin", flavor);
	snprintf(candidates[1], sizeof(candidates[1]),
		 "mediatek/mt6789/WIFI_RAM_CODE_soc2_2_1%c_1.bin", flavor);
	snprintf(candidates[2], sizeof(candidates[2]),
		 "WIFI_RAM_CODE_soc2_2.bin");
	snprintf(candidates[3], sizeof(candidates[3]),
		 "mediatek/mt6789/WIFI_RAM_CODE_soc2_2.bin");

	for (i = 0; i < ARRAY_SIZE(candidates); i++) {
		ret = firmware_request_nowarn(fw_out, candidates[i], wf->dev);
		if (!ret) {
			dev_info(wf->dev, "Loaded Wi-Fi RAM firmware %s (%zuB)\n",
				 candidates[i], (*fw_out)->size);
			return 0;
		}
	}

	dev_err(wf->dev, "Failed to load %s (%d)\n", candidates[0], ret);
	return ret;
}

int mtk_wifi_download_fw(struct mtk_wifi_dev *wf)
{
	const struct firmware *fw = NULL;
	const struct mtk_fw_tailer_common *common;
	const struct mtk_fw_tailer_region *regions;
	struct mtk_init_cmd_wifi_start start_cmd = {};
	size_t tail_sz, data_off = 0;
	u32 ram_entry = 0, misc;
	u8 seq = 0;
	int i, ret;

	ret = mtk_wifi_request_ram_fw(wf, &fw);
	if (ret)
		return ret;

	if (fw->size < sizeof(*common)) {
		ret = -EINVAL;
		goto out_rel;
	}

	common = (const struct mtk_fw_tailer_common *)(fw->data + fw->size -
						       sizeof(*common));
	if (!common->region_num || common->region_num > MTK_FW_MAX_SECTIONS) {
		dev_err(wf->dev, "Invalid Wi-Fi FW region_num=%u\n",
			common->region_num);
		ret = -EINVAL;
		goto out_rel;
	}

	tail_sz = sizeof(*common) + common->region_num * sizeof(*regions);
	if (fw->size < tail_sz) {
		ret = -EINVAL;
		goto out_rel;
	}

	regions = (const struct mtk_fw_tailer_region *)(fw->data + fw->size -
							tail_sz);

	dev_info(wf->dev, "Wi-Fi FW ver=%.10s date=%.15s regions=%u\n",
		 common->ram_version, common->ram_built_date,
		 common->region_num);

	mtk_wifi_pdma_fwdl_bypass(wf, true);

	for (i = 0; i < common->region_num; i++) {
		u32 r_addr = le32_to_cpu(regions[i].addr);
		u32 r_len = le32_to_cpu(regions[i].len);
		u8 feat = regions[i].feature_set;

		if (data_off + r_len > fw->size - tail_sz) {
			dev_err(wf->dev, "FW region %d out of bounds\n", i);
			ret = -EINVAL;
			goto out_bypass;
		}

		if (feat & FW_FEAT_OVERRIDE_RAM_ADDR)
			ram_entry = r_addr;

		if (feat & FW_FEAT_NOT_DOWNLOAD) {
			data_off += r_len;
			continue;
		}

		if (feat & FW_FEAT_DL_TO_EMI) {
			u32 emi_off = r_addr & 0x00FFFFFFU;

			ret = mtk_connsys_emi_write(wf->connsys, emi_off,
						    fw->data + data_off, r_len);
			if (ret) {
				dev_err(wf->dev,
					"EMI FW region %d copy failed (off=0x%x len=%u): %d\n",
					i, emi_off, r_len, ret);
				goto out_bypass;
			}
			data_off += r_len;
			continue;
		}

		{
			struct mtk_init_cmd_dl_cfg dl_cfg = {
				.addr = cpu_to_le32(r_addr),
				.len = cpu_to_le32(r_len),
				.data_mode = cpu_to_le32(mtk_wifi_fwdl_data_mode(feat)),
			};

			ret = mtk_wifi_fwdl_send_init_cmd(wf,
							  INIT_CMD_ID_DOWNLOAD_CONFIG,
							  seq++, &dl_cfg,
							  sizeof(dl_cfg), true);
			if (ret)
				goto out_bypass;
		}

		ret = mtk_wifi_fwdl_stream_region(wf, fw->data + data_off,
						  r_len, &seq);
		if (ret)
			goto out_bypass;

		data_off += r_len;
	}

	if (ram_entry) {
		start_cmd.override_flag = cpu_to_le32(FW_START_OVERRIDE_ADDR);
		start_cmd.addr = cpu_to_le32(ram_entry);
	}
	ret = mtk_wifi_fwdl_send_init_cmd(wf, INIT_CMD_ID_WIFI_START, seq++,
					  &start_cmd, sizeof(start_cmd), true);
	if (ret)
		goto out_bypass;

	mtk_wifi_pdma_fwdl_bypass(wf, false);

	/* Poll CONN_ON_MISC (0xC1140) bits [2:1] == 0b11 for N9 FW ready */
	ret = readl_poll_timeout(wf->csr_base + WF_CONN_ON_MISC, misc,
				 (misc & WF_CONN_ON_MISC_READY_MASK) ==
				 WF_CONN_ON_MISC_READY_MASK,
				 5000, 2500000);
	if (ret) {
		dev_err(wf->dev, "Wi-Fi N9 FW ready timeout (misc=0x%08x)\n",
			misc);
		goto out_rel;
	}

	dev_info(wf->dev, "Wi-Fi N9 firmware ready (misc=0x%08x)\n", misc);
	goto out_rel;

out_bypass:
	mtk_wifi_pdma_fwdl_bypass(wf, false);
out_rel:
	release_firmware(fw);
	return ret;
}
