// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CONNSYS STP/WMT Native BlueZ HCI Transport Driver
 *
 * Binds to the auxiliary device registered by drivers/soc/mediatek/mtk_connsys
 * and exposes a standard Linux BlueZ HCI device (hci0) directly over STP
 * channel 0 (BT_TASK_INDX) with WMT power management and reset recovery.
 */

#include <linux/auxiliary_bus.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/kfifo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <linux/soc/mediatek/mtk_connsys.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#define MTK_BT_RX_FIFO_SIZE	16384
#define MTK_BT_RX_CHUNK_SIZE	2048
#define MTK_BT_TX_RETRIES	8
#define MTK_HCI_OP_SET_BDADDR	0xFC1A

struct btmtk_stp {
	struct device *dev;
	struct mtk_connsys_dev *connsys;
	struct hci_dev *hdev;

	struct workqueue_struct *rx_wq;
	struct work_struct rx_work;
	struct notifier_block reset_nb;

	struct mutex tx_lock;
	struct mutex rx_lock;
	spinlock_t fifo_lock;
	DECLARE_KFIFO(rx_fifo, u8, MTK_BT_RX_FIFO_SIZE);
	u8 rx_chunk[MTK_BT_RX_CHUNK_SIZE];

	struct sk_buff *rx_skb;
	size_t rx_need;
	bool rx_have_hdr;

	bool opened;
	bool resetting;
};

static char bdaddr_param[24];
module_param_string(bdaddr, bdaddr_param, sizeof(bdaddr_param), 0644);
MODULE_PARM_DESC(bdaddr, "Optional Bluetooth MAC override (XX:XX:XX:XX:XX:XX)");

static size_t h4_hdr_len(u8 pkt_type)
{
	switch (pkt_type) {
	case HCI_EVENT_PKT:
		return HCI_EVENT_HDR_SIZE;
	case HCI_ACLDATA_PKT:
		return HCI_ACL_HDR_SIZE;
	case HCI_SCODATA_PKT:
		return HCI_SCO_HDR_SIZE;
	case HCI_ISODATA_PKT:
		return HCI_ISO_HDR_SIZE;
	default:
		return 0;
	}
}

static size_t h4_payload_len(u8 pkt_type, const u8 *hdr)
{
	switch (pkt_type) {
	case HCI_EVENT_PKT:
		return hdr[1];
	case HCI_ACLDATA_PKT:
		return get_unaligned_le16(hdr + 2);
	case HCI_SCODATA_PKT:
		return hdr[2];
	case HCI_ISODATA_PKT:
		return get_unaligned_le16(hdr + 2) & 0x3FFF;
	default:
		return 0;
	}
}

static void btmtk_stp_reset_rx_state(struct btmtk_stp *bt)
{
	kfree_skb(bt->rx_skb);
	bt->rx_skb = NULL;
	bt->rx_need = 0;
	bt->rx_have_hdr = false;
}

static void btmtk_stp_feed_h4(struct btmtk_stp *bt, const u8 *data, size_t len)
{
	struct hci_dev *hdev = bt->hdev;

	while (len > 0) {
		size_t take;

		if (!bt->rx_skb) {
			u8 pkt_type = data[0];
			size_t hdr_sz = h4_hdr_len(pkt_type);

			data++;
			len--;
			if (!hdr_sz) {
				bt_dev_warn_ratelimited(hdev,
							"dropping unknown H4 pkt type 0x%02x",
							pkt_type);
				hdev->stat.err_rx++;
				continue;
			}
			bt->rx_skb = bt_skb_alloc(HCI_MAX_FRAME_SIZE, GFP_KERNEL);
			if (!bt->rx_skb) {
				hdev->stat.err_rx++;
				return;
			}
			hci_skb_pkt_type(bt->rx_skb) = pkt_type;
			bt->rx_need = hdr_sz;
			bt->rx_have_hdr = false;
		}

		take = min(len, bt->rx_need);
		if (skb_tailroom(bt->rx_skb) < take) {
			bt_dev_err(hdev, "H4 frame overflow (%u + %zu)",
				   bt->rx_skb->len, take);
			hdev->stat.err_rx++;
			btmtk_stp_reset_rx_state(bt);
			data += take;
			len -= take;
			continue;
		}

		skb_put_data(bt->rx_skb, data, take);
		data += take;
		len -= take;
		bt->rx_need -= take;

		if (bt->rx_need == 0) {
			if (!bt->rx_have_hdr) {
				u8 pkt_type = hci_skb_pkt_type(bt->rx_skb);
				size_t plen = h4_payload_len(pkt_type,
							     bt->rx_skb->data);

				bt->rx_have_hdr = true;
				bt->rx_need = plen;
				if (plen > skb_tailroom(bt->rx_skb)) {
					bt_dev_err(hdev, "H4 payload too large (%zu)",
						   plen);
					hdev->stat.err_rx++;
					btmtk_stp_reset_rx_state(bt);
					continue;
				}
			}
			if (bt->rx_need == 0) {
				struct sk_buff *skb = bt->rx_skb;

				bt->rx_skb = NULL;
				bt->rx_have_hdr = false;
				hdev->stat.byte_rx += skb->len;
				hci_recv_frame(hdev, skb);
			}
		}
	}
}

static void btmtk_stp_rx_work(struct work_struct *work)
{
	struct btmtk_stp *bt = container_of(work, struct btmtk_stp, rx_work);
	unsigned int n;

	guard(mutex)(&bt->rx_lock);
	while (READ_ONCE(bt->opened) && !READ_ONCE(bt->resetting)) {
		n = kfifo_out_spinlocked(&bt->rx_fifo, bt->rx_chunk,
					 sizeof(bt->rx_chunk), &bt->fifo_lock);
		if (!n)
			break;
		btmtk_stp_feed_h4(bt, bt->rx_chunk, n);
	}
}

static void btmtk_stp_rx_cb(void *ctx, const u8 *buf, size_t len)
{
	struct btmtk_stp *bt = ctx;
	unsigned int copied;

	if (!READ_ONCE(bt->opened) || READ_ONCE(bt->resetting))
		return;

	copied = kfifo_in_spinlocked(&bt->rx_fifo, buf, len, &bt->fifo_lock);
	if (copied < len)
		bt_dev_warn_ratelimited(bt->hdev, "STP BT RX FIFO overflow (%u/%zu)",
					copied, len);
	queue_work(bt->rx_wq, &bt->rx_work);
}

static int btmtk_stp_reset_notifier(struct notifier_block *nb,
				    unsigned long event, void *data)
{
	struct btmtk_stp *bt = container_of(nb, struct btmtk_stp, reset_nb);

	if (event == MTK_CONNSYS_RESET_START) {
		bt_dev_warn(bt->hdev, "CONNSYS whole-chip reset started");
		WRITE_ONCE(bt->resetting, true);
	} else if (event == MTK_CONNSYS_RESET_END ||
		   event == MTK_CONNSYS_RESET_FAILED) {
		static const u8 hw_err[3] = { HCI_EV_HARDWARE_ERROR, 0x01, 0x00 };
		struct sk_buff *skb;

		bt_dev_warn(bt->hdev, "CONNSYS whole-chip reset finished (%lu)",
			    event);
		WRITE_ONCE(bt->resetting, false);

		if (READ_ONCE(bt->opened)) {
			skb = bt_skb_alloc(sizeof(hw_err), GFP_KERNEL);
			if (skb) {
				hci_skb_pkt_type(skb) = HCI_EVENT_PKT;
				skb_put_data(skb, hw_err, sizeof(hw_err));
				hci_recv_frame(bt->hdev, skb);
			}
		}
	}

	return NOTIFY_OK;
}

static int btmtk_stp_open(struct hci_dev *hdev)
{
	struct btmtk_stp *bt = hci_get_drvdata(hdev);
	unsigned long flags;
	int ret;

	if (READ_ONCE(bt->opened))
		return 0;

	spin_lock_irqsave(&bt->fifo_lock, flags);
	kfifo_reset(&bt->rx_fifo);
	spin_unlock_irqrestore(&bt->fifo_lock, flags);

	ret = mtk_connsys_stp_register_rx(bt->connsys, MTK_STP_CH_BT,
					  btmtk_stp_rx_cb, bt);
	if (ret)
		return ret;

	WRITE_ONCE(bt->resetting, false);
	WRITE_ONCE(bt->opened, true);

	ret = mtk_connsys_func_on(bt->connsys, MTK_CONNSYS_FUNC_BT);
	if (ret) {
		WRITE_ONCE(bt->opened, false);
		mtk_connsys_stp_unregister_rx(bt->connsys, MTK_STP_CH_BT);
		bt_dev_err(hdev, "CONNSYS BT power-on failed (%d)", ret);
		return ret;
	}

	bt_dev_info(hdev, "MTK CONNSYS STP Bluetooth transport opened");
	return 0;
}

static int btmtk_stp_close(struct hci_dev *hdev)
{
	struct btmtk_stp *bt = hci_get_drvdata(hdev);
	int ret;

	if (!READ_ONCE(bt->opened))
		return 0;

	WRITE_ONCE(bt->opened, false);
	mtk_connsys_stp_unregister_rx(bt->connsys, MTK_STP_CH_BT);
	cancel_work_sync(&bt->rx_work);

	scoped_guard(mutex, &bt->rx_lock)
		btmtk_stp_reset_rx_state(bt);

	ret = mtk_connsys_func_off(bt->connsys, MTK_CONNSYS_FUNC_BT);
	if (ret)
		bt_dev_warn(hdev, "CONNSYS BT power-off failed (%d)", ret);

	bt_dev_info(hdev, "MTK CONNSYS STP Bluetooth transport closed");
	return 0;
}

static int btmtk_stp_flush(struct hci_dev *hdev)
{
	struct btmtk_stp *bt = hci_get_drvdata(hdev);
	unsigned long flags;

	guard(mutex)(&bt->rx_lock);
	spin_lock_irqsave(&bt->fifo_lock, flags);
	kfifo_reset(&bt->rx_fifo);
	spin_unlock_irqrestore(&bt->fifo_lock, flags);
	btmtk_stp_reset_rx_state(bt);
	return 0;
}

static int btmtk_stp_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtk_stp *bt = hci_get_drvdata(hdev);
	u8 pkt_type = hci_skb_pkt_type(skb);
	int ret = -EIO;
	int retry;

	if (!READ_ONCE(bt->opened) || READ_ONCE(bt->resetting)) {
		kfree_skb(skb);
		return -ENODEV;
	}

	switch (pkt_type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	case HCI_ISODATA_PKT:
		break;
	default:
		kfree_skb(skb);
		return -EILSEQ;
	}

	memcpy(skb_push(skb, 1), &pkt_type, 1);

	scoped_guard(mutex, &bt->tx_lock) {
		for (retry = 0; retry < MTK_BT_TX_RETRIES; retry++) {
			ret = mtk_connsys_stp_send(bt->connsys, MTK_STP_CH_BT,
						   skb->data, skb->len);
			if (ret >= 0 || ret == -ENODEV)
				break;
			msleep(10);
		}
	}

	if (ret < 0) {
		bt_dev_err(hdev, "STP BT TX failed (len=%u, err=%d)",
			   skb->len, ret);
		hdev->stat.err_tx++;
		kfree_skb(skb);
		return ret;
	}

	hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);
	return 0;
}

static int btmtk_stp_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct sk_buff *skb;
	int err;

	skb = __hci_cmd_sync(hdev, MTK_HCI_OP_SET_BDADDR, 6, bdaddr,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "changing MediaTek BD_ADDR failed (%d)", err);
		return err;
	}
	kfree_skb(skb);
	return 0;
}

static bool btmtk_stp_bdaddr_valid(const u8 mac[6])
{
	return ((mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) != 0x00) &&
	       ((mac[0] & mac[1] & mac[2] & mac[3] & mac[4] & mac[5]) != 0xFF);
}

static bool btmtk_stp_load_factory_bdaddr(struct btmtk_stp *bt, bdaddr_t *out)
{
	const struct firmware *fw = NULL;
	unsigned int b[6];
	u8 mac[6];
	int i;

	/* 1. Optional module parameter override (XX:XX:XX:XX:XX:XX) */
	if (bdaddr_param[0] &&
	    sscanf(bdaddr_param, "%2x:%2x:%2x:%2x:%2x:%2x",
		   &b[5], &b[4], &b[3], &b[2], &b[1], &b[0]) == 6) {
		for (i = 0; i < 6; i++)
			mac[i] = (u8)b[i];
		if (btmtk_stp_bdaddr_valid(mac)) {
			memcpy(out->b, mac, 6);
			return true;
		}
	}

	/* 2. Device-tree local-bd-address (already LSB-first per DT binding) */
	if (bt->dev->parent &&
	    !of_property_read_u8_array(bt->dev->parent->of_node,
				       "local-bd-address", mac, 6) &&
	    btmtk_stp_bdaddr_valid(mac)) {
		memcpy(out->b, mac, 6);
		return true;
	}

	/* 3. Optional 6-byte factory BT_Addr firmware file (MSB-first on disk) */
	if (!firmware_request_nowarn(&fw, "mediatek/mt6789/BT_Addr", bt->dev) ||
	    !firmware_request_nowarn(&fw, "BT_Addr", bt->dev)) {
		bool ok = false;

		if (fw->size >= 6 && btmtk_stp_bdaddr_valid(fw->data)) {
			for (i = 0; i < 6; i++)
				out->b[i] = fw->data[5 - i];
			ok = true;
		}
		release_firmware(fw);
		if (ok)
			return true;
	}

	return false;
}

static int btmtk_stp_setup(struct hci_dev *hdev)
{
	struct btmtk_stp *bt = hci_get_drvdata(hdev);
	bdaddr_t bdaddr;

	if (btmtk_stp_load_factory_bdaddr(bt, &bdaddr)) {
		int err = btmtk_stp_set_bdaddr(hdev, &bdaddr);

		if (err)
			bt_dev_warn(hdev, "factory BD_ADDR setup ignored (%d)",
				    err);
		else
			bt_dev_info(hdev, "programmed factory BD_ADDR %pMR",
				    &bdaddr);
	}

	return 0;
}

static int btmtk_stp_probe(struct auxiliary_device *adev,
			   const struct auxiliary_device_id *id)
{
	struct mtk_connsys_aux_dev *caux =
		container_of(adev, struct mtk_connsys_aux_dev, adev);
	struct btmtk_stp *bt;
	struct hci_dev *hdev;
	int err;

	bt = devm_kzalloc(&adev->dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	bt->dev = &adev->dev;
	bt->connsys = caux->connsys;
	mutex_init(&bt->tx_lock);
	mutex_init(&bt->rx_lock);
	spin_lock_init(&bt->fifo_lock);
	INIT_KFIFO(bt->rx_fifo);
	INIT_WORK(&bt->rx_work, btmtk_stp_rx_work);

	bt->rx_wq = alloc_ordered_workqueue("btmtk_stp_rx", WQ_HIGHPRI);
	if (!bt->rx_wq)
		return -ENOMEM;

	hdev = hci_alloc_dev();
	if (!hdev) {
		err = -ENOMEM;
		goto err_wq;
	}

	bt->hdev = hdev;
	hdev->bus = HCI_SMD;
	hci_set_drvdata(hdev, bt);
	SET_HCIDEV_DEV(hdev, &adev->dev);

	hdev->open = btmtk_stp_open;
	hdev->close = btmtk_stp_close;
	hdev->flush = btmtk_stp_flush;
	hdev->send = btmtk_stp_send_frame;
	hdev->setup = btmtk_stp_setup;
	hdev->set_bdaddr = btmtk_stp_set_bdaddr;

	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/*
	 * MT6789/MT6631 CONNSYS advertises LMP_SYNC_TRAIN in Extended Features
	 * Page 2, but rejects HCI_OP_READ_SYNC_TRAIN_PARAMS (0x0c77).
	 */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);

	bt->reset_nb.notifier_call = btmtk_stp_reset_notifier;
	mtk_connsys_register_reset_notifier(bt->connsys, &bt->reset_nb);

	auxiliary_set_drvdata(adev, bt);

	err = hci_register_dev(hdev);
	if (err) {
		mtk_connsys_unregister_reset_notifier(bt->connsys, &bt->reset_nb);
		hci_free_dev(hdev);
		goto err_wq;
	}

	dev_info(&adev->dev, "registered BlueZ %s over CONNSYS STP\n",
		 hdev->name);
	return 0;

err_wq:
	destroy_workqueue(bt->rx_wq);
	return err;
}

static void btmtk_stp_remove(struct auxiliary_device *adev)
{
	struct btmtk_stp *bt = auxiliary_get_drvdata(adev);

	mtk_connsys_unregister_reset_notifier(bt->connsys, &bt->reset_nb);
	hci_unregister_dev(bt->hdev);
	hci_free_dev(bt->hdev);
	destroy_workqueue(bt->rx_wq);
	btmtk_stp_reset_rx_state(bt);
}

static const struct auxiliary_device_id btmtk_stp_id_table[] = {
	{ .name = MTK_CONNSYS_BT_AUX_ID },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, btmtk_stp_id_table);

static struct auxiliary_driver btmtk_stp_driver = {
	.name = "btmtk_stp",
	.probe = btmtk_stp_probe,
	.remove = btmtk_stp_remove,
	.id_table = btmtk_stp_id_table,
};
module_auxiliary_driver(btmtk_stp_driver);

MODULE_AUTHOR("cpday11-dev <dev@cpday11-dev.github.io>");
MODULE_DESCRIPTION("MediaTek MT6789 CONNSYS STP Native BlueZ Bluetooth Driver");
MODULE_LICENSE("GPL");
