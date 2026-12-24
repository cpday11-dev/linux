/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 (SOC2_2 / CONNAC1x) Wi-Fi AXI CSR, PDMA, DMASHDL,
 * TXD_V1, RXD_V1, and MSDU Cut-Through Hardware Definitions.
 */

#ifndef __MTK_WIFI_REGS_H__
#define __MTK_WIFI_REGS_H__

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/types.h>

/* =========================================================================
 * AXI MMIO Register Offsets (relative to wifi@18000000, 1 MiB aperture)
 * ========================================================================= */
#define MTK_WF_MCU_CFG_BASE		0x00002000
#define MTK_WF_PDMA_BASE		0x00004000
#define MTK_WF_DMASHDL_BASE		0x00006000
#define MTK_WF_HIF_ON_BASE		0x00007000
#define MTK_WF_TOP_MISC_ON_BASE		0x000C1000

/* CONN_HIF_ON (HOST_CSR, 0x07000) — only block accessible while FW owns chip */
#define WF_HIF_ON_LPCTL			(MTK_WF_HIF_ON_BASE + 0x000)
#define   WF_LPCTL_HOST_SET_OWN		BIT(0)	/* W1: give FW own; R: 1=FW own */
#define   WF_LPCTL_HOST_CLR_OWN		BIT(1)	/* W1: request driver own */
#define WF_HIF_ON_IRQ_STAT		(MTK_WF_HIF_ON_BASE + 0x004)
#define WF_HIF_ON_IRQ_ENA		(MTK_WF_HIF_ON_BASE + 0x008)
#define WF_HIF_ON_DBGCR01		(MTK_WF_HIF_ON_BASE + 0x104)

/* CONN_CFG_ON_CONN_ON_MISC (SW_SYNC0, chip 0x81021140 -> bus 0xC1140) */
#define WF_CONN_ON_MISC			(MTK_WF_TOP_MISC_ON_BASE + 0x140)
#define   WF_CONN_ON_MISC_READY_MASK	(0x3U << 1)

/* WPDMA (0x04000) */
#define WF_CONN_DUMMY_CR		(MTK_WF_PDMA_BASE + 0x0A8)
#define   WF_DUMMY_RESET_VAL		0x0FU
#define   WF_DUMMY_MAGIC_VAL		0x13U

#define WF_CONN_HIF_RST			(MTK_WF_PDMA_BASE + 0x100)
#define WF_HOST2MCU_SW_INT_SET		(MTK_WF_PDMA_BASE + 0x108)
#define WF_PDMA_SLP_PROT		(MTK_WF_PDMA_BASE + 0x154)
#define   WF_PDMA_SLP_PROT_EN		BIT(0)
#define   WF_PDMA_SLP_PROT_RDY		BIT(16)
#define WF_PDMA_APSRC_ACK_LOCK		(MTK_WF_PDMA_BASE + 0x160)
#define WF_MCU2HOST_SW_INT_STA		(MTK_WF_PDMA_BASE + 0x1F0)
#define WF_MCU2HOST_SW_INT_ENA		(MTK_WF_PDMA_BASE + 0x1F4)
#define   WF_MCU2HOST_ERR_MASK		0x0000003CU

#define WF_WPDMA_INT_STA		(MTK_WF_PDMA_BASE + 0x200)
#define WF_WPDMA_INT_MSK		(MTK_WF_PDMA_BASE + 0x204)
#define   WF_INT_RX_DONE_0		BIT(0)
#define   WF_INT_RX_DONE_1		BIT(1)
#define   WF_INT_TX_DONE_0		BIT(4)
#define   WF_INT_TX_DONE_1		BIT(5)
#define   WF_INT_TX_DONE_3		BIT(7)
#define   WF_INT_TX_DONE_15		BIT(19)
#define   WF_INT_MCU2HOST_SW		BIT(29)
#define   WF_INT_ALL_MASK		(WF_INT_RX_DONE_0 | WF_INT_RX_DONE_1 | \
					 WF_INT_TX_DONE_0 | WF_INT_TX_DONE_1 | \
					 WF_INT_TX_DONE_3 | WF_INT_TX_DONE_15 | \
					 WF_INT_MCU2HOST_SW)

#define WF_WPDMA_GLO_CFG		(MTK_WF_PDMA_BASE + 0x208)
#define   WF_GLO_TX_DMA_EN		BIT(0)
#define   WF_GLO_TX_DMA_BUSY		BIT(1)
#define   WF_GLO_RX_DMA_EN		BIT(2)
#define   WF_GLO_RX_DMA_BUSY		BIT(3)
#define   WF_GLO_BT_SIZE_MASK		GENMASK(5, 4)
#define   WF_GLO_BT_SIZE_3		(3U << 4)
#define   WF_GLO_TX_WB_DDONE		BIT(6)
#define   WF_GLO_BYPASS_DMASHDL_TX3	BIT(9)
#define   WF_GLO_MULTI_DMA_MASK		GENMASK(11, 10)
#define   WF_GLO_MULTI_DMA_2		(2U << 10)
#define   WF_GLO_FIFO_LITTLE_ENDIAN	BIT(12)
#define   WF_GLO_ADDR_EXT_EN		BIT(26)
#define   WF_GLO_CLK_GATE_DIS		BIT(30)

#define WF_WPDMA_RST_PTR		(MTK_WF_PDMA_BASE + 0x20C)
#define WF_WPDMA_PAUSE_TX_Q		(MTK_WF_PDMA_BASE + 0x224)
#define WF_WPDMA_PAUSE_RX_Q_TH10	(MTK_WF_PDMA_BASE + 0x260)
#define WF_WPDMA_PAUSE_RX_Q_TH32	(MTK_WF_PDMA_BASE + 0x264)

/* Ring register banks (stride 0x10 per HW ring index) */
#define WF_TX_RING_BASE(hw)		(MTK_WF_PDMA_BASE + 0x300 + (hw) * 0x10)
#define WF_RX_RING_BASE(hw)		(MTK_WF_PDMA_BASE + 0x400 + (hw) * 0x10)
#define   WF_RING_CTRL0_BASE		0x00
#define   WF_RING_CTRL1_CNT		0x04
#define   WF_RING_CTRL2_CIDX		0x08
#define   WF_RING_CTRL3_DIDX		0x0C
#define WF_TX_RING_EXT(hw)		(MTK_WF_PDMA_BASE + 0x500 + (hw) * 0x04)
#define WF_RX_RING_EXT(hw)		(MTK_WF_PDMA_BASE + 0x580 + (hw) * 0x04)

/* SOC2_1X1 HW ring indices */
#define WF_HW_TX_RING_DATA0		0
#define WF_HW_TX_RING_DATA1		1
#define WF_HW_TX_RING_FWDL		3
#define WF_HW_TX_RING_CMD		15
#define WF_HW_RX_RING_DATA		0
#define WF_HW_RX_RING_EVT		1

/* DMASHDL (0x06000) */
#define WF_DMASHDL_REFILL_CTRL		(MTK_WF_DMASHDL_BASE + 0x010)
#define WF_DMASHDL_PKT_MAX_SIZE		(MTK_WF_DMASHDL_BASE + 0x01C)
#define WF_DMASHDL_GROUP_CTRL(g)	(MTK_WF_DMASHDL_BASE + 0x020 + (g) * 4)
#define WF_DMASHDL_Q_MAP0		(MTK_WF_DMASHDL_BASE + 0x0D0)

/* =========================================================================
 * 16-Byte PDMA Hardware Descriptors
 * ========================================================================= */
struct mtk_pdma_txd {
	__le32 sdp0;
	__le32 ctrl;	/* [13:0] sdl1, [14] ls1, [15] burst, [29:16] sdl0, [30] ls0, [31] ddone */
	__le32 sdp1;
	__le16 sdp0_ext;
	__le16 sdp1_ext;
} __packed;

static_assert(sizeof(struct mtk_pdma_txd) == 16);

#define PDMA_TXD_SDL0_SHIFT		16
#define PDMA_TXD_SDL0_MASK		GENMASK(29, 16)
#define PDMA_TXD_LS0			BIT(30)
#define PDMA_TXD_DDONE			BIT(31)

struct mtk_pdma_rxd {
	__le32 sdp0;
	__le32 ctrl;	/* [29:16] sdl0, [30] ls0, [31] ddone */
	__le32 sdp1;	/* [3:0] sdp0_ext PA[35:32] */
	__le32 rxinfo;	/* CSO report on RX0 */
} __packed;

static_assert(sizeof(struct mtk_pdma_rxd) == 16);

#define PDMA_RXD_SDL0_SHIFT		16
#define PDMA_RXD_SDL0_MASK		GENMASK(29, 16)
#define PDMA_RXD_LS0			BIT(30)
#define PDMA_RXD_DDONE			BIT(31)

/* =========================================================================
 * CONNAC1x MAC TXD_V1 (32B Long Format) & Cut-Through CONNAC_APPEND (32B)
 * ========================================================================= */
struct mtk_mac_txd {
	/* DW0 */
	__le16 tx_byte_count;
	u8 ether_offset;	/* [6:0] offset in 16b words, [7] IP csum */
	u8 port_queue;		/* [0] TCP/UDP csum, [6:2] queue, [7] port */
	/* DW1 */
	u8 wlan_idx;
	u8 hdr_format;		/* [4:0] hdr_len/2 or Eth flags, [6:5] HF, [7] FT(1=long) */
	u8 hdr_pad;		/* [1] pad2B, [4] AMSDU_C, [7:5] TID */
	u8 own_mac;		/* [1:0] PKT_FT, [7:2] OMAC */
	/* DW2 */
	u8 type_subtype;	/* [3:0] subtype, [5:4] type */
	u8 frag;		/* [1] RTS, [2] BMC, [3] BIP, [4] dur_sw, [7:6] frag */
	u8 rem_tx_time;		/* 32 TU units */
	u8 pwr_opt;		/* [4:0] pwr_off, [5] BA_DIS, [7] FIXED_RATE */
	/* DW3 */
	__le16 tx_ctrl;		/* [0] NO_ACK, [1] PROT, [15:11] rem_tx_cnt */
	__le16 sn;		/* [11:0] SN, [14] PN_VLD, [15] SN_VLD */
	/* DW4 */
	__le32 pn1;
	/* DW5 */
	u8 pid;
	u8 tx_status;		/* [1] TXS_TO_MCU, [2] TXS_TO_HOST, [5] SW_PM */
	__le16 pn2;
	/* DW6 */
	__le16 ant_id;		/* [2:0] BW (4=20M,5=40M,6=80M) */
	__le16 fixed_rate;	/* [5:0] rate, [8:6] mode, [10:9] nsts */
	/* DW7 */
	__le16 sw_tx_time;
	__le16 pse_fid;
} __packed;

static_assert(sizeof(struct mtk_mac_txd) == 32);

/* TXD DW0 port/queue */
#define TXD_PORT_LMAC			0
#define TXD_PORT_MCU			BIT(7)
#define TXD_QUEUE_SHIFT			2
#define TXD_MCU_Q0			0
#define TXD_MCU_Q1			1
#define TXD_LMAC_BMC0			17

/* TXD DW1 hdr_format */
#define TXD_HF_NON_80211		(0U << 5)
#define TXD_HF_CMD			(1U << 5)
#define TXD_HF_80211_NORMAL		(2U << 5)
#define TXD_HF_LONG_FMT			BIT(7)
#define TXD_HF_ETH_II			BIT(4)

/* TXD DW1 own_mac / PKT_FT */
#define TXD_PKT_FT_CUT_THROUGH		0
#define TXD_PKT_FT_TXD_PAYLOAD		1
#define TXD_PKT_FT_CMD			2
#define TXD_PKT_FT_FWDL			3
#define TXD_OMAC_SHIFT			2

/* TXD DW2 frag / pwr_opt */
#define TXD_FRAG_BMC			BIT(2)
#define TXD_FRAG_BIP			BIT(3)
#define TXD_PWR_BA_DISABLE		BIT(5)
#define TXD_PWR_FIXED_RATE		BIT(7)

/* TXD DW3 tx_ctrl */
#define TXD_CTRL_NO_ACK			BIT(0)
#define TXD_CTRL_PROTECTED		BIT(1)
#define TXD_CTRL_REM_CNT_SHIFT		11

/* TXD DW5 tx_status */
#define TXD_TXS_TO_MCU			BIT(1)
#define TXD_TXS_TO_HOST			BIT(2)

/* Fixed-rate codes (DW6 fixed_rate) */
#define TXD_RATE_MODE_CCK		(0U << 6)
#define TXD_RATE_MODE_OFDM		(1U << 6)
#define TXD_RATE_CCK_1M			(TXD_RATE_MODE_CCK | 0x00)
#define TXD_RATE_OFDM_6M		(TXD_RATE_MODE_OFDM | 0x0B)

/* 32-byte Cut-Through CONNAC_APPEND (immediately follows 32B TXD on Ring 0/1) */
struct mtk_txd_ptr_len {
	__le32 ptr0;
	__le16 len0;	/* [11:0] len, [14:12] PA[34:32], [15] ML_V2(1) */
	__le16 len1;
	__le32 ptr1;
} __packed;

struct mtk_connac_append {
	__le16 msdu_id[4];		/* token_id | BIT(15) valid */
	struct mtk_txd_ptr_len ptr_len[2];
} __packed;

static_assert(sizeof(struct mtk_connac_append) == 32);

#define TXD_MSDU_ID_VLD			BIT(15)
#define TXD_LEN_ML_V2			BIT(15)

/* =========================================================================
 * CONNAC1x MAC RXD_V1 (20B) + Optional Groups (Order: 4 -> 1 -> 2 -> 3)
 * ========================================================================= */
struct mtk_mac_rxd {
	/* DW0 */
	__le16 rx_byte_count;
	__le16 pkt_type;	/* [12:9] GROUP_VLD, [15:13] PKT_TYPE */
	/* DW1 */
	u8 match_pkt;
	u8 chan_freq;		/* 802.11 channel number */
	u8 hdr_len;		/* [5:0] len, [6] HDR_OFF(2B pad), [7] HDR_TRAN */
	u8 bssid_pf;		/* [1:0] payload_fmt, [7:2] bssid */
	/* DW2 */
	u8 wlan_idx;
	u8 tid_sec_mode;	/* [3:0] TID, [7:4] SEC_MODE */
	__le16 status_flag;
	/* DW3 */
	__le32 pf_info;		/* [13:12] OFLD (1=EAPOL,2=ARP,3=TDLS) */
	/* DW4 */
	__le32 pf_info2;
} __packed;

static_assert(sizeof(struct mtk_mac_rxd) == 20);

#define RXD_PKT_TYPE_SHIFT		13
#define RXD_PKT_TYPE_MASK		GENMASK(15, 13)
#define RXD_PKT_TYPE_DATA		2
#define RXD_PKT_TYPE_MSDU_REPORT	6
#define RXD_PKT_TYPE_SW_DEFINED		7

#define RXD_SW_TYPE_MASK		0xE00FU
#define RXD_SW_TYPE_EVENT		0xE000U
#define RXD_SW_TYPE_FRAME		0xE001U

#define RXD_GROUP_VLD_1			BIT(9)
#define RXD_GROUP_VLD_2			BIT(10)
#define RXD_GROUP_VLD_3			BIT(11)
#define RXD_GROUP_VLD_4			BIT(12)

#define RXD_HDR_OFFSET_BIT		BIT(6)
#define RXD_HDR_TRAN_BIT		BIT(7)

#define RXD_STATUS_FCS_ERR		BIT(1)
#define RXD_STATUS_CM			BIT(2)
#define RXD_STATUS_CLM			BIT(3)
#define RXD_STATUS_ICV_ERR		BIT(4)
#define RXD_STATUS_TKIP_MIC_ERR		BIT(5)
#define RXD_STATUS_NON_DATA		BIT(13)

#define RXD_PF_OFLD_SHIFT		12
#define RXD_PF_OFLD_MASK		GENMASK(13, 12)

struct mtk_rx_sts_group4 {	/* 16 bytes — FIRST if GROUP_VLD_4 set */
	__le16 frame_ctl;
	u8 ta[6];
	__le16 seq_frag;
	__le16 qos;
	__le32 htc;
} __packed;

struct mtk_rx_sts_group1 {	/* 16 bytes — SECOND if GROUP_VLD_1 set */
	u8 pn[16];
} __packed;

struct mtk_rx_sts_group2 {	/* 8 bytes — THIRD if GROUP_VLD_2 set */
	__le32 timestamp;
	__le32 crc;
} __packed;

struct mtk_rx_sts_group3 {	/* 24 bytes — FOURTH if GROUP_VLD_3 set */
	__le32 rxv[6];
} __packed;

static_assert(sizeof(struct mtk_rx_sts_group4) == 16);
static_assert(sizeof(struct mtk_rx_sts_group1) == 16);
static_assert(sizeof(struct mtk_rx_sts_group2) == 8);
static_assert(sizeof(struct mtk_rx_sts_group3) == 24);

/* TX_FREE_DONE / MSDU_REPORT (PKT_TYPE == 6 on RX Ring 1) */
struct mtk_msdu_report_hdr {
	__le16 buf_byte_count;
	__le16 msdu_cnt_info;	/* [6:0] msdu_count, [15:13] pkt_type=6 */
	__le32 txd_ver_info;	/* [18:16] ver (1 on CONNAC1x) */
} __packed;

struct mtk_msdu_report_entry_v1 {
	__le16 msdu_id;
	__le16 wlan_q_info;
} __packed;

static_assert(sizeof(struct mtk_msdu_report_hdr) == 8);
static_assert(sizeof(struct mtk_msdu_report_entry_v1) == 4);

#endif /* __MTK_WIFI_REGS_H__ */
