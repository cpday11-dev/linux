// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CCCI kernel RPC responder (ch=32 -> ch=33 over CCIF0 Q1).
 *
 * Wire framing and opcode IDs match the Gen95 CCCI RPC ABI. All returned
 * SIM EINT, GPIO, AUXADC, and md_attr values are sourced strictly from the
 * Advan X1 runtime-merged DT, stock ccci_md_all.ko, and stock ccci_dump.log.
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/align.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/poll.h>
#include <linux/printk.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include <linux/soc/mediatek/mtk_ccci.h>

#define MTK_CCCI_RPC_MAX_ARG		6
#define MTK_CCCI_RPC_MAX_BUF		2048U
#define MTK_CCCI_RPC_RESP_MASK		0xffff0000U
#define MTK_CCCI_RPC_MAX_REQ_IDX	2U

/* RPC status / error codes (Gen95 CCCI FS/RPC ABI) */
#define MTK_CCCI_RPC_OK			0
#define MTK_CCCI_RPC_NO_OP		(-1)
#define MTK_CCCI_RPC_PARAM_ERR		(-2)
#define MTK_CCCI_RPC_FUNC_FAIL		(-5)

/* SIM hot-plug EINT query error codes */
#define MTK_CCCI_EINT_ERR_TYPE		(-12)
#define MTK_CCCI_EINT_ERR_STRING	(-11)

/* Gen95 IPC RPC operation IDs */
enum mtk_ccci_rpc_op {
	IPC_RPC_GET_TDD_EINT_NUM_OP	= 0x4001,
	IPC_RPC_GET_GPIO_NUM_OP		= 0x4002,
	IPC_RPC_GET_ADC_NUM_OP		= 0x4003,
	IPC_RPC_GET_EMI_CLK_TYPE_OP	= 0x4004,
	IPC_RPC_GET_EINT_ATTR_OP	= 0x4005,
	IPC_RPC_GET_GPIO_VAL_OP		= 0x4006,
	IPC_RPC_GET_ADC_VAL_OP		= 0x4007,
	IPC_RPC_GET_GPIO_ADC_OP		= 0x4009,
	IPC_RPC_CCCI_LHIF_MAPPING	= 0x400d,
	IPC_RPC_DTSI_QUERY_OP		= 0x400e,
	IPC_RPC_QUERY_AP_SYS_PROPERTY	= 0x400f,
	IPC_RPC_SAR_TABLE_IDX_QUERY_OP	= 0x4010,
	IPC_RPC_TRNG			= 0x4012,
	IPC_RPC_QUERY_CARD_TYPE		= 0x4013,
	IPC_RPC_AMMS_DRDI_CONTROL	= 0x4014,
	IPC_RPC_SAVE_MD_CAPID		= 0x4015,
	IPC_RPC_IT_OP			= 0x4321,
};

enum mtk_ccci_sim_eint_type {
	SIM_EINT_NUM = 0,
	SIM_EINT_DEBOUNCE,
	SIM_EINT_POLA,
	SIM_EINT_SENS,
	SIM_EINT_SOCKE,
	SIM_EINT_DEDICATEDEN,
	SIM_EINT_SRCPIN,
	SIM_EINT_MAX,
};

struct mtk_ccci_rpc_hdr {
	struct mtk_ccci_header ccci;
	u32 op_id;
	u32 para_num;
} __packed;

struct mtk_ccci_rpc_arg {
	u32 len;
	const void *buf;
};

#define MTK_RPC_GPIO_MAX_V1		3
#define MTK_RPC_GPIO_MAX_V2		10
#define MTK_RPC_GPIO_NAME_LEN		34
#define MTK_RPC_ADC_NAME_LEN		33

#define MTK_RPC_REQ_GPIO_PIN		BIT(0)
#define MTK_RPC_REQ_GPIO_VALUE		BIT(1)
#define MTK_RPC_REQ_ADC_PIN		BIT(4)
#define MTK_RPC_REQ_ADC_VALUE		BIT(5)

struct mtk_ccci_rpc_gpio_adc_in {
	u8 req_mask;
	u8 gpio_valid_pin_mask;
	char gpio_pin_name[MTK_RPC_GPIO_MAX_V1][MTK_RPC_GPIO_NAME_LEN];
	u32 gpio_pin_num[MTK_RPC_GPIO_MAX_V1];
	char adc_ch_name[MTK_RPC_ADC_NAME_LEN];
	u32 adc_ch_num;
	u32 adc_ch_meas_count;
} __packed;

struct mtk_ccci_rpc_gpio_adc_out {
	u32 gpio_pin_num[MTK_RPC_GPIO_MAX_V1];
	u32 gpio_pin_value[MTK_RPC_GPIO_MAX_V1];
	u32 adc_ch_num;
	u32 adc_ch_meas_sum;
} __packed;

struct mtk_ccci_rpc_gpio_adc_in_v2 {
	u16 req_mask;
	u16 gpio_valid_pin_mask;
	char gpio_pin_name[MTK_RPC_GPIO_MAX_V2][MTK_RPC_GPIO_NAME_LEN];
	u32 gpio_pin_num[MTK_RPC_GPIO_MAX_V2];
	char adc_ch_name[MTK_RPC_ADC_NAME_LEN];
	u32 adc_ch_num;
	u32 adc_ch_meas_count;
} __packed;

struct mtk_ccci_rpc_gpio_adc_out_v2 {
	u32 gpio_pin_num[MTK_RPC_GPIO_MAX_V2];
	u32 gpio_pin_value[MTK_RPC_GPIO_MAX_V2];
	u32 adc_ch_num;
	u32 adc_ch_meas_sum;
} __packed;

struct mtk_ccci_rpc_lhif_map {
	u32 net_if;
	u32 lhif_q;
} __packed;

#define MTK_RPC_REQ_PROP_VALUE		1

struct mtk_ccci_rpc_dtsi_in {
	u8 req;
	u8 index;
	char str_name[64];
} __packed;

struct mtk_ccci_rpc_dtsi_out {
	u32 ret_value;
	char ret_string[64];
} __packed;

/*
 * Advan X1 SIM hot-plug EINT attributes from runtime_merged.dts
 * (MD1_SIM1_HOT_PLUG_EINT / MD1_SIM2_HOT_PLUG_EINT) and verified against
 * stock ccci_dump.log:
 *   SIM1: interrupts=<0 8> (num=0, LEVEL_LOW->pola=0,sens=0),
 *         debounce=<0 0xc350> (50 ms), dedicated=0, src_pin=1, sockettype=0
 *   SIM2: interrupts=<1 8> (num=1, LEVEL_LOW->pola=0,sens=0),
 *         debounce=<1 0xc350> (50 ms), dedicated=0, src_pin=2, sockettype=0
 */
struct mtk_ccci_sim_eint_cfg {
	const char *name;
	s32 val[SIM_EINT_MAX];
};

static const struct mtk_ccci_sim_eint_cfg advan_x1_sim_eint[] = {
	{
		.name = "MD1_SIM1_HOT_PLUG_EINT",
		.val = {
			[SIM_EINT_NUM]		= 0,
			[SIM_EINT_DEBOUNCE]	= 50,
			[SIM_EINT_POLA]		= 0,
			[SIM_EINT_SENS]		= 0,
			[SIM_EINT_SOCKE]	= 0,
			[SIM_EINT_DEDICATEDEN]	= 0,
			[SIM_EINT_SRCPIN]	= 1,
		},
	},
	{
		.name = "MD1_SIM2_HOT_PLUG_EINT",
		.val = {
			[SIM_EINT_NUM]		= 1,
			[SIM_EINT_DEBOUNCE]	= 50,
			[SIM_EINT_POLA]		= 0,
			[SIM_EINT_SENS]		= 0,
			[SIM_EINT_SOCKE]	= 0,
			[SIM_EINT_DEDICATEDEN]	= 0,
			[SIM_EINT_SRCPIN]	= 2,
		},
	},
};

/*
 * Advan X1 MD-view GPIO mapping from runtime_merged.dts
 * (/soc/gpio_usage_mapping) and stock ccci_md_all.ko gpio_mapping_table.
 */
struct mtk_ccci_gpio_entry {
	const char *name;
	u32 md_pin;
};

static const struct mtk_ccci_gpio_entry advan_x1_gpio_map[] = {
	{ "GPIO_SIM1_HOT_PLUG",				23 },
	{ "GPIO_SIM2_HOT_PLUG",				24 },
	{ "GPIO_SIM1_SCLK",				77 },
	{ "GPIO_SIM1_SRST",				78 },
	{ "GPIO_SIM1_SIO",				79 },
	{ "GPIO_SIM2_SCLK",				80 },
	{ "GPIO_SIM2_SRST",				81 },
	{ "GPIO_SIM2_SIO",				82 },
	{ "GPIO_FDD_BAND_SUPPORT_DETECT_1ST_PIN",	111 },
	{ "GPIO_FDD_Band_Support_Detection_1",		111 },
};

/*
 * Advan X1 md_attr_node properties from runtime_merged.dts and verified
 * in stock ccci_dump.log (get_md_dtsi_val ... -- 0xf0f0f0f).
 */
struct mtk_ccci_attr_entry {
	const char *name;
	u32 value;
};

static const struct mtk_ccci_attr_entry advan_x1_md_attr[] = {
	{ "mediatek,md_product_name_model_id",	0x0f0f0f0fU },
	{ "mediatek,md_drdi_rf_set_idx",	0x0f0f0f0fU },
};

/*
 * Advan X1 md_auxadc from runtime_merged.dts (io-channels = <&auxadc 2>)
 * and stock ccci_dump.log ("ADC val:1, EVB" -> 1 mV, 12-bit code = 3).
 */
#define ADVAN_X1_MD_ADC_CH		2
#define ADVAN_X1_MD_ADC_RAW		3

static int mtk_ccci_lookup_eint(struct mtk_ccci_dev *ccci, const char *name,
				u32 name_len, u32 type, s32 *out_val)
{
	size_t eff_len = strnlen(name, name_len);
	size_t i;

	if (type >= SIM_EINT_MAX)
		return MTK_CCCI_EINT_ERR_TYPE;

	for (i = 0; i < ARRAY_SIZE(advan_x1_sim_eint); i++) {
		if (eff_len == strlen(advan_x1_sim_eint[i].name) &&
		    !memcmp(name, advan_x1_sim_eint[i].name, eff_len)) {
			if (type == SIM_EINT_DEBOUNCE && ccci->sim_eint_debounce_ms)
				*out_val = (s32)ccci->sim_eint_debounce_ms;
			else
				*out_val = advan_x1_sim_eint[i].val[type];
			return MTK_CCCI_RPC_OK;
		}
	}

	return MTK_CCCI_EINT_ERR_STRING;
}

static int mtk_ccci_lookup_gpio(const char *name, u32 name_len)
{
	size_t eff_len = strnlen(name, name_len);
	size_t i;

	for (i = 0; i < ARRAY_SIZE(advan_x1_gpio_map); i++) {
		if (eff_len == strlen(advan_x1_gpio_map[i].name) &&
		    !memcmp(name, advan_x1_gpio_map[i].name, eff_len))
			return advan_x1_gpio_map[i].md_pin;
	}

	return -ENOENT;
}

static int mtk_ccci_lookup_md_attr(const char *name, size_t max_len,
				   u32 *out_val)
{
	size_t eff_len = strnlen(name, max_len);
	size_t i;

	for (i = 0; i < ARRAY_SIZE(advan_x1_md_attr); i++) {
		if (eff_len == strlen(advan_x1_md_attr[i].name) &&
		    !memcmp(name, advan_x1_md_attr[i].name, eff_len)) {
			*out_val = advan_x1_md_attr[i].value;
			return 0;
		}
	}

	return -ENOENT;
}

static void mtk_ccci_rpc_fill_gpio_adc(struct mtk_ccci_dev *ccci,
				       const struct mtk_ccci_rpc_gpio_adc_in *in,
				       struct mtk_ccci_rpc_gpio_adc_out *out)
{
	u32 i;

	memset(out, 0x0f, sizeof(*out));

	if (in->req_mask & MTK_RPC_REQ_GPIO_PIN) {
		for (i = 0; i < MTK_RPC_GPIO_MAX_V1; i++) {
			int pin;

			if (!(in->gpio_valid_pin_mask & BIT(i)))
				continue;
			pin = mtk_ccci_lookup_gpio(in->gpio_pin_name[i],
						   MTK_RPC_GPIO_NAME_LEN);
			if (pin >= 0) {
				out->gpio_pin_num[i] = pin;
				if (in->req_mask & MTK_RPC_REQ_GPIO_VALUE)
					out->gpio_pin_value[i] = 0;
			}
		}
	} else if (in->req_mask & MTK_RPC_REQ_GPIO_VALUE) {
		for (i = 0; i < MTK_RPC_GPIO_MAX_V1; i++) {
			if (in->gpio_valid_pin_mask & BIT(i))
				out->gpio_pin_value[i] = 0;
		}
	}

	if (in->req_mask & MTK_RPC_REQ_ADC_PIN)
		out->adc_ch_num = ADVAN_X1_MD_ADC_CH;
	if (in->req_mask & MTK_RPC_REQ_ADC_VALUE)
		out->adc_ch_meas_sum = ADVAN_X1_MD_ADC_RAW *
				       in->adc_ch_meas_count;

	dev_dbg(ccci->dev, "RPC GET_GPIO_ADC v1: mask=0x%x valid=0x%x adc_cnt=%u\n",
		in->req_mask, in->gpio_valid_pin_mask, in->adc_ch_meas_count);
}

static void mtk_ccci_rpc_fill_gpio_adc_v2(struct mtk_ccci_dev *ccci,
					  const struct mtk_ccci_rpc_gpio_adc_in_v2 *in,
					  struct mtk_ccci_rpc_gpio_adc_out_v2 *out)
{
	u32 i;

	memset(out, 0x0f, sizeof(*out));

	if (in->req_mask & MTK_RPC_REQ_GPIO_PIN) {
		for (i = 0; i < MTK_RPC_GPIO_MAX_V2; i++) {
			int pin;

			if (!(in->gpio_valid_pin_mask & BIT(i)))
				continue;
			pin = mtk_ccci_lookup_gpio(in->gpio_pin_name[i],
						   MTK_RPC_GPIO_NAME_LEN);
			if (pin >= 0) {
				out->gpio_pin_num[i] = pin;
				if (in->req_mask & MTK_RPC_REQ_GPIO_VALUE)
					out->gpio_pin_value[i] = 0;
			}
		}
	} else if (in->req_mask & MTK_RPC_REQ_GPIO_VALUE) {
		for (i = 0; i < MTK_RPC_GPIO_MAX_V2; i++) {
			if (in->gpio_valid_pin_mask & BIT(i))
				out->gpio_pin_value[i] = 0;
		}
	}

	if (in->req_mask & MTK_RPC_REQ_ADC_PIN)
		out->adc_ch_num = ADVAN_X1_MD_ADC_CH;
	if (in->req_mask & MTK_RPC_REQ_ADC_VALUE)
		out->adc_ch_meas_sum = ADVAN_X1_MD_ADC_RAW *
				       in->adc_ch_meas_count;

	dev_dbg(ccci->dev, "RPC GET_GPIO_ADC v2: mask=0x%x valid=0x%x adc_cnt=%u\n",
		in->req_mask, in->gpio_valid_pin_mask, in->adc_ch_meas_count);
}

static int mtk_ccci_rpc_send_reply(struct mtk_ccci_dev *ccci,
				   const struct mtk_ccci_rpc_hdr *req_hdr,
				   const struct mtk_ccci_rpc_arg *resp,
				   u32 resp_num)
{
	struct mtk_ccci_rpc_hdr *out_hdr;
	u8 *buf;
	u32 pos, i;
	int ret;

	if (resp_num > MTK_CCCI_RPC_MAX_ARG)
		return -EINVAL;

	buf = kzalloc(MTK_CCCI_RPC_MAX_BUF, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	pos = sizeof(*out_hdr);
	for (i = 0; i < resp_num; i++) {
		u32 aligned = ALIGN(resp[i].len, 4);

		if (pos + sizeof(u32) + aligned > MTK_CCCI_RPC_MAX_BUF) {
			kfree(buf);
			return -ENOSPC;
		}
		memcpy(buf + pos, &resp[i].len, sizeof(u32));
		pos += sizeof(u32);
		if (resp[i].len && resp[i].buf)
			memcpy(buf + pos, resp[i].buf, resp[i].len);
		pos += aligned;
	}

	out_hdr = (struct mtk_ccci_rpc_hdr *)buf;
	out_hdr->ccci.data[0] = 0;
	out_hdr->ccci.data[1] = pos;
	out_hdr->ccci.channel = CCCI_CH_RPC_TX;
	out_hdr->ccci.seq_assert = 0;
	out_hdr->ccci.reserved = req_hdr->ccci.reserved;
	out_hdr->op_id = req_hdr->op_id | MTK_CCCI_RPC_RESP_MASK;
	out_hdr->para_num = resp_num;

	ret = mtk_ccci_tx_send(ccci, MTK_CCIF_RPC_QUEUE, buf, pos);
	if (ret)
		dev_err(ccci->dev, "RPC reply TX failed op=0x%08x len=%u ret=%d\n",
			req_hdr->op_id, pos, ret);
	kfree(buf);
	return ret;
}

static void mtk_ccci_rpc_user_rx(struct mtk_ccci_dev *ccci,
				 const u8 *data, u32 len);

void mtk_ccci_rpc_handle(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len)
{
	struct mtk_ccci_rpc_arg args[MTK_CCCI_RPC_MAX_ARG];
	struct mtk_ccci_rpc_arg resp[MTK_CCCI_RPC_MAX_ARG];
	struct mtk_ccci_rpc_hdr hdr;
	u32 resp_num = 0;
	u32 pos, i;
	s32 status = MTK_CCCI_RPC_OK;
	s32 val = 0;
	u32 u32_val = 0;

	static_assert(sizeof(struct mtk_ccci_rpc_hdr) == 24);
	static_assert(sizeof(struct mtk_ccci_rpc_gpio_adc_in) == 157);
	static_assert(sizeof(struct mtk_ccci_rpc_gpio_adc_out) == 32);
	static_assert(sizeof(struct mtk_ccci_rpc_gpio_adc_in_v2) == 425);
	static_assert(sizeof(struct mtk_ccci_rpc_gpio_adc_out_v2) == 88);
	static_assert(sizeof(struct mtk_ccci_rpc_dtsi_in) == 66);
	static_assert(sizeof(struct mtk_ccci_rpc_dtsi_out) == 68);

	if (len < sizeof(hdr) || len > MTK_CCCI_RPC_MAX_BUF) {
		dev_warn(ccci->dev, "RPC bad packet length %u\n", len);
		print_hex_dump_debug("mtk-ccci rpc: ", DUMP_PREFIX_OFFSET,
				     16, 1, pkt, min_t(u32, len, 64), true);
		return;
	}

	memcpy(&hdr, pkt, sizeof(hdr));
	if (hdr.ccci.reserved > MTK_CCCI_RPC_MAX_REQ_IDX ||
	    hdr.para_num > MTK_CCCI_RPC_MAX_ARG) {
		dev_warn(ccci->dev, "RPC invalid rsv=%u para_num=%u op=0x%08x\n",
			 hdr.ccci.reserved, hdr.para_num, hdr.op_id);
		print_hex_dump_debug("mtk-ccci rpc: ", DUMP_PREFIX_OFFSET,
				     16, 1, pkt, min_t(u32, len, 64), true);
		return;
	}

	pos = sizeof(hdr);
	for (i = 0; i < hdr.para_num; i++) {
		u32 arg_len, aligned;

		if (pos + sizeof(u32) > len)
			goto err_malformed;
		memcpy(&arg_len, pkt + pos, sizeof(u32));
		pos += sizeof(u32);
		aligned = ALIGN(arg_len, 4);
		if (arg_len > len || aligned < arg_len || pos + aligned > len)
			goto err_malformed;
		args[i].len = arg_len;
		args[i].buf = pkt + pos;
		pos += aligned;
	}

	atomic_inc(&ccci->rpc_count);

	switch (hdr.op_id) {
	case IPC_RPC_GET_EINT_ATTR_OP: {
		u32 type = 0;
		int err;

		if (hdr.para_num < 3 || args[0].len == 0 ||
		    args[2].len < sizeof(u32)) {
			status = MTK_CCCI_RPC_PARAM_ERR;
			val = status;
		} else {
			memcpy(&type, args[2].buf, sizeof(type));
			err = mtk_ccci_lookup_eint(ccci, args[0].buf, args[0].len,
						   type, &val);
			status = err;
			if (err)
				val = err;
			dev_dbg(ccci->dev,
				"RPC GET_EINT_ATTR: name=%.*s type=%u -> err=%d val=%d\n",
				(int)strnlen(args[0].buf, args[0].len),
				(const char *)args[0].buf, type, err, val);
		}
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(val);
		resp[1].buf = &val;
		resp_num = 2;
		break;
	}

	case IPC_RPC_GET_TDD_EINT_NUM_OP:
	case IPC_RPC_GET_GPIO_NUM_OP:
	case IPC_RPC_GET_ADC_NUM_OP: {
		if (hdr.para_num < 2 || args[0].len == 0) {
			val = MTK_CCCI_RPC_PARAM_ERR;
		} else if (hdr.op_id == IPC_RPC_GET_TDD_EINT_NUM_OP) {
			val = MTK_CCCI_RPC_FUNC_FAIL;
		} else if (hdr.op_id == IPC_RPC_GET_GPIO_NUM_OP) {
			int pin = mtk_ccci_lookup_gpio(args[0].buf, args[0].len);

			val = (pin >= 0) ? pin : MTK_CCCI_RPC_FUNC_FAIL;
		} else {
			val = ADVAN_X1_MD_ADC_CH;
		}
		dev_dbg(ccci->dev, "RPC op=0x%04x name=%.*s -> %d\n",
			hdr.op_id,
			hdr.para_num >= 1 ? (int)strnlen(args[0].buf, args[0].len) : 0,
			hdr.para_num >= 1 ? (const char *)args[0].buf : "", val);
		resp[0].len = sizeof(val);
		resp[0].buf = &val;
		resp[1].len = sizeof(val);
		resp[1].buf = &val;
		resp_num = 2;
		break;
	}

	case IPC_RPC_GET_EMI_CLK_TYPE_OP: {
		val = (hdr.para_num == 0) ? MTK_CCCI_RPC_FUNC_FAIL :
					    MTK_CCCI_RPC_PARAM_ERR;
		dev_dbg(ccci->dev, "RPC GET_EMI_CLK_TYPE -> %d\n", val);
		resp[0].len = sizeof(val);
		resp[0].buf = &val;
		resp[1].len = sizeof(val);
		resp[1].buf = &val;
		resp[2].len = sizeof(val);
		resp[2].buf = &val;
		resp_num = 3;
		break;
	}

	case IPC_RPC_GET_GPIO_VAL_OP:
	case IPC_RPC_GET_ADC_VAL_OP: {
		u32 num = 0;

		if (hdr.para_num != 1 || args[0].len < sizeof(u32)) {
			val = MTK_CCCI_RPC_PARAM_ERR;
		} else {
			memcpy(&num, args[0].buf, sizeof(num));
			val = (hdr.op_id == IPC_RPC_GET_ADC_VAL_OP) ?
			      ADVAN_X1_MD_ADC_RAW : 0;
		}
		dev_dbg(ccci->dev, "RPC op=0x%04x num=%u -> %d\n",
			hdr.op_id, num, val);
		resp[0].len = sizeof(val);
		resp[0].buf = &val;
		resp[1].len = sizeof(val);
		resp[1].buf = &val;
		resp_num = 2;
		break;
	}

	case IPC_RPC_GET_GPIO_ADC_OP: {
		if (hdr.para_num == 1 &&
		    args[0].len == sizeof(struct mtk_ccci_rpc_gpio_adc_in)) {
			struct mtk_ccci_rpc_gpio_adc_in in;
			struct mtk_ccci_rpc_gpio_adc_out out;

			memcpy(&in, args[0].buf, sizeof(in));
			mtk_ccci_rpc_fill_gpio_adc(ccci, &in, &out);
			status = MTK_CCCI_RPC_OK;
			resp[0].len = sizeof(status);
			resp[0].buf = &status;
			resp[1].len = sizeof(out);
			resp[1].buf = &out;
			resp_num = 2;
			mtk_ccci_rpc_send_reply(ccci, &hdr, resp, resp_num);
			return;
		}
		if (hdr.para_num == 1 &&
		    args[0].len == sizeof(struct mtk_ccci_rpc_gpio_adc_in_v2)) {
			struct mtk_ccci_rpc_gpio_adc_in_v2 *in_v2;
			struct mtk_ccci_rpc_gpio_adc_out_v2 *out_v2;

			in_v2 = kmalloc_obj(*in_v2);
			out_v2 = kmalloc_obj(*out_v2);
			if (in_v2 && out_v2) {
				memcpy(in_v2, args[0].buf, sizeof(*in_v2));
				mtk_ccci_rpc_fill_gpio_adc_v2(ccci, in_v2, out_v2);
				status = MTK_CCCI_RPC_OK;
				resp[0].len = sizeof(status);
				resp[0].buf = &status;
				resp[1].len = sizeof(*out_v2);
				resp[1].buf = out_v2;
				mtk_ccci_rpc_send_reply(ccci, &hdr, resp, 2);
			}
			kfree(out_v2);
			kfree(in_v2);
			return;
		}
		status = MTK_CCCI_RPC_PARAM_ERR;
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(status);
		resp[1].buf = &status;
		resp_num = 2;
		break;
	}

	case IPC_RPC_CCCI_LHIF_MAPPING: {
		if (hdr.para_num == 1 &&
		    args[0].len >= sizeof(struct mtk_ccci_rpc_lhif_map)) {
			struct mtk_ccci_rpc_lhif_map map;

			memcpy(&map, args[0].buf, sizeof(map));
			dev_dbg(ccci->dev,
				"RPC LHIF_MAPPING: net_if=%u lhif_q=%u\n",
				map.net_if, map.lhif_q);
			status = MTK_CCCI_RPC_OK;
		} else {
			status = MTK_CCCI_RPC_PARAM_ERR;
		}
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(status);
		resp[1].buf = &status;
		resp_num = 2;
		break;
	}

	case IPC_RPC_DTSI_QUERY_OP: {
		if (hdr.para_num == 1 &&
		    args[0].len >= sizeof(struct mtk_ccci_rpc_dtsi_in)) {
			struct mtk_ccci_rpc_dtsi_in in;
			struct mtk_ccci_rpc_dtsi_out out;
			u32 prop_val;

			memcpy(&in, args[0].buf, sizeof(in));
			memset(&out, 0x0f, sizeof(out));
			if (in.req == MTK_RPC_REQ_PROP_VALUE &&
			    !mtk_ccci_lookup_md_attr(in.str_name,
						     sizeof(in.str_name),
						     &prop_val))
				out.ret_value = prop_val;
			dev_dbg(ccci->dev,
				"RPC DTSI_QUERY: req=%u name=%.*s -> 0x%08x\n",
				in.req,
				(int)strnlen(in.str_name, sizeof(in.str_name)),
				in.str_name, out.ret_value);
			status = MTK_CCCI_RPC_OK;
			resp[0].len = sizeof(status);
			resp[0].buf = &status;
			resp[1].len = sizeof(out);
			resp[1].buf = &out;
			mtk_ccci_rpc_send_reply(ccci, &hdr, resp, 2);
			return;
		}
		status = MTK_CCCI_RPC_PARAM_ERR;
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(status);
		resp[1].buf = &status;
		resp_num = 2;
		break;
	}

	case IPC_RPC_TRNG: {
		if (hdr.para_num != 1) {
			status = MTK_CCCI_RPC_PARAM_ERR;
			u32_val = status;
		} else {
			status = MTK_CCCI_RPC_OK;
			u32_val = get_random_u32();
			dev_dbg(ccci->dev, "RPC TRNG -> 0x%08x\n", u32_val);
		}
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(u32_val);
		resp[1].buf = &u32_val;
		resp_num = 2;
		break;
	}

	case IPC_RPC_QUERY_CARD_TYPE: {
		dev_dbg(ccci->dev, "RPC QUERY_CARD_TYPE: para=%u\n",
			hdr.para_num);
		for (i = 0; i < hdr.para_num; i++)
			resp[i] = args[i];
		resp_num = hdr.para_num;
		break;
	}

	case IPC_RPC_IT_OP: {
		status = 1;
		u32_val = 0xa5a5U;
		dev_dbg(ccci->dev, "RPC IT_OP -> (1, 0xa5a5)\n");
		resp[0].len = sizeof(status);
		resp[0].buf = &status;
		resp[1].len = sizeof(u32_val);
		resp[1].buf = &u32_val;
		resp_num = 2;
		break;
	}

	case IPC_RPC_QUERY_AP_SYS_PROPERTY:
	case IPC_RPC_SAR_TABLE_IDX_QUERY_OP:
	case IPC_RPC_AMMS_DRDI_CONTROL:
	case IPC_RPC_SAVE_MD_CAPID:
		dev_dbg(ccci->dev,
			"RPC user-forward op=0x%04x para=%u len=%u rsv=%u\n",
			hdr.op_id, hdr.para_num, len, hdr.ccci.reserved);
		mtk_ccci_rpc_user_rx(ccci, pkt, len);
		return;

	default:
		dev_warn(ccci->dev,
			 "RPC unhandled op=0x%08x para=%u len=%u rsv=0x%08x\n",
			 hdr.op_id, hdr.para_num, len, hdr.ccci.reserved);
		print_hex_dump_debug("mtk-ccci rpc: ", DUMP_PREFIX_OFFSET,
				     16, 1, pkt, min_t(u32, len, 64), true);
		return;
	}

	mtk_ccci_rpc_send_reply(ccci, &hdr, resp, resp_num);
	return;

err_malformed:
	dev_warn(ccci->dev,
		 "RPC malformed packet op=0x%08x para=%u len=%u\n",
		 hdr.op_id, hdr.para_num, len);
	print_hex_dump_debug("mtk-ccci rpc: ", DUMP_PREFIX_OFFSET,
			     16, 1, pkt, min_t(u32, len, 64), true);
}

struct mtk_ccci_rpc_pkt {
	struct list_head node;
	u32 len;
	u8 data[] __counted_by(len);
};

static void mtk_ccci_rpc_purge_rx(struct mtk_ccci_dev *ccci)
{
	struct mtk_ccci_rpc_pkt *pkt, *tmp;
	unsigned long flags;
	LIST_HEAD(local);

	spin_lock_irqsave(&ccci->rpc_rx_lock, flags);
	list_splice_init(&ccci->rpc_rx_list, &local);
	WRITE_ONCE(ccci->rpc_rx_qlen, 0);
	spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);

	list_for_each_entry_safe(pkt, tmp, &local, node) {
		list_del(&pkt->node);
		kfree(pkt);
	}
}

static void mtk_ccci_rpc_user_rx(struct mtk_ccci_dev *ccci,
				 const u8 *data, u32 len)
{
	struct mtk_ccci_rpc_pkt *pkt;
	unsigned long flags;

	if (!data || len < sizeof(struct mtk_ccci_header) ||
	    len > MTK_CCCI_RPC_MAX_PKT)
		return;

	pkt = kmalloc(struct_size(pkt, data, len), GFP_KERNEL);
	if (!pkt)
		return;

	pkt->len = len;
	memcpy(pkt->data, data, len);

	spin_lock_irqsave(&ccci->rpc_rx_lock, flags);
	if (ccci->rpc_rx_qlen >= MTK_CCCI_RPC_RX_QUEUE_MAX) {
		spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);
		dev_warn_ratelimited(ccci->dev,
				     "ccci_rpc RX queue full (%u), dropping\n",
				     MTK_CCCI_RPC_RX_QUEUE_MAX);
		kfree(pkt);
		return;
	}
	list_add_tail(&pkt->node, &ccci->rpc_rx_list);
	WRITE_ONCE(ccci->rpc_rx_qlen, ccci->rpc_rx_qlen + 1);
	spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);

	wake_up_interruptible(&ccci->rpc_rx_wq);
}

static int mtk_ccci_rpc_open(struct inode *inode, struct file *filp)
{
	struct miscdevice *mdev = filp->private_data;
	struct mtk_ccci_dev *ccci = container_of(mdev, struct mtk_ccci_dev,
						 rpc_miscdev);

	if (atomic_cmpxchg(&ccci->rpc_open, 0, 1) != 0)
		return -EBUSY;

	filp->private_data = ccci;
	nonseekable_open(inode, filp);
	return 0;
}

static int mtk_ccci_rpc_release(struct inode *inode, struct file *filp)
{
	struct mtk_ccci_dev *ccci = filp->private_data;

	mtk_ccci_rpc_purge_rx(ccci);
	atomic_set(&ccci->rpc_open, 0);
	return 0;
}

static ssize_t mtk_ccci_rpc_read(struct file *filp, char __user *buf,
				 size_t count, loff_t *ppos)
{
	struct mtk_ccci_dev *ccci = filp->private_data;
	struct mtk_ccci_rpc_pkt *pkt;
	unsigned long flags;
	ssize_t ret;

	for (;;) {
		spin_lock_irqsave(&ccci->rpc_rx_lock, flags);
		pkt = list_first_entry_or_null(&ccci->rpc_rx_list,
					       struct mtk_ccci_rpc_pkt, node);
		if (pkt) {
			if (count < pkt->len) {
				spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);
				return -EMSGSIZE;
			}
			list_del(&pkt->node);
			WRITE_ONCE(ccci->rpc_rx_qlen, ccci->rpc_rx_qlen - 1);
			spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);
			break;
		}
		spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);

		if (READ_ONCE(ccci->rpc_closing))
			return -ENODEV;

		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(ccci->rpc_rx_wq,
					       READ_ONCE(ccci->rpc_rx_qlen) > 0 ||
					       READ_ONCE(ccci->rpc_closing));
		if (ret)
			return ret;
	}

	if (copy_to_user(buf, pkt->data, pkt->len))
		ret = -EFAULT;
	else
		ret = pkt->len;

	kfree(pkt);
	return ret;
}

static ssize_t mtk_ccci_rpc_write(struct file *filp, const char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct mtk_ccci_dev *ccci = filp->private_data;
	struct mtk_ccci_header *hdr;
	enum mtk_ccci_state st;
	u8 *kbuf;
	int ret, tries;

	if (count < sizeof(*hdr) || count > MTK_CCCI_RPC_MAX_PKT)
		return -EINVAL;

	st = READ_ONCE(ccci->state);
	if (st != MTK_CCCI_STATE_HS1_DONE && st != MTK_CCCI_STATE_READY &&
	    st != MTK_CCCI_STATE_EXCEPTION)
		return -ENODEV;

	kbuf = memdup_user(buf, count);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	hdr = (struct mtk_ccci_header *)kbuf;
	hdr->channel = CCCI_CH_RPC_TX;
	hdr->data[1] = (u32)count;

	for (tries = 0; tries < 200; tries++) {
		ret = mtk_ccci_tx_send(ccci, MTK_CCIF_RPC_QUEUE, kbuf, count);
		if (ret != -ENOSPC || (filp->f_flags & O_NONBLOCK))
			break;
		usleep_range(500, 1000);
	}

	kfree(kbuf);
	if (ret)
		return ret == -ENOSPC ? -EAGAIN : ret;

	return count;
}

static __poll_t mtk_ccci_rpc_poll(struct file *filp, poll_table *wait)
{
	struct mtk_ccci_dev *ccci = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;
	unsigned long flags;

	poll_wait(filp, &ccci->rpc_rx_wq, wait);

	spin_lock_irqsave(&ccci->rpc_rx_lock, flags);
	if (ccci->rpc_rx_qlen > 0)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&ccci->rpc_rx_lock, flags);

	return mask;
}

static int mtk_ccci_rpc_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct mtk_ccci_dev *ccci = filp->private_data;
	unsigned long len = vma->vm_end - vma->vm_start;
	u32 drdi_off = ccci->smem.md_drdi.ap_off;
	u32 drdi_sz = ccci->smem.md_drdi.size;
	unsigned long pfn;

	if (vma->vm_pgoff != 0 || !len || len > drdi_sz)
		return -EINVAL;

	if ((size_t)drdi_off + len > ccci->nc_smem_size)
		return -EINVAL;

	pfn = (ccci->nc_smem_phys + drdi_off) >> PAGE_SHIFT;
	vm_flags_set(vma, VM_IO | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	return remap_pfn_range(vma, vma->vm_start, pfn, len, vma->vm_page_prot);
}

static const struct file_operations mtk_ccci_rpc_fops = {
	.owner = THIS_MODULE,
	.open = mtk_ccci_rpc_open,
	.release = mtk_ccci_rpc_release,
	.read = mtk_ccci_rpc_read,
	.write = mtk_ccci_rpc_write,
	.poll = mtk_ccci_rpc_poll,
	.mmap = mtk_ccci_rpc_mmap,
};

int mtk_ccci_rpc_register(struct mtk_ccci_dev *ccci)
{
	spin_lock_init(&ccci->rpc_rx_lock);
	INIT_LIST_HEAD(&ccci->rpc_rx_list);
	init_waitqueue_head(&ccci->rpc_rx_wq);
	atomic_set(&ccci->rpc_open, 0);

	ccci->rpc_miscdev.minor = MISC_DYNAMIC_MINOR;
	ccci->rpc_miscdev.name = "ccci_rpc";
	ccci->rpc_miscdev.fops = &mtk_ccci_rpc_fops;
	ccci->rpc_miscdev.parent = ccci->dev;

	return misc_register(&ccci->rpc_miscdev);
}

void mtk_ccci_rpc_unregister(struct mtk_ccci_dev *ccci)
{
	WRITE_ONCE(ccci->rpc_closing, true);
	wake_up_interruptible_all(&ccci->rpc_rx_wq);
	misc_deregister(&ccci->rpc_miscdev);
	mtk_ccci_rpc_purge_rx(ccci);
}
