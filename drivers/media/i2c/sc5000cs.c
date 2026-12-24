// SPDX-License-Identifier: GPL-2.0-only
/*
 * SmartSens SC5000CS 12.5MP (4-in-1) / 50MP CMOS image sensor driver
 * Configured for 24 MHz XVCLK, 4-lane MIPI CSI-2, 10-bit RAW Bayer.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "sc5000cs_regs.h"

#define SC5000CS_REG_MODE_SELECT	0x0100
#define SC5000CS_MODE_STANDBY		0x00
#define SC5000CS_MODE_STREAMING		0x01

#define SC5000CS_REG_SW_RESET		0x0103
#define SC5000CS_REG_CHIP_ID_H		0x3107
#define SC5000CS_REG_CHIP_ID_L		0x3108
#define SC5000CS_CHIP_ID		0xc75b

#define SC5000CS_REG_VTS_H		0x320e
#define SC5000CS_REG_VTS_L		0x320f
#define SC5000CS_REG_VTS_EXT		0x326d
#define SC5000CS_REG_FLIP_MIRROR	0x3221

#define SC5000CS_REG_EXP_H		0x3e00
#define SC5000CS_REG_EXP_M		0x3e01
#define SC5000CS_REG_EXP_L		0x3e02
#define SC5000CS_REG_EXP_CTRL		0x3e20

#define SC5000CS_REG_AGAIN_H		0x3e08
#define SC5000CS_REG_AGAIN_L		0x3e09

#define SC5000CS_VTS_MAX		0xfff0
#define SC5000CS_EXPOSURE_MIN		3
#define SC5000CS_EXPOSURE_MARGIN	8
#define SC5000CS_GAIN_MIN		64	/* 1.0x */
#define SC5000CS_GAIN_MAX		960	/* 15.0x */
#define SC5000CS_GAIN_DEFAULT		64

#define SC5000CS_NATIVE_WIDTH		4096
#define SC5000CS_NATIVE_HEIGHT		3072

static const char * const sc5000cs_supply_names[] = {
	"dovdd",	/* 1.8V I/O */
	"dvdd",		/* 1.2V core */
	"avdd",		/* 2.8V analog */
};

static const s64 sc5000cs_link_freqs[] = {
	600000000,
};

struct sc5000cs_mode {
	u32 width;
	u32 height;
	u32 hts;	/* effective pixels per line (4 * reg_hts) */
	u32 vts_def;
	u64 pixel_rate;
	struct v4l2_rect crop;
	const struct sc5000cs_reg *regs;
	unsigned int num_regs;
};

static const struct sc5000cs_mode sc5000cs_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.hts = 4960,		/* 1240 * 4 */
		.vts_def = 3224,	/* 30.0 fps */
		.pixel_rate = 480000000,
		.crop = { 0, 0, 4096, 3072 },
		.regs = sc5000cs_mode_4096x3072_regs,
		.num_regs = ARRAY_SIZE(sc5000cs_mode_4096x3072_regs),
	},
	{
		.width = 1280,
		.height = 720,
		.hts = 2472,		/* 618 * 4 */
		.vts_def = 3232,	/* 60.0 fps (min VTS 1616 = 120 fps) */
		.pixel_rate = 479370240,
		.crop = { 768, 816, 2560, 1440 },
		.regs = sc5000cs_mode_1280x720_regs,
		.num_regs = ARRAY_SIZE(sc5000cs_mode_1280x720_regs),
	},
};

struct sc5000cs {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc5000cs_supply_names)];

	struct mutex lock;
	const struct sc5000cs_mode *cur_mode;
	bool streaming;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc5000cs *to_sc5000cs(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc5000cs, sd);
}

static int sc5000cs_write_reg(struct i2c_client *client, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(client, buf, sizeof(buf));

	if (ret != sizeof(buf)) {
		dev_err(&client->dev, "i2c write reg 0x%04x=0x%02x failed: %d\n",
			reg, val, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int sc5000cs_read_reg(struct i2c_client *client, u16 reg, u8 *val)
{
	u8 rbuf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .flags = 0, .len = 2, .buf = rbuf },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int sc5000cs_write_array(struct i2c_client *client,
				const struct sc5000cs_reg *regs,
				unsigned int count)
{
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = sc5000cs_write_reg(client, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
		if (regs[i].addr == SC5000CS_REG_SW_RESET)
			usleep_range(5000, 6000);
	}
	return 0;
}

static int sc5000cs_set_vts(struct sc5000cs *sc, u32 vts)
{
	int ret;

	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_VTS_EXT,
				 (vts >> 16) & 0xff);
	if (ret)
		return ret;
	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_VTS_H,
				 (vts >> 8) & 0xff);
	if (ret)
		return ret;
	return sc5000cs_write_reg(sc->client, SC5000CS_REG_VTS_L, vts & 0xff);
}

static int sc5000cs_set_exposure(struct sc5000cs *sc, u32 exp)
{
	int ret;

	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_EXP_CTRL, 0x00);
	if (ret)
		return ret;
	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_EXP_H,
				 (exp >> 12) & 0x0f);
	if (ret)
		return ret;
	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_EXP_M,
				 (exp >> 4) & 0xff);
	if (ret)
		return ret;
	return sc5000cs_write_reg(sc->client, SC5000CS_REG_EXP_L,
				 (exp << 4) & 0xf0);
}

static int sc5000cs_set_gain(struct sc5000cs *sc, u32 gain)
{
	int ret;

	gain = clamp_t(u32, gain, SC5000CS_GAIN_MIN, SC5000CS_GAIN_MAX);
	ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_AGAIN_H,
				 (gain >> 7) & 0xff);
	if (ret)
		return ret;
	return sc5000cs_write_reg(sc->client, SC5000CS_REG_AGAIN_L,
				 (gain << 1) & 0xff);
}

static int sc5000cs_set_flip(struct sc5000cs *sc)
{
	u8 val = 0;

	if (sc->hflip->val)
		val |= 0x06;
	if (sc->vflip->val)
		val |= 0x60;

	return sc5000cs_write_reg(sc->client, SC5000CS_REG_FLIP_MIRROR, val);
}

static int sc5000cs_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc5000cs *sc =
		container_of(ctrl->handler, struct sc5000cs, ctrl_handler);
	u32 vts;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = sc->cur_mode->height + ctrl->val -
			      SC5000CS_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(sc->exposure, SC5000CS_EXPOSURE_MIN,
					 exp_max, 1,
					 min_t(s64, sc->exposure->val, exp_max));
	}

	if (pm_runtime_get_if_in_use(&sc->client->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		vts = sc->cur_mode->height + ctrl->val;
		ret = sc5000cs_set_vts(sc, vts);
		break;
	case V4L2_CID_EXPOSURE:
		ret = sc5000cs_set_exposure(sc, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc5000cs_set_gain(sc, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = sc5000cs_set_flip(sc);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(&sc->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops sc5000cs_ctrl_ops = {
	.s_ctrl = sc5000cs_s_ctrl,
};

static int sc5000cs_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc5000cs *sc = to_sc5000cs(sd);
	int ret;

	gpiod_set_value_cansleep(sc->pwdn_gpio, 0);
	gpiod_set_value_cansleep(sc->reset_gpio, 0);

	ret = clk_prepare_enable(sc->xvclk);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc5000cs_supply_names),
				    sc->supplies);
	if (ret) {
		clk_disable_unprepare(sc->xvclk);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sc->pwdn_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(sc->reset_gpio, 1);
	usleep_range(5000, 6000);

	return 0;
}

static int sc5000cs_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc5000cs *sc = to_sc5000cs(sd);

	gpiod_set_value_cansleep(sc->reset_gpio, 0);
	gpiod_set_value_cansleep(sc->pwdn_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(sc5000cs_supply_names), sc->supplies);
	clk_disable_unprepare(sc->xvclk);

	return 0;
}

static int sc5000cs_identify(struct sc5000cs *sc)
{
	u8 id_h = 0, id_l = 0;
	u16 id;
	int ret;

	ret = sc5000cs_read_reg(sc->client, SC5000CS_REG_CHIP_ID_H, &id_h);
	if (ret)
		return ret;
	ret = sc5000cs_read_reg(sc->client, SC5000CS_REG_CHIP_ID_L, &id_l);
	if (ret)
		return ret;

	id = ((u16)id_h << 8) | id_l;
	if (id != SC5000CS_CHIP_ID) {
		dev_err(&sc->client->dev,
			"unexpected chip id 0x%04x (expected 0x%04x)\n",
			id, SC5000CS_CHIP_ID);
		return -ENXIO;
	}

	dev_info(&sc->client->dev, "identified SmartSens SC5000CS (0x%04x)\n", id);
	return 0;
}

static int sc5000cs_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sc5000cs *sc = to_sc5000cs(sd);
	int ret = 0;

	mutex_lock(&sc->lock);

	if (sc->streaming == !!enable) {
		mutex_unlock(&sc->lock);
		return 0;
	}

	if (enable) {
		ret = pm_runtime_resume_and_get(&sc->client->dev);
		if (ret < 0)
			goto err_unlock;

		ret = sc5000cs_write_array(sc->client, sc->cur_mode->regs,
					   sc->cur_mode->num_regs);
		if (ret)
			goto err_rpm;

		ret = __v4l2_ctrl_handler_setup(&sc->ctrl_handler);
		if (ret)
			goto err_rpm;

		ret = sc5000cs_write_reg(sc->client, SC5000CS_REG_MODE_SELECT,
					 SC5000CS_MODE_STREAMING);
		if (ret)
			goto err_rpm;

		usleep_range(5000, 6000);
		sc->streaming = true;
	} else {
		sc5000cs_write_reg(sc->client, SC5000CS_REG_MODE_SELECT,
				   SC5000CS_MODE_STANDBY);
		sc->streaming = false;
		pm_runtime_put_sync(&sc->client->dev);
	}

	mutex_unlock(&sc->lock);
	return 0;

err_rpm:
	pm_runtime_put_sync(&sc->client->dev);
err_unlock:
	mutex_unlock(&sc->lock);
	return ret;
}

static void sc5000cs_fill_fmt(const struct sc5000cs_mode *mode,
			      struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc5000cs_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt =
		v4l2_subdev_state_get_format(state, 0);

	sc5000cs_fill_fmt(&sc5000cs_modes[0], fmt);
	return 0;
}

static int sc5000cs_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int sc5000cs_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(sc5000cs_modes))
		return -EINVAL;
	if (fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	fse->min_width = sc5000cs_modes[fse->index].width;
	fse->max_width = sc5000cs_modes[fse->index].width;
	fse->min_height = sc5000cs_modes[fse->index].height;
	fse->max_height = sc5000cs_modes[fse->index].height;
	return 0;
}

static int sc5000cs_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *fmt)
{
	struct sc5000cs *sc = to_sc5000cs(sd);
	const struct sc5000cs_mode *mode;
	struct v4l2_mbus_framefmt *pad_fmt;

	mode = v4l2_find_nearest_size(sc5000cs_modes, ARRAY_SIZE(sc5000cs_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	sc5000cs_fill_fmt(mode, &fmt->format);
	pad_fmt = v4l2_subdev_state_get_format(state, fmt->pad);
	*pad_fmt = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s64 hblank, vblank_def, vblank_max;

		mutex_lock(&sc->lock);
		sc->cur_mode = mode;
		hblank = mode->hts - mode->width;
		vblank_def = mode->vts_def - mode->height;
		vblank_max = SC5000CS_VTS_MAX - mode->height;

		__v4l2_ctrl_s_ctrl_int64(sc->pixel_rate, mode->pixel_rate);
		__v4l2_ctrl_modify_range(sc->hblank, hblank, hblank, 1, hblank);
		__v4l2_ctrl_modify_range(sc->vblank, vblank_def, vblank_max,
					 1, vblank_def);
		__v4l2_ctrl_s_ctrl(sc->vblank, vblank_def);
		mutex_unlock(&sc->lock);
	}

	return 0;
}

static int sc5000cs_get_selection(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_selection *sel)
{
	struct sc5000cs *sc = to_sc5000cs(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		mutex_lock(&sc->lock);
		sel->r = sc->cur_mode->crop;
		mutex_unlock(&sc->lock);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = SC5000CS_NATIVE_WIDTH;
		sel->r.height = SC5000CS_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_video_ops sc5000cs_video_ops = {
	.s_stream = sc5000cs_s_stream,
};

static const struct v4l2_subdev_pad_ops sc5000cs_pad_ops = {
	.enum_mbus_code = sc5000cs_enum_mbus_code,
	.enum_frame_size = sc5000cs_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc5000cs_set_fmt,
	.get_selection = sc5000cs_get_selection,
};

static const struct v4l2_subdev_internal_ops sc5000cs_internal_ops = {
	.init_state = sc5000cs_init_state,
};

static const struct v4l2_subdev_ops sc5000cs_subdev_ops = {
	.video = &sc5000cs_video_ops,
	.pad = &sc5000cs_pad_ops,
};

static int sc5000cs_init_controls(struct sc5000cs *sc)
{
	const struct sc5000cs_mode *mode = sc->cur_mode;
	struct v4l2_ctrl_handler *hdl = &sc->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank_def, vblank_max, exp_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);
	hdl->lock = &sc->lock;

	sc->link_freq = v4l2_ctrl_new_int_menu(hdl, &sc5000cs_ctrl_ops,
					       V4L2_CID_LINK_FREQ,
					       ARRAY_SIZE(sc5000cs_link_freqs) - 1,
					       0, sc5000cs_link_freqs);
	if (sc->link_freq)
		sc->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc->pixel_rate = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
					   V4L2_CID_PIXEL_RATE,
					   1, 1000000000, 1, mode->pixel_rate);
	if (sc->pixel_rate)
		sc->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hblank = mode->hts - mode->width;
	sc->hblank = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
				       V4L2_CID_HBLANK, hblank, hblank, 1,
				       hblank);
	if (sc->hblank)
		sc->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	vblank_max = SC5000CS_VTS_MAX - mode->height;
	sc->vblank = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
				       V4L2_CID_VBLANK, vblank_def, vblank_max,
				       1, vblank_def);

	exp_max = mode->vts_def - SC5000CS_EXPOSURE_MARGIN;
	sc->exposure = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
					 V4L2_CID_EXPOSURE,
					 SC5000CS_EXPOSURE_MIN, exp_max, 1,
					 exp_max / 2);

	sc->gain = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
				     V4L2_CID_ANALOGUE_GAIN,
				     SC5000CS_GAIN_MIN, SC5000CS_GAIN_MAX,
				     1, SC5000CS_GAIN_DEFAULT);

	sc->hflip = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
				      V4L2_CID_HFLIP, 0, 1, 1, 0);
	sc->vflip = v4l2_ctrl_new_std(hdl, &sc5000cs_ctrl_ops,
				      V4L2_CID_VFLIP, 0, 1, 1, 0);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(&sc->client->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc5000cs_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static const struct dev_pm_ops sc5000cs_pm_ops = {
	RUNTIME_PM_OPS(sc5000cs_power_off, sc5000cs_power_on, NULL)
};

static int sc5000cs_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc5000cs *sc;
	unsigned int i;
	int ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->client = client;
	sc->cur_mode = &sc5000cs_modes[0];
	mutex_init(&sc->lock);

	sc->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sc->xvclk))
		return dev_err_probe(dev, PTR_ERR(sc->xvclk),
				     "failed to get xvclk\n");

	sc->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(sc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc->reset_gpio),
				     "failed to get reset gpio\n");

	sc->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn", GPIOD_OUT_LOW);
	if (IS_ERR(sc->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc->pwdn_gpio),
				     "failed to get pwdn gpio\n");

	for (i = 0; i < ARRAY_SIZE(sc5000cs_supply_names); i++)
		sc->supplies[i].supply = sc5000cs_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc5000cs_supply_names),
				      sc->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&sc->sd, client, &sc5000cs_subdev_ops);
	sc->sd.internal_ops = &sc5000cs_internal_ops;
	sc->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = sc5000cs_power_on(dev);
	if (ret)
		return ret;

	ret = sc5000cs_identify(sc);
	sc5000cs_power_off(dev);
	if (ret)
		return ret;

	ret = sc5000cs_init_controls(sc);
	if (ret)
		return ret;

	sc->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sc->sd.entity, 1, &sc->pad);
	if (ret)
		goto err_ctrl;

	ret = v4l2_subdev_init_finalize(&sc->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sc->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&sc->sd);
err_entity:
	media_entity_cleanup(&sc->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&sc->ctrl_handler);
	return ret;
}

static void sc5000cs_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc5000cs *sc = to_sc5000cs(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc->ctrl_handler);
	mutex_destroy(&sc->lock);
}

static const struct of_device_id sc5000cs_of_match[] = {
	{ .compatible = "smartsens,sc5000cs" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc5000cs_of_match);

static struct i2c_driver sc5000cs_driver = {
	.driver = {
		.name = "sc5000cs",
		.of_match_table = sc5000cs_of_match,
		.pm = pm_ptr(&sc5000cs_pm_ops),
	},
	.probe = sc5000cs_probe,
	.remove = sc5000cs_remove,
};
module_i2c_driver(sc5000cs_driver);

MODULE_AUTHOR("cpday11-dev");
MODULE_DESCRIPTION("SmartSens SC5000CS camera sensor driver");
MODULE_LICENSE("GPL");
