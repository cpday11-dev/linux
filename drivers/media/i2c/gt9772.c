// SPDX-License-Identifier: GPL-2.0-only
/*
 * Giantec GT9772 10-bit VCM autofocus lens driver
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define GT9772_REG_IC_INFO		0x00
#define GT9772_IC_INFO_VAL		0xeb
#define GT9772_REG_CONTROL		0x02
#define GT9772_REG_VCM_MSB		0x03
#define GT9772_REG_VCM_LSB		0x04
#define GT9772_REG_UNLOCK		0xed
#define GT9772_UNLOCK_VAL		0xab

#define GT9772_MAX_FOCUS_POS		1023
#define GT9772_DEFAULT_FOCUS_POS	256

struct gt9772_dev {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct regulator *vcc;
	struct regulator *vio;
	u16 current_pos;
};

static inline struct gt9772_dev *to_gt9772(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct gt9772_dev, ctrls);
}

static int gt9772_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret = i2c_master_send(client, buf, sizeof(buf));

	if (ret != sizeof(buf))
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int gt9772_set_pos(struct gt9772_dev *gt, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&gt->sd);
	int ret;

	ret = gt9772_write_reg(client, GT9772_REG_VCM_MSB, (pos >> 8) & 0x03);
	if (ret)
		return ret;

	ret = gt9772_write_reg(client, GT9772_REG_VCM_LSB, pos & 0xff);
	if (ret)
		return ret;

	gt->current_pos = pos;
	return 0;
}

static int gt9772_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gt9772_dev *gt = to_gt9772(ctrl);
	struct i2c_client *client = v4l2_get_subdevdata(&gt->sd);

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	if (pm_runtime_get_if_in_use(&client->dev) == 0) {
		gt->current_pos = ctrl->val;
		return 0;
	}

	gt9772_set_pos(gt, ctrl->val);
	pm_runtime_put(&client->dev);
	return 0;
}

static const struct v4l2_ctrl_ops gt9772_ctrl_ops = {
	.s_ctrl = gt9772_s_ctrl,
};

static int gt9772_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int gt9772_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops gt9772_int_ops = {
	.open = gt9772_open,
	.close = gt9772_close,
};

static const struct v4l2_subdev_ops gt9772_ops = { };

static int gt9772_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gt9772_dev *gt = container_of(sd, struct gt9772_dev, sd);
	struct i2c_client *client = to_i2c_client(dev);
	int ret;

	if (gt->vio) {
		ret = regulator_enable(gt->vio);
		if (ret)
			return ret;
	}

	ret = regulator_enable(gt->vcc);
	if (ret) {
		if (gt->vio)
			regulator_disable(gt->vio);
		return ret;
	}

	usleep_range(5000, 6000);

	/* Unlock GT9772 DAC mode and restore focus position */
	ret = gt9772_write_reg(client, GT9772_REG_UNLOCK, GT9772_UNLOCK_VAL);
	if (ret) {
		regulator_disable(gt->vcc);
		if (gt->vio)
			regulator_disable(gt->vio);
		return ret;
	}
	usleep_range(1000, 2000);

	return gt9772_set_pos(gt, gt->current_pos);
}

static int gt9772_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gt9772_dev *gt = container_of(sd, struct gt9772_dev, sd);
	struct i2c_client *client = to_i2c_client(dev);

	/* Park lens gently before removing VAF rail */
	gt9772_write_reg(client, GT9772_REG_CONTROL, 0x01);
	regulator_disable(gt->vcc);
	if (gt->vio)
		regulator_disable(gt->vio);
	return 0;
}

static const struct dev_pm_ops gt9772_pm_ops = {
	RUNTIME_PM_OPS(gt9772_power_off, gt9772_power_on, NULL)
};

static int gt9772_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gt9772_dev *gt;
	int ic_info, ret;

	gt = devm_kzalloc(dev, sizeof(*gt), GFP_KERNEL);
	if (!gt)
		return -ENOMEM;

	gt->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(gt->vcc))
		return dev_err_probe(dev, PTR_ERR(gt->vcc),
				     "failed to get vcc regulator\n");

	gt->vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(gt->vio)) {
		if (PTR_ERR(gt->vio) == -ENODEV)
			gt->vio = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(gt->vio),
					     "failed to get vio regulator\n");
	}

	gt->current_pos = GT9772_DEFAULT_FOCUS_POS;
	v4l2_i2c_subdev_init(&gt->sd, client, &gt9772_ops);
	gt->sd.internal_ops = &gt9772_int_ops;
	gt->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gt->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&gt->ctrls, 1);
	v4l2_ctrl_new_std(&gt->ctrls, &gt9772_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE, 0, GT9772_MAX_FOCUS_POS,
			  1, GT9772_DEFAULT_FOCUS_POS);
	if (gt->ctrls.error) {
		ret = gt->ctrls.error;
		goto err_ctrl;
	}
	gt->sd.ctrl_handler = &gt->ctrls;

	ret = media_entity_pads_init(&gt->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrl;

	/* Verify chip ID once at probe, then keep VAF powered off while idle */
	ret = gt9772_power_on(dev);
	if (ret) {
		dev_err(dev, "failed to power on gt9772: %d\n", ret);
		goto err_entity;
	}

	ic_info = i2c_smbus_read_byte_data(client, GT9772_REG_IC_INFO);
	gt9772_power_off(dev);
	if (ic_info < 0) {
		dev_err(dev, "failed to read IC_INFO: %d\n", ic_info);
		ret = ic_info;
		goto err_entity;
	}
	if (ic_info != GT9772_IC_INFO_VAL)
		dev_warn(dev, "unexpected IC_INFO 0x%02x (expected 0x%02x)\n",
			 ic_info, GT9772_IC_INFO_VAL);

	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&gt->sd);
	if (ret)
		goto err_pm;

	dev_info(dev, "GT9772 autofocus VCM registered (ic_info=0x%02x)\n", ic_info);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_entity:
	media_entity_cleanup(&gt->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&gt->ctrls);
	return ret;
}

static void gt9772_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gt9772_dev *gt = container_of(sd, struct gt9772_dev, sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gt->ctrls);
}

static const struct of_device_id gt9772_of_match[] = {
	{ .compatible = "giantec,gt9772" },
	{ }
};
MODULE_DEVICE_TABLE(of, gt9772_of_match);

static struct i2c_driver gt9772_driver = {
	.driver = {
		.name = "gt9772",
		.of_match_table = gt9772_of_match,
		.pm = pm_ptr(&gt9772_pm_ops),
	},
	.probe = gt9772_probe,
	.remove = gt9772_remove,
};
module_i2c_driver(gt9772_driver);

MODULE_AUTHOR("cpday11-dev");
MODULE_DESCRIPTION("Giantec GT9772 VCM autofocus lens driver");
MODULE_LICENSE("GPL");
