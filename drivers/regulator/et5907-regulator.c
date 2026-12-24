// SPDX-License-Identifier: GPL-2.0-only
/*
 * ETEK ET5907 7-channel camera PMIC LDO regulator driver
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define ET5907_REG_CHIP_ID		0x00
#define ET5907_REG_LDO_EN		0x03
#define ET5907_REG_LDO1_VOUT		0x04
#define ET5907_REG_LDO2_VOUT		0x05
#define ET5907_REG_LDO3_VOUT		0x06
#define ET5907_REG_LDO4_VOUT		0x07
#define ET5907_REG_LDO5_VOUT		0x08
#define ET5907_REG_LDO6_VOUT		0x09
#define ET5907_REG_LDO7_VOUT		0x0a
#define ET5907_REG_SEQ1			0x0b
#define ET5907_REG_SEQ2			0x0c
#define ET5907_REG_SEQ3			0x0d
#define ET5907_REG_SEQ4			0x0e
#define ET5907_REG_SEQ_C		0x0f
#define ET5907_REG_DISCHARGE		0x10
#define ET5907_REG_RESET		0x11
#define ET5907_REG_UVP_MASK		0x12
#define ET5907_REG_ILIM1		0x1c
#define ET5907_REG_ILIM2		0x1d
#define ET5907_REG_ILIM3		0x1e
#define ET5907_REG_MAX			0x2f

#define ET5907_SOFT_RESET_VAL		0xb0

enum et5907_regulators {
	ET5907_LDO1,
	ET5907_LDO2,
	ET5907_LDO3,
	ET5907_LDO4,
	ET5907_LDO5,
	ET5907_LDO6,
	ET5907_LDO7,
	ET5907_NUM_REGULATORS,
};

struct et5907_chip {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
};

static const struct linear_range et5907_ldo12_ranges[] = {
	REGULATOR_LINEAR_RANGE(600000, 0, 200, 6000),
};

static const struct linear_range et5907_ldo37_ranges[] = {
	REGULATOR_LINEAR_RANGE(1500000, 30, 255, 10000),
};

static const struct regulator_ops et5907_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear_range,
	.map_voltage		= regulator_map_voltage_linear_range,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
};

#define ET5907_LDO_DESC(_id, _name, _vreg, _ranges, _nvolt)	\
	[ET5907_LDO##_id] = {					\
		.name		= _name,			\
		.of_match	= of_match_ptr(_name),		\
		.regulators_node = of_match_ptr("regulators"),	\
		.id		= ET5907_LDO##_id,		\
		.ops		= &et5907_ldo_ops,		\
		.type		= REGULATOR_VOLTAGE,		\
		.n_voltages	= _nvolt,			\
		.linear_ranges	= _ranges,			\
		.n_linear_ranges = ARRAY_SIZE(_ranges),		\
		.vsel_reg	= _vreg,			\
		.vsel_mask	= 0xff,				\
		.enable_reg	= ET5907_REG_LDO_EN,		\
		.enable_mask	= BIT((_id) - 1),		\
		.enable_time	= 1000,				\
		.owner		= THIS_MODULE,			\
	}

static const struct regulator_desc et5907_regulators_desc[ET5907_NUM_REGULATORS] = {
	ET5907_LDO_DESC(1, "ldo1", ET5907_REG_LDO1_VOUT, et5907_ldo12_ranges, 201),
	ET5907_LDO_DESC(2, "ldo2", ET5907_REG_LDO2_VOUT, et5907_ldo12_ranges, 201),
	ET5907_LDO_DESC(3, "ldo3", ET5907_REG_LDO3_VOUT, et5907_ldo37_ranges, 256),
	ET5907_LDO_DESC(4, "ldo4", ET5907_REG_LDO4_VOUT, et5907_ldo37_ranges, 256),
	ET5907_LDO_DESC(5, "ldo5", ET5907_REG_LDO5_VOUT, et5907_ldo37_ranges, 256),
	ET5907_LDO_DESC(6, "ldo6", ET5907_REG_LDO6_VOUT, et5907_ldo37_ranges, 256),
	ET5907_LDO_DESC(7, "ldo7", ET5907_REG_LDO7_VOUT, et5907_ldo37_ranges, 256),
};

static const struct reg_sequence et5907_init_seq[] = {
	{ ET5907_REG_LDO_EN,	0x00 },
	{ ET5907_REG_SEQ1,	0x00 },
	{ ET5907_REG_SEQ2,	0x00 },
	{ ET5907_REG_SEQ3,	0x00 },
	{ ET5907_REG_SEQ4,	0x00 },
	{ ET5907_REG_SEQ_C,	0x00 },
	{ ET5907_REG_DISCHARGE,	0x7f },
	{ ET5907_REG_RESET,	0x07 },
	{ ET5907_REG_UVP_MASK,	0x01 },
	{ ET5907_REG_ILIM1,	0x00 },
	{ ET5907_REG_ILIM2,	0x00 },
	{ ET5907_REG_ILIM3,	0x00 },
};

static const struct regmap_config et5907_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= ET5907_REG_MAX,
	.cache_type	= REGCACHE_NONE,
};

static int et5907_hw_init(struct et5907_chip *chip)
{
	unsigned int chip_id = 0;
	int ret;

	if (chip->reset_gpio) {
		gpiod_set_value_cansleep(chip->reset_gpio, 1);
		msleep(10);
	}

	ret = regmap_read(chip->regmap, ET5907_REG_CHIP_ID, &chip_id);
	if (ret) {
		dev_err(chip->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	/* Soft reset followed by default power-off/discharge configuration */
	ret = regmap_write(chip->regmap, ET5907_REG_RESET, ET5907_SOFT_RESET_VAL);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	ret = regmap_multi_reg_write(chip->regmap, et5907_init_seq,
				     ARRAY_SIZE(et5907_init_seq));
	if (ret)
		return ret;

	dev_info(chip->dev, "ET5907 camera PMIC initialized (chip_id=0x%02x)\n",
		 chip_id);
	return 0;
}

static int et5907_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct et5907_chip *chip;
	int i, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	i2c_set_clientdata(client, chip);

	chip->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(chip->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->reset_gpio),
				     "failed to get reset gpio\n");

	chip->regmap = devm_regmap_init_i2c(client, &et5907_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "failed to init regmap\n");

	ret = et5907_hw_init(chip);
	if (ret)
		return ret;

	config.dev = dev;
	config.regmap = chip->regmap;
	config.driver_data = chip;

	for (i = 0; i < ET5907_NUM_REGULATORS; i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &et5907_regulators_desc[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     et5907_regulators_desc[i].name);
	}

	return 0;
}

static void et5907_remove(struct i2c_client *client)
{
	struct et5907_chip *chip = i2c_get_clientdata(client);

	regmap_write(chip->regmap, ET5907_REG_LDO_EN, 0x00);
}

static const struct of_device_id et5907_of_match[] = {
	{ .compatible = "etek,et5907" },
	{ }
};
MODULE_DEVICE_TABLE(of, et5907_of_match);

static const struct i2c_device_id et5907_id[] = {
	{ "et5907" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, et5907_id);

static struct i2c_driver et5907_driver = {
	.driver = {
		.name = "et5907-regulator",
		.of_match_table = et5907_of_match,
	},
	.probe = et5907_probe,
	.remove = et5907_remove,
	.id_table = et5907_id,
};
module_i2c_driver(et5907_driver);

MODULE_AUTHOR("cpday11-dev");
MODULE_DESCRIPTION("ETEK ET5907 7-channel LDO regulator driver");
MODULE_LICENSE("GPL");
