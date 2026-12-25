// SPDX-License-Identifier: GPL-2.0
/*
 * Unisemipower UPM7610 USB Type-C / PD port controller (TCPCI).
 *
 * The UPM7610 implements the standard TCPCI register set; this glue adds the
 * vendor reset, the init sequence of the vendor driver (Hodafone/Zinwa
 * 5.10 kernel, tcpc_upm7610.c 2.0.6) and VBUS sourcing through an external
 * regulator (the charger's OTG boost on the Zinwa Q25).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define UPM7610_DID			0x0100

#define UPM7610_REG_CC_CTRL		0x92
#define UPM7610_CC_CTRL_DISABLED_REQ	BIT(6)	/* shutdown (ship) mode */
#define UPM7610_REG_RESET_CTRL		0xa0
#define UPM7610_RESET_CTRL_SW_RESET	BIT(0)
#define UPM7610_RESET_CTRL_POST_RESET	0x60
#define UPM7610_REG_HIDDEN_MODE		0xb0
#define UPM7610_HIDDEN_MODE_KEY		0x6e
#define UPM7610_REG_TRIM_B6		0xb6
#define UPM7610_REG_TRIM_B8		0xb8
#define UPM7610_REG_DEBUG_B9		0xb9
#define UPM7610_REG_TRIM_C0		0xc0
#define UPM7610_REG_TRIM_C1		0xc1
#define UPM7610_REG_TRIM_C5		0xc5
#define UPM7610_REG_TRIM_C6		0xc6

#define UPM7610_FAULT_CTRL_DIS_VCONN_OV	BIT(7)	/* vendor bit, not in TCPCI 2.0 */

struct upm7610_chip {
	struct tcpci_data data;
	struct tcpci *tcpci;
	struct device *dev;
	struct regulator *vbus;
	struct mutex vbus_lock;
	int irq;
	bool src_en;
	bool shutting_down;
	u16 did;
};

static struct upm7610_chip *tdata_to_upm7610(struct tcpci_data *tdata)
{
	return container_of(tdata, struct upm7610_chip, data);
}

static int upm7610_read16(struct upm7610_chip *chip, unsigned int reg, u16 *val)
{
	return regmap_raw_read(chip->data.regmap, reg, val, sizeof(u16));
}

static int upm7610_write16(struct upm7610_chip *chip, unsigned int reg, u16 val)
{
	return regmap_raw_write(chip->data.regmap, reg, &val, sizeof(u16));
}

static const struct regmap_config upm7610_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,	/* 0x80..0xff are vendor defined */
};

/*
 * Trim fix-up from the vendor driver ("optimization at 1101"): parts whose
 * 0xB9[7:4] is not 1 get C5[2:0] = 3 and C6[1:0] = 2. The trim registers are
 * only accessible in hidden mode.
 */
static int upm7610_trim(struct upm7610_chip *chip)
{
	struct regmap *map = chip->data.regmap;
	unsigned int b9, c1;
	int ret, ret2;

	ret = regmap_write(map, UPM7610_REG_HIDDEN_MODE, UPM7610_HIDDEN_MODE_KEY);
	if (ret)
		return ret;

	ret = regmap_read(map, UPM7610_REG_DEBUG_B9, &b9);
	if (!ret && ((b9 >> 4) & 0xf) != 1) {
		ret = regmap_read(map, UPM7610_REG_TRIM_C1, &c1);
		if (!ret && !(c1 & BIT(5))) {
			ret = regmap_write(map, UPM7610_REG_TRIM_C1, c1 | BIT(5));
			if (!ret)
				ret = regmap_write(map, UPM7610_REG_TRIM_B6, 0xc2);
			if (!ret)
				ret = regmap_write(map, UPM7610_REG_TRIM_B8, 0x02);
			if (!ret)
				ret = regmap_write(map, UPM7610_REG_TRIM_C0, 0x03);
			if (!ret)
				ret = regmap_read(map, UPM7610_REG_TRIM_C1, &c1);
		}
		if (!ret)
			ret = regmap_update_bits(map, UPM7610_REG_TRIM_C5, 0x07, 0x03);
		if (!ret)
			ret = regmap_update_bits(map, UPM7610_REG_TRIM_C6, 0x03, 0x02);
	}

	ret2 = regmap_write(map, UPM7610_REG_HIDDEN_MODE, 0);
	return ret ? ret : ret2;
}

static int upm7610_init(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct upm7610_chip *chip = tdata_to_upm7610(tdata);
	struct regmap *map = chip->data.regmap;
	int ret;

	/* Leave shutdown mode */
	ret = regmap_update_bits(map, UPM7610_REG_CC_CTRL,
				 UPM7610_CC_CTRL_DISABLED_REQ, 0);
	if (ret)
		return ret;

	if (chip->did == UPM7610_DID) {
		ret = regmap_write(map, TCPC_FAULT_CTRL,
				   UPM7610_FAULT_CTRL_DIS_VCONN_OV);
		if (ret)
			return ret;
	}

	ret = upm7610_trim(chip);
	if (ret)
		dev_warn(chip->dev, "trim fix-up failed: %d\n", ret);

	usleep_range(1000, 2000);
	return 0;
}

static int upm7610_set_vbus(struct tcpci *tcpci, struct tcpci_data *tdata,
			    bool src, bool snk)
{
	struct upm7610_chip *chip = tdata_to_upm7610(tdata);
	int ret;

	if (src && snk)
		return -EINVAL;

	/*
	 * UPM7610 advertises Source/Sink VBUS = 0 in DEV_CAP_1 and relies on
	 * the external charger OTG boost regulator. Return 1 so tcpci_set_vbus
	 * bypasses unsupported internal VBUS TCPC commands while VBUS presence
	 * continues to be sensed via ENABLE_VBUS_DETECT.
	 */
	if (!chip->vbus)
		return src ? -EOPNOTSUPP : 1;

	mutex_lock(&chip->vbus_lock);
	if (chip->shutting_down) {
		mutex_unlock(&chip->vbus_lock);
		return src ? -ESHUTDOWN : 1;
	}

	if (chip->src_en == src) {
		mutex_unlock(&chip->vbus_lock);
		return 1;
	}

	ret = src ? regulator_enable(chip->vbus) : regulator_disable(chip->vbus);
	if (!ret)
		chip->src_en = src;
	mutex_unlock(&chip->vbus_lock);

	return ret < 0 ? ret : 1;
}

static irqreturn_t upm7610_irq(int irq, void *dev_id)
{
	struct upm7610_chip *chip = dev_id;
	unsigned int fault, cc_status;
	u16 alert;
	bool handled = false;

	if (!chip->tcpci)
		return IRQ_HANDLED;

	if (upm7610_read16(chip, TCPC_ALERT, &alert) == 0) {
		if (alert & TCPC_ALERT_FAULT) {
			if (!regmap_read(chip->data.regmap, TCPC_FAULT_STATUS,
					 &fault) && fault) {
				dev_warn(chip->dev, "TCPC fault status: 0x%02x\n",
					 fault);
				regmap_write(chip->data.regmap,
					     TCPC_FAULT_STATUS, fault);
			}
			upm7610_write16(chip, TCPC_ALERT, TCPC_ALERT_FAULT);
			handled = true;
		}

		if (alert & TCPC_ALERT_RX_BUF_OVF) {
			upm7610_write16(chip, TCPC_ALERT,
					TCPC_ALERT_RX_BUF_OVF);
			handled = true;
		}

		if (alert & TCPC_ALERT_CC_STATUS) {
			if (!regmap_read(chip->data.regmap, TCPC_CC_STATUS,
					 &cc_status) &&
			    (cc_status & TCPC_CC_STATUS_TOGGLING)) {
				upm7610_write16(chip, TCPC_ALERT,
						TCPC_ALERT_CC_STATUS);
				handled = true;
			}
		}
	}

	if (tcpci_irq(chip->tcpci) == IRQ_HANDLED)
		return IRQ_HANDLED;

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int upm7610_sw_reset(struct upm7610_chip *chip)
{
	int ret = regmap_write(chip->data.regmap, UPM7610_REG_RESET_CTRL,
			       UPM7610_RESET_CTRL_SW_RESET);

	if (ret)
		return ret;
	usleep_range(1000, 2000);
	return regmap_write(chip->data.regmap, UPM7610_REG_RESET_CTRL,
			    UPM7610_RESET_CTRL_POST_RESET);
}

static void upm7610_disable_vbus(struct upm7610_chip *chip, bool shutdown)
{
	mutex_lock(&chip->vbus_lock);
	if (shutdown)
		chip->shutting_down = true;
	if (chip->src_en && chip->vbus) {
		regulator_disable(chip->vbus);
		chip->src_en = false;
	}
	mutex_unlock(&chip->vbus_lock);
}

static void upm7610_unregister_port(void *data)
{
	struct upm7610_chip *chip = data;

	upm7610_write16(chip, TCPC_ALERT_MASK, 0);
	tcpci_unregister_port(chip->tcpci);
	upm7610_disable_vbus(chip, true);
}

static int upm7610_probe(struct i2c_client *client)
{
	const u16 alert_mask = TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_DISCARDED |
			       TCPC_ALERT_TX_FAILED | TCPC_ALERT_RX_HARD_RST |
			       TCPC_ALERT_RX_STATUS | TCPC_ALERT_POWER_STATUS |
			       TCPC_ALERT_CC_STATUS | TCPC_ALERT_RX_BUF_OVF |
			       TCPC_ALERT_FAULT;
	struct device *dev = &client->dev;
	struct upm7610_chip *chip;
	u16 vid, pid;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	mutex_init(&chip->vbus_lock);

	chip->data.regmap = devm_regmap_init_i2c(client, &upm7610_regmap_config);
	if (IS_ERR(chip->data.regmap))
		return PTR_ERR(chip->data.regmap);

	ret = upm7610_read16(chip, TCPC_VENDOR_ID, &vid);
	if (!ret)
		ret = upm7610_read16(chip, TCPC_PRODUCT_ID, &pid);
	if (!ret)
		ret = upm7610_read16(chip, TCPC_BCD_DEV, &chip->did);
	if (ret)
		return dev_err_probe(dev, ret, "no response\n");
	if (vid != 0x362f || pid != 0x7610)
		return dev_err_probe(dev, -ENODEV, "unexpected id %04x:%04x\n",
				     vid, pid);

	i2c_set_clientdata(client, chip);
	chip->irq = client->irq;

	/*
	 * Not "vbus": the regulator core also searches child nodes, and the
	 * I2C bus driver (i2c-mt65xx) asks for an optional "vbus" supply of its
	 * own, which would then wait forever for this charger-provided rail.
	 * Optional for sink-only boards without an exposed OTG boost regulator.
	 * Acquire before resetting the TCPC so -EPROBE_DEFER avoids resets.
	 */
	chip->vbus = devm_regulator_get_optional(dev, "otg-vbus");
	if (IS_ERR(chip->vbus)) {
		if (PTR_ERR(chip->vbus) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(chip->vbus),
					     "failed to get otg-vbus supply\n");
		chip->vbus = NULL;
	}

	ret = upm7610_sw_reset(chip);
	if (ret)
		return ret;

	/* No interrupts until the port is registered */
	ret = upm7610_write16(chip, TCPC_ALERT_MASK, 0);
	if (ret)
		return ret;

	chip->data.init = upm7610_init;
	chip->data.set_vbus = upm7610_set_vbus;
	chip->tcpci = tcpci_register_port(dev, &chip->data);
	if (IS_ERR_OR_NULL(chip->tcpci))
		return chip->tcpci ? PTR_ERR(chip->tcpci) : -ENODEV;

	ret = devm_add_action_or_reset(dev, upm7610_unregister_port, chip);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, upm7610_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_LOW,
					dev_name(dev), chip);
	if (ret)
		return ret;

	ret = upm7610_write16(chip, TCPC_ALERT_MASK, alert_mask);
	if (ret)
		return ret;

	enable_irq_wake(client->irq);
	dev_info(dev, "UPM7610 rev %04x\n", chip->did);
	return 0;
}

static void upm7610_shutdown(struct i2c_client *client)
{
	struct upm7610_chip *chip = i2c_get_clientdata(client);

	if (!chip)
		return;

	disable_irq(chip->irq);
	upm7610_write16(chip, TCPC_ALERT_MASK, 0);
	upm7610_disable_vbus(chip, true);
}

static const struct of_device_id upm7610_of_match[] = {
	{ .compatible = "unisemipower,upm7610" },
	{ }
};
MODULE_DEVICE_TABLE(of, upm7610_of_match);

static const struct i2c_device_id upm7610_id[] = {
	{ "upm7610" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, upm7610_id);

static struct i2c_driver upm7610_driver = {
	.driver = {
		.name = "upm7610",
		.of_match_table = upm7610_of_match,
	},
	.probe = upm7610_probe,
	.shutdown = upm7610_shutdown,
	.id_table = upm7610_id,
};
module_i2c_driver(upm7610_driver);

MODULE_DESCRIPTION("Unisemipower UPM7610 USB Type-C port controller driver");
MODULE_LICENSE("GPL");
