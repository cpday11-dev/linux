// SPDX-License-Identifier: GPL-2.0
/*
 * Ilitek IL79505A 720x1158 90Hz MIPI-DSI TDDI panel driver (Coolpad CPDAY11)
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct il79505a {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *avdd;
	struct regulator *avee;
	struct gpio_desc *reset_gpio;
	bool boot_power_cycled;
};

static DEFINE_MUTEX(il79505a_bias_lock);
static struct i2c_client *il79505a_bias_client;

static void il79505a_bias_write(u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret;

	mutex_lock(&il79505a_bias_lock);
	if (il79505a_bias_client) {
		ret = i2c_master_send(il79505a_bias_client, buf, sizeof(buf));
		if (ret < 0)
			dev_warn(&il79505a_bias_client->dev,
				 "LCD bias I2C write 0x%02x=0x%02x failed: %d\n",
				 reg, val, ret);
	}
	mutex_unlock(&il79505a_bias_lock);
}

static inline struct il79505a *to_il79505a(struct drm_panel *panel)
{
	return container_of(panel, struct il79505a, panel);
}

static int il79505a_init_sequence(struct il79505a *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x47);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x01, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x04, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x05, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0xb4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x17, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x18, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x47);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29, 0x88);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xee, 0x14);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xba, 0x04);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf1, 0x20);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf2, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x33, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x34, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x36, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3c, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3e, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x42, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x43, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x44, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x45, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x48, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x49, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4a, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4b, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4c, 0x1b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4d, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4e, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4f, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x52, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x54, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x56, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x57, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5c, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x1b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x69, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6a, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6b, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6e, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x70, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x71, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x73, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x74, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x75, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x78, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x79, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7a, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7b, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7c, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7d, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7e, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7f, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x86, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x89, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8c, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8d, 0x07);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe0, 0x16);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xda, 0xcc);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xdd, 0xd0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd8, 0xff);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd9, 0x0f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xdc, 0x11);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xde, 0x05);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x06, 0x82);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x07, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0xf8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3c, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3e, 0xf4);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x43, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0xd3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x48, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x86);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x49, 0x86);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x49, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x69, 0x06);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0xff);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x44, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x45, 0x9d);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x54, 0x7e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x7e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0xdd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0xdd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0xcf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3e, 0xd1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x44, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x87);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x02, 0x13);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x20);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd9, 0x1f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc0, 0x86);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc1, 0x14);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xca, 0xd0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xcb, 0x02);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc3, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0d, 0x8a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0e, 0x67);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe0, 0x00, 0x00, 0x4d, 0x81, 0xc2, 0x54, 0xf6, 0x1f, 0x50, 0x78, 0xa5, 0xb6, 0xe9, 0x16, 0x40, 0xaa, 0x6b, 0x9f, 0xbf, 0xe9, 0xff, 0x0c, 0x3a, 0x72, 0x9f, 0x03, 0xd7);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe1, 0x00, 0x00, 0x4d, 0x81, 0xc2, 0x54, 0xf6, 0x1f, 0x50, 0x78, 0xa5, 0xb6, 0xe9, 0x16, 0x40, 0xaa, 0x6b, 0x9f, 0xbf, 0xe9, 0xff, 0x0c, 0x3a, 0x72, 0x9f, 0x03, 0xd7);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe0, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe1, 0x0b);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe2, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x06);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd6, 0x55);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xdc, 0x68);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0xc4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa8, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa9, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaa, 0x66);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xab, 0x66);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbd, 0x22);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbe, 0xe0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x14, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0xa0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int il79505a_prepare(struct drm_panel *panel)
{
	struct il79505a *ctx = to_il79505a(panel);
	int ret;

	/*
	 * MediaTek LK leaves AVDD/AVEE powered on and the IL79505A TDDI
	 * running in active video mode. Pulsing RESX alone while AVDD/AVEE
	 * remain high leaves the glass blank even when all DSI init commands
	 * succeed. Perform one clean cold power-off before the first prepare
	 * so the panel sees a proper AVDD/AVEE power-up while RESX is low.
	 */
	if (!ctx->boot_power_cycled) {
		ctx->boot_power_cycled = true;
		dev_info(panel->dev, "cold-boot panel power cycle (RESX low + AVEE/AVDD off)\n");
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(5);
		if (regulator_enable(ctx->avee) == 0)
			regulator_disable(ctx->avee);
		msleep(5);
		if (regulator_enable(ctx->avdd) == 0)
			regulator_disable(ctx->avdd);
		msleep(150);
	}

	ret = regulator_enable(ctx->avdd);
	if (ret < 0) {
		dev_err(panel->dev, "failed to enable avdd: %d\n", ret);
		return ret;
	}

	ret = regulator_enable(ctx->avee);
	if (ret < 0) {
		dev_err(panel->dev, "failed to enable avee: %d\n", ret);
		regulator_disable(ctx->avdd);
		return ret;
	}

	msleep(15);

	il79505a_bias_write(0x00, 0x17);
	msleep(5);
	il79505a_bias_write(0x01, 0x17);
	msleep(5);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(15);

	ret = il79505a_init_sequence(ctx);
	if (ret < 0) {
		dev_err(panel->dev, "failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_disable(ctx->avee);
		regulator_disable(ctx->avdd);
		return ret;
	}

	return 0;
}

static int il79505a_unprepare(struct drm_panel *panel)
{
	struct il79505a *ctx = to_il79505a(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(5);

	regulator_disable(ctx->avee);
	msleep(5);
	regulator_disable(ctx->avdd);

	return dsi_ctx.accum_err;
}

static const struct drm_display_mode il79505a_modes[] = {
	{
		/* 120.00 Hz (VFP = 244, from vendor_boot_120hz) */
		.clock = 128340,
		.hdisplay = 720,
		.hsync_start = 720 + 10,
		.hsync_end = 720 + 10 + 10,
		.htotal = 720 + 10 + 10 + 10,
		.vdisplay = 1158,
		.vsync_start = 1158 + 244,
		.vsync_end = 1158 + 244 + 4,
		.vtotal = 1158 + 244 + 4 + 20,
		.width_mm = 85,
		.height_mm = 138,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{
		/* 90.02 Hz (VFP = 719, preferred default) */
		.clock = 128340,
		.hdisplay = 720,
		.hsync_start = 720 + 10,
		.hsync_end = 720 + 10 + 10,
		.htotal = 720 + 10 + 10 + 10,
		.vdisplay = 1158,
		.vsync_start = 1158 + 719,
		.vsync_end = 1158 + 719 + 4,
		.vtotal = 1158 + 719 + 4 + 20,
		.width_mm = 85,
		.height_mm = 138,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		/* 60.00 Hz (VFP = 1670) */
		.clock = 128340,
		.hdisplay = 720,
		.hsync_start = 720 + 10,
		.hsync_end = 720 + 10 + 10,
		.htotal = 720 + 10 + 10 + 10,
		.vdisplay = 1158,
		.vsync_start = 1158 + 1670,
		.vsync_end = 1158 + 1670 + 4,
		.vtotal = 1158 + 1670 + 4 + 20,
		.width_mm = 85,
		.height_mm = 138,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int il79505a_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(il79505a_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &il79505a_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = il79505a_modes[0].width_mm;
	connector->display_info.height_mm = il79505a_modes[0].height_mm;

	return ARRAY_SIZE(il79505a_modes);
}

static const struct drm_panel_funcs il79505a_panel_funcs = {
	.prepare = il79505a_prepare,
	.unprepare = il79505a_unprepare,
	.get_modes = il79505a_get_modes,
};

static int il79505a_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct il79505a *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct il79505a, panel,
				   &il79505a_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ctx->avdd))
		return dev_err_probe(dev, PTR_ERR(ctx->avdd),
				     "failed to get avdd supply\n");

	ctx->avee = devm_regulator_get(dev, "avee");
	if (IS_ERR(ctx->avee))
		return dev_err_probe(dev, PTR_ERR(ctx->avee),
				     "failed to get avee supply\n");

	/* Keep reset deasserted during probe to preserve bootloader splash until modeset */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO |
			  MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void il79505a_remove(struct mipi_dsi_device *dsi)
{
	struct il79505a *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id il79505a_of_match[] = {
	{ .compatible = "coolpad,cpday11-il79505a" },
	{ .compatible = "ilitek,il79505a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, il79505a_of_match);

static struct mipi_dsi_driver il79505a_driver = {
	.probe = il79505a_probe,
	.remove = il79505a_remove,
	.driver = {
		.name = "panel-ilitek-il79505a",
		.of_match_table = il79505a_of_match,
	},
};

static int il79505a_bias_probe(struct i2c_client *client)
{
	mutex_lock(&il79505a_bias_lock);
	il79505a_bias_client = client;
	mutex_unlock(&il79505a_bias_lock);
	dev_info(&client->dev, "registered LCD bias I2C controller\n");
	return 0;
}

static void il79505a_bias_remove(struct i2c_client *client)
{
	mutex_lock(&il79505a_bias_lock);
	if (il79505a_bias_client == client)
		il79505a_bias_client = NULL;
	mutex_unlock(&il79505a_bias_lock);
}

static const struct of_device_id il79505a_bias_of_match[] = {
	{ .compatible = "coolpad,cpday11-lcd-bias" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, il79505a_bias_of_match);

static struct i2c_driver il79505a_bias_driver = {
	.probe = il79505a_bias_probe,
	.remove = il79505a_bias_remove,
	.driver = {
		.name = "cpday11-lcd-bias",
		.of_match_table = il79505a_bias_of_match,
	},
};

static int __init il79505a_init(void)
{
	int ret;

	ret = i2c_add_driver(&il79505a_bias_driver);
	if (ret)
		return ret;

	ret = mipi_dsi_driver_register(&il79505a_driver);
	if (ret) {
		i2c_del_driver(&il79505a_bias_driver);
		return ret;
	}

	return 0;
}
module_init(il79505a_init);

static void __exit il79505a_exit(void)
{
	mipi_dsi_driver_unregister(&il79505a_driver);
	i2c_del_driver(&il79505a_bias_driver);
}
module_exit(il79505a_exit);

MODULE_DESCRIPTION("Ilitek IL79505A 720x1158 90Hz MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
