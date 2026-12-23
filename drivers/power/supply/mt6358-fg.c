// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6358/MT6366 PMIC FGADC coulomb-counter battery fuel gauge.
 *
 * Uses the PMIC's hardware FGADC block (instantaneous current, hardware
 * average current, and 32-bit coulomb counter CAR) together with AUXADC
 * battery voltage and an optional battery NTC thermal zone to report
 * accurate status, capacity, voltage, current, power, energy, and temperature.
 *
 * Hardware register layout and LSB constants follow MediaTek's MT6358/MT6366
 * FGADC specification (adapted from zinwa-q25-linux q25_mt6358_gauge).
 */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define RG_FGADC_CON1		0x0d0a
#define  FG_LATCHDATA_ST	BIT(15)
#define  FG_SW_CLEAR		BIT(3)
#define  FG_SW_READ_PRE		BIT(0)
#define RG_FGADC_CAR_CON0	0x0d14	/* CAR[15:0] */
#define RG_FGADC_CAR_CON1	0x0d16	/* CAR[31:16] */
#define RG_FGADC_IAVG_CON0	0x0d30	/* IAVG[15:0] */
#define RG_FGADC_IAVG_CON1	0x0d32	/* [15] VLD, [11:0] IAVG[27:16] */
#define  FG_IAVG_VLD		BIT(15)
#define RG_FGADC_CUR_CON0	0x0d8a	/* FG_CURRENT_OUT, s16 */

/* LSBs for 10 mOhm reference sense resistor (DEFAULT_R_FG = 100) */
#define FG_CUR_LSB_NA		381470LL
#define FG_IAVG_LSB_NA		190735LL
#define FG_CAR_LSB_NAS		190735LL
#define FG_REF_RSENSE_UOHM	10000LL

#define POLL_ONLINE_MS		(15 * 1000)
#define POLL_OFFLINE_MS		(30 * 1000)
#define RELAX_MIN_S		(30 * 60)
#define RELAX_MAX_AVG_UA	30000
#define RELAX_MAX_NOW_UA	200000
#define RELAX_MIN_DIFF_PCT	5

struct mt6358_fg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct iio_channel *vbat_chan;
	struct delayed_work work;
	struct mutex lock;	/* cached state */
	struct mutex hw_lock;	/* FG latch handshake */

	u32 rsense_uohm;	/* sense resistor in uOhm */
	u32 car_tune;		/* CAR calibration factor per mille */
	int rint_uohm;		/* battery + path resistance for OCV estimate */
	int qmax_uah;		/* charge-full-design in uAh */
	int emax_uwh;		/* energy-full-design in uWh */
	const char *tz_name;
	const char *model_name;
	const char *manufacturer;

	bool anchored;
	s64 anchor_car_uah;
	s64 anchor_charge_uah;

	s64 last_car_uah;
	u64 last_ns;
	bool last_valid;
	int empty_hits;

	/* cached results, under lock */
	int status;
	int soc;
	s64 charge_uah;
	s64 car_uah;
	int cur_ua;
	int avg_ua;
	bool avg_valid;
	int vbat_uv;
	int ocv_uv;
};

struct mt6358_fg_snap {
	s16 cur;
	s32 car;
	s32 iavg;
	bool iavg_valid;
};

static s64 mt6358_fg_scale(struct mt6358_fg *fg, s64 v)
{
	v = div_s64(v * fg->car_tune, 1000);
	return div_s64(v * FG_REF_RSENSE_UOHM, fg->rsense_uohm);
}

static int mt6358_fg_read_snap(struct mt6358_fg *fg, struct mt6358_fg_snap *s)
{
	struct regmap *map = fg->regmap;
	unsigned int v, lo, hi;
	int ret, ret2;

	guard(mutex)(&fg->hw_lock);

	ret = regmap_update_bits(map, RG_FGADC_CON1,
				 FG_SW_CLEAR | FG_SW_READ_PRE, FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(map, RG_FGADC_CON1, v,
				       v & FG_LATCHDATA_ST, 100, 20000);
	if (ret) {
		dev_warn_ratelimited(fg->dev, "FG latch timeout (con1=%#x)\n", v);
		goto release;
	}

	ret = regmap_read(map, RG_FGADC_CUR_CON0, &v);
	if (ret)
		goto release;
	s->cur = (s16)v;

	ret = regmap_read(map, RG_FGADC_CAR_CON0, &lo);
	if (!ret)
		ret = regmap_read(map, RG_FGADC_CAR_CON1, &hi);
	if (ret)
		goto release;
	s->car = (s32)((hi << 16) | (lo & 0xffff));

	ret = regmap_read(map, RG_FGADC_IAVG_CON0, &lo);
	if (!ret)
		ret = regmap_read(map, RG_FGADC_IAVG_CON1, &hi);
	if (ret)
		goto release;
	s->iavg_valid = !!(hi & FG_IAVG_VLD);
	s->iavg = sign_extend32(((hi & 0xfff) << 16) | (lo & 0xffff), 27);

release:
	ret2 = regmap_update_bits(map, RG_FGADC_CON1,
				  FG_SW_CLEAR | FG_SW_READ_PRE, FG_SW_CLEAR);
	if (!ret2)
		ret2 = regmap_read_poll_timeout(map, RG_FGADC_CON1, v,
						!(v & FG_LATCHDATA_ST), 100, 20000);
	regmap_update_bits(map, RG_FGADC_CON1, FG_SW_CLEAR, 0);
	return ret ? ret : ret2;
}

static int mt6358_fg_get_vbat_uv(struct mt6358_fg *fg, int *uv)
{
	int mv, ret;

	ret = iio_read_channel_processed(fg->vbat_chan, &mv);
	if (ret < 0)
		return ret;
	if (mv <= 0)
		return -EIO;
	*uv = mv * 1000;
	return 0;
}

static int mt6358_fg_get_temp_dc(struct mt6358_fg *fg, int *temp_dc)
{
#if IS_ENABLED(CONFIG_THERMAL)
	struct thermal_zone_device *tz;
	int ret, mc;

	if (!fg->tz_name)
		return -ENODATA;

	tz = thermal_zone_get_zone_by_name(fg->tz_name);
	if (IS_ERR(tz))
		return PTR_ERR(tz);
	ret = thermal_zone_get_temp(tz, &mc);
	if (ret)
		return ret;
	*temp_dc = mc / 100;
	return 0;
#else
	return -ENODATA;
#endif
}

static int mt6358_fg_ocv_soc(struct mt6358_fg *fg, int ocv_uv)
{
	int soc;

	soc = power_supply_batinfo_ocv2cap(fg->psy->battery_info, ocv_uv, 25);
	return clamp(soc, 0, 100);
}

static void mt6358_fg_anchor(struct mt6358_fg *fg, s64 car_uah, s64 charge_uah,
			     const char *why)
{
	charge_uah = clamp_t(s64, charge_uah, 0, fg->qmax_uah);
	if (!fg->anchored || abs(charge_uah - fg->charge_uah) > fg->qmax_uah / 100)
		dev_info(fg->dev, "anchor %s: %lld -> %lld uAh (V=%d OCV~%d I=%d uA)\n",
			 why, fg->anchored ? fg->charge_uah : -1LL, charge_uah,
			 fg->vbat_uv, fg->ocv_uv, fg->cur_ua);
	fg->anchor_car_uah = car_uah;
	fg->anchor_charge_uah = charge_uah;
	fg->charge_uah = charge_uah;
	fg->anchored = true;
}

static int mt6358_fg_charger_status(struct mt6358_fg *fg, bool *online)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_am_i_supplied(fg->psy);
	*online = ret > 0;
	if (!*online)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	ret = power_supply_get_property_from_supplier(fg->psy,
				POWER_SUPPLY_PROP_STATUS, &val);
	if (ret)
		return POWER_SUPPLY_STATUS_UNKNOWN;
	switch (val.intval) {
	case POWER_SUPPLY_STATUS_FULL:
	case POWER_SUPPLY_STATUS_CHARGING:
	case POWER_SUPPLY_STATUS_NOT_CHARGING:
		return val.intval;
	default:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	}
}

static void mt6358_fg_update(struct mt6358_fg *fg)
{
	struct mt6358_fg_snap s;
	bool online, changed;
	int status, soc, soc_ocv, soc_cc, vbat_uv, old_soc, old_status;
	s64 car_uah, charge;
	u64 now = ktime_get_boottime_ns();
	int ret;

	ret = mt6358_fg_read_snap(fg, &s);
	if (ret) {
		dev_warn_ratelimited(fg->dev, "FG read failed: %d\n", ret);
		return;
	}
	if (mt6358_fg_get_vbat_uv(fg, &vbat_uv))
		vbat_uv = 0;
	status = mt6358_fg_charger_status(fg, &online);

	mutex_lock(&fg->lock);
	old_soc = fg->soc;
	old_status = fg->status;

	/* CAR: LSB 190.735 uAs @10 mOhm; nAs / 3600 = nAh */
	car_uah = div_s64(mt6358_fg_scale(fg, div_s64((s64)s.car * FG_CAR_LSB_NAS,
						      3600)), 1000);
	fg->car_uah = car_uah;
	fg->cur_ua = (int)div_s64(mt6358_fg_scale(fg, (s64)s.cur * FG_CUR_LSB_NA), 1000);
	fg->avg_valid = s.iavg_valid;
	fg->avg_ua = (int)div_s64(mt6358_fg_scale(fg, (s64)s.iavg * FG_IAVG_LSB_NA), 1000);
	if (vbat_uv)
		fg->vbat_uv = vbat_uv;
	fg->ocv_uv = fg->vbat_uv -
		(int)div_s64((s64)fg->cur_ua * fg->rint_uohm, 1000000);
	soc_ocv = mt6358_fg_ocv_soc(fg, fg->ocv_uv);

	if (!fg->anchored) {
		if (!vbat_uv)
			goto out_unlock;
		mt6358_fg_anchor(fg, car_uah, div_s64((s64)fg->qmax_uah * soc_ocv, 100),
				 "initial OCV");
	}

	charge = fg->anchor_charge_uah + (car_uah - fg->anchor_car_uah);
	soc_cc = (int)div_s64(charge * 100, fg->qmax_uah);

	if (online && status == POWER_SUPPLY_STATUS_FULL) {
		mt6358_fg_anchor(fg, car_uah, fg->qmax_uah, "charger full");
	} else if (fg->last_valid && !online && vbat_uv &&
		   now - fg->last_ns >= (u64)RELAX_MIN_S * NSEC_PER_SEC &&
		   abs(fg->cur_ua) < RELAX_MAX_NOW_UA &&
		   abs(div_s64((car_uah - fg->last_car_uah) * 3600,
			       div_u64(now - fg->last_ns, NSEC_PER_SEC))) <
			RELAX_MAX_AVG_UA &&
		   abs(soc_ocv - soc_cc) >= RELAX_MIN_DIFF_PCT) {
		mt6358_fg_anchor(fg, car_uah, div_s64((s64)fg->qmax_uah * soc_ocv, 100),
				 "relaxed OCV");
	} else if (charge > fg->qmax_uah) {
		mt6358_fg_anchor(fg, car_uah, fg->qmax_uah, "counted above full");
	} else if (charge <= 0 && soc_ocv >= 3 && vbat_uv) {
		mt6358_fg_anchor(fg, car_uah, div_s64((s64)fg->qmax_uah * soc_ocv, 100),
				 "counted empty, OCV not");
	} else {
		fg->charge_uah = max_t(s64, charge, 0);
	}

	if (!online && vbat_uv && soc_ocv == 0 && fg->charge_uah > 0) {
		if (++fg->empty_hits >= 2)
			mt6358_fg_anchor(fg, car_uah, 0, "OCV empty");
	} else {
		fg->empty_hits = 0;
	}

	soc = (int)div_s64(fg->charge_uah * 100 + fg->qmax_uah / 2, fg->qmax_uah);
	soc = clamp(soc, 0, 100);
	if (online && status != POWER_SUPPLY_STATUS_FULL && soc > 99)
		soc = 99;
	if (online && status == POWER_SUPPLY_STATUS_FULL)
		soc = 100;

	fg->soc = soc;
	fg->status = status;
	fg->last_car_uah = car_uah;
	fg->last_ns = now;
	fg->last_valid = true;

out_unlock:
	changed = fg->soc != old_soc || fg->status != old_status;
	mutex_unlock(&fg->lock);

	if (changed)
		power_supply_changed(fg->psy);
}

static void mt6358_fg_work(struct work_struct *work)
{
	struct mt6358_fg *fg = container_of(work, struct mt6358_fg, work.work);
	bool online;

	mt6358_fg_update(fg);
	online = power_supply_am_i_supplied(fg->psy) > 0;
	queue_delayed_work(system_freezable_power_efficient_wq, &fg->work,
			   msecs_to_jiffies(online ? POLL_ONLINE_MS : POLL_OFFLINE_MS));
}

static void mt6358_fg_external_power_changed(struct power_supply *psy)
{
	struct mt6358_fg *fg = power_supply_get_drvdata(psy);

	mod_delayed_work(system_freezable_power_efficient_wq, &fg->work,
			 msecs_to_jiffies(250));
}

static enum power_supply_property mt6358_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int mt6358_fg_get_health(struct mt6358_fg *fg, int *health)
{
	union power_supply_propval val;
	int temp_dc;

	if (!power_supply_get_property_from_supplier(fg->psy,
						     POWER_SUPPLY_PROP_HEALTH, &val) &&
	    val.intval != POWER_SUPPLY_HEALTH_UNKNOWN &&
	    val.intval != POWER_SUPPLY_HEALTH_GOOD) {
		*health = val.intval;
		return 0;
	}

	if (!mt6358_fg_get_temp_dc(fg, &temp_dc)) {
		if (temp_dc >= 600) {
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
			return 0;
		}
		if (temp_dc <= 0) {
			*health = POWER_SUPPLY_HEALTH_COLD;
			return 0;
		}
	}

	*health = POWER_SUPPLY_HEALTH_GOOD;
	return 0;
}

static int mt6358_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct mt6358_fg *fg = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		return mt6358_fg_get_health(fg, &val->intval);
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = fg->model_name;
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = fg->manufacturer;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		return mt6358_fg_get_temp_dc(fg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = fg->qmax_uah;
		return 0;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		val->intval = fg->emax_uwh;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6358_fg_get_vbat_uv(fg, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
	case POWER_SUPPLY_PROP_POWER_NOW: {
		struct mt6358_fg_snap s;
		int cur_ua, vbat_uv;

		if (mt6358_fg_read_snap(fg, &s) == 0) {
			cur_ua = (int)div_s64(mt6358_fg_scale(fg,
					(s64)s.cur * FG_CUR_LSB_NA), 1000);
			if (psp == POWER_SUPPLY_PROP_CURRENT_NOW) {
				val->intval = cur_ua;
				return 0;
			}
			if (mt6358_fg_get_vbat_uv(fg, &vbat_uv) == 0) {
				val->intval = (int)div_s64(abs((s64)cur_ua) *
							   (s64)vbat_uv, 1000000);
				return 0;
			}
		}
		break;
	}
	default:
		break;
	}

	mutex_lock(&fg->lock);
	if (!fg->anchored) {
		ret = -ENODATA;
		goto out;
	}
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = fg->status;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = fg->soc;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = fg->ocv_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = fg->cur_ua;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		if (!fg->avg_valid)
			ret = -ENODATA;
		else
			val->intval = fg->avg_ua;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		val->intval = (int)div_s64(abs((s64)fg->cur_ua) *
					   (s64)fg->vbat_uv, 1000000);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = (int)fg->charge_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = (int)fg->car_uah;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		val->intval = (int)div_s64(fg->charge_uah * (s64)fg->emax_uwh,
					   fg->qmax_uah);
		break;
	default:
		ret = -EINVAL;
	}
out:
	mutex_unlock(&fg->lock);
	return ret;
}

static const struct power_supply_desc mt6358_fg_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6358_fg_props,
	.num_properties = ARRAY_SIZE(mt6358_fg_props),
	.get_property = mt6358_fg_get_property,
	.external_power_changed = mt6358_fg_external_power_changed,
};

static void mt6358_fg_put_device(void *data)
{
	put_device(data);
}

static void mt6358_fg_cancel_work(void *data)
{
	struct mt6358_fg *fg = data;

	cancel_delayed_work_sync(&fg->work);
}

static int mt6358_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct power_supply_battery_info *info;
	struct platform_device *pmic_pdev;
	struct device_node *pmic_np;
	struct mt6397_chip *chip;
	struct mt6358_fg *fg;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;
	fg->dev = dev;
	mutex_init(&fg->lock);
	mutex_init(&fg->hw_lock);
	INIT_DELAYED_WORK(&fg->work, mt6358_fg_work);
	fg->status = POWER_SUPPLY_STATUS_UNKNOWN;

	pmic_np = of_parse_phandle(dev->of_node, "mediatek,pmic", 0);
	if (!pmic_np)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,pmic\n");
	pmic_pdev = of_find_device_by_node(pmic_np);
	of_node_put(pmic_np);
	if (!pmic_pdev)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, mt6358_fg_put_device, &pmic_pdev->dev);
	if (ret)
		return ret;
	chip = platform_get_drvdata(pmic_pdev);
	if (!chip || !chip->regmap)
		return -EPROBE_DEFER;
	fg->regmap = chip->regmap;

	if (of_property_read_u32(dev->of_node, "mediatek,fg-rsense-micro-ohms",
				 &fg->rsense_uohm) || !fg->rsense_uohm)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,fg-rsense-micro-ohms\n");
	if (of_property_read_u32(dev->of_node, "mediatek,fg-car-tune-permille",
				 &fg->car_tune) || !fg->car_tune)
		fg->car_tune = 1000;

	of_property_read_string(dev->of_node, "thermal-zone-name", &fg->tz_name);
	if (of_property_read_string(dev->of_node, "model-name", &fg->model_name))
		fg->model_name = "MT6358 Li-ion";
	if (of_property_read_string(dev->of_node, "manufacturer", &fg->manufacturer))
		fg->manufacturer = "MediaTek";

	fg->vbat_chan = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(fg->vbat_chan))
		return dev_err_probe(dev, PTR_ERR(fg->vbat_chan), "no vbat channel\n");

	cfg.drv_data = fg;
	cfg.fwnode = dev_fwnode(dev);
	fg->psy = devm_power_supply_register(dev, &mt6358_fg_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy), "psy register failed\n");

	info = fg->psy->battery_info;
	if (!info || info->charge_full_design_uah <= 0 || !info->ocv_table_size[0])
		return dev_err_probe(dev, -EINVAL,
			"monitored-battery needs charge-full-design and an OCV table\n");
	fg->qmax_uah = info->charge_full_design_uah;
	fg->rint_uohm = max(info->factory_internal_resistance_uohm, 0);
	if (info->energy_full_design_uwh > 0)
		fg->emax_uwh = info->energy_full_design_uwh;
	else
		fg->emax_uwh = (int)div_s64((s64)fg->qmax_uah * 3870, 1000);

	ret = devm_add_action_or_reset(dev, mt6358_fg_cancel_work, fg);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, fg);

	mt6358_fg_update(fg);
	queue_delayed_work(system_freezable_power_efficient_wq, &fg->work,
			   msecs_to_jiffies(POLL_ONLINE_MS));

	dev_info(dev, "MT6358/6366 FG: Rsense %u uOhm, car_tune %u, Qmax %d uAh (%d uWh), Rint %d uOhm; I=%d uA V=%d uV OCV~%d uV soc=%d%%\n",
		 fg->rsense_uohm, fg->car_tune, fg->qmax_uah, fg->emax_uwh,
		 fg->rint_uohm, fg->cur_ua, fg->vbat_uv, fg->ocv_uv, fg->soc);
	return 0;
}

static int mt6358_fg_resume(struct device *dev)
{
	struct mt6358_fg *fg = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_power_efficient_wq, &fg->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6358_fg_pm, NULL, mt6358_fg_resume);

static const struct of_device_id mt6358_fg_of_match[] = {
	{ .compatible = "mediatek,mt6358-fg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_fg_of_match);

static struct platform_driver mt6358_fg_driver = {
	.probe = mt6358_fg_probe,
	.driver = {
		.name = "mt6358-fg",
		.of_match_table = mt6358_fg_of_match,
		.pm = pm_sleep_ptr(&mt6358_fg_pm),
	},
};
module_platform_driver(mt6358_fg_driver);

MODULE_DESCRIPTION("MediaTek MT6358/MT6366 FGADC coulomb-counter fuel gauge");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
