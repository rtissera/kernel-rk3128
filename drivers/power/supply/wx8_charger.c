// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * WX8 power management and charger driver
 *
 * - charger is independent Li-Ion linear charger TP4056 with 2 status output
 *   (only /CHRG is connected in WX8)
 * - battery voltage read with ADC
 * - automatic power switching "usb2sys" and "boost2usb"
 *
 * Authors:
 * Martin Cerveny <M.Cerveny@computer.org>
 */

#include <linux/delay.h>
#include <linux/extcon.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define DRIVER_DESC "WX8 battery charger and power management driver"

#define WX8_RECHECK_CHARGER	(60 * 60 * 1000)	/* ms */
#define WX8_UPDATE_STATUS	500			/* ms */

struct wx8_charger {
	struct device *dev;

	struct power_supply *bat;
	struct power_supply *usb;

	struct workqueue_struct *bat_monitor_wq;
	struct delayed_work bat_delay_work;

	struct workqueue_struct *usb_charger_wq;
	struct delayed_work usb_delay_work;
	struct notifier_block usb_nb;

	struct extcon_dev *edev;
	struct iio_channel *iio_chan;

	struct gpio_desc *dc_det_gpiod;
	struct gpio_desc *charging_gpiod;
	struct gpio_desc *usb2sys_gpiod;
	struct gpio_desc *boost2usb_gpiod;

	u32 ref_voltage;
	u32 voltage_divider[2];
	u32 discharge_table[32];
	u32 charge_table[32];
	u32 design_capacity;

	u32 voltage;
	u32 percent;
	u32 status;

	u8 charge_table_size;
	u8 discharge_table_size;
	int dc_det_irq;
	bool dc_det_wakeup;
	bool ready;
};

static enum power_supply_property wx8_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
};

static int wx8_bat_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct wx8_charger *chgr = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = chgr->voltage * 1000;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = !!chgr->voltage;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = chgr->status;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = chgr->percent;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = chgr->design_capacity * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = max(chgr->charge_table[chgr->charge_table_size - 1],
				  chgr->discharge_table[chgr->discharge_table_size - 1]) * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = min(chgr->charge_table[0],
				  chgr->discharge_table[0]) * 1000;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static enum power_supply_property wx8_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static int wx8_usb_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct wx8_charger *chgr = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;

	val->intval = chgr->status != POWER_SUPPLY_STATUS_DISCHARGING;
	return 0;
}

static const struct power_supply_desc wx8_bat_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= wx8_bat_props,
	.num_properties	= ARRAY_SIZE(wx8_bat_props),
	.get_property	= wx8_bat_get_property,
};

static const struct power_supply_desc wx8_usb_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= wx8_usb_props,
	.num_properties	= ARRAY_SIZE(wx8_usb_props),
	.get_property	= wx8_usb_get_property,
};

static int wx8_init_power_supply(struct wx8_charger *chgr)
{
	struct power_supply_config psy_cfg = { .drv_data = chgr, };

	chgr->bat = devm_power_supply_register(chgr->dev, &wx8_bat_desc,
					       &psy_cfg);
	if (IS_ERR(chgr->bat)) {
		dev_err(chgr->dev, "register bat power supply fail\n");
		return PTR_ERR(chgr->bat);
	}

	chgr->usb = devm_power_supply_register(chgr->dev, &wx8_usb_desc,
					       &psy_cfg);
	if (IS_ERR(chgr->usb)) {
		dev_err(chgr->dev, "register usb power supply fail\n");
		return PTR_ERR(chgr->usb);
	}

	return 0;
}

static void wx8_battery_work(struct work_struct *work)
{
	struct wx8_charger *chgr = container_of(work, struct wx8_charger,
						bat_delay_work.work);
	int val, ret, i, d;
	u32 *table, size;

	if (gpiod_get_value_cansleep(chgr->dc_det_gpiod)) {
		if (gpiod_get_value_cansleep(chgr->charging_gpiod)) {
			chgr->status = POWER_SUPPLY_STATUS_CHARGING;
		} else {
			if (chgr->percent > 90)
				chgr->status = POWER_SUPPLY_STATUS_FULL;
			else
				chgr->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
		table = chgr->charge_table;
		size = chgr->charge_table_size;
	} else {
		chgr->status = POWER_SUPPLY_STATUS_DISCHARGING;
		table = chgr->discharge_table;
		size = chgr->discharge_table_size;
	}

	ret = iio_read_channel_raw(chgr->iio_chan, &val);
	if (ret < 0)
		goto out;

	chgr->voltage = (val * chgr->ref_voltage *
			 (chgr->voltage_divider[0] +
			  chgr->voltage_divider[1])) /
			(1024 * chgr->voltage_divider[0]);

	for (i = 0; i < size; i++) {
		if (chgr->voltage < table[i])
			break;
	}

	if (i > 0 && i < size) {
		d = ((chgr->voltage - table[i - 1]) *
		     (1000 / (size - 1))) /
		    (table[i] - table[i - 1]) +
		    (i - 1) * (1000 / (size - 1));
	} else {
		d = (i == 0) ? 0 : 1000;
	}
	chgr->percent = d / 10;

out:
	queue_delayed_work(chgr->bat_monitor_wq, &chgr->bat_delay_work,
			   msecs_to_jiffies(WX8_UPDATE_STATUS));
}

static void wx8_usb_work(struct work_struct *work)
{
	struct wx8_charger *chgr = container_of(work, struct wx8_charger,
						usb_delay_work.work);
	struct device *dev = chgr->dev;

	if (extcon_get_state(chgr->edev, EXTCON_USB_HOST) > 0) {
		if (!gpiod_get_value_cansleep(chgr->dc_det_gpiod)) {
			if (gpiod_get_value_cansleep(chgr->boost2usb_gpiod)) {
				gpiod_set_value_cansleep(chgr->boost2usb_gpiod, 0);
				gpiod_set_value_cansleep(chgr->usb2sys_gpiod, 1);

				msleep(5);

				if (!gpiod_get_value_cansleep(chgr->dc_det_gpiod)) {
					dev_dbg(dev, "recheck, continue booster to USB\n");
					gpiod_set_value_cansleep(chgr->usb2sys_gpiod, 0);
					gpiod_set_value_cansleep(chgr->boost2usb_gpiod, 1);
					queue_delayed_work(chgr->usb_charger_wq,
							   &chgr->usb_delay_work,
							   msecs_to_jiffies(WX8_RECHECK_CHARGER));
				} else {
					dev_dbg(dev, "recheck, now charger powered\n");
				}
			} else {
				dev_dbg(dev, "enable booster to USB\n");
				gpiod_set_value_cansleep(chgr->usb2sys_gpiod, 0);
				gpiod_set_value_cansleep(chgr->boost2usb_gpiod, 1);
				queue_delayed_work(chgr->usb_charger_wq,
						   &chgr->usb_delay_work,
						   msecs_to_jiffies(WX8_RECHECK_CHARGER));
			}
		} else {
			dev_dbg(dev, "charger powered\n");
		}
	} else {
		dev_dbg(dev, "power not needed\n");
		gpiod_set_value_cansleep(chgr->boost2usb_gpiod, 0);
		gpiod_set_value_cansleep(chgr->usb2sys_gpiod, 1);
	}
}

static int wx8_usb_evt_notifier(struct notifier_block *nb,
				unsigned long event, void *ptr)
{
	struct wx8_charger *chgr = container_of(nb, struct wx8_charger, usb_nb);

	dev_dbg(chgr->dev, "wx8_usb_evt_notifier\n");
	if (chgr->ready)
		mod_delayed_work(chgr->usb_charger_wq, &chgr->usb_delay_work, 0);

	return NOTIFY_DONE;
}

static irqreturn_t wx8_dc_det_irq_thread(int irq, void *data)
{
	struct wx8_charger *chgr = data;
	int level;

	dev_dbg(chgr->dev, "wx8_dc_det_isr\n");
	level = gpiod_get_value_cansleep(chgr->dc_det_gpiod);
	irq_set_irq_type(irq, level ? IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
	if (chgr->ready)
		mod_delayed_work(chgr->usb_charger_wq, &chgr->usb_delay_work, 0);

	return IRQ_HANDLED;
}

static int wx8_charger_read_table(struct device *dev, const char *prop,
				  u32 *table, u8 *size)
{
	int count, ret;

	count = of_property_count_u32_elems(dev->of_node, prop);
	if (count < 2 || count > 32) {
		dev_err(dev, "bad %s\n", prop);
		return -EINVAL;
	}

	ret = of_property_read_u32_array(dev->of_node, prop, table, count);
	if (ret)
		return ret;

	*size = count;
	return 0;
}

static int wx8_charger_parse_dt(struct wx8_charger *chgr)
{
	struct device *dev = chgr->dev;
	int ret;

	ret = of_property_read_u32(dev->of_node, "ref-voltage",
				   &chgr->ref_voltage);
	if (ret) {
		dev_err(dev, "ref-voltage not found\n");
		return ret;
	}

	ret = of_property_read_u32(dev->of_node, "design-capacity",
				   &chgr->design_capacity);
	if (ret) {
		dev_err(dev, "design-capacity not found\n");
		return ret;
	}

	ret = wx8_charger_read_table(dev, "charge-table",
				     chgr->charge_table,
				     &chgr->charge_table_size);
	if (ret)
		return ret;

	ret = wx8_charger_read_table(dev, "discharge-table",
				     chgr->discharge_table,
				     &chgr->discharge_table_size);
	if (ret)
		return ret;

	ret = of_property_read_u32_array(dev->of_node, "voltage-divider",
					 chgr->voltage_divider,
					 ARRAY_SIZE(chgr->voltage_divider));
	if (ret) {
		dev_err(dev, "bad voltage-divider\n");
		return ret;
	}
	if (!chgr->voltage_divider[0]) {
		dev_err(dev, "voltage-divider[0] must be non-zero\n");
		return -EINVAL;
	}

	chgr->dc_det_gpiod = devm_gpiod_get(dev, "dc-det", GPIOD_IN);
	if (IS_ERR(chgr->dc_det_gpiod))
		return dev_err_probe(dev, PTR_ERR(chgr->dc_det_gpiod),
				     "bad dc-det-gpios\n");

	chgr->charging_gpiod = devm_gpiod_get(dev, "charging", GPIOD_IN);
	if (IS_ERR(chgr->charging_gpiod))
		return dev_err_probe(dev, PTR_ERR(chgr->charging_gpiod),
				     "bad charging-gpios\n");

	chgr->boost2usb_gpiod = devm_gpiod_get(dev, "boost2usb",
					      GPIOD_OUT_LOW);
	if (IS_ERR(chgr->boost2usb_gpiod))
		return dev_err_probe(dev, PTR_ERR(chgr->boost2usb_gpiod),
				     "bad boost2usb-gpios\n");

	chgr->usb2sys_gpiod = devm_gpiod_get(dev, "usb2sys",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(chgr->usb2sys_gpiod))
		return dev_err_probe(dev, PTR_ERR(chgr->usb2sys_gpiod),
				     "bad usb2sys-gpios\n");

	chgr->edev = extcon_get_edev_by_phandle(dev, 0);
	if (IS_ERR(chgr->edev)) {
		if (PTR_ERR(chgr->edev) != -EPROBE_DEFER)
			dev_err(dev, "invalid or missing extcon\n");
		return PTR_ERR(chgr->edev);
	}

	chgr->iio_chan = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(chgr->iio_chan)) {
		if (PTR_ERR(chgr->iio_chan) != -EPROBE_DEFER)
			dev_err(dev, "ADC io-channels error\n");
		return PTR_ERR(chgr->iio_chan);
	}

	return 0;
}

static void wx8_destroy_workqueues(void *data)
{
	struct wx8_charger *chgr = data;

	if (chgr->bat_monitor_wq) {
		cancel_delayed_work_sync(&chgr->bat_delay_work);
		destroy_workqueue(chgr->bat_monitor_wq);
	}

	if (chgr->usb_charger_wq) {
		cancel_delayed_work_sync(&chgr->usb_delay_work);
		destroy_workqueue(chgr->usb_charger_wq);
	}
}

static int wx8_charger_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct wx8_charger *chgr;
	int ret, irq_flags;

	if (!dev->of_node)
		return -ENODEV;

	chgr = devm_kzalloc(dev, sizeof(*chgr), GFP_KERNEL);
	if (!chgr)
		return -ENOMEM;

	chgr->dev = dev;
	platform_set_drvdata(pdev, chgr);

	ret = wx8_charger_parse_dt(chgr);
	if (ret)
		return ret;

	ret = wx8_init_power_supply(chgr);
	if (ret)
		return ret;

	chgr->bat_monitor_wq = alloc_ordered_workqueue("wx8-bat-monitor-wq",
						       WQ_MEM_RECLAIM |
						       WQ_FREEZABLE);
	if (!chgr->bat_monitor_wq)
		return -ENOMEM;

	chgr->usb_charger_wq = alloc_ordered_workqueue("wx8-usb-charger-wq",
						       WQ_MEM_RECLAIM |
						       WQ_FREEZABLE);
	if (!chgr->usb_charger_wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, wx8_destroy_workqueues, chgr);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&chgr->bat_delay_work, wx8_battery_work);
	queue_delayed_work(chgr->bat_monitor_wq, &chgr->bat_delay_work, 0);

	INIT_DELAYED_WORK(&chgr->usb_delay_work, wx8_usb_work);
	queue_delayed_work(chgr->usb_charger_wq, &chgr->usb_delay_work, 0);

	chgr->usb_nb.notifier_call = wx8_usb_evt_notifier;
	ret = devm_extcon_register_notifier(dev, chgr->edev,
					    EXTCON_USB_HOST, &chgr->usb_nb);
	if (ret < 0) {
		dev_err(dev, "failed to register notifier for USB_HOST\n");
		return ret;
	}

	chgr->dc_det_irq = gpiod_to_irq(chgr->dc_det_gpiod);
	if (chgr->dc_det_irq < 0)
		return chgr->dc_det_irq;

	irq_flags = gpiod_get_value_cansleep(chgr->dc_det_gpiod) ?
		    IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH;
	ret = devm_request_threaded_irq(dev, chgr->dc_det_irq, NULL,
					wx8_dc_det_irq_thread,
					irq_flags | IRQF_ONESHOT,
					"wx8_dc_det", chgr);
	if (ret) {
		dev_err(dev, "wx8_dc_det_irq request failed\n");
		return ret;
	}

	ret = enable_irq_wake(chgr->dc_det_irq);
	if (!ret)
		chgr->dc_det_wakeup = true;

	chgr->ready = true;
	return 0;
}

static void wx8_charger_remove(struct platform_device *pdev)
{
	struct wx8_charger *chgr = platform_get_drvdata(pdev);

	chgr->ready = false;
	if (chgr->dc_det_wakeup)
		disable_irq_wake(chgr->dc_det_irq);
}

static const struct of_device_id wx8_charger_of_match[] = {
	{ .compatible = "wx8-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, wx8_charger_of_match);

static struct platform_driver wx8_charger_driver = {
	.probe = wx8_charger_probe,
	.remove = wx8_charger_remove,
	.driver = {
		.name = "wx8-charger",
		.of_match_table = wx8_charger_of_match,
	},
};
module_platform_driver(wx8_charger_driver);

MODULE_AUTHOR("Martin Cerveny <M.Cerveny@computer.org>");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
