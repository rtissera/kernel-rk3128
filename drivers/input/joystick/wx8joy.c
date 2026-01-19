// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for WX8 joysticks
 *
 * Authors:
 * Martin Cerveny <M.Cerveny@computer.org>
 */

#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define WX8JOY_DRIVER_NAME "wx8-joysticks"

/* i2c data offsets */
#define WX8JOY_LV	9
#define WX8JOY_LH	7
#define WX8JOY_RV	1
#define WX8JOY_RH	3

/* i2c joystick ADC data */
#define WX8JOY_MAX_AXIS	225
#define WX8JOY_MIN_AXIS	95
#define WX8JOY_FUZZ	2
#define WX8JOY_FLAT	4

/* joystick keys emulation */
#define WX8JOY_MIDDLE	165
#define WX8JOY_RESET	15	/* +- from MIDDLE */
#define WX8JOY_SET	30	/* +- from MIDDLE */

/* timer, 200Hz */
#define WX8JOY_INTERVAL_MS 5

struct wx8joy_device {
	struct input_dev *input_dev;
	struct i2c_client *i2c_client;
	struct workqueue_struct *wq;
	struct delayed_work work;

	bool key_emulation;	/* switch between analog joysticks and key emulation */
	u32 axes[4];		/* joystick axes mapping */
	int axes_size;
	u32 keys[8];		/* joystick keys emulation mapping */
	int keys_size;
};

static const struct attribute_group wx8joy_attr_group;

static void wx8joy_destroy_wq(void *data)
{
	struct wx8joy_device *wx8joy = data;

	if (!wx8joy->wq)
		return;

	cancel_delayed_work_sync(&wx8joy->work);
	destroy_workqueue(wx8joy->wq);
}

static void wx8joy_remove_sysfs(void *data)
{
	struct device *dev = data;

	sysfs_remove_group(&dev->kobj, &wx8joy_attr_group);
}

/* main periodic worker */
static void wx8joy_work(struct work_struct *work)
{
	struct wx8joy_device *wx8joy = container_of(work, struct wx8joy_device,
						    work.work);
	u8 buf[16];
	int ret;
	u8 vals[4];
	u8 idx;

	ret = i2c_master_recv(wx8joy->i2c_client, buf, sizeof(buf));
	if (ret == sizeof(buf)) {
		vals[0] = buf[WX8JOY_RH];
		vals[1] = buf[WX8JOY_RV];
		vals[2] = buf[WX8JOY_LH];
		vals[3] = buf[WX8JOY_LV];

		for (idx = 0; idx < wx8joy->axes_size; idx++) {
			if (!wx8joy->key_emulation) {
				input_report_abs(wx8joy->input_dev,
						 wx8joy->axes[idx],
						 vals[idx]);
				continue;
			}

			if (vals[idx] < WX8JOY_MIDDLE - WX8JOY_SET) {
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2], 1);
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2 + 1], 0);
			} else if (vals[idx] > WX8JOY_MIDDLE + WX8JOY_SET) {
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2], 0);
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2 + 1], 1);
			} else if (vals[idx] >= WX8JOY_MIDDLE - WX8JOY_RESET &&
				   vals[idx] <= WX8JOY_MIDDLE + WX8JOY_RESET) {
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2], 0);
				input_event(wx8joy->input_dev, EV_KEY,
					    wx8joy->keys[idx * 2 + 1], 0);
			}
		}
		input_sync(wx8joy->input_dev);
	}

	mod_delayed_work(wx8joy->wq, &wx8joy->work,
			 msecs_to_jiffies(WX8JOY_INTERVAL_MS));
}

static ssize_t wx8joy_store_key_type(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct wx8joy_device *wx8joy = dev_get_drvdata(dev);
	unsigned long val;

	if (kstrtoul(buf, 10, &val))
		return -EINVAL;

	wx8joy->key_emulation = !!val;

	return count;
}

static ssize_t wx8joy_show_key_type(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct wx8joy_device *wx8joy = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE - 1, "%d", wx8joy->key_emulation);
}

static DEVICE_ATTR_RW(key_type);

static struct attribute *wx8joy_attrs[] = {
	&dev_attr_key_type.attr,
	NULL,
};

static const struct attribute_group wx8joy_attr_group = {
	.attrs = wx8joy_attrs,
};

static int wx8joy_parse_mappings(struct device *dev,
				 struct wx8joy_device *wx8joy)
{
	int count, ret;

	count = device_property_count_u32(dev, "axes");
	if (count <= 0 || count > ARRAY_SIZE(wx8joy->axes))
		return -EINVAL;

	wx8joy->axes_size = count;
	ret = device_property_read_u32_array(dev, "axes",
					     wx8joy->axes, count);
	if (ret)
		return ret;

	count = device_property_count_u32(dev, "keys");
	if (count <= 0 || count > ARRAY_SIZE(wx8joy->keys) ||
	    count != wx8joy->axes_size * 2)
		return -EINVAL;

	wx8joy->keys_size = count;
	return device_property_read_u32_array(dev, "keys",
					      wx8joy->keys, count);
}

static int wx8joy_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct wx8joy_device *wx8joy;
	int idx, ret;

	wx8joy = devm_kzalloc(dev, sizeof(*wx8joy), GFP_KERNEL);
	if (!wx8joy)
		return -ENOMEM;

	wx8joy->i2c_client = client;
	i2c_set_clientdata(client, wx8joy);

	ret = wx8joy_parse_mappings(dev, wx8joy);
	if (ret) {
		dev_err(dev, "missing or invalid axes/keys mapping\n");
		return ret;
	}

	wx8joy->input_dev = devm_input_allocate_device(dev);
	if (!wx8joy->input_dev)
		return -ENOMEM;

	wx8joy->input_dev->name = "WX8 Joysticks";
	wx8joy->input_dev->id.bustype = BUS_I2C;
	input_set_drvdata(wx8joy->input_dev, wx8joy);

	for (idx = 0; idx < wx8joy->axes_size; idx++)
		input_set_abs_params(wx8joy->input_dev, wx8joy->axes[idx],
				     WX8JOY_MIN_AXIS, WX8JOY_MAX_AXIS,
				     WX8JOY_FUZZ, WX8JOY_FLAT);

	for (idx = 0; idx < wx8joy->keys_size; idx++)
		input_set_capability(wx8joy->input_dev, EV_KEY,
				     wx8joy->keys[idx]);

	ret = devm_input_register_device(dev, wx8joy->input_dev);
	if (ret)
		return ret;

	ret = sysfs_create_group(&dev->kobj, &wx8joy_attr_group);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, wx8joy_remove_sysfs, dev);
	if (ret)
		return ret;

	wx8joy->wq = alloc_ordered_workqueue("wx8joy", 0);
	if (!wx8joy->wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, wx8joy_destroy_wq, wx8joy);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&wx8joy->work, wx8joy_work);
	queue_delayed_work(wx8joy->wq, &wx8joy->work,
			   msecs_to_jiffies(WX8JOY_INTERVAL_MS));

	return 0;
}

static const struct of_device_id wx8joy_of_match[] = {
	{ .compatible = "wx8-joysticks" },
	{ .compatible = "wx8joy" },
	{ }
};
MODULE_DEVICE_TABLE(of, wx8joy_of_match);

static const struct i2c_device_id wx8joy_id[] = {
	{ WX8JOY_DRIVER_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wx8joy_id);

static struct i2c_driver wx8joy_driver = {
	.driver = {
		.name = WX8JOY_DRIVER_NAME,
		.of_match_table = of_match_ptr(wx8joy_of_match),
	},
	.probe = wx8joy_probe,
	.id_table = wx8joy_id,
};
module_i2c_driver(wx8joy_driver);

MODULE_AUTHOR("Martin Cerveny <M.Cerveny@computer.org>");
MODULE_DESCRIPTION("WX8 joystick driver");
MODULE_LICENSE("GPL");
