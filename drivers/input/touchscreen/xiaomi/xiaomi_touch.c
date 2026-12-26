// SPDX-License-Identifier: GPL-2.0
#include "xiaomi_touch.h"

static struct xiaomi_touch_pdata *touch_pdata;
int mi_log_level = TOUCH_INFO;
EXPORT_SYMBOL_GPL(mi_log_level);

static int xiaomi_touch_dev_open(struct inode *inode, struct file *file)
{
	struct xiaomi_touch *dev;
	int i = MINOR(inode->i_rdev);
	struct xiaomi_touch_pdata *pdata;

	dev = xiaomi_touch_dev_get(i);
	if (!dev) {
		pr_err("%s %s: cant get dev\n", MI_TAG, __func__);
		return -ENODEV;
	}
	pdata = dev_get_drvdata(dev->dev);
	file->private_data = pdata;
	return 0;
}

static ssize_t xiaomi_touch_dev_read(struct file *file, char __user *buf,
				     size_t count, loff_t *pos)
{
	return 0;
}

static ssize_t xiaomi_touch_dev_write(struct file *file,
				      const char __user *buf, size_t count,
				      loff_t *pos)
{
	return 0;
}

static __poll_t xiaomi_touch_dev_poll(struct file *file, poll_table *wait)
{
	return 0;
}

static long xiaomi_touch_dev_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	int ret = 0;
	int buf[VALUE_TYPE_SIZE] = {0, };
	struct xiaomi_touch_pdata *pdata = file->private_data;
	void __user *argp = (void __user *)arg;
	struct xiaomi_touch_interface *touch_data;
	struct xiaomi_touch *dev;
	int user_cmd = _IOC_NR(cmd);

	if (!pdata || !pdata->touch_data || !pdata->device) {
		pr_err("%s %s: invalid memory\n", MI_TAG, __func__);
		return -ENODEV;
	}

	touch_data = pdata->touch_data;
	dev = pdata->device;

	mutex_lock(&dev->mutex);
	if (copy_from_user(&buf, (int __user *)argp, sizeof(buf))) {
		mutex_unlock(&dev->mutex);
		return -EFAULT;
	}

	MI_TOUCH_LOGI(1, "%s %s: cmd:%d, mode:%d, value:%d\n",
		      MI_TAG, __func__, user_cmd, buf[0], buf[1]);

	switch (user_cmd) {
	case SET_CUR_VALUE:
		if (touch_data->setModeValue)
			buf[0] = touch_data->setModeValue(buf[0], buf[1]);
		else
			ret = -EOPNOTSUPP;
		break;
	case GET_CUR_VALUE:
	case GET_DEF_VALUE:
	case GET_MIN_VALUE:
	case GET_MAX_VALUE:
		if (touch_data->getModeValue)
			buf[0] = touch_data->getModeValue(buf[0], user_cmd);
		else
			ret = -EOPNOTSUPP;
		break;
	case RESET_MODE:
		if (touch_data->resetMode)
			buf[0] = touch_data->resetMode(buf[0]);
		else
			ret = -EOPNOTSUPP;
		break;
	case GET_MODE_VALUE:
		if (touch_data->getModeAll)
			ret = touch_data->getModeAll(buf[0], buf);
		else
			ret = -EOPNOTSUPP;
		break;
	case SET_LONG_VALUE:
		if (touch_data->setModeLongValue) {
			int len = buf[1];

			if (len > VALUE_TYPE_SIZE - 2)
				len = VALUE_TYPE_SIZE - 2;
			if (len < 0)
				len = 0;
			buf[0] = touch_data->setModeLongValue(buf[0], len, &buf[2]);
		} else if (touch_data->setModeValue) {
			buf[0] = touch_data->setModeValue(buf[0], buf[2]);
		} else {
			ret = -EOPNOTSUPP;
		}
		break;
	default:
		pr_err("%s %s: don't support cmd %d\n", MI_TAG, __func__, user_cmd);
		ret = -EINVAL;
		break;
	}

	if (ret >= 0) {
		if (copy_to_user((int __user *)argp, &buf, sizeof(buf)))
			ret = -EFAULT;
	} else {
		pr_err("%s %s: touch driver cmd %d failed (%d)\n",
		       MI_TAG, __func__, user_cmd, ret);
	}

	mutex_unlock(&dev->mutex);
	return ret;
}

static int xiaomi_touch_dev_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations xiaomitouch_dev_fops = {
	.owner = THIS_MODULE,
	.open = xiaomi_touch_dev_open,
	.read = xiaomi_touch_dev_read,
	.write = xiaomi_touch_dev_write,
	.poll = xiaomi_touch_dev_poll,
	.unlocked_ioctl = xiaomi_touch_dev_ioctl,
	.compat_ioctl = xiaomi_touch_dev_ioctl,
	.release = xiaomi_touch_dev_release,
};

static struct xiaomi_touch xiaomi_touch_dev = {
	.misc_dev = {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "xiaomi-touch",
		.fops = &xiaomitouch_dev_fops,
		.parent = NULL,
	},
	.mutex = __MUTEX_INITIALIZER(xiaomi_touch_dev.mutex),
	.palm_mutex = __MUTEX_INITIALIZER(xiaomi_touch_dev.palm_mutex),
	.psensor_mutex = __MUTEX_INITIALIZER(xiaomi_touch_dev.psensor_mutex),
	.wait_queue = __WAIT_QUEUE_HEAD_INITIALIZER(xiaomi_touch_dev.wait_queue),
};

struct xiaomi_touch *xiaomi_touch_dev_get(int minor)
{
	if (xiaomi_touch_dev.misc_dev.minor == minor)
		return &xiaomi_touch_dev;
	return NULL;
}
EXPORT_SYMBOL_GPL(xiaomi_touch_dev_get);

struct class *get_xiaomi_touch_class(void)
{
	return xiaomi_touch_dev.class;
}
EXPORT_SYMBOL_GPL(get_xiaomi_touch_class);

struct device *get_xiaomi_touch_dev(void)
{
	return xiaomi_touch_dev.dev;
}
EXPORT_SYMBOL_GPL(get_xiaomi_touch_dev);

int xiaomitouch_register_modedata(struct xiaomi_touch_interface *data)
{
	struct xiaomi_touch_interface *touch_data;

	if (!touch_pdata || !touch_pdata->touch_data || !data)
		return -ENODEV;

	touch_data = touch_pdata->touch_data;
	pr_info("%s %s\n", MI_TAG, __func__);

	mutex_lock(&xiaomi_touch_dev.mutex);
	touch_data->setModeValue = data->setModeValue;
	touch_data->setModeLongValue = data->setModeLongValue;
	touch_data->getModeValue = data->getModeValue;
	touch_data->resetMode = data->resetMode;
	touch_data->getModeAll = data->getModeAll;
	touch_data->palm_sensor_read = data->palm_sensor_read;
	touch_data->palm_sensor_write = data->palm_sensor_write;
	touch_data->p_sensor_read = data->p_sensor_read;
	touch_data->p_sensor_write = data->p_sensor_write;
	touch_data->panel_vendor_read = data->panel_vendor_read;
	touch_data->panel_color_read = data->panel_color_read;
	touch_data->panel_display_read = data->panel_display_read;
	touch_data->touch_vendor_read = data->touch_vendor_read;
	mutex_unlock(&xiaomi_touch_dev.mutex);

	return 0;
}
EXPORT_SYMBOL_GPL(xiaomitouch_register_modedata);

void xiaomitouch_unregister_modedata(void)
{
	if (!touch_pdata || !touch_pdata->touch_data)
		return;

	mutex_lock(&xiaomi_touch_dev.mutex);
	memset(touch_pdata->touch_data, 0, sizeof(*touch_pdata->touch_data));
	mutex_unlock(&xiaomi_touch_dev.mutex);
}
EXPORT_SYMBOL_GPL(xiaomitouch_unregister_modedata);

int update_palm_sensor_value(int value)
{
	struct xiaomi_touch *dev;

	mutex_lock(&xiaomi_touch_dev.palm_mutex);
	if (!touch_pdata) {
		mutex_unlock(&xiaomi_touch_dev.palm_mutex);
		return -ENODEV;
	}

	dev = touch_pdata->device;
	if (value != touch_pdata->palm_value) {
		pr_info("%s %s: value:%d\n", MI_TAG, __func__, value);
		touch_pdata->palm_value = value;
		touch_pdata->palm_changed = true;
		wake_up(&dev->wait_queue);
	}

	mutex_unlock(&xiaomi_touch_dev.palm_mutex);
	return 0;
}
EXPORT_SYMBOL_GPL(update_palm_sensor_value);

static ssize_t palm_sensor_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);
	struct xiaomi_touch *touch_dev = pdata->device;

	if (wait_event_interruptible(touch_dev->wait_queue, pdata->palm_changed))
		return -ERESTARTSYS;
	pdata->palm_changed = false;

	return sysfs_emit(buf, "%d\n", pdata->palm_value);
}

static ssize_t palm_sensor_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	unsigned int input;
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (kstrtouint(buf, 10, &input))
		return -EINVAL;

	if (pdata->touch_data && pdata->touch_data->palm_sensor_write)
		pdata->touch_data->palm_sensor_write(!!input);
	else
		pr_err("%s %s: not implemented\n", MI_TAG, __func__);

	pr_info("%s %s: value:%d\n", MI_TAG, __func__, !!input);
	return count;
}

int update_p_sensor_value(int value)
{
	struct xiaomi_touch *dev;

	mutex_lock(&xiaomi_touch_dev.psensor_mutex);
	if (!touch_pdata) {
		mutex_unlock(&xiaomi_touch_dev.psensor_mutex);
		return -ENODEV;
	}

	dev = touch_pdata->device;
	if (value != touch_pdata->psensor_value) {
		pr_info("%s %s: value:%d\n", MI_TAG, __func__, value);
		touch_pdata->psensor_value = value;
		touch_pdata->psensor_changed = true;
		wake_up(&dev->wait_queue);
	}

	mutex_unlock(&xiaomi_touch_dev.psensor_mutex);
	return 0;
}
EXPORT_SYMBOL_GPL(update_p_sensor_value);

static ssize_t p_sensor_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);
	struct xiaomi_touch *touch_dev = pdata->device;

	if (wait_event_interruptible(touch_dev->wait_queue, pdata->psensor_changed))
		return -ERESTARTSYS;
	pdata->psensor_changed = false;

	return sysfs_emit(buf, "%d\n", pdata->psensor_value);
}

static ssize_t p_sensor_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int input;
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (kstrtouint(buf, 10, &input))
		return -EINVAL;

	if (pdata->touch_data && pdata->touch_data->p_sensor_write)
		pdata->touch_data->p_sensor_write(!!input);
	else
		pr_err("%s %s: not implemented\n", MI_TAG, __func__);

	pr_info("%s %s: value:%d\n", MI_TAG, __func__, !!input);
	return count;
}

static ssize_t panel_vendor_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (pdata->touch_data && pdata->touch_data->panel_vendor_read)
		return sysfs_emit(buf, "%c", pdata->touch_data->panel_vendor_read());
	return 0;
}

static ssize_t panel_color_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (pdata->touch_data && pdata->touch_data->panel_color_read)
		return sysfs_emit(buf, "%c", pdata->touch_data->panel_color_read());
	return 0;
}

static ssize_t panel_display_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (pdata->touch_data && pdata->touch_data->panel_display_read)
		return sysfs_emit(buf, "%c", pdata->touch_data->panel_display_read());
	return 0;
}

static ssize_t touch_vendor_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct xiaomi_touch_pdata *pdata = dev_get_drvdata(dev);

	if (pdata->touch_data && pdata->touch_data->touch_vendor_read)
		return sysfs_emit(buf, "%c", pdata->touch_data->touch_vendor_read());
	return 0;
}

static DEVICE_ATTR(palm_sensor, 0664, palm_sensor_show, palm_sensor_store);
static DEVICE_ATTR(p_sensor, 0664, p_sensor_show, p_sensor_store);
static DEVICE_ATTR(panel_vendor, 0444, panel_vendor_show, NULL);
static DEVICE_ATTR(panel_color, 0444, panel_color_show, NULL);
static DEVICE_ATTR(panel_display, 0444, panel_display_show, NULL);
static DEVICE_ATTR(touch_vendor, 0444, touch_vendor_show, NULL);

static struct attribute *touch_attr_group[] = {
	&dev_attr_palm_sensor.attr,
	&dev_attr_p_sensor.attr,
	&dev_attr_panel_vendor.attr,
	&dev_attr_panel_color.attr,
	&dev_attr_panel_display.attr,
	&dev_attr_touch_vendor.attr,
	NULL,
};

static const struct of_device_id xiaomi_touch_of_match[] = {
	{ .compatible = "xiaomi-touch", },
	{ },
};
MODULE_DEVICE_TABLE(of, xiaomi_touch_of_match);

static int xiaomi_touch_parse_dt(struct device *dev, struct xiaomi_touch_pdata *data)
{
	struct device_node *np = dev->of_node;

	if (!np)
		return -ENODEV;

	if (of_property_read_string(np, "touch,name", &data->name))
		data->name = "xiaomi-touch";

	pr_info("%s %s: touch,name:%s\n", MI_TAG, __func__, data->name);
	return 0;
}

static int xiaomi_touch_probe(struct platform_device *pdev)
{
	int ret;
	struct device *dev = &pdev->dev;
	struct xiaomi_touch_pdata *pdata;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	pr_info("%s %s enter\n", MI_TAG, __func__);

	ret = xiaomi_touch_parse_dt(dev, pdata);
	if (ret < 0)
		return ret;

	ret = misc_register(&xiaomi_touch_dev.misc_dev);
	if (ret) {
		pr_err("%s %s: create misc device err:%d\n", MI_TAG, __func__, ret);
		return ret;
	}

	if (!xiaomi_touch_dev.class)
		xiaomi_touch_dev.class = class_create("touch");
	if (IS_ERR(xiaomi_touch_dev.class)) {
		ret = PTR_ERR(xiaomi_touch_dev.class);
		xiaomi_touch_dev.class = NULL;
		pr_err("%s %s: create device class err:%d\n", MI_TAG, __func__, ret);
		goto class_create_err;
	}

	xiaomi_touch_dev.dev = device_create(xiaomi_touch_dev.class, NULL,
					     MKDEV(0, 0), NULL, "touch_dev");
	if (IS_ERR(xiaomi_touch_dev.dev)) {
		ret = PTR_ERR(xiaomi_touch_dev.dev);
		xiaomi_touch_dev.dev = NULL;
		pr_err("%s %s: create device dev err:%d\n", MI_TAG, __func__, ret);
		goto device_create_err;
	}

	pdata->touch_data = kzalloc(sizeof(*pdata->touch_data), GFP_KERNEL);
	if (!pdata->touch_data) {
		ret = -ENOMEM;
		goto data_mem_err;
	}

	pdata->device = &xiaomi_touch_dev;
	dev_set_drvdata(xiaomi_touch_dev.dev, pdata);
	touch_pdata = pdata;

	xiaomi_touch_dev.attrs.attrs = touch_attr_group;
	ret = sysfs_create_group(&xiaomi_touch_dev.dev->kobj, &xiaomi_touch_dev.attrs);
	if (ret) {
		pr_err("%s %s: create sysfs group err:%d\n", MI_TAG, __func__, ret);
		goto sys_group_err;
	}

	pr_info("%s %s over\n", MI_TAG, __func__);
	return 0;

sys_group_err:
	touch_pdata = NULL;
	kfree(pdata->touch_data);
	pdata->touch_data = NULL;
data_mem_err:
	device_destroy(xiaomi_touch_dev.class, MKDEV(0, 0));
	xiaomi_touch_dev.dev = NULL;
device_create_err:
	class_destroy(xiaomi_touch_dev.class);
	xiaomi_touch_dev.class = NULL;
class_create_err:
	misc_deregister(&xiaomi_touch_dev.misc_dev);
	return ret;
}

static void xiaomi_touch_remove(struct platform_device *pdev)
{
	if (xiaomi_touch_dev.dev) {
		sysfs_remove_group(&xiaomi_touch_dev.dev->kobj, &xiaomi_touch_dev.attrs);
		device_destroy(xiaomi_touch_dev.class, MKDEV(0, 0));
		xiaomi_touch_dev.dev = NULL;
	}
	if (xiaomi_touch_dev.class) {
		class_destroy(xiaomi_touch_dev.class);
		xiaomi_touch_dev.class = NULL;
	}
	misc_deregister(&xiaomi_touch_dev.misc_dev);
	if (touch_pdata && touch_pdata->touch_data) {
		kfree(touch_pdata->touch_data);
		touch_pdata->touch_data = NULL;
	}
	touch_pdata = NULL;
}

static struct platform_driver xiaomi_touch_device_driver = {
	.probe  = xiaomi_touch_probe,
	.remove = xiaomi_touch_remove,
	.driver = {
		.name = "xiaomi-touch",
		.of_match_table = of_match_ptr(xiaomi_touch_of_match),
	},
};

static int __init xiaomi_touch_init(void)
{
	return platform_driver_register(&xiaomi_touch_device_driver);
}

static void __exit xiaomi_touch_exit(void)
{
	platform_driver_unregister(&xiaomi_touch_device_driver);
}

module_init(xiaomi_touch_init);
module_exit(xiaomi_touch_exit);

MODULE_DESCRIPTION("Xiaomi Touch Feature Driver");
MODULE_LICENSE("GPL");
