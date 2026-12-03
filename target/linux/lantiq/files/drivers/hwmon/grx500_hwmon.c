// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2017 Intel Corporation (sensor protocol/interpolation). */
/* GRX500 sensor register protocol/interpolation from Intel's GPLv2
 * ltq_thermal.c (2017), ugw_8.4.2 patch 0084. Bounded polling and 64-bit
 * arithmetic replace the old unbounded loop and overflowing interpolation.
 * Board-limited compatibility module for the existing AX50 device tree.
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/math64.h>
#include <linux/of.h>

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "Enable sensor conversions after verifying register state");

struct grx500_sensor { void __iomem *base; struct mutex lock; };
static struct platform_device *sensor_pdev;

static int grx500_temp_read(struct device *dev, enum hwmon_sensor_types type,
			   u32 attr, int channel, long *val)
{
	struct grx500_sensor *s = dev_get_drvdata(dev);
	u32 saved, raw;
	s64 v, t;
	int ret;

	if (!READ_ONCE(enable))
		return -ENODATA;
	mutex_lock(&s->lock);
	saved = ioread32be(s->base);
	iowrite32be((saved & ~(BIT(0) | BIT(3))) | BIT(11), s->base);
	usleep_range(20, 50);
	iowrite32be((saved & ~(GENMASK(10, 8) | BIT(11) | BIT(3))) | BIT(8) | BIT(0), s->base);
	ret = read_poll_timeout(ioread32be, raw, raw & BIT(31), 10, 20000,
				false, s->base + 4);
	iowrite32be(saved, s->base);
	mutex_unlock(&s->lock);
	if (ret)
		return ret;
	v = raw & GENMASK(11, 0);
	t = div_s64(-40000000LL - 435356LL * (v - 3800) -
		    360LL * (v - 3800) * (v - 3421) + 1, 1000);
	if (t < -40000 || t > 150000)
		return -ERANGE;
	*val = t;
	return 0;
}

static umode_t grx500_visible(const void *data, enum hwmon_sensor_types type,
			      u32 attr, int channel) { return 0444; }
static const struct hwmon_ops grx500_ops = {
	.is_visible = grx500_visible, .read = grx500_temp_read,
};
static const struct hwmon_channel_info * const grx500_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT), NULL
};
static const struct hwmon_chip_info grx500_chip = {
	.ops = &grx500_ops, .info = grx500_info,
};

static int grx500_probe(struct platform_device *pdev)
{
	struct grx500_sensor *s;
	struct device *hwmon;
	s = devm_kzalloc(&pdev->dev, sizeof(*s), GFP_KERNEL);
	if (!s) return -ENOMEM;
	s->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->base)) return PTR_ERR(s->base);
	mutex_init(&s->lock);
	dev_info(&pdev->dev, "sensor ctrl=0x%08x data=0x%08x (conversions %s)\n",
		ioread32be(s->base), ioread32be(s->base + 4), enable ? "enabled" : "disabled");
	hwmon = devm_hwmon_device_register_with_info(&pdev->dev, "grx500", s,
						    &grx500_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static struct platform_driver grx500_driver = {
	.probe = grx500_probe, .driver = { .name = "ax50-grx500-hwmon" },
};
static int __init grx500_init(void)
{
	struct resource res = DEFINE_RES_MEM(0x16080100, 8);
	int ret;
	if (!of_machine_is_compatible("tplink,archer-ax50-v1")) return -ENODEV;
	ret = platform_driver_register(&grx500_driver);
	if (ret) return ret;
	sensor_pdev = platform_device_register_simple("ax50-grx500-hwmon", -1, &res, 1);
	if (IS_ERR(sensor_pdev)) {
		platform_driver_unregister(&grx500_driver);
		return PTR_ERR(sensor_pdev);
	}
	return 0;
}
static void __exit grx500_exit(void)
{
	platform_device_unregister(sensor_pdev);
	platform_driver_unregister(&grx500_driver);
}
module_init(grx500_init);
module_exit(grx500_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("AX50 GRX500 temperature sensor");
