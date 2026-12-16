/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: 主线已移除 include/linux/of_gpio.h 与 of_get_named_gpio()，
 * 原厂 wmt_gpio.c 还在用；用主线 fwnode gpiod 接口实现同名兼容函数。
 */
#ifndef _LINUX_OF_GPIO_H
#define _LINUX_OF_GPIO_H

#include <linux/of.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>

static inline int of_get_named_gpio(struct device_node *np,
				    const char *propname, int index)
{
	struct gpio_desc *desc;
	int ret;

	desc = fwnode_gpiod_get_index(of_fwnode_handle(np), propname, index,
				      GPIOD_ASIS, NULL);
	if (IS_ERR(desc))
		return PTR_ERR(desc);

	ret = desc_to_gpio(desc);
	gpiod_put(desc);
	return ret;
}

#endif /* _LINUX_OF_GPIO_H */
