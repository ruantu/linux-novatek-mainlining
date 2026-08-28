// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Evan Zane <evan.zean@fastmail.com>
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "../core.h"
#include "../pinmux.h"
#include "pinctrl-novatek.h"

struct novatek_pinctrl {
	void __iomem *top_base;
	void __iomem *pad_base;
	raw_spinlock_t lock;
	const struct novatek_pinctrl_soc_data *soc;
	const struct novatek_pinctrl_package *package;
	struct pinctrl_desc desc;
	struct pinctrl_dev *pctldev;
};

static const struct pinctrl_ops novatek_pinctrl_ops = {
	.get_groups_count = pinctrl_generic_get_group_count,
	.get_group_name = pinctrl_generic_get_group_name,
	.get_group_pins = pinctrl_generic_get_group_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_all,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static const struct novatek_mux_bank *novatek_find_bank(const struct novatek_pinctrl *npctl,
							uint pin)
{
	const struct novatek_pinctrl_package *package = npctl->package;
	uint i;

	for (i = 0; i < package->nbanks; i++) {
		const struct novatek_mux_bank *bank = &package->banks[i];
		uint offset = pin - bank->pin_base;

		if (offset < 32 && (bank->valid_mask & BIT(offset)))
			return bank;
	}

	return NULL;
}

static int novatek_set_mux(struct pinctrl_dev *pctldev, unsigned int selector,
			   unsigned int group_selector)
{
	struct novatek_pinctrl *npctl = pinctrl_dev_get_drvdata(pctldev);
	const struct novatek_pinctrl_soc_data *soc = npctl->soc;
	const struct group_desc *desc = pinctrl_generic_get_group(pctldev, group_selector);
	const struct novatek_pinctrl_group *group;
	ulong flags;
	uint i;
	int ret = 0;

	if (!desc)
		return -EINVAL;
	group = desc->data;
	raw_spin_lock_irqsave(&npctl->lock, flags);
	for (i = 0; i < group->nsettings; i++) {
		const struct novatek_mux_setting *setting = &group->settings[i];
		u32 val;

		val = readl(npctl->top_base + setting->reg);
		val &= ~setting->mask;
		val |= setting->val & setting->mask;
		writel(val, npctl->top_base + setting->reg);
	}

	for (i = 0; i < desc->grp.npins; i++) {
		const struct novatek_mux_bank *bank;
		u32 bits = soc->mux_peripheral;
		u32 mask, val;
		uint bit;

		bank = novatek_find_bank(npctl, group->pins[i]);
		if (!bank) {
			ret = -EINVAL;
			goto out_unlock;
		}

		bit = group->pins[i] - bank->pin_base;
		if (group->gpio_modes && test_bit(i, group->gpio_modes))
			bits = soc->mux_gpio;
		mask = soc->mux_pin_mask << bit;
		val = readl(npctl->top_base + bank->reg);
		val &= ~mask;
		val |= (bits << bit) & mask;
		writel(val, npctl->top_base + bank->reg);
	}

out_unlock:
	raw_spin_unlock_irqrestore(&npctl->lock, flags);

	return ret;
}

static int novatek_gpio_request_enable(struct pinctrl_dev *pctldev,
				       struct pinctrl_gpio_range *range, unsigned int pin)
{
	struct novatek_pinctrl *npctl = pinctrl_dev_get_drvdata(pctldev);
	const struct novatek_pinctrl_soc_data *soc = npctl->soc;
	const struct novatek_mux_bank *bank;
	ulong flags;
	u32 mask, val;
	uint bit;
	int ret = 0;

	raw_spin_lock_irqsave(&npctl->lock, flags);
	bank = novatek_find_bank(npctl, pin);
	if (!bank) {
		ret = -EINVAL;
		goto out_unlock;
	}
	bit = pin - bank->pin_base;
	mask = soc->mux_pin_mask << bit;
	val = readl(npctl->top_base + bank->reg);
	val &= ~mask;
	val |= (soc->mux_gpio << bit) & mask;
	writel(val, npctl->top_base + bank->reg);

out_unlock:
	raw_spin_unlock_irqrestore(&npctl->lock, flags);

	return ret;
}

static const struct pinmux_ops novatek_pinmux_ops = {
	.get_functions_count = pinmux_generic_get_function_count,
	.get_function_name = pinmux_generic_get_function_name,
	.get_function_groups = pinmux_generic_get_function_groups,
	.set_mux = novatek_set_mux,
	.gpio_request_enable = novatek_gpio_request_enable,
	.strict = true,
};

static int novatek_get_power_field(struct novatek_pinctrl *npctl, uint pin,
				   struct novatek_pad_field *field)
{
	const struct novatek_pad_power *power = npctl->soc->power;
	const struct novatek_mux_bank *bank = &power->bank;
	uint offset;

	if (pin < bank->pin_base)
		return -ENOTSUPP;
	offset = pin - bank->pin_base;
	if (offset >= 32 || !(bank->valid_mask & BIT(offset)))
		return -ENOTSUPP;
	field->reg = bank->reg;
	field->mask = power->mask;
	field->shift = 0;

	return 0;
}

static int novatek_pin_config_get(struct pinctrl_dev *pctldev, unsigned int pin,
				  unsigned long *config)
{
	struct novatek_pinctrl *npctl = pinctrl_dev_get_drvdata(pctldev);
	const struct novatek_pinctrl_soc_data *soc = npctl->soc;
	struct novatek_pad_field field;
	enum pin_config_param param = pinconf_to_config_param(*config);
	u32 arg, raw, val;
	int ret;

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
	case PIN_CONFIG_BIAS_PULL_DOWN:
	case PIN_CONFIG_BIAS_PULL_UP:
	case PIN_CONFIG_BIAS_BUS_HOLD:
		ret = soc->get_pull_field(pin, &field);
		if (ret)
			return ret;
		val = readl(npctl->pad_base + field.reg);
		raw = field_get(field.mask, val);
		if ((param == PIN_CONFIG_BIAS_DISABLE && raw != soc->pull_none) ||
		    (param == PIN_CONFIG_BIAS_PULL_DOWN && raw != soc->pull_down) ||
		    (param == PIN_CONFIG_BIAS_PULL_UP && raw != soc->pull_up) ||
		    (param == PIN_CONFIG_BIAS_BUS_HOLD && raw != soc->pull_keeper))
			return -EINVAL;
		arg = param == PIN_CONFIG_BIAS_DISABLE ? 0 : 1;
		break;

	case PIN_CONFIG_DRIVE_STRENGTH:
		ret = soc->get_drive_field(pin, &field);
		if (ret)
			return ret;
		val = readl(npctl->pad_base + field.reg);
		raw = field_get(field.mask, val);
		arg = soc->raw_to_drive(&field, raw);
		if (!arg)
			return -EINVAL;
		break;

	case PIN_CONFIG_POWER_SOURCE:
		ret = novatek_get_power_field(npctl, pin, &field);
		if (ret)
			return ret;
		val = readl(npctl->pad_base + field.reg);
		raw = val & soc->power->read_mask;
		if (raw == soc->power->value_1v8)
			arg = 1800;
		else if (raw == soc->power->value_3v3)
			arg = 3300;
		else
			return -EINVAL;
		break;

	default:
		return -ENOTSUPP;
	}
	*config = pinconf_to_config_packed(param, arg);

	return 0;
}

static int novatek_pin_config_decode(struct novatek_pinctrl *npctl, uint pin, ulong config,
				     struct novatek_pad_field *field, u32 *raw)
{
	const struct novatek_pinctrl_soc_data *soc = npctl->soc;
	enum pin_config_param param = pinconf_to_config_param(config);
	u32 arg = pinconf_to_config_argument(config);
	int ret;

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		*raw = soc->pull_none;
		return soc->get_pull_field(pin, field);

	case PIN_CONFIG_BIAS_PULL_DOWN:
		*raw = soc->pull_down;
		return soc->get_pull_field(pin, field);

	case PIN_CONFIG_BIAS_PULL_UP:
		*raw = soc->pull_up;
		return soc->get_pull_field(pin, field);

	case PIN_CONFIG_BIAS_BUS_HOLD:
		*raw = soc->pull_keeper;
		return soc->get_pull_field(pin, field);

	case PIN_CONFIG_DRIVE_STRENGTH:
		ret = soc->get_drive_field(pin, field);
		if (ret)
			return ret;
		return soc->drive_to_raw(field, arg, raw);

	case PIN_CONFIG_POWER_SOURCE:
		ret = novatek_get_power_field(npctl, pin, field);
		if (ret)
			return ret;
		switch (arg) {
		case 1800:
			*raw = soc->power->value_1v8;
			return 0;
		case 3300:
			*raw = soc->power->value_3v3;
			return 0;
		default:
			return -EINVAL;
		}

	default:
		return -ENOTSUPP;
	}
}

static int novatek_pin_config_set(struct pinctrl_dev *pctldev, unsigned int pin,
				  unsigned long *configs, unsigned int num_configs)
{
	struct novatek_pinctrl *npctl = pinctrl_dev_get_drvdata(pctldev);
	struct novatek_pad_field field;
	ulong flags;
	uint i;
	u32 raw, val;
	int ret;

	for (i = 0; i < num_configs; i++) {
		ret = novatek_pin_config_decode(npctl, pin, configs[i], &field, &raw);
		if (ret)
			return ret;
	}

	for (i = 0; i < num_configs; i++) {
		ret = novatek_pin_config_decode(npctl, pin, configs[i], &field, &raw);
		if (ret)
			return ret;
		raw_spin_lock_irqsave(&npctl->lock, flags);
		val = readl(npctl->pad_base + field.reg);
		val &= ~field.mask;
		val |= pinconf_to_config_param(configs[i]) == PIN_CONFIG_POWER_SOURCE ?
		       raw : field_prep(field.mask, raw);
		writel(val, npctl->pad_base + field.reg);
		raw_spin_unlock_irqrestore(&npctl->lock, flags);
	}

	return 0;
}

static int novatek_pin_config_group_set(struct pinctrl_dev *pctldev, unsigned int selector,
					unsigned long *configs, unsigned int num_configs)
{
	struct novatek_pinctrl *npctl = pinctrl_dev_get_drvdata(pctldev);
	const struct group_desc *group = pinctrl_generic_get_group(pctldev, selector);
	struct novatek_pad_field field;
	uint i, j;
	u32 raw;
	int ret;

	if (!group)
		return -EINVAL;

	for (i = 0; i < group->grp.npins; i++) {
		for (j = 0; j < num_configs; j++) {
			ret = novatek_pin_config_decode(npctl, group->grp.pins[i], configs[j],
							&field, &raw);
			if (ret)
				return ret;
		}
	}

	for (i = 0; i < group->grp.npins; i++) {
		ret = novatek_pin_config_set(pctldev, group->grp.pins[i], configs, num_configs);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct pinconf_ops novatek_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = novatek_pin_config_get,
	.pin_config_set = novatek_pin_config_set,
	.pin_config_group_set = novatek_pin_config_group_set,
};

static int novatek_register_function(struct novatek_pinctrl *npctl,
				     const struct novatek_pinctrl_function *func)
{
	struct pinctrl_dev *pctldev = npctl->pctldev;
	const char **names;
	uint i, ngroups = 0;
	int ret;

	names = devm_kcalloc(pctldev->dev, func->ngroups, sizeof(*names), GFP_KERNEL);
	if (!names)
		return -ENOMEM;

	for (i = 0; i < func->ngroups; i++) {
		const struct novatek_pinctrl_group *group = &func->groups[i];
		uint npins;

		for (npins = 0; npins < group->npins; npins++)
			if (!novatek_find_bank(npctl, group->pins[npins]))
				break;

		if (npins < group->npins - group->optional_last_pin)
			continue;

		ret = pinctrl_generic_add_group(pctldev, group->name, group->pins,
						npins, (void *)group);
		if (ret < 0)
			return ret;

		names[ngroups++] = group->name;
	}

	if (!ngroups)
		return 0;

	ret = pinmux_generic_add_function(pctldev, func->name, names, ngroups, NULL);
	return ret < 0 ? ret : 0;
}

int novatek_pinctrl_probe(struct platform_device *pdev, const struct novatek_pinctrl_soc_data *soc)
{
	const struct novatek_pinctrl_package *package = device_get_match_data(&pdev->dev);
	struct pinctrl_pin_desc *pins;
	struct novatek_pinctrl *npctl;
	uint i;
	int ret;

	if (!package)
		return -EINVAL;

	npctl = devm_kzalloc(&pdev->dev, sizeof(*npctl), GFP_KERNEL);
	if (!npctl)
		return -ENOMEM;

	npctl->top_base = devm_platform_ioremap_resource_byname(pdev, soc->top_resource);
	if (IS_ERR(npctl->top_base))
		return PTR_ERR(npctl->top_base);

	npctl->pad_base = devm_platform_ioremap_resource_byname(pdev, soc->pad_resource);
	if (IS_ERR(npctl->pad_base))
		return PTR_ERR(npctl->pad_base);

	raw_spin_lock_init(&npctl->lock);
	npctl->soc = soc;
	npctl->package = package;

	npctl->desc.name = soc->name;

	npctl->desc.pctlops = &novatek_pinctrl_ops;
	npctl->desc.pmxops = &novatek_pinmux_ops;
	npctl->desc.confops = &novatek_pinconf_ops;

	pins = devm_kcalloc(&pdev->dev, soc->npins, sizeof(*pins), GFP_KERNEL);
	if (!pins)
		return -ENOMEM;

	for (i = 0; i < soc->npins; i++)
		if (novatek_find_bank(npctl, soc->pins[i].number))
			pins[npctl->desc.npins++] = soc->pins[i];

	npctl->desc.pins = pins;
	npctl->desc.owner = pdev->dev.driver->owner;

	ret = devm_pinctrl_register_and_init(&pdev->dev, &npctl->desc, npctl, &npctl->pctldev);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to register pinctrl\n");

	for (i = 0; i < soc->nfunctions; i++) {
		ret = novatek_register_function(npctl, &soc->functions[i]);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "failed to register %s\n",
					     soc->functions[i].name);
	}

	ret = pinctrl_enable(npctl->pctldev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, npctl);

	return 0;
}
