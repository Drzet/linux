// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Willsemi WL2864C seven channel camera LDO
 *
 * LDO1/2 (core, from VIN1): 0.6 V + 12.5 mV * code
 * LDO3-7 (analogue and I/O, from VIN2): 1.2 V + 12.5 mV * code
 *
 * Register layout, ranges and start-up values from Motorola's GPL driver
 * (MotorolaMobilityLLC/motorola-kernel-modules, drivers/regulator/wl2864c,
 * Copyright (C) 2019 Motorola Mobility LLC, author ChengLong). Structure as
 * the WL2866D driver of royka1/diting-ubuntu.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define WL2864C_REG_CHIP_REV		0x00
#define WL2864C_REG_CURRENT_LIMIT	0x01
#define WL2864C_REG_DISCHARGE		0x02
#define WL2864C_REG_LDO1_VOUT		0x03
#define WL2864C_REG_LDO1_LDO2_SEQ	0x0a
#define WL2864C_REG_LDO3_LDO4_SEQ	0x0b
#define WL2864C_REG_LDO5_LDO6_SEQ	0x0c
#define WL2864C_REG_LDO7_SEQ		0x0d
#define WL2864C_REG_ENABLE		0x0e
#define WL2864C_REG_SEQ_STATUS		0x0f

#define WL2864C_NUM_LDOS		7

static const struct regulator_ops wl2864c_ldo_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define WL2864C_LDO(_n, _supply, _min, _codes)				\
	{								\
		.name = "ldo" #_n,					\
		.of_match = of_match_ptr("ldo" #_n),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.supply_name = _supply,					\
		.id = (_n) - 1,						\
		.ops = &wl2864c_ldo_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.min_uV = _min,						\
		.uV_step = 12500,					\
		.n_voltages = _codes,					\
		.vsel_reg = WL2864C_REG_LDO1_VOUT + (_n) - 1,		\
		.vsel_mask = 0xff,					\
		.enable_reg = WL2864C_REG_ENABLE,			\
		.enable_mask = BIT((_n) - 1),				\
		.enable_time = 1000,					\
	}

/* The code counts stop at the ranges of the stock device tree: 1.8 and 4.3 V */
static const struct regulator_desc wl2864c_ldos[WL2864C_NUM_LDOS] = {
	WL2864C_LDO(1, "vin1", 600000, 97),
	WL2864C_LDO(2, "vin1", 600000, 97),
	WL2864C_LDO(3, "vin2", 1200000, 249),
	WL2864C_LDO(4, "vin2", 1200000, 249),
	WL2864C_LDO(5, "vin2", 1200000, 249),
	WL2864C_LDO(6, "vin2", 1200000, 249),
	WL2864C_LDO(7, "vin2", 1200000, 249),
};

static const struct regmap_config wl2864c_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WL2864C_REG_SEQ_STATUS,
};

/* All outputs off first, then no automatic sequencing, as the vendor driver */
static const struct reg_sequence wl2864c_init[] = {
	{ WL2864C_REG_ENABLE, 0x00 },
	{ WL2864C_REG_CURRENT_LIMIT, 0x40 },
	{ WL2864C_REG_DISCHARGE, 0x00 },
	{ WL2864C_REG_LDO1_LDO2_SEQ, 0x00 },
	{ WL2864C_REG_LDO3_LDO4_SEQ, 0x00 },
	{ WL2864C_REG_LDO5_LDO6_SEQ, 0x00 },
	{ WL2864C_REG_LDO7_SEQ, 0x00 },
	{ WL2864C_REG_SEQ_STATUS, 0x00 },
};

static int wl2864c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { .dev = dev };
	struct regulator_dev *rdev;
	struct gpio_desc *gpio;
	unsigned int rev;
	int i, ret;

	gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "failed to get enable GPIO\n");
	fsleep(10 * USEC_PER_MSEC);

	config.regmap = devm_regmap_init_i2c(client, &wl2864c_regmap_config);
	if (IS_ERR(config.regmap))
		return dev_err_probe(dev, PTR_ERR(config.regmap), "failed to init regmap\n");

	ret = regmap_read(config.regmap, WL2864C_REG_CHIP_REV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to access the chip\n");
	dev_info(dev, "WL2864C revision 0x%02x\n", rev);

	ret = regmap_multi_reg_write(config.regmap, wl2864c_init, ARRAY_SIZE(wl2864c_init));
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialise the chip\n");

	for (i = 0; i < WL2864C_NUM_LDOS; i++) {
		rdev = devm_regulator_register(dev, &wl2864c_ldos[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "failed to register %s\n",
					     wl2864c_ldos[i].name);
	}

	i2c_set_clientdata(client, config.regmap);

	return 0;
}

static void wl2864c_shutdown(struct i2c_client *client)
{
	struct regmap *regmap = i2c_get_clientdata(client);

	regmap_write(regmap, WL2864C_REG_ENABLE, 0x00);
}

static const struct of_device_id wl2864c_of_match[] = {
	{ .compatible = "willsemi,wl2864c" },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2864c_of_match);

static struct i2c_driver wl2864c_driver = {
	.driver = {
		.name = "wl2864c-regulator",
		.of_match_table = wl2864c_of_match,
	},
	.probe = wl2864c_probe,
	.shutdown = wl2864c_shutdown,
};
module_i2c_driver(wl2864c_driver);

MODULE_DESCRIPTION("Willsemi WL2864C camera LDO regulator driver");
MODULE_LICENSE("GPL");
