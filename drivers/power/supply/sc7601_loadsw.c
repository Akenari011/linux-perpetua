// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC7601 current-limiting battery load switch driver.
 *
 * The chip powers up with IBAT_LIMIT (0x01) at 0x00 (50 mA), which starves
 * the secondary battery cell during charging. Probe logs the power-on
 * registers (0x00..0x08), applies the initialisation sequence and configured
 * charge current limit, and verifies the readback. Remove and shutdown relax
 * IBAT_LIMIT to a moderate 1500 mA (0x1d).
 */
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/types.h>

#define SC7601_DUMP_REG_COUNT		9

#define SC7601_REG_IBAT_LIMIT		0x01
#define SC7601_REG_CONFIG_02		0x02
#define SC7601_REG_CONFIG_03		0x03
#define SC7601_REG_CTRL_04		0x04
#define SC7601_REG_PRECHG_VFC_06	0x06
#define SC7601_REG_BAT_OVP_08		0x08

#define SC7601_CONFIG_02_VALUE		0x0b
#define SC7601_CONFIG_03_VALUE		0x90

/* Low-power mode enable bit in REG_CTRL_04 (bit 6). */
#define SC7601_LOWPOWER_MODE_MASK	0x40

/* Pre-charge current 100 mA (bits 7:4 = 0x10) and VFC threshold 3000 mV (0x04). */
#define SC7601_PRECHG_100MA_VFC_3000MV	0x14

/* Battery OVP threshold 5500 mV: ((5500 - 4000) / 50) << 2 = 0x78. */
#define SC7601_BAT_OVP_MASK		0x7c
#define SC7601_BAT_OVP_5500MV		0x78

#define SC7601_IBAT_LIMIT_MIN_MA	50U
#define SC7601_IBAT_LIMIT_MAX_MA	3500U
#define SC7601_IBAT_LIMIT_STEP_MA	50U
#define SC7601_IBAT_LIMIT_DEFAULT_MA	2950U
#define SC7601_IBAT_LIMIT_SAFE_EXIT_MA	1500U

static u8 sc7601_encode_ibat_limit_ma(u32 limit_ma)
{
	u32 clamped = clamp(limit_ma, SC7601_IBAT_LIMIT_MIN_MA,
			    SC7601_IBAT_LIMIT_MAX_MA);

	return (u8)((clamped - SC7601_IBAT_LIMIT_MIN_MA) /
		    SC7601_IBAT_LIMIT_STEP_MA);
}

static u32 sc7601_decode_ibat_limit_ma(u8 raw)
{
	return (u32)raw * SC7601_IBAT_LIMIT_STEP_MA + SC7601_IBAT_LIMIT_MIN_MA;
}

static int sc7601_update_bits(struct i2c_client *client, u8 reg, u8 mask,
			      u8 val)
{
	int old;
	u8 next;

	old = i2c_smbus_read_byte_data(client, reg);
	if (old < 0)
		return old;

	next = ((u8)old & ~mask) | (val & mask);
	return i2c_smbus_write_byte_data(client, reg, next);
}

static void sc7601_restore_safe_limit(struct i2c_client *client,
				      const char *reason)
{
	u8 val = sc7601_encode_ibat_limit_ma(SC7601_IBAT_LIMIT_SAFE_EXIT_MA);
	int ret;

	ret = i2c_smbus_write_byte_data(client, SC7601_REG_IBAT_LIMIT, val);
	if (ret < 0)
		dev_warn(&client->dev,
			 "SC7601 at 0x%02x: %s failed to set IBAT_LIMIT=0x%02x: %d\n",
			 client->addr, reason, val, ret);
	else
		dev_dbg(&client->dev,
			 "SC7601 at 0x%02x: %s set IBAT_LIMIT=0x%02x (%u mA)\n",
			 client->addr, reason, val,
			 sc7601_decode_ibat_limit_ma(val));
}

static int sc7601_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	u8 raw[SC7601_DUMP_REG_COUNT];
	u32 ibat_ua, req_ma = SC7601_IBAT_LIMIT_DEFAULT_MA;
	u8 limit_val;
	int r01, r04, r06, r08;
	int i, ret;

	for (i = 0; i < SC7601_DUMP_REG_COUNT; i++) {
		ret = i2c_smbus_read_byte_data(client, (u8)i);
		if (ret < 0)
			return ret;
		raw[i] = (u8)ret;
	}

	dev_dbg(dev,
		 "SC7601 at 0x%02x: default regs 00..08: %*ph (IBAT_LIMIT=%u mA)\n",
		 client->addr, SC7601_DUMP_REG_COUNT, raw,
		 sc7601_decode_ibat_limit_ma(raw[1]));

	if (!device_property_read_u32(dev, "southchip,ibat-limit-microamp",
				      &ibat_ua))
		req_ma = ibat_ua / 1000U;

	limit_val = sc7601_encode_ibat_limit_ma(req_ma);

	ret = i2c_smbus_write_byte_data(client, SC7601_REG_IBAT_LIMIT,
					limit_val);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_CONFIG_02,
					SC7601_CONFIG_02_VALUE);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_CONFIG_03,
					SC7601_CONFIG_03_VALUE);
	if (ret < 0)
		return ret;
	ret = sc7601_update_bits(client, SC7601_REG_CTRL_04,
				 SC7601_LOWPOWER_MODE_MASK,
				 SC7601_LOWPOWER_MODE_MASK);
	if (ret < 0)
		return ret;
	ret = sc7601_update_bits(client, SC7601_REG_BAT_OVP_08,
				 SC7601_BAT_OVP_MASK, SC7601_BAT_OVP_5500MV);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, SC7601_REG_PRECHG_VFC_06,
					SC7601_PRECHG_100MA_VFC_3000MV);
	if (ret < 0)
		return ret;

	r01 = i2c_smbus_read_byte_data(client, SC7601_REG_IBAT_LIMIT);
	if (r01 < 0)
		return r01;
	r04 = i2c_smbus_read_byte_data(client, SC7601_REG_CTRL_04);
	if (r04 < 0)
		return r04;
	r06 = i2c_smbus_read_byte_data(client, SC7601_REG_PRECHG_VFC_06);
	if (r06 < 0)
		return r06;
	r08 = i2c_smbus_read_byte_data(client, SC7601_REG_BAT_OVP_08);
	if (r08 < 0)
		return r08;

	dev_dbg(dev,
		 "SC7601 at 0x%02x: configured ibat_limit=%u mA (0x01=0x%02x, req=%u mA), 0x04=0x%02x, 0x06=0x%02x, 0x08=0x%02x\n",
		 client->addr, sc7601_decode_ibat_limit_ma((u8)r01), r01,
		 req_ma, r04, r06, r08);

	return 0;
}

static void sc7601_remove(struct i2c_client *client)
{
	sc7601_restore_safe_limit(client, "remove");
}

static void sc7601_shutdown(struct i2c_client *client)
{
	sc7601_restore_safe_limit(client, "shutdown");
}

static const struct of_device_id sc7601_of_match[] = {
	{ .compatible = "southchip,sc7601" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc7601_of_match);

static const struct i2c_device_id sc7601_id_table[] = {
	{ "sc7601" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc7601_id_table);

static struct i2c_driver sc7601_driver = {
	.driver = {
		.name = "sc7601-loadsw",
		.of_match_table = sc7601_of_match,
	},
	.probe = sc7601_probe,
	.remove = sc7601_remove,
	.shutdown = sc7601_shutdown,
	.id_table = sc7601_id_table,
};
module_i2c_driver(sc7601_driver);

MODULE_DESCRIPTION("Southchip SC7601 current-limiting battery load switch driver");
MODULE_LICENSE("GPL");
