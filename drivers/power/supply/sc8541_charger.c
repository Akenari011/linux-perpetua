// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC8541 dual 2:1 switched-capacitor charge pump driver.
 *
 * Probe programs the hardware protection thresholds, watchdog state, OVP gate,
 * and 2:1 mode with direct charging left disabled, then logs an initial ADC
 * telemetry snapshot.
 *
 * On the master instance (nodes without "southchip,slave-mode"), probe arms a
 * one-second delayed work loop implementing 2:1 USB PD PPS direct charging on
 * top of the coordination helpers exported by xiaomi_mca_chg. When a slave
 * SC8541 instance is present, the master brings it online in parallel for
 * higher PPS power (up to 67W MiPPS) and steps back cleanly to single-pump
 * mode during CV taper before handing off to the main buck charger.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/power/sc8541.h>
#include <linux/power/xiaomi_mca_chg.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define SC8541_REG_DEVICE_ID		0x22
#define SC8541_DEVICE_ID		0x41

#define SC8541_REG_VBAT_OVP		0x00
#define SC8541_REG_VBAT_OVP_ALARM	0x01
#define SC8541_REG_02			0x02
#define SC8541_REG_03			0x03
#define SC8541_REG_05			0x05
#define SC8541_REG_BUS_OVP		0x06
#define SC8541_REG_07			0x07
#define SC8541_REG_BUS_OCP		0x08
#define SC8541_REG_0A			0x0a
#define SC8541_REG_0B			0x0b
#define SC8541_REG_0C			0x0c
#define SC8541_REG_0D			0x0d
#define SC8541_REG_USB_OVP		0x0e
#define SC8541_REG_CHARGE_CTRL		0x0f
#define SC8541_REG_WDT_CTRL		0x10
#define SC8541_REG_11			0x11
#define SC8541_REG_12			0x12
#define SC8541_REG_13			0x13
#define SC8541_REG_14			0x14
#define SC8541_REG_16			0x16
#define SC8541_REG_1C			0x1c
#define SC8541_REG_20			0x20
#define SC8541_REG_21			0x21
#define SC8541_REG_ADC_CTRL		0x23
#define SC8541_REG_24			0x24

#define SC8541_REG_IBUS_ADC_H		0x25
#define SC8541_REG_IBUS_ADC_L		0x26
#define SC8541_REG_VBUS_ADC_H		0x27
#define SC8541_REG_VBUS_ADC_L		0x28
#define SC8541_REG_VAC1_ADC_H		0x29
#define SC8541_REG_VAC1_ADC_L		0x2a
#define SC8541_REG_VAC2_ADC_H		0x2b
#define SC8541_REG_VAC2_ADC_L		0x2c
#define SC8541_REG_VOUT_ADC_H		0x2d
#define SC8541_REG_VOUT_ADC_L		0x2e
#define SC8541_REG_VBAT_ADC_H		0x2f
#define SC8541_REG_VBAT_ADC_L		0x30
#define SC8541_REG_IBAT_ADC_H		0x31
#define SC8541_REG_IBAT_ADC_L		0x32
#define SC8541_REG_TSBUS_ADC_H		0x33
#define SC8541_REG_TSBUS_ADC_L		0x34
#define SC8541_REG_TSBAT_ADC_H		0x35
#define SC8541_REG_TSBAT_ADC_L		0x36
#define SC8541_REG_TDIE_ADC_H		0x37
#define SC8541_REG_TDIE_ADC_L		0x38
#define SC8541_REG_OVPGATE_CTRL		0x40
#define SC8541_REG_41			0x41

#define SC8541_REG_FAULT_15		0x15
#define SC8541_REG_FAULT_17		0x17
#define SC8541_REG_FAULT_18		0x18
#define SC8541_REG_FAULT_19		0x19
#define SC8541_REG_FAULT_1A		0x1a
#define SC8541_REG_FAULT_1B		0x1b
#define SC8541_REG_FAULT_1D		0x1d
#define SC8541_REG_FAULT_1E		0x1e

#define SC8541_CHARGE_ENABLE		0x10
#define SC8541_CHARGE_PUMP_ENABLE	0x80
#define SC8541_ADC_ENABLE		0x80
#define SC8541_OVPGATE_MANUAL_EN	0x40
#define SC8541_OVPGATE_EN		0x20
#define SC8541_BUSUCP_DISABLE		0x80
#define SC8541_VBUS_ERRORHI		0x10
#define SC8541_VBUS_ERRORLO		0x08

/*
 * Fatal fault masks:
 * 0x18: bit7=VBAT_OVP | bit4=IBAT_OCP | bit1=VBUS_OVP (ignore VBAT_OVP_ALARM).
 * 0x19: bit7=IBUS_OCP | bit5=IBUS_UCP_FALL.
 */
#define SC8541_FAULT_18_MASK		0x92
#define SC8541_FAULT_19_MASK		0xa0

#define SC8541_POLL_INTERVAL_MS		1000U
#define SC8541_IDLE_POLL_INTERVAL_MS	30000U
#define SC8541_TELEMETRY_TICKS		5U
#define SC8541_ADC_SETTLE_MS		300U
#define SC8541_OPEN_PATH_SETTLE_MS	100U
#define SC8541_RESTART_COOLDOWN_TICKS	5U
#define SC8541_SELF_STOP_MAX_RETRIES	3U
#define SC8541_SELF_STOP_BACKOFF_STEP_S	15U
#define SC8541_SELF_STOP_BACKOFF_MAX_TICKS	60U
#define SC8541_STABLE_TICKS		30U
#define SC8541_SLAVE_RETRY_TICKS	5U
#define SC8541_BUSUCP_ENABLE_IBUS_MA	600U
#define SC8541_DUAL_MIN_TARGET_MA	2500U
#define SC8541_DUAL_MASTER_MIN_IBUS_MA	1800U
#define SC8541_SLAVE_ENABLE_WAIT_MS	150U
#define SC8541_OPEN_PATH_CURRENT_MA	2000U
#define SC8541_VBUS_TUNE_STEP_MV	40U
#define SC8541_VBUS_TUNE_FLOOR_MV	6800U
#define SC8541_VBUS_TUNE_ATTEMPTS	10U
#define SC8541_VBUS_TUNE_SETTLE_MS	200U
#define SC8541_OPEN_PATH_ATTEMPTS	10U
#define SC8541_OPEN_PATH_BUSUCP_RETRY	5U
#define SC8541_OPEN_PATH_WAIT_MS	300U
#define SC8541_OPEN_PATH_STEP_MV	40U
#define SC8541_OPEN_PATH_RETRY_MS	200U
#define SC8541_VBUS_WINDOW_LOW_MV	120U
#define SC8541_VBUS_WINDOW_HIGH_MV	280U

#define SC8541_TARGET_IBUS_MIN_MA	1500U
#define SC8541_TARGET_IBUS_MAX_MA	6200U
#define SC8541_PPS_REQ_SINGLE_MAX_MA	3500U
#define SC8541_PPS_REQ_DUAL_MAX_MA	6200U
#define SC8541_PPS_MIN_VOLTAGE_MV	9000U
#define SC8541_PPS_MIN_CURRENT_MA	2000U
#define SC8541_PPS_LOOP_FLOOR_MV	7000U
#define SC8541_PPS_CEIL_MV		10800U
#define SC8541_PPS_STEP_MV		20U
#define SC8541_PPS_START_OFFSET_MV	200U
#define SC8541_PPS_LOOP_STEP_MV		40U
#define SC8541_PPS_LOOP_FAST_STEP_MV	60U
#define SC8541_PPS_LOOP_FAST_ERR_MA	800U

/* Cell voltage (mV), weighted SOC (%), and temperature (0.1 C) limits. */
#define SC8541_CELL_VBAT_MIN_MV		3300U
#define SC8541_CELL_VBAT_SLOW_RAMP_MV	4550U
#define SC8541_CELL_VBAT_DUAL_ENTER_MV	4445U
#define SC8541_CELL_VBAT_DUAL_EXIT_MV	4555U
#define SC8541_CELL_VBAT_CV_HOLD_MV	4573U
#define SC8541_CELL_VBAT_CV_TAPER_MV	4578U
#define SC8541_CELL_VBAT_CV_FAST_MV	4584U
#define SC8541_CELL_VBAT_COOL_TAPER_MV	4545U
#define SC8541_CELL_VBAT_MAX_MV		4575U
#define SC8541_CELL_VBAT_STOP_MV	4595U
#define SC8541_CELL_VBAT_HARD_STOP_MV	4615U

#define SC8541_ADC_VBAT_SLOW_RAMP_MV	4665U
#define SC8541_ADC_VBAT_CV_HOLD_MV	4700U
#define SC8541_ADC_VBAT_CV_TAPER_MV	4715U
#define SC8541_ADC_VBAT_CV_FAST_MV	4730U
#define SC8541_ADC_VBAT_HARD_STOP_MV	4780U
#define SC8541_OVP_GUARD_TICKS		3U

#define SC8541_CELL_SOC_START_MAX	100
#define SC8541_CELL_SOC_MAX		100
#define SC8541_TAPER_RECHARGE_SOC	97
#define SC8541_TAPER_RECHARGE_VBAT_MV	4420U
#define SC8541_CELL_TEMP_MIN		130
#define SC8541_CELL_TEMP_COOL_MAX	180
#define SC8541_CELL_TEMP_WARM_LOW	230
#define SC8541_CELL_TEMP_MAX		450

#define SC8541_TAPER_MIN_IBUS_MA	220U
#define SC8541_TAPER_LOW_IBUS_TICKS	5U
#define SC8541_ZERO_IBUS_MA		100U
#define SC8541_ZERO_IBUS_TICKS		5U

#define SC8541_VBUS_MIN_MV		6500U
#define SC8541_VBUS_MAX_MV		11500U
#define SC8541_TDIE_SOFT_LIMIT_C	82U
#define SC8541_TDIE_MAX_C		90U

struct sc8541_field_update {
	u8 reg;
	u8 mask;
	u8 val;
};

static const struct sc8541_field_update sc8541_safety_limits[] = {
	/* 0x0F: clear REG_RST (bit 7) and CHARGE_ENABLE (bit 4). */
	{ SC8541_REG_CHARGE_CTRL, SC8541_CHARGE_PUMP_ENABLE | SC8541_CHARGE_ENABLE, 0x00 },
	/* 0x10: disable watchdog timer (bit 2 = 1). */
	{ SC8541_REG_WDT_CTRL, 0x04, 0x04 },
	/* 0x23/0x24: continuous ADC mode (bit 6 = 0), enable all channels. */
	{ SC8541_REG_ADC_CTRL, 0x43, 0x00 },
	{ SC8541_REG_24, 0x7f, 0x00 },
	/* 0x00: Vbat OVP = 4950 mV -> (4950 - 3840) / 10 = 0x6f. */
	{ SC8541_REG_VBAT_OVP, 0xff, 0x6f },
	/* 0x01: Vbat OVP alarm = 4600 mV -> (4600 - 3840) / 10 = 0x4c. */
	{ SC8541_REG_VBAT_OVP_ALARM, 0xff, 0x4c },
	{ SC8541_REG_02, 0xff, 0xd0 },
	{ SC8541_REG_03, 0xff, 0xc4 },
	/* 0x05: clear bit 7 (enable BUSUCP). */
	{ SC8541_REG_05, SC8541_BUSUCP_DISABLE, 0x00 },
	/* 0x06: Bus OVP = 13000 mV -> (13000 - 7000) / 50 = 0x78. */
	{ SC8541_REG_BUS_OVP, 0xff, 0x78 },
	{ SC8541_REG_07, 0xff, 0xa2 },
	/* 0x08: Bus OCP = 4000 mA -> (4000 - 1000) / 250 = 0x0c in bits 4:0. */
	{ SC8541_REG_BUS_OCP, 0x80, 0x00 },
	{ SC8541_REG_BUS_OCP, 0x1f, 0x0c },
	{ SC8541_REG_0A, 0x0c, 0x0c },
	{ SC8541_REG_0B, 0xff, 0x82 },
	{ SC8541_REG_0C, 0xff, 0x00 },
	{ SC8541_REG_0D, 0xff, 0x00 },
	/* 0x0E: USB OVP = 14000 mV -> 0x60 in bits 7:5. */
	{ SC8541_REG_USB_OVP, 0xe0, 0x60 },
	{ SC8541_REG_11, 0x0c, 0x0c },
	{ SC8541_REG_11, 0x70, 0x70 },
	{ SC8541_REG_12, 0x80, 0x80 },
	{ SC8541_REG_20, 0x20, 0x20 },
	/* 0x0F: clear bit 3 -> 2:1 charge-pump mode. */
	{ SC8541_REG_CHARGE_CTRL, 0x08, 0x00 },
};

struct sc8541_telemetry {
	u32 vbus_mv;
	u32 ibus_ma;
	u32 vbat_mv;
	u32 ibat_ma;
	u16 tdie_c;
};

struct sc8541_pps_status {
	u32 min_mv;
	u32 max_mv;
	u32 max_ma;
	u32 vbus_uv;
	int t_min;
	int t_max;
};

struct sc8541_cells {
	u32 vbat_min_mv;
	u32 vbat_max_mv;
	int soc_max;
};

struct sc8541_admission {
	struct sc8541_pps_status pps;
	struct sc8541_cells cells;
};

struct sc8541_data {
	struct i2c_client *client;
	struct delayed_work work;
	struct notifier_block psy_nb;
	struct mutex lock;

	bool is_slave;
	bool enable_dual;
	u32 target_ibus_ma;

	bool psy_nb_reg;
	bool suspended;
	bool stopped;
	bool started;
	bool active;
	bool busucp_enabled;
	bool slave_active;
	bool slave_busucp_enabled;
	u32 slave_cooldown_ticks;
	u32 taper_low_ibus_ticks;
	u32 zero_ibus_ticks;
	bool taper_handoff_done;
	bool self_stop_latched;
	u32 self_stop_count;
	u32 stable_ticks;
	u32 ovp_guard_ticks;
	u32 v_req_mv;
	u32 ticks;
	u32 cooldown_ticks;
	const char *last_idle_reason;
};

static struct i2c_driver sc8541_driver;
static DEFINE_MUTEX(sc8541_slave_lock);
static struct i2c_client *sc8541_slave_client;

static void sc8541_register_slave(struct i2c_client *client)
{
	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client)
		put_device(&sc8541_slave_client->dev);
	get_device(&client->dev);
	sc8541_slave_client = client;
	mutex_unlock(&sc8541_slave_lock);
}

static void sc8541_unregister_slave(struct i2c_client *client)
{
	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client == client) {
		put_device(&sc8541_slave_client->dev);
		sc8541_slave_client = NULL;
	}
	mutex_unlock(&sc8541_slave_lock);
}

static struct i2c_client *sc8541_get_slave(void)
{
	struct i2c_client *slave = NULL;

	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client) {
		get_device(&sc8541_slave_client->dev);
		slave = sc8541_slave_client;
	}
	mutex_unlock(&sc8541_slave_lock);

	return slave;
}

static int sc8541_read_u8(struct i2c_client *client, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int sc8541_update_bits(struct i2c_client *client, u8 reg, u8 mask,
			      u8 val)
{
	u8 old, next;
	int ret;

	ret = sc8541_read_u8(client, reg, &old);
	if (ret)
		return ret;
	next = (old & ~mask) | (val & mask);
	return i2c_smbus_write_byte_data(client, reg, next);
}

static int sc8541_set_bits(struct i2c_client *client, u8 reg, u8 bits)
{
	return sc8541_update_bits(client, reg, bits, bits);
}

static int sc8541_clear_bits(struct i2c_client *client, u8 reg, u8 bits)
{
	return sc8541_update_bits(client, reg, bits, 0);
}

static int sc8541_set_ovpgate(struct i2c_client *client, bool enable)
{
	u8 val;
	int ret;

	ret = sc8541_set_bits(client, SC8541_REG_OVPGATE_CTRL,
			      SC8541_OVPGATE_MANUAL_EN);
	if (ret)
		return ret;

	if (enable)
		ret = sc8541_set_bits(client, SC8541_REG_OVPGATE_CTRL,
				      SC8541_OVPGATE_EN);
	else
		ret = sc8541_clear_bits(client, SC8541_REG_OVPGATE_CTRL,
					SC8541_OVPGATE_EN);
	if (ret)
		return ret;

	ret = sc8541_read_u8(client, SC8541_REG_OVPGATE_CTRL, &val);
	if (ret)
		return ret;

	if (!!(val & SC8541_OVPGATE_EN) != enable) {
		dev_warn(&client->dev,
			 "SC8541: OVPGATE readback mismatch: 0x40=0x%02x, expected=%d\n",
			 val, enable);
		return -EIO;
	}

	return 0;
}

/**
 * sc8541_ext_set_ovpgate - toggle a bound SC8541's OVPGATE under its locks
 * @client: I2C client resolved from the companion device's DT phandle
 * @enable: true to close USB-IN path (normal charging), false to isolate
 */
int sc8541_ext_set_ovpgate(struct i2c_client *client, bool enable)
{
	struct sc8541_data *data;
	int ret;

	if (!client)
		return -EINVAL;

	device_lock(&client->dev);
	if (client->dev.driver != &sc8541_driver.driver) {
		device_unlock(&client->dev);
		return -ENODEV;
	}
	data = i2c_get_clientdata(client);
	if (!data) {
		device_unlock(&client->dev);
		return -ENODEV;
	}
	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped)) {
		mutex_unlock(&data->lock);
		device_unlock(&client->dev);
		return -ESHUTDOWN;
	}
	if (data->active) {
		mutex_unlock(&data->lock);
		device_unlock(&client->dev);
		return -EBUSY;
	}
	ret = sc8541_set_ovpgate(client, enable);
	mutex_unlock(&data->lock);
	device_unlock(&client->dev);

	return ret;
}
EXPORT_SYMBOL_GPL(sc8541_ext_set_ovpgate);

static int sc8541_program_safety_limits(struct i2c_client *client)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(sc8541_safety_limits); i++) {
		const struct sc8541_field_update *u = &sc8541_safety_limits[i];

		ret = sc8541_update_bits(client, u->reg, u->mask, u->val);
		if (ret)
			return ret;
	}

	/*
	 * Open OVPGATE right after safety thresholds are programmed: it sits
	 * in series between USB-IN and the main buck charger.
	 */
	return sc8541_set_ovpgate(client, true);
}

static int sc8541_read_adc(struct i2c_client *client, u8 hi_reg, u8 lo_reg,
			   u16 *out)
{
	u8 hi, lo;
	int ret;

	ret = sc8541_read_u8(client, hi_reg, &hi);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, lo_reg, &lo);
	if (ret)
		return ret;

	*out = ((u16)hi << 8) | lo;
	return 0;
}

static int sc8541_read_telemetry(struct i2c_client *client,
				 struct sc8541_telemetry *tel)
{
	u16 vbus, ibus, vbat, ibat, tdie;
	int ret;

	ret = sc8541_read_adc(client, SC8541_REG_VBUS_ADC_H,
			      SC8541_REG_VBUS_ADC_L, &vbus);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_IBUS_ADC_H,
			      SC8541_REG_IBUS_ADC_L, &ibus);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_VBAT_ADC_H,
			      SC8541_REG_VBAT_ADC_L, &vbat);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_IBAT_ADC_H,
			      SC8541_REG_IBAT_ADC_L, &ibat);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_TDIE_ADC_H,
			      SC8541_REG_TDIE_ADC_L, &tdie);
	if (ret)
		return ret;

	tel->vbus_mv = (u32)vbus * 375U / 100U;
	tel->ibus_ma = (u32)ibus * 25U / 10U;
	tel->vbat_mv = (u32)vbat * 125U / 100U;
	tel->ibat_ma = (u32)ibat * 3125U / 1000U;
	tel->tdie_c = tdie >> 1;
	return 0;
}

static int sc8541_read_faults(struct i2c_client *client, u8 faults[4])
{
	int ret;

	ret = sc8541_read_u8(client, SC8541_REG_FAULT_15, &faults[0]);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &faults[1]);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, SC8541_REG_FAULT_18, &faults[2]);
	if (ret)
		return ret;
	return sc8541_read_u8(client, SC8541_REG_FAULT_19, &faults[3]);
}

static void sc8541_dump_cp_diagnostics(struct i2c_client *client,
				       u32 v_req_mv, u32 ma)
{
	static const u8 regs[16] = {
		SC8541_REG_FAULT_15, SC8541_REG_FAULT_17, SC8541_REG_FAULT_18,
		SC8541_REG_FAULT_19, SC8541_REG_FAULT_1A, SC8541_REG_FAULT_1B,
		SC8541_REG_05, SC8541_REG_0B, SC8541_REG_CHARGE_CTRL,
		SC8541_REG_WDT_CTRL, SC8541_REG_13, SC8541_REG_14,
		SC8541_REG_16, SC8541_REG_1C, SC8541_REG_21,
		SC8541_REG_OVPGATE_CTRL,
	};
	struct sc8541_telemetry tel = {};
	u8 vals[16];
	u8 low[19];
	u8 r1d = 0xff, r1e = 0xff, r20 = 0xff, r22 = 0xff;
	u8 r23 = 0xff, r24 = 0xff, r41 = 0xff;
	u16 vout_raw = 0, vac1_raw = 0, vac2_raw = 0;
	u16 tsbus_raw = 0, tsbat_raw = 0;
	unsigned int i;

	memset(vals, 0xff, sizeof(vals));
	memset(low, 0xff, sizeof(low));

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		sc8541_read_u8(client, regs[i], &vals[i]);
	sc8541_read_telemetry(client, &tel);
	sc8541_read_adc(client, SC8541_REG_VOUT_ADC_H, SC8541_REG_VOUT_ADC_L,
			&vout_raw);

	dev_warn(&client->dev,
		 "SC8541: CP mismatch: PPS %u mV/%u mA, VBUS=%u VBAT=%u VOUT=%u mV, 15=%02x 17=%02x 18=%02x 19=%02x 1a=%02x 1b=%02x 05=%02x 0b=%02x 0f=%02x 10=%02x 13=%02x 14=%02x 16=%02x 1c=%02x 21=%02x 40=%02x\n",
		 v_req_mv, ma, tel.vbus_mv, tel.vbat_mv,
		 (u32)vout_raw * 125U / 100U,
		 vals[0], vals[1], vals[2], vals[3], vals[4], vals[5],
		 vals[6], vals[7], vals[8], vals[9], vals[10], vals[11],
		 vals[12], vals[13], vals[14], vals[15]);

	for (i = 0; i < ARRAY_SIZE(low); i++)
		sc8541_read_u8(client, (u8)i, &low[i]);
	sc8541_read_u8(client, SC8541_REG_FAULT_1D, &r1d);
	sc8541_read_u8(client, SC8541_REG_FAULT_1E, &r1e);
	sc8541_read_u8(client, SC8541_REG_20, &r20);
	sc8541_read_u8(client, SC8541_REG_DEVICE_ID, &r22);
	sc8541_read_u8(client, SC8541_REG_ADC_CTRL, &r23);
	sc8541_read_u8(client, SC8541_REG_24, &r24);
	sc8541_read_u8(client, SC8541_REG_41, &r41);
	sc8541_read_adc(client, SC8541_REG_VAC1_ADC_H, SC8541_REG_VAC1_ADC_L,
			&vac1_raw);
	sc8541_read_adc(client, SC8541_REG_VAC2_ADC_H, SC8541_REG_VAC2_ADC_L,
			&vac2_raw);
	sc8541_read_adc(client, SC8541_REG_TSBUS_ADC_H, SC8541_REG_TSBUS_ADC_L,
			&tsbus_raw);
	sc8541_read_adc(client, SC8541_REG_TSBAT_ADC_H, SC8541_REG_TSBAT_ADC_L,
			&tsbat_raw);

	dev_warn(&client->dev,
		 "SC8541: regs 00..12: %*ph | 1d=%02x 1e=%02x 20=%02x 22=%02x 23=%02x 24=%02x 41=%02x\n",
		 (int)sizeof(low), low, r1d, r1e, r20, r22, r23, r24, r41);
	dev_warn(&client->dev,
		 "SC8541: extra ADCs: VAC1=%u mV, VAC2=%u mV, TSBUS=0x%04x, TSBAT=0x%04x\n",
		 (u32)vac1_raw * 5U, (u32)vac2_raw * 5U, tsbus_raw, tsbat_raw);
}

static int sc8541_report_telemetry(struct i2c_client *client, u8 id)
{
	struct sc8541_telemetry tel;
	u8 faults[4];
	int ret, f_ret, off_ret;

	ret = sc8541_set_bits(client, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret)
		return ret;

	ret = sc8541_read_telemetry(client, &tel);
	f_ret = sc8541_read_faults(client, faults);
	off_ret = sc8541_clear_bits(client, SC8541_REG_ADC_CTRL,
				    SC8541_ADC_ENABLE);
	if (ret)
		return ret;
	if (f_ret)
		return f_ret;
	if (off_ret)
		return off_ret;

	dev_dbg(&client->dev,
		 "SC8541 at 0x%02x: id=0x%02x, VBUS=%u mV, IBUS=%u mA, VBAT=%u mV, IBAT=%u mA, TDIE=%u C, faults 0x15=0x%02x 0x17=0x%02x 0x18=0x%02x 0x19=0x%02x\n",
		 client->addr, id, tel.vbus_mv, tel.ibus_ma, tel.vbat_mv,
		 tel.ibat_ma, tel.tdie_c, faults[0], faults[1], faults[2],
		 faults[3]);

	return 0;
}

static void sc8541_quiesce(struct i2c_client *client)
{
	int ret;

	ret = sc8541_clear_bits(client, SC8541_REG_CHARGE_CTRL,
				SC8541_CHARGE_ENABLE);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541: failed to disable charge: %d\n", ret);

	ret = sc8541_clear_bits(client, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541: failed to re-enable BUSUCP: %d\n", ret);

	ret = sc8541_clear_bits(client, SC8541_REG_ADC_CTRL,
				SC8541_ADC_ENABLE);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541: failed to disable ADC: %d\n", ret);
}

static u32 sc8541_stage_ibus_cap_ma(u32 vbat_max_mv, int t_min, int t_max,
				    u16 max_tdie_c)
{
	u32 cap;

	if (vbat_max_mv < 4145U)
		cap = 6200U;
	else if (vbat_max_mv < 4245U)
		cap = 5650U;
	else if (vbat_max_mv < 4445U)
		cap = 4950U;
	else if (vbat_max_mv < SC8541_CELL_VBAT_DUAL_EXIT_MV)
		cap = 3250U;
	else if (vbat_max_mv < SC8541_CELL_VBAT_CV_HOLD_MV)
		cap = 2970U;
	else
		cap = 2500U;

	if (t_min < SC8541_CELL_TEMP_COOL_MAX)
		cap = min(cap, 2400U);
	else if (t_min < SC8541_CELL_TEMP_WARM_LOW)
		cap = min(cap, 4450U);

	if (t_max >= 430)
		cap = min(cap, 3200U);
	else if (t_max >= 415)
		cap = min(cap, 4500U);

	if (max_tdie_c >= SC8541_TDIE_SOFT_LIMIT_C)
		cap = min(cap, 3500U);

	return cap;
}

static u32 sc8541_round_down_pps(u32 mv)
{
	return mv - (mv % SC8541_PPS_STEP_MV);
}

static u32 sc8541_sat_sub(u32 a, u32 b)
{
	return a > b ? a - b : 0;
}

static u32 sc8541_near_full_vbat_mv(int t_min)
{
	return t_min < SC8541_CELL_TEMP_COOL_MAX ?
	       SC8541_CELL_VBAT_COOL_TAPER_MV - 10U :
	       SC8541_CELL_VBAT_SLOW_RAMP_MV;
}

static void sc8541_clear_latched_flags(struct i2c_client *client)
{
	static const u8 regs[] = {
		SC8541_REG_FAULT_1A, SC8541_REG_FAULT_1B, SC8541_REG_1C,
		SC8541_REG_FAULT_1D, SC8541_REG_FAULT_1E,
	};
	u8 dummy;
	unsigned int round, i;

	for (round = 0; round < 2; round++) {
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			sc8541_read_u8(client, regs[i], &dummy);
	}
}

static const char *sc8541_check_admission(struct sc8541_admission *adm,
					  bool *idle_backoff, bool *handoff)
{
	int ret;

	*idle_backoff = false;
	*handoff = false;
	ret = xiamca_pps_get_status(&adm->pps.min_mv, &adm->pps.max_mv,
				    &adm->pps.max_ma, &adm->pps.vbus_uv,
				    &adm->pps.t_min, &adm->pps.t_max);
	if (ret == -EALREADY) {
		*idle_backoff = true;
		return "pack full (5V maintenance)";
	}
	if (ret == -ENODEV) {
		*idle_backoff = true;
		return "no PPS charger online";
	}
	if (ret)
		return "xiamca_pps_get_status failed";
	if (adm->pps.max_mv < SC8541_PPS_MIN_VOLTAGE_MV) {
		*idle_backoff = true;
		return "PPS max voltage < 9000 mV";
	}
	if (adm->pps.max_ma < SC8541_PPS_MIN_CURRENT_MA) {
		*idle_backoff = true;
		return "PPS max current < 2000 mA";
	}

	if (xiamca_read_cells(&adm->cells.vbat_min_mv, &adm->cells.vbat_max_mv,
			      &adm->cells.soc_max))
		return "xiamca_read_cells failed";
	if (adm->cells.vbat_min_mv < SC8541_CELL_VBAT_MIN_MV)
		return "vbat_min < 3300 mV";
	if (adm->cells.vbat_max_mv > SC8541_CELL_VBAT_MAX_MV) {
		*idle_backoff = true;
		*handoff = true;
		return "vbat_max > 4575 mV";
	}
	if (adm->cells.vbat_max_mv >= sc8541_near_full_vbat_mv(adm->pps.t_min)) {
		*idle_backoff = true;
		*handoff = true;
		return "vbat_max near full, handoff to main buck";
	}
	if (adm->cells.soc_max >= SC8541_CELL_SOC_START_MAX) {
		*idle_backoff = true;
		*handoff = true;
		return "weighted soc >= 100%";
	}

	if (adm->pps.t_min < SC8541_CELL_TEMP_MIN)
		return "cell temp < 13 C";
	if (adm->pps.t_max > SC8541_CELL_TEMP_MAX)
		return "cell temp > 45 C";

	return NULL;
}

static void sc8541_disable_slave(struct sc8541_data *data,
				 struct i2c_client *slave, const char *reason)
{
	struct device *dev = &data->client->dev;
	bool was_active;
	int ret;

	ret = sc8541_clear_bits(slave, SC8541_REG_CHARGE_CTRL,
				SC8541_CHARGE_ENABLE);
	if (ret)
		dev_warn(dev, "SC8541: slave 0x%02x: failed to disable charge: %d\n",
			 slave->addr, ret);

	ret = sc8541_clear_bits(slave, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret)
		dev_warn(dev, "SC8541: slave 0x%02x: failed to re-enable BUSUCP: %d\n",
			 slave->addr, ret);
	data->slave_busucp_enabled = true;

	ret = sc8541_clear_bits(slave, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret)
		dev_warn(dev, "SC8541: slave 0x%02x: failed to disable ADC: %d\n",
			 slave->addr, ret);

	was_active = data->slave_active;
	data->slave_active = false;
	if (was_active)
		dev_warn(dev, "SC8541: slave 0x%02x stopped: %s\n",
			 slave->addr, reason);
}

static void sc8541_try_enable_slave(struct sc8541_data *data,
				    struct i2c_client *slave)
{
	struct i2c_client *master = data->client;
	struct device *dev = &master->dev;
	const char *fail_msg = NULL;
	u8 r0f, r17;
	int ret;

	ret = sc8541_set_ovpgate(slave, true);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: OVPGATE enable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "OVPGATE enable failed";
		goto out_fail;
	}

	ret = sc8541_set_bits(slave, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: ADC enable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "ADC enable failed";
		goto out_fail;
	}

	ret = sc8541_set_bits(slave, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: BUSUCP disable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "BUSUCP disable failed";
		goto out_fail;
	}
	data->slave_busucp_enabled = false;

	sc8541_clear_latched_flags(slave);

	/*
	 * Temporarily mask BUSUCP on the master pump before closing the slave
	 * path so the instant 50/50 load split cannot trip master BUSUCP.
	 */
	if (!sc8541_set_bits(master, SC8541_REG_05, SC8541_BUSUCP_DISABLE))
		data->busucp_enabled = false;

	ret = sc8541_set_bits(slave, SC8541_REG_CHARGE_CTRL,
			      SC8541_CHARGE_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: CHARGE_ENABLE failed: %d\n",
			 slave->addr, ret);
		fail_msg = "CHARGE_ENABLE failed";
		goto out_fail;
	}
	msleep(SC8541_SLAVE_ENABLE_WAIT_MS);

	ret = sc8541_read_u8(slave, SC8541_REG_CHARGE_CTRL, &r0f);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: 0x0f readback failed: %d\n",
			 slave->addr, ret);
		fail_msg = "0x0f readback failed";
		goto out_fail;
	}
	ret = sc8541_read_u8(slave, SC8541_REG_FAULT_17, &r17);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: 0x17 readback failed: %d\n",
			 slave->addr, ret);
		fail_msg = "0x17 readback failed";
		goto out_fail;
	}

	if (r0f & SC8541_CHARGE_ENABLE) {
		data->slave_active = true;
		data->slave_busucp_enabled = false;
		data->slave_cooldown_ticks = 0;
		dev_dbg(dev,
			 "SC8541: slave 0x%02x joined dual 2:1 mode: 0x0f=0x%02x 0x17=0x%02x\n",
			 slave->addr, r0f, r17);
		return;
	}

	dev_warn(dev,
		 "SC8541: slave 0x%02x enable rejected: 0x0f=0x%02x 0x17=0x%02x\n",
		 slave->addr, r0f, r17);
	fail_msg = "CHARGE_ENABLE readback clear";

out_fail:
	sc8541_disable_slave(data, slave, fail_msg);
	data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	dev_warn(dev,
		 "SC8541: slave 0x%02x enable failed (continuing single-pump): %s\n",
		 slave->addr, fail_msg);
}

static void sc8541_stop_cp(struct sc8541_data *data, const char *reason)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	bool was_active;
	int ret;

	if (data->slave_active) {
		struct i2c_client *slave = sc8541_get_slave();

		if (slave) {
			sc8541_disable_slave(data, slave, reason);
			put_device(&slave->dev);
		} else {
			data->slave_active = false;
			data->slave_busucp_enabled = true;
		}
	}

	ret = sc8541_clear_bits(client, SC8541_REG_CHARGE_CTRL,
				SC8541_CHARGE_ENABLE);
	if (ret)
		dev_warn(dev, "SC8541: failed to disable charge: %d\n", ret);

	ret = sc8541_clear_bits(client, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret)
		dev_warn(dev, "SC8541: failed to re-enable BUSUCP: %d\n", ret);
	data->busucp_enabled = true;

	/* Leave OVPGATE enabled so VBUS remains available to the main buck. */
	ret = sc8541_clear_bits(client, SC8541_REG_ADC_CTRL,
				SC8541_ADC_ENABLE);
	if (ret)
		dev_warn(dev, "SC8541: failed to disable ADC: %d\n", ret);

	ret = xiamca_buck_hold(false);
	if (ret)
		dev_warn(dev, "SC8541: failed to release main buck: %d\n", ret);

	was_active = data->active;
	data->active = false;
	data->slave_cooldown_ticks = 0;
	data->taper_low_ibus_ticks = 0;
	data->zero_ibus_ticks = 0;
	data->ovp_guard_ticks = 0;
	data->v_req_mv = 0;
	data->last_idle_reason = "";
	data->stable_ticks = 0;
	if (data->self_stop_latched || data->taper_handoff_done)
		data->cooldown_ticks = 0;
	else
		data->cooldown_ticks = max(data->cooldown_ticks,
					   SC8541_RESTART_COOLDOWN_TICKS);

	if (was_active && (data->self_stop_latched || !data->taper_handoff_done))
		dev_warn(dev, "SC8541: 2:1 charge pump stopped: %s\n", reason);
	else
		dev_dbg(dev, "SC8541: 2:1 charge pump stopped: %s\n", reason);
}

static const char *sc8541_start_cp(struct sc8541_data *data,
				   const struct sc8541_admission *adm)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	struct sc8541_telemetry tel;
	u8 faults[4], f17;
	u32 hi, v_req, ma, window_low, window_high, target_ma;
	u16 vout_raw = 0;
	bool enabled = false;
	u8 enabled_r0f = 0, enabled_r17 = 0;
	unsigned int attempt, enabled_attempt = 0;
	int ret;

	ret = xiamca_buck_hold(true);
	if (ret) {
		dev_warn(dev, "SC8541: buck hold failed: %d\n", ret);
		sc8541_stop_cp(data, "failed to hold main buck");
		return "failed to hold main buck";
	}

	ret = sc8541_set_ovpgate(client, true);
	if (ret) {
		dev_warn(dev, "SC8541: failed to enable OVPGATE: %d\n", ret);
		sc8541_stop_cp(data, "OVPGATE enable failed");
		return "OVPGATE enable failed";
	}

	ret = sc8541_set_bits(client, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: failed to enable ADC: %d\n", ret);
		sc8541_stop_cp(data, "ADC enable failed");
		return "ADC enable failed";
	}
	msleep(SC8541_OPEN_PATH_SETTLE_MS);

	ret = sc8541_read_telemetry(client, &tel);
	if (ret) {
		dev_warn(dev, "SC8541: ADC read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "ADC read failed during start");
		return "ADC read failed during start";
	}
	if (tel.vbat_mv >= SC8541_ADC_VBAT_SLOW_RAMP_MV) {
		if (adm->cells.vbat_max_mv >= SC8541_TAPER_RECHARGE_VBAT_MV) {
			data->taper_handoff_done = true;
			sc8541_stop_cp(data,
				       "VBAT(adc) >= 4665 mV near full, handoff to main buck");
			return "VBAT(adc) >= 4665 mV near full, handoff to main buck";
		}

		data->self_stop_count++;
		if (data->self_stop_count >= SC8541_SELF_STOP_MAX_RETRIES) {
			data->self_stop_latched = true;
			data->cooldown_ticks = 0;
			dev_warn(dev,
				 "SC8541: VBAT(adc) %u mV diverges from cell %u mV %u times; latching handoff until replug\n",
				 tel.vbat_mv, adm->cells.vbat_max_mv,
				 data->self_stop_count);
		} else {
			data->cooldown_ticks = min(SC8541_SELF_STOP_BACKOFF_STEP_S *
						   (1U << min(data->self_stop_count - 1U, 2U)),
						   SC8541_SELF_STOP_BACKOFF_MAX_TICKS);
		}
		sc8541_stop_cp(data, "VBAT(adc) >= 4665 mV diverges from cell voltage");
		return "VBAT(adc) >= 4665 mV diverges from cell voltage";
	}

	hi = min(adm->pps.max_mv, SC8541_PPS_CEIL_MV);
	v_req = sc8541_round_down_pps(clamp(2U * tel.vbat_mv +
					    SC8541_PPS_START_OFFSET_MV,
					    SC8541_VBUS_TUNE_FLOOR_MV, hi));
	ma = min(adm->pps.max_ma, SC8541_OPEN_PATH_CURRENT_MA);
	ret = xiamca_pps_select(v_req, ma);
	if (ret) {
		dev_warn(dev, "SC8541: initial PPS select (%u mV/%u mA) failed: %d\n",
			 v_req, ma, ret);
		sc8541_stop_cp(data, "initial PPS select failed");
		return "initial PPS select failed";
	}
	msleep(SC8541_ADC_SETTLE_MS);

	ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &f17);
	if (ret) {
		dev_warn(dev, "SC8541: 0x17 read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "0x17 read failed during start");
		return "0x17 read failed during start";
	}

	for (attempt = 0; attempt < SC8541_VBUS_TUNE_ATTEMPTS; attempt++) {
		window_low = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV;
		window_high = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV;
		if (!(f17 & (SC8541_VBUS_ERRORHI | SC8541_VBUS_ERRORLO)) &&
		    tel.vbus_mv >= window_low && tel.vbus_mv <= window_high)
			break;

		if ((f17 & SC8541_VBUS_ERRORHI) || tel.vbus_mv > window_high)
			v_req = sc8541_sat_sub(v_req, SC8541_VBUS_TUNE_STEP_MV);
		else if ((f17 & SC8541_VBUS_ERRORLO) || tel.vbus_mv < window_low)
			v_req += SC8541_VBUS_TUNE_STEP_MV;

		v_req = sc8541_round_down_pps(clamp(v_req,
						    SC8541_VBUS_TUNE_FLOOR_MV,
						    hi));
		ret = xiamca_pps_select(v_req, ma);
		if (ret) {
			dev_warn(dev,
				 "SC8541: PPS select during VBUS tune (%u mV/%u mA) failed: %d\n",
				 v_req, ma, ret);
			sc8541_stop_cp(data, "PPS select during VBUS window tuning failed");
			return "PPS select during VBUS window tuning failed";
		}
		msleep(SC8541_VBUS_TUNE_SETTLE_MS);

		ret = sc8541_read_telemetry(client, &tel);
		if (ret) {
			dev_warn(dev, "SC8541: ADC read failed during VBUS tune: %d\n",
				 ret);
			sc8541_stop_cp(data, "ADC read failed during VBUS window tuning");
			return "ADC read failed during VBUS window tuning";
		}
		ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &f17);
		if (ret) {
			dev_warn(dev, "SC8541: 0x17 read failed during VBUS tune: %d\n",
				 ret);
			sc8541_stop_cp(data, "0x17 read failed during VBUS window tuning");
			return "0x17 read failed during VBUS window tuning";
		}

		dev_dbg(dev,
			 "SC8541: VBUS window tune %u/%u: PPS %u mV, VBUS=%u mV, VBAT=%u mV (window %u..%u mV), 0x17=0x%02x\n",
			 attempt + 1, SC8541_VBUS_TUNE_ATTEMPTS, v_req,
			 tel.vbus_mv, tel.vbat_mv,
			 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV,
			 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV, f17);
	}

	window_low = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV;
	window_high = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV;
	if ((f17 & (SC8541_VBUS_ERRORHI | SC8541_VBUS_ERRORLO)) ||
	    tel.vbus_mv < window_low || tel.vbus_mv > window_high) {
		dev_warn(dev,
			 "SC8541: VBUS window tuning failed after %u attempts: PPS %u mV, VBUS=%u mV, VBAT=%u mV, 0x17=0x%02x\n",
			 SC8541_VBUS_TUNE_ATTEMPTS, v_req, tel.vbus_mv,
			 tel.vbat_mv, f17);
		sc8541_stop_cp(data, "VBUS window tuning failed");
		return "VBUS window tuning failed";
	}

	ret = sc8541_read_faults(client, faults);
	if (ret) {
		dev_warn(dev, "SC8541: fault read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "fault read failed during start");
		return "fault read failed during start";
	}
	if ((faults[2] & SC8541_FAULT_18_MASK) ||
	    (faults[3] & SC8541_FAULT_19_MASK)) {
		dev_warn(dev,
			 "SC8541: fault after OVPGATE enable: 0x17=0x%02x 0x18=0x%02x 0x19=0x%02x\n",
			 faults[1], faults[2], faults[3]);
		sc8541_stop_cp(data, "fault register non-zero before charge enable");
		return "fault register non-zero before charge enable";
	}
	if (tel.tdie_c >= SC8541_TDIE_MAX_C) {
		dev_warn(dev, "SC8541: TDIE %u C >= 90 C before charge enable\n",
			 tel.tdie_c);
		sc8541_stop_cp(data, "TDIE too hot before charge enable");
		return "TDIE too hot before charge enable";
	}
	if (tel.vbus_mv < SC8541_VBUS_MIN_MV || tel.vbus_mv > SC8541_VBUS_MAX_MV) {
		dev_warn(dev,
			 "SC8541: VBUS %u mV outside 6500..11500 mV before charge enable\n",
			 tel.vbus_mv);
		sc8541_stop_cp(data, "VBUS out of range before charge enable");
		return "VBUS out of range before charge enable";
	}

	ret = sc8541_set_bits(client, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret) {
		dev_warn(dev, "SC8541: failed to disable BUSUCP: %d\n", ret);
		sc8541_stop_cp(data, "BUSUCP disable failed");
		return "BUSUCP disable failed";
	}
	data->busucp_enabled = false;

	sc8541_clear_latched_flags(client);

	for (attempt = 0; attempt < SC8541_OPEN_PATH_ATTEMPTS; attempt++) {
		struct sc8541_telemetry fresh;
		u8 r0f, r17;

		if (attempt == SC8541_OPEN_PATH_BUSUCP_RETRY) {
			ret = sc8541_clear_bits(client, SC8541_REG_05,
						SC8541_BUSUCP_DISABLE);
			if (ret) {
				dev_warn(dev,
					 "SC8541: failed to restore BUSUCP for retry %u/%u: %d\n",
					 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS,
					 ret);
				sc8541_stop_cp(data, "BUSUCP restore failed during retry");
				return "BUSUCP restore failed during retry";
			}
			data->busucp_enabled = true;
			dev_dbg(dev,
				 "SC8541: open_path retry %u/%u: restoring BUSUCP (0x05=0x00)\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS);
		}

		ret = sc8541_set_bits(client, SC8541_REG_CHARGE_CTRL,
				      SC8541_CHARGE_ENABLE);
		if (ret) {
			dev_warn(dev,
				 "SC8541: failed to enable charge path (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "charge enable failed");
			return "charge enable failed";
		}
		msleep(SC8541_OPEN_PATH_WAIT_MS);

		ret = sc8541_read_u8(client, SC8541_REG_CHARGE_CTRL, &r0f);
		if (ret) {
			dev_warn(dev,
				 "SC8541: charge enable readback failed (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "charge enable readback failed");
			return "charge enable readback failed";
		}
		ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &r17);
		if (ret) {
			dev_warn(dev,
				 "SC8541: 0x17 readback failed (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "0x17 readback failed");
			return "0x17 readback failed";
		}

		if (!sc8541_read_telemetry(client, &fresh))
			tel = fresh;

		if (r0f & SC8541_CHARGE_ENABLE) {
			enabled = true;
			enabled_r0f = r0f;
			enabled_r17 = r17;
			enabled_attempt = attempt + 1;
			break;
		}

		dev_dbg(dev,
			 "SC8541: open_path retry %u/%u: PPS %u mV, VBUS=%u mV, VBAT=%u mV, 0x0f=0x%02x, 0x17=0x%02x, busucp=%d\n",
			 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, v_req,
			 tel.vbus_mv, tel.vbat_mv, r0f, r17,
			 data->busucp_enabled);

		if (attempt + 1 < SC8541_OPEN_PATH_ATTEMPTS) {
			v_req = sc8541_round_down_pps(clamp(v_req +
							    SC8541_OPEN_PATH_STEP_MV,
							    SC8541_VBUS_TUNE_FLOOR_MV,
							    hi));
			ret = xiamca_pps_select(v_req, ma);
			if (ret) {
				dev_warn(dev,
					 "SC8541: PPS select during open_path retry (%u mV/%u mA) failed: %d\n",
					 v_req, ma, ret);
				sc8541_stop_cp(data,
					       "PPS select during open_path retry failed");
				return "PPS select during open_path retry failed";
			}
			msleep(SC8541_OPEN_PATH_RETRY_MS);
		}
	}

	if (!enabled) {
		dev_warn(dev,
			 "SC8541: charge enable readback mismatch after %u attempts\n",
			 SC8541_OPEN_PATH_ATTEMPTS);
		sc8541_dump_cp_diagnostics(client, v_req, ma);
		sc8541_stop_cp(data, "charge enable readback mismatch");
		return "charge enable readback mismatch";
	}

	sc8541_read_adc(client, SC8541_REG_VOUT_ADC_H, SC8541_REG_VOUT_ADC_L,
			&vout_raw);

	target_ma = min(data->target_ibus_ma,
			min(adm->pps.max_ma, SC8541_PPS_REQ_SINGLE_MAX_MA));

	data->active = true;
	data->taper_low_ibus_ticks = 0;
	data->zero_ibus_ticks = 0;
	data->ovp_guard_ticks = 0;
	data->v_req_mv = v_req;
	data->ticks = 0;
	data->last_idle_reason = "";

	dev_dbg(dev,
		 "SC8541: 2:1 charge pump started (attempt %u/%u): 0x0f=0x%02x 0x17=0x%02x busucp=%d, PPS %u mV/%u mA (range %u..%u mV, max %u mA), VBUS=%u mV (ADSP %u uV), IBUS=%u mA, VBAT(adc)=%u mV, VOUT=%u mV, IBAT=%u mA, TDIE=%u C, cells %u..%u mV, SOC=%d%%, temp %d..%d (0.1C), target IBUS=%u mA\n",
		 enabled_attempt, SC8541_OPEN_PATH_ATTEMPTS, enabled_r0f,
		 enabled_r17, data->busucp_enabled, v_req, ma,
		 adm->pps.min_mv, adm->pps.max_mv, adm->pps.max_ma,
		 tel.vbus_mv, adm->pps.vbus_uv, tel.ibus_ma, tel.vbat_mv,
		 (u32)vout_raw * 125U / 100U, tel.ibat_ma, tel.tdie_c,
		 adm->cells.vbat_min_mv, adm->cells.vbat_max_mv,
		 adm->cells.soc_max, adm->pps.t_min, adm->pps.t_max,
		 target_ma);

	return NULL;
}

static const char *sc8541_active_tick(struct sc8541_data *data)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	struct i2c_client *slave = NULL;
	struct sc8541_pps_status pps;
	struct sc8541_cells cells;
	struct sc8541_telemetry tel, s_tel = {};
	bool have_s_tel = false, in_cv_low_ibus;
	u8 r0f, f18, f19, slave_f18 = 0, slave_f19 = 0;
	u32 pre_stage_cap, stage_cap_ma, pps_ma, target_ma, total_ibus;
	u32 slave_ibus_ma, cv_hold_mv, cv_taper_mv, v_req, pps_hi, step;
	u16 slave_tdie_c, max_tdie_c;

	if (xiamca_pps_get_status(&pps.min_mv, &pps.max_mv, &pps.max_ma,
				  &pps.vbus_uv, &pps.t_min, &pps.t_max))
		return "xiamca_pps_get_status failed";
	if (pps.max_mv < SC8541_PPS_MIN_VOLTAGE_MV)
		return "PPS max voltage < 9000 mV";
	if (pps.max_ma < SC8541_PPS_MIN_CURRENT_MA)
		return "PPS max current < 2000 mA";

	if (xiamca_read_cells(&cells.vbat_min_mv, &cells.vbat_max_mv,
			      &cells.soc_max))
		return "xiamca_read_cells failed";
	if (sc8541_read_telemetry(client, &tel))
		return "ADC read failed";
	if (sc8541_read_u8(client, SC8541_REG_CHARGE_CTRL, &r0f))
		return "reg 0x0f read failed";
	if (sc8541_read_u8(client, SC8541_REG_FAULT_18, &f18))
		return "fault 0x18 read failed";
	if (sc8541_read_u8(client, SC8541_REG_FAULT_19, &f19))
		return "fault 0x19 read failed";

	if (!(r0f & SC8541_CHARGE_ENABLE)) {
		bool near_full = cells.soc_max >= SC8541_CELL_SOC_MAX ||
				 cells.vbat_max_mv >= sc8541_near_full_vbat_mv(pps.t_min) ||
				 (tel.vbat_mv >= SC8541_ADC_VBAT_SLOW_RAMP_MV &&
				  cells.vbat_max_mv >= SC8541_TAPER_RECHARGE_VBAT_MV);

		if (near_full) {
			data->taper_handoff_done = true;
			data->self_stop_count = 0;
			data->self_stop_latched = false;
			return "master converter stopped near full (0x0f clear)";
		}

		data->self_stop_count++;
		if (data->self_stop_count >= SC8541_SELF_STOP_MAX_RETRIES) {
			data->self_stop_latched = true;
			data->cooldown_ticks = 0;
			dev_warn(dev,
				 "SC8541: master stopped switching %u times (soc=%d%%, vbat=%u/%u mV); latching handoff until replug\n",
				 data->self_stop_count, cells.soc_max,
				 cells.vbat_max_mv, tel.vbat_mv);
			return "master converter repeated self-stop, latched to main buck";
		}
		data->cooldown_ticks = min(SC8541_SELF_STOP_BACKOFF_STEP_S *
					   (1U << min(data->self_stop_count - 1U, 2U)),
					   SC8541_SELF_STOP_BACKOFF_MAX_TICKS);
		return "master converter stopped switching (0x0f CHARGE_ENABLE clear)";
	}
	if (cells.vbat_max_mv >= SC8541_CELL_VBAT_HARD_STOP_MV ||
	    tel.vbat_mv >= SC8541_ADC_VBAT_HARD_STOP_MV) {
		if (cells.soc_max > SC8541_TAPER_RECHARGE_SOC)
			data->taper_handoff_done = true;
		return "vbat_max >= 4615 mV hard guard";
	}
	if (cells.vbat_max_mv >= SC8541_CELL_VBAT_STOP_MV) {
		data->ovp_guard_ticks++;
		if (data->ovp_guard_ticks >= SC8541_OVP_GUARD_TICKS) {
			if (cells.soc_max > SC8541_TAPER_RECHARGE_SOC)
				data->taper_handoff_done = true;
			return "vbat_max >= 4595 mV sustained";
		}
	} else {
		data->ovp_guard_ticks = 0;
	}
	if (cells.soc_max >= SC8541_CELL_SOC_MAX) {
		data->taper_handoff_done = true;
		return "weighted soc >= 100%, handoff to 5V maintenance";
	}
	if (pps.t_min < SC8541_CELL_TEMP_MIN)
		return "cell temp < 13 C";
	if (pps.t_max >= SC8541_CELL_TEMP_MAX)
		return "cell temp >= 45 C";
	if (tel.tdie_c >= SC8541_TDIE_MAX_C)
		return "TDIE >= 90 C";
	if ((f18 & SC8541_FAULT_18_MASK) || (f19 & SC8541_FAULT_19_MASK))
		return "fault register non-zero";
	if (tel.vbus_mv < SC8541_VBUS_MIN_MV || tel.vbus_mv > SC8541_VBUS_MAX_MV)
		return "VBUS out of 6500..11500 mV";

	/*
	 * In high-voltage CV taper (>= 4.538 V) as IBUS decays below 780 mA
	 * toward 220 mA (~99% SOC), mask BUSUCP so hardware under-current
	 * protection does not trip prematurely.
	 */
	in_cv_low_ibus = (cells.vbat_max_mv >= SC8541_CELL_VBAT_CV_HOLD_MV - 35U ||
			  tel.vbat_mv >= 4575U) && tel.ibus_ma < 780U;
	if (in_cv_low_ibus && data->busucp_enabled) {
		if (!sc8541_set_bits(client, SC8541_REG_05,
				     SC8541_BUSUCP_DISABLE))
			data->busucp_enabled = false;
	} else if (!in_cv_low_ibus && !data->busucp_enabled &&
		   tel.ibus_ma >= SC8541_BUSUCP_ENABLE_IBUS_MA) {
		if (sc8541_clear_bits(client, SC8541_REG_05,
				      SC8541_BUSUCP_DISABLE))
			return "failed to re-enable BUSUCP";
		data->busucp_enabled = true;
		dev_dbg(dev, "SC8541: BUSUCP re-enabled: IBUS=%u mA >= %u mA\n",
			 tel.ibus_ma, SC8541_BUSUCP_ENABLE_IBUS_MA);
	}

	pre_stage_cap = sc8541_stage_ibus_cap_ma(cells.vbat_max_mv, pps.t_min,
						 pps.t_max, tel.tdie_c);
	slave = sc8541_get_slave();

	if (data->slave_cooldown_ticks > 0)
		data->slave_cooldown_ticks--;

	if (data->slave_active) {
		if (!data->enable_dual) {
			if (slave) {
				sc8541_disable_slave(data, slave,
						     "dual pump disabled");
			} else {
				data->slave_active = false;
				data->slave_busucp_enabled = true;
			}
		} else if (cells.vbat_max_mv >= SC8541_CELL_VBAT_DUAL_EXIT_MV ||
			   tel.vbat_mv >= SC8541_ADC_VBAT_CV_HOLD_MV ||
			   pre_stage_cap <= SC8541_DUAL_MIN_TARGET_MA) {
			if (slave) {
				sc8541_disable_slave(data, slave,
						     "CV taper single-pump stage");
			} else {
				data->slave_active = false;
				data->slave_busucp_enabled = true;
			}
			data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		} else if (slave) {
			u8 sf18, sf19, s0f;
			int sret;

			sret = sc8541_read_telemetry(slave, &s_tel);
			if (!sret)
				sret = sc8541_read_u8(slave, SC8541_REG_FAULT_18,
						      &sf18);
			if (!sret)
				sret = sc8541_read_u8(slave, SC8541_REG_FAULT_19,
						      &sf19);
			if (!sret)
				sret = sc8541_read_u8(slave,
						      SC8541_REG_CHARGE_CTRL,
						      &s0f);
			if (sret) {
				dev_warn(dev,
					 "SC8541: slave 0x%02x telemetry/fault read failed: %d\n",
					 slave->addr, sret);
				sc8541_disable_slave(data, slave,
						     "slave read failed");
				data->slave_cooldown_ticks =
					SC8541_SLAVE_RETRY_TICKS;
			} else if (s_tel.tdie_c >= SC8541_TDIE_MAX_C) {
				sc8541_disable_slave(data, slave,
						     "slave TDIE >= 90 C");
				data->slave_cooldown_ticks =
					SC8541_SLAVE_RETRY_TICKS;
			} else if ((sf18 & SC8541_FAULT_18_MASK) ||
				   (sf19 & SC8541_FAULT_19_MASK)) {
				dev_warn(dev,
					 "SC8541: slave 0x%02x fault: 0x18=0x%02x 0x19=0x%02x\n",
					 slave->addr, sf18, sf19);
				sc8541_disable_slave(data, slave,
						     "slave fault register non-zero");
				data->slave_cooldown_ticks =
					SC8541_SLAVE_RETRY_TICKS;
			} else if (!(s0f & SC8541_CHARGE_ENABLE)) {
				sc8541_disable_slave(data, slave,
						     "slave CHARGE_ENABLE cleared");
				data->slave_cooldown_ticks =
					SC8541_SLAVE_RETRY_TICKS;
			} else {
				if (!data->slave_busucp_enabled &&
				    s_tel.ibus_ma >= SC8541_BUSUCP_ENABLE_IBUS_MA) {
					if (!sc8541_clear_bits(slave, SC8541_REG_05,
							       SC8541_BUSUCP_DISABLE)) {
						data->slave_busucp_enabled = true;
						dev_dbg(dev,
							 "SC8541: slave 0x%02x: BUSUCP re-enabled: IBUS=%u mA >= %u mA\n",
							 slave->addr, s_tel.ibus_ma,
							 SC8541_BUSUCP_ENABLE_IBUS_MA);
					}
				}
				slave_f18 = sf18;
				slave_f19 = sf19;
				have_s_tel = true;
			}
		} else {
			dev_warn(dev,
				 "SC8541: slave disappeared, falling back to single-pump\n");
			data->slave_active = false;
			data->slave_busucp_enabled = true;
		}
	} else if (data->enable_dual && data->slave_cooldown_ticks == 0 &&
		   cells.vbat_max_mv < SC8541_CELL_VBAT_DUAL_ENTER_MV &&
		   tel.vbat_mv < SC8541_ADC_VBAT_CV_HOLD_MV &&
		   tel.ibus_ma >= SC8541_DUAL_MASTER_MIN_IBUS_MA) {
		u32 desired = min(data->target_ibus_ma,
				  min(pps.max_ma, pre_stage_cap));

		if (desired > SC8541_DUAL_MIN_TARGET_MA && slave) {
			sc8541_try_enable_slave(data, slave);
			if (data->slave_active &&
			    !sc8541_read_telemetry(slave, &s_tel))
				have_s_tel = true;
		}
	}

	if (slave)
		put_device(&slave->dev);

	slave_ibus_ma = have_s_tel ? s_tel.ibus_ma : 0;
	slave_tdie_c = have_s_tel ? s_tel.tdie_c : 0;
	max_tdie_c = max(tel.tdie_c, slave_tdie_c);
	stage_cap_ma = sc8541_stage_ibus_cap_ma(cells.vbat_max_mv, pps.t_min,
						pps.t_max, max_tdie_c);

	pps_ma = min(pps.max_ma,
		     data->slave_active ? SC8541_PPS_REQ_DUAL_MAX_MA
					: SC8541_PPS_REQ_SINGLE_MAX_MA);
	target_ma = min(data->target_ibus_ma, min(pps_ma, stage_cap_ma));
	total_ibus = tel.ibus_ma + (data->slave_active ? slave_ibus_ma : 0);

	cv_hold_mv = pps.t_min < SC8541_CELL_TEMP_COOL_MAX ?
		     SC8541_CELL_VBAT_COOL_TAPER_MV - 10U :
		     SC8541_CELL_VBAT_CV_HOLD_MV;
	cv_taper_mv = pps.t_min < SC8541_CELL_TEMP_COOL_MAX ?
		      SC8541_CELL_VBAT_COOL_TAPER_MV :
		      SC8541_CELL_VBAT_CV_TAPER_MV;

	if (total_ibus < SC8541_ZERO_IBUS_MA) {
		data->zero_ibus_ticks++;
		if (data->zero_ibus_ticks >= SC8541_ZERO_IBUS_TICKS)
			return "charge pump zero-current stall (<100 mA)";
	} else {
		data->zero_ibus_ticks = 0;
	}

	if ((cells.vbat_max_mv >= cv_hold_mv ||
	     (tel.vbat_mv >= SC8541_ADC_VBAT_CV_HOLD_MV &&
	      cells.vbat_max_mv >= SC8541_TAPER_RECHARGE_VBAT_MV)) &&
	    total_ibus < SC8541_TAPER_MIN_IBUS_MA) {
		data->taper_low_ibus_ticks++;
		if (data->taper_low_ibus_ticks >= SC8541_TAPER_LOW_IBUS_TICKS) {
			data->taper_handoff_done = true;
			return "CV taper complete (<220 mA), handoff to main buck";
		}
	} else {
		data->taper_low_ibus_ticks = 0;
	}

	v_req = data->v_req_mv;
	/*
	 * Lead-compensated CV control: combine zero-latency SC8541 VBAT(adc)
	 * with fuel-gauge cell voltage and pace final approach to +20 mV/s.
	 */
	if (cells.vbat_max_mv >= SC8541_CELL_VBAT_CV_FAST_MV ||
	    tel.vbat_mv >= SC8541_ADC_VBAT_CV_FAST_MV) {
		v_req = sc8541_sat_sub(v_req, SC8541_PPS_LOOP_STEP_MV);
	} else if (cells.vbat_max_mv >= cv_taper_mv ||
		   tel.vbat_mv >= SC8541_ADC_VBAT_CV_TAPER_MV) {
		v_req = sc8541_sat_sub(v_req, SC8541_PPS_STEP_MV);
	} else if (cells.vbat_max_mv >= cv_hold_mv ||
		   tel.vbat_mv >= SC8541_ADC_VBAT_CV_HOLD_MV) {
		if (total_ibus > target_ma)
			v_req = sc8541_sat_sub(v_req, SC8541_PPS_STEP_MV);
	} else if (total_ibus < target_ma) {
		if (cells.vbat_max_mv >= SC8541_CELL_VBAT_SLOW_RAMP_MV ||
		    tel.vbat_mv >= SC8541_ADC_VBAT_SLOW_RAMP_MV) {
			v_req += SC8541_PPS_STEP_MV;
		} else {
			step = (target_ma - total_ibus > SC8541_PPS_LOOP_FAST_ERR_MA) ?
			       SC8541_PPS_LOOP_FAST_STEP_MV :
			       SC8541_PPS_LOOP_STEP_MV;
			v_req += step;
		}
	} else if (total_ibus > target_ma) {
		step = (total_ibus - target_ma > SC8541_PPS_LOOP_FAST_ERR_MA) ?
		       SC8541_PPS_LOOP_FAST_STEP_MV :
		       SC8541_PPS_LOOP_STEP_MV;
		v_req = sc8541_sat_sub(v_req, step);
	}

	pps_hi = min(pps.max_mv, SC8541_PPS_CEIL_MV);
	v_req = sc8541_round_down_pps(clamp(v_req, SC8541_PPS_LOOP_FLOOR_MV,
					    pps_hi));
	data->v_req_mv = v_req;

	if (xiamca_pps_select(v_req, pps_ma))
		return "xiamca_pps_select failed";

	if (data->stable_ticks < SC8541_STABLE_TICKS) {
		data->stable_ticks++;
		if (data->stable_ticks == SC8541_STABLE_TICKS)
			data->self_stop_count = 0;
	}

	if (data->ticks % SC8541_TELEMETRY_TICKS == 0) {
		dev_dbg(dev,
			 "SC8541: CP telemetry: PPS %u mV/%u mA (range %u..%u mV, max %u mA), VBUS=%u mV (ADSP %u uV), IBUS=%u mA (M=%u + S=%u, target %u, stage_cap %u, dual=%d), VBAT(adc)=%u mV, IBAT=%u mA, M_TDIE=%u C / S_TDIE=%u C, cells %u..%u mV, weighted_SOC=%d%%, temp %d..%d (0.1C), faults M 0x18=0x%02x 0x19=0x%02x S 0x18=0x%02x 0x19=0x%02x\n",
			 v_req, pps_ma, pps.min_mv, pps.max_mv, pps.max_ma,
			 tel.vbus_mv, pps.vbus_uv, total_ibus, tel.ibus_ma,
			 data->slave_active ? slave_ibus_ma : 0, target_ma,
			 stage_cap_ma, data->slave_active, tel.vbat_mv,
			 tel.ibat_ma, tel.tdie_c, slave_tdie_c,
			 cells.vbat_min_mv, cells.vbat_max_mv, cells.soc_max,
			 pps.t_min, pps.t_max, f18, f19, slave_f18, slave_f19);
	}

	return NULL;
}

static void sc8541_cp_work(struct work_struct *work)
{
	struct sc8541_data *data = container_of(to_delayed_work(work),
						struct sc8541_data, work);
	struct device *dev = &data->client->dev;
	unsigned int next_ms = SC8541_POLL_INTERVAL_MS;

	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped) || READ_ONCE(data->suspended))
		goto out_unlock;

	if (data->active) {
		const char *reason = sc8541_active_tick(data);

		if (reason) {
			sc8541_stop_cp(data, reason);
			if (data->taper_handoff_done || data->self_stop_latched)
				next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
		}
	} else if (data->cooldown_ticks > 0) {
		data->cooldown_ticks--;
	} else {
		if (data->taper_handoff_done || data->self_stop_latched) {
			struct sc8541_pps_status pps;
			struct sc8541_cells cells;
			int pps_ret;

			pps_ret = xiamca_pps_get_status(&pps.min_mv,
							&pps.max_mv,
							&pps.max_ma,
							&pps.vbus_uv,
							&pps.t_min,
							&pps.t_max);
			if (pps_ret == -ENODEV) {
				data->taper_handoff_done = false;
				data->self_stop_latched = false;
				data->self_stop_count = 0;
			} else if (pps_ret == 0 &&
				   data->taper_handoff_done &&
				   !data->self_stop_latched &&
				   !xiamca_read_cells(&cells.vbat_min_mv,
						      &cells.vbat_max_mv,
						      &cells.soc_max)) {
				u32 rearm_vbat_mv =
					sc8541_near_full_vbat_mv(pps.t_min) - 20U;

				if ((cells.soc_max <= SC8541_TAPER_RECHARGE_SOC &&
				     cells.vbat_max_mv < rearm_vbat_mv) ||
				    (cells.soc_max < SC8541_CELL_SOC_MAX &&
				     cells.vbat_max_mv < SC8541_TAPER_RECHARGE_VBAT_MV))
					data->taper_handoff_done = false;
			}
		}

		if (data->taper_handoff_done || data->self_stop_latched) {
			const char *reason = data->self_stop_latched ?
				"repeated self-stop latched to main buck" :
				"CV taper handed off to main buck";

			if (strcmp(data->last_idle_reason, reason) != 0) {
				dev_dbg(dev,
					"SC8541: waiting to start 2:1 charge pump: %s\n",
					reason);
				data->last_idle_reason = reason;
			}
			next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
		} else {
			struct sc8541_admission adm;
			bool idle_backoff = false, handoff = false;
			const char *reason = sc8541_check_admission(&adm,
								    &idle_backoff,
								    &handoff);

			if (!reason) {
				reason = sc8541_start_cp(data, &adm);
				if (reason) {
					data->last_idle_reason = reason;
					if (data->taper_handoff_done ||
					    data->self_stop_latched)
						next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
				}
			} else {
				if (handoff)
					data->taper_handoff_done = true;
				if (strcmp(data->last_idle_reason, reason) != 0) {
					dev_dbg(dev,
						"SC8541: waiting to start 2:1 charge pump: %s\n",
						reason);
					data->last_idle_reason = reason;
				}
				if (idle_backoff)
					next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
			}
		}
	}

	data->ticks++;

	if (!READ_ONCE(data->stopped) && !READ_ONCE(data->suspended))
		schedule_delayed_work(&data->work, msecs_to_jiffies(next_ms));

out_unlock:
	mutex_unlock(&data->lock);
}

static int sc8541_psy_notifier_cb(struct notifier_block *nb,
				  unsigned long action, void *ptr)
{
	struct sc8541_data *data = container_of(nb, struct sc8541_data, psy_nb);
	struct power_supply *psy = ptr;

	if (action == PSY_EVENT_PROP_CHANGED && psy && psy->desc &&
	    psy->desc->name && !strcmp(psy->desc->name, "xiaomi-mca-usb") &&
	    !READ_ONCE(data->stopped) && !READ_ONCE(data->suspended))
		mod_delayed_work(system_percpu_wq, &data->work, msecs_to_jiffies(200));

	return NOTIFY_OK;
}

static void sc8541_teardown(struct i2c_client *client, const char *reason)
{
	struct sc8541_data *data = i2c_get_clientdata(client);
	bool started, psy_nb_reg;

	mutex_lock(&data->lock);
	WRITE_ONCE(data->stopped, true);
	started = data->started;
	psy_nb_reg = data->psy_nb_reg;
	data->psy_nb_reg = false;
	mutex_unlock(&data->lock);

	if (psy_nb_reg)
		power_supply_unreg_notifier(&data->psy_nb);
	if (started)
		cancel_delayed_work_sync(&data->work);

	mutex_lock(&data->lock);
	data->started = false;
	if (data->is_slave)
		sc8541_unregister_slave(client);
	if (data->active)
		sc8541_stop_cp(data, reason);
	else
		sc8541_quiesce(client);
	mutex_unlock(&data->lock);
}

static int sc8541_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc8541_data *data;
	u32 target_ua;
	u8 id;
	int ret;

	ret = sc8541_read_u8(client, SC8541_REG_DEVICE_ID, &id);
	if (ret)
		return ret;
	if (id != SC8541_DEVICE_ID) {
		dev_err(dev, "SC8541: unexpected device id 0x%02x at 0x%02x\n",
			id, client->addr);
		return -ENODEV;
	}

	ret = sc8541_program_safety_limits(client);
	if (ret)
		return ret;

	ret = sc8541_report_telemetry(client, id);
	if (ret)
		return ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	data->is_slave = device_property_read_bool(dev, "southchip,slave-mode");
	data->enable_dual = !device_property_read_bool(dev,
						       "southchip,disable-dual-pump");
	data->target_ibus_ma = SC8541_TARGET_IBUS_MAX_MA;
	if (!device_property_read_u32(dev, "southchip,target-ibus-microamp",
				      &target_ua))
		data->target_ibus_ma = clamp(target_ua / 1000U,
					     SC8541_TARGET_IBUS_MIN_MA,
					     SC8541_TARGET_IBUS_MAX_MA);
	data->busucp_enabled = true;
	data->slave_busucp_enabled = true;
	data->last_idle_reason = "";

	mutex_init(&data->lock);
	INIT_DELAYED_WORK(&data->work, sc8541_cp_work);
	i2c_set_clientdata(client, data);

	if (data->is_slave) {
		sc8541_register_slave(client);
		dev_info(dev,
			 "SC8541 at 0x%02x: registered as slave pump for dual 2:1 mode\n",
			 client->addr);
	} else {
		data->psy_nb.notifier_call = sc8541_psy_notifier_cb;
		ret = power_supply_reg_notifier(&data->psy_nb);
		if (ret)
			dev_warn(dev, "SC8541: failed to register psy notifier: %d\n",
				 ret);
		else
			data->psy_nb_reg = true;
		mutex_lock(&data->lock);
		data->started = true;
		schedule_delayed_work(&data->work,
				      msecs_to_jiffies(SC8541_POLL_INTERVAL_MS));
		mutex_unlock(&data->lock);
		dev_info(dev,
			 "SC8541 at 0x%02x: 2:1 charge pump loop armed (dual=%d, target_ibus=%u mA)\n",
			 client->addr, data->enable_dual, data->target_ibus_ma);
	}

	return 0;
}

static void sc8541_remove(struct i2c_client *client)
{
	sc8541_teardown(client, "remove");
}

static void sc8541_shutdown(struct i2c_client *client)
{
	sc8541_teardown(client, "shutdown");
}

static int sc8541_suspend(struct device *dev)
{
	struct sc8541_data *data = dev_get_drvdata(dev);

	if (data->is_slave)
		return 0;

	WRITE_ONCE(data->suspended, true);
	cancel_delayed_work_sync(&data->work);
	mutex_lock(&data->lock);
	if (data->active)
		sc8541_stop_cp(data, "system suspend");
	mutex_unlock(&data->lock);
	return 0;
}

static int sc8541_resume(struct device *dev)
{
	struct sc8541_data *data = dev_get_drvdata(dev);

	if (data->is_slave)
		return 0;

	WRITE_ONCE(data->suspended, false);
	mutex_lock(&data->lock);
	if (data->started && !READ_ONCE(data->stopped))
		schedule_delayed_work(&data->work,
				      msecs_to_jiffies(SC8541_POLL_INTERVAL_MS));
	mutex_unlock(&data->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc8541_pm_ops, sc8541_suspend, sc8541_resume);

static const struct of_device_id sc8541_of_match[] = {
	{ .compatible = "southchip,sc8541" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8541_of_match);

static const struct i2c_device_id sc8541_id_table[] = {
	{ "sc8541" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc8541_id_table);

static struct i2c_driver sc8541_driver = {
	.driver = {
		.name = "sc8541-charger",
		.of_match_table = sc8541_of_match,
		.pm = pm_sleep_ptr(&sc8541_pm_ops),
	},
	.probe = sc8541_probe,
	.remove = sc8541_remove,
	.shutdown = sc8541_shutdown,
	.id_table = sc8541_id_table,
};
module_i2c_driver(sc8541_driver);

MODULE_DESCRIPTION("Southchip SC8541 dual 2:1 charge pump driver");
MODULE_LICENSE("GPL");
