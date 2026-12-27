// SPDX-License-Identifier: GPL-2.0-only
//
// Southchip SC8541 charge pump driver (Rust).

//! Rust driver for the Southchip SC8541 dual 2:1 switched capacitor charge pump.
//!
//! Probe reproduces the fixed hardware safety limits the vendor driver writes
//! on a fresh device: protection thresholds, watchdog and 2:1 mode, with
//! direct charging left disabled (`charge_enable = 0`).  It then performs a
//! one-shot ADC readout of VBUS, IBUS, VBAT, IBAT and TDIE and logs the fault
//! registers.
//!
//! By default (`enable_cp=1`), the master pump (`0x6a`) additionally arms a
//! one-second delayed work loop implementing a conservative 2:1 charge pump
//! PPS fast-charge loop on top of the coordination helpers exported by
//! `xiaomi_mca_chg`.  When `enable_dual=1` (the default) and the slave pump
//! (`0x6c`) is registered, the loop brings the slave online in parallel for
//! higher PPS power.  Pass `enable_cp=0` to probe only without enabling
//! direct charging.

use kernel::{
    bindings,
    device::{Core, DeviceContext},
    error::code::{EIO, ENODEV},
    i2c, of,
    prelude::*,
    sync::{aref::ARef, new_mutex, Arc, Mutex},
    time::{delay, msecs_to_jiffies, Delta},
    workqueue::{self, impl_has_delayed_work, new_delayed_work, DelayedWork, WorkItem},
};

/// Device identification register.
const REG_DEVICE_ID: u8 = 0x22;
/// Expected device identification value.
const SC8541_DEVICE_ID: u8 = 0x41;
/// I2C address of the secondary (slave) charge pump.
const SLAVE_PUMP_ADDR: u16 = 0x6c;

/// Register addresses used by the driver.
///
/// The descriptive names follow the function the vendor driver assigns to
/// the register; remaining fixed configuration registers keep their address
/// as the name.
const REG_VBAT_OVP: u8 = 0x00;
const REG_VBAT_OVP_ALARM: u8 = 0x01;
const REG_02: u8 = 0x02;
const REG_03: u8 = 0x03;
const REG_05: u8 = 0x05;
const REG_BUS_OVP: u8 = 0x06;
const REG_07: u8 = 0x07;
const REG_BUS_OCP: u8 = 0x08;
const REG_0A: u8 = 0x0A;
const REG_0B: u8 = 0x0B;
const REG_0C: u8 = 0x0C;
const REG_0D: u8 = 0x0D;
const REG_USB_OVP: u8 = 0x0E;
const REG_CHARGE_CTRL: u8 = 0x0F;
const REG_WDT_CTRL: u8 = 0x10;
const REG_11: u8 = 0x11;
const REG_12: u8 = 0x12;
const REG_13: u8 = 0x13;
const REG_14: u8 = 0x14;
const REG_16: u8 = 0x16;
const REG_1C: u8 = 0x1C;
const REG_20: u8 = 0x20;
const REG_21: u8 = 0x21;
const REG_ADC_CTRL: u8 = 0x23;
const REG_24: u8 = 0x24;

/// IBUS ADC result, high then low byte.
const REG_IBUS_ADC_H: u8 = 0x25;
const REG_IBUS_ADC_L: u8 = 0x26;
/// VBUS ADC result, high then low byte.
const REG_VBUS_ADC_H: u8 = 0x27;
const REG_VBUS_ADC_L: u8 = 0x28;
/// VAC1 ADC result, high then low byte.
const REG_VAC1_ADC_H: u8 = 0x29;
const REG_VAC1_ADC_L: u8 = 0x2A;
/// VAC2 ADC result, high then low byte.
const REG_VAC2_ADC_H: u8 = 0x2B;
const REG_VAC2_ADC_L: u8 = 0x2C;
/// VOUT ADC result, high then low byte.
const REG_VOUT_ADC_H: u8 = 0x2D;
const REG_VOUT_ADC_L: u8 = 0x2E;
/// VBAT ADC result, high then low byte.
const REG_VBAT_ADC_H: u8 = 0x2F;
const REG_VBAT_ADC_L: u8 = 0x30;
/// IBAT ADC result, high then low byte.
const REG_IBAT_ADC_H: u8 = 0x31;
const REG_IBAT_ADC_L: u8 = 0x32;
/// TSBUS ADC result, high then low byte.
const REG_TSBUS_ADC_H: u8 = 0x33;
const REG_TSBUS_ADC_L: u8 = 0x34;
/// TSBAT ADC result, high then low byte.
const REG_TSBAT_ADC_H: u8 = 0x35;
const REG_TSBAT_ADC_L: u8 = 0x36;
/// TDIE ADC result, high then low byte.
const REG_TDIE_ADC_H: u8 = 0x37;
const REG_TDIE_ADC_L: u8 = 0x38;
/// OVPGATE control: bit 6 is the manual enable, bit 5 enables the gate.
const REG_OVPGATE_CTRL: u8 = 0x40;
const REG_41: u8 = 0x41;

/// Fault status registers.
const REG_FAULT_15: u8 = 0x15;
const REG_FAULT_17: u8 = 0x17;
const REG_FAULT_18: u8 = 0x18;
const REG_FAULT_19: u8 = 0x19;
const REG_FAULT_1A: u8 = 0x1a;
const REG_FAULT_1B: u8 = 0x1b;
const REG_FAULT_1D: u8 = 0x1d;
const REG_FAULT_1E: u8 = 0x1e;

/// Charge enable bit of `REG_CHARGE_CTRL` (bit 4).
const CHARGE_ENABLE: u8 = 0x10;
/// Charge pump enable bit of `REG_CHARGE_CTRL` (bit 7).
const CHARGE_PUMP_ENABLE: u8 = 0x80;
/// ADC enable bit of `REG_ADC_CTRL` (bit 7).
const ADC_ENABLE: u8 = 0x80;
/// Manual enable bit of `REG_OVPGATE_CTRL` (bit 6).
const OVPGATE_MANUAL_EN: u8 = 0x40;
/// OVPGATE enable bit of `REG_OVPGATE_CTRL` (bit 5).
const OVPGATE_EN: u8 = 0x20;
/// BUSUCP disable bit of `REG_05` (bit 7): 1 = disable, 0 = enable.
const BUSUCP_DISABLE: u8 = 0x80;
/// VBUS window error flags of `REG_FAULT_17`.
const VBUS_ERRORHI: u8 = 0x10;
const VBUS_ERRORLO: u8 = 0x08;
/// Fatal fault masks matching stock `sc8541_dump_important_regs()`:
/// 0x18: bit7=VBAT_OVP | bit4=IBAT_OCP | bit1=VBUS_OVP (ignore bit6 VBAT_OVP_ALARM).
const FAULT_18_MASK: u8 = 0x92;
/// 0x19: bit7=IBUS_OCP | bit5=IBUS_UCP_FALL.
const FAULT_19_MASK: u8 = 0xA0;

/// Period of the 2:1 charge pump control loop.
const CP_POLL_INTERVAL_MS: u32 = 1000;
/// Number of loop ticks between telemetry log lines.
const CP_TELEMETRY_INTERVAL_TICKS: u32 = 5;
/// Delay after the initial PPS request before conversions are trusted.
const CP_ADC_SETTLE_MS: i64 = 300;
/// Delay after holding the main buck and enabling OVPGATE and the ADC before
/// the pump VBAT conversion is trusted.
const CP_OPEN_PATH_SETTLE_MS: i64 = 100;
/// Cooldown ticks after a stop before another start attempt is allowed.
const CP_RESTART_COOLDOWN_TICKS: u32 = 5;
/// Cooldown ticks after a failed slave start before retrying.
const CP_SLAVE_RETRY_COOLDOWN_TICKS: u32 = 5;
/// IBUS at which BUSUCP is re-enabled after a charge pump start.
const CP_BUSUCP_ENABLE_IBUS_MA: u32 = 600;
/// Minimum target IBUS (mA) above which the slave pump is brought online.
const CP_DUAL_MIN_TARGET_MA: u32 = 2500;
/// Minimum master IBUS (mA) required before closing the slave charge path so
/// load sharing across two pumps (~900+ mA each) cannot trip master BUSUCP.
const CP_DUAL_MASTER_MIN_IBUS_MA: u32 = 1800;
/// Delay after setting CHARGE_ENABLE on the slave before reading back 0x0F/0x17.
const CP_SLAVE_ENABLE_WAIT_MS: i64 = 150;
/// Initial PPS current requested while the main buck is held (the vendor
/// `mca_quick_charge_open_path` requests 2000 mA before closing the path).
const CP_OPEN_PATH_CURRENT_MA: u32 = 2000;
/// VBUS window tuning: step, floor, attempts and settle delay.
const CP_VBUS_TUNE_STEP_MV: u32 = 40;
const CP_VBUS_TUNE_FLOOR_MV: u32 = 6800;
const CP_VBUS_TUNE_ATTEMPTS: u32 = 10;
const CP_VBUS_TUNE_SETTLE_MS: i64 = 200;
/// Vendor `mca_quick_charge_open_path` retry parameters.
const CP_OPEN_PATH_ATTEMPTS: u32 = 10;
const CP_OPEN_PATH_BUSUCP_RETRY_START: u32 = 5;
const CP_OPEN_PATH_ENABLE_WAIT_MS: i64 = 300;
const CP_OPEN_PATH_RETRY_STEP_MV: u32 = 40;
const CP_OPEN_PATH_RETRY_SETTLE_MS: i64 = 200;
/// Target VBUS window above twice the pump VBAT reading.
const CP_VBUS_WINDOW_LOW_MV: u32 = 120;
const CP_VBUS_WINDOW_HIGH_MV: u32 = 280;

/// Runtime clamp for the `target_ibus_ma` module parameter.
const TARGET_IBUS_MIN_MA: u32 = 1500;
const TARGET_IBUS_MAX_MA: u32 = 6200;
/// Maximum PPS current requested from the adapter once the charge path is
/// closed (single pump hardware OCP is 4000 mA; dual parallel pumps share load
/// at ~3100 mA each for 67W Mi Turbo Charge).
const PPS_REQ_SINGLE_MAX_MA: u32 = 3500;
const PPS_REQ_DUAL_MAX_MA: u32 = 6200;
/// PPS capability and voltage limits.
const PPS_MIN_VOLTAGE_MV: u32 = 9000;
const PPS_MIN_CURRENT_MA: u32 = 2000;
const PPS_LOOP_FLOOR_MV: u32 = 7000;
const PPS_CEIL_MV: u32 = 10800;
const PPS_STEP_MV: u32 = 20;
/// Initial PPS voltage headroom above twice the pump VBAT reading.
const PPS_START_OFFSET_MV: u32 = 200;
/// Closed-loop PPS voltage steps and current-error threshold for ramping.
const PPS_LOOP_STEP_MV: u32 = 40;
const PPS_LOOP_FAST_STEP_MV: u32 = 60;
const PPS_LOOP_FAST_ERR_MA: u32 = 800;

/// Cell voltage, state of charge and temperature limits (temperatures are in 0.1 C).
/// Calibrated to stock `MiCode/kernel_devicetree:bixi-v-oss` (`bixi-charger-common.dtsi`):
/// - hardware `bat-ovp-alarm-threshold = <4600>`, `bat-ovp-threshold = <4800>` (SC8541 0x00 = 4950 mV)
/// - stock `ffc_fv = <4580>` (18..48 C), `ffc_volt_para` final target = `4573 mV`
/// - stock `multi_ibus_th = <2000 1700 600>`, `cp_switch_pmic_th = <1460>` (IBAT ~= 750..850 mA IBUS)
const CELL_VBAT_MIN_MV: u32 = 3300;
const CELL_VBAT_SLOW_RAMP_MV: u32 = 4530;
const CELL_VBAT_DUAL_ENTER_MAX_MV: u32 = 4430;
const CELL_VBAT_DUAL_EXIT_MV: u32 = 4548;
const CELL_VBAT_CV_HOLD_MV: u32 = 4555;
const CELL_VBAT_CV_TAPER_MV: u32 = 4568;
const CELL_VBAT_CV_FAST_TAPER_MV: u32 = 4576;
const CELL_VBAT_COOL_CV_TAPER_MV: u32 = 4545;
const CELL_VBAT_MAX_MV: u32 = 4560;
const CELL_VBAT_STOP_MV: u32 = 4586;
const CELL_VBAT_HARD_STOP_MV: u32 = 4605;
const ADC_VBAT_SLOW_RAMP_MV: u32 = 4565;
const ADC_VBAT_CV_HOLD_MV: u32 = 4592;
const ADC_VBAT_CV_TAPER_MV: u32 = 4604;
const ADC_VBAT_CV_FAST_TAPER_MV: u32 = 4616;
const ADC_VBAT_HARD_STOP_MV: u32 = 4660;
const CP_OVP_GUARD_TICKS: u32 = 3;
const CELL_SOC_START_MAX: i32 = 96;
const CELL_SOC_MAX: i32 = 97;
const CELL_TEMP_MIN: i32 = 130;
const CELL_TEMP_COOL_MAX: i32 = 180;
const CELL_TEMP_WARM_LOW: i32 = 230;
const CELL_TEMP_MAX: i32 = 450;

/// Single-pump CV taper handoff threshold to 9V main buck (~760 mA IBAT at ~97% SOC).
const CP_TAPER_MIN_IBUS_MA: u32 = 380;
const CP_TAPER_LOW_IBUS_TICKS: u32 = 3;

/// Pump VBUS and die temperature limits.
const CP_VBUS_MIN_MV: u32 = 6500;
const CP_VBUS_MAX_MV: u32 = 11500;
const CP_TDIE_SOFT_LIMIT_C: u16 = 82;
const CP_TDIE_MAX_C: u16 = 90;

/// Multi-stage FFC step-down IBUS ceiling (mA) matching stock `bixi-charger-common.dtsi`
/// (`ffc_volt_para23_30` / `ffc_volt_para30_40`: 13230 -> 11386 -> 9900 -> 6500 mA IBAT,
/// divided by 2 for 2:1 charge pump IBUS) so 75%..92% SOC sustains ~25..30W on single master pump.
fn compute_stage_ibus_cap_ma(
    vbat_max_mv: u32,
    cell_t_min: i32,
    cell_t_max: i32,
    max_tdie_c: u16,
) -> u32 {
    let mut cap = if vbat_max_mv < 4145 {
        6200
    } else if vbat_max_mv < 4245 {
        5650
    } else if vbat_max_mv < 4445 {
        4950
    } else if vbat_max_mv < CELL_VBAT_DUAL_EXIT_MV {
        3250
    } else if vbat_max_mv < CELL_VBAT_CV_HOLD_MV {
        2500
    } else {
        1900
    };

    // Stock JEITA temperature derating (`normal_volt_para13_18` & `ffc_volt_para18_23` & `40_48`).
    if cell_t_min < CELL_TEMP_COOL_MAX {
        cap = cap.min(2400);
    } else if cell_t_min < CELL_TEMP_WARM_LOW {
        cap = cap.min(4450);
    }

    if cell_t_max >= 430 {
        cap = cap.min(3200);
    } else if cell_t_max >= 415 {
        cap = cap.min(4500);
    }

    if max_tdie_c >= CP_TDIE_SOFT_LIMIT_C {
        cap = cap.min(3500);
    }

    cap
}

/// A read-modify-write update of one register field.
#[derive(Clone, Copy)]
struct FieldUpdate {
    reg: u8,
    mask: u8,
    value: u8,
}

const fn field(reg: u8, mask: u8, value: u8) -> FieldUpdate {
    FieldUpdate { reg, mask, value }
}

/// Hardware safety-limit sequence decoded from the vendor `sc8541.ko`
/// initialisation (`sc8541_init_device()` / `sc8541_set_operation_mode()`).
///
/// Entries are applied in order with [`update_bits`].  A mask of `0xff`
/// replaces the whole register; a smaller mask keeps the other bits.
const SAFETY_LIMITS: [FieldUpdate; 23] = [
    // 0x0F: clear bit 7 (REG_RST) and bit 4 (charge enable).
    field(REG_CHARGE_CTRL, CHARGE_PUMP_ENABLE | CHARGE_ENABLE, 0x00),
    // 0x10: disable watchdog timer (bit 2 = 1), matching sc8541_init_device().
    field(REG_WDT_CTRL, 0x04, 0x04),
    // 0x23/0x24: continuous ADC mode (bit 6 = 0) and enable all ADC channels.
    field(REG_ADC_CTRL, 0x43, 0x00),
    field(REG_24, 0x7F, 0x00),
    // 0x00: Vbat OVP = 4950 mV -> (4950 - 3840) / 10 = 0x6f, bit 7 = 0.
    field(REG_VBAT_OVP, 0xFF, 0x6F),
    // 0x01: Vbat OVP alarm = 4600 mV -> (4600 - 3840) / 10 = 0x4c, bit 7 = 0.
    field(REG_VBAT_OVP_ALARM, 0xFF, 0x4C),
    field(REG_02, 0xFF, 0xD0),
    field(REG_03, 0xFF, 0xC4),
    // 0x05: clear bit 7 (enable BUSUCP).
    field(REG_05, BUSUCP_DISABLE, 0x00),
    // 0x06: Bus OVP = 13000 mV -> (13000 - 7000) / 50 = 0x78.
    field(REG_BUS_OVP, 0xFF, 0x78),
    field(REG_07, 0xFF, 0xA2),
    // 0x08: Bus OCP = 4000 mA -> (4000 - 1000) / 250 = 0x0c in bits 4:0 (preserve bits 6:5).
    field(REG_BUS_OCP, 0x80, 0x00),
    field(REG_BUS_OCP, 0x1F, 0x0C),
    // 0x0A: set bits 3:2.
    field(REG_0A, 0x0C, 0x0C),
    field(REG_0B, 0xFF, 0x82),
    field(REG_0C, 0xFF, 0x00),
    field(REG_0D, 0xFF, 0x00),
    // 0x0E: USB OVP = 14000 mV -> 0x60 in bits 7:5.
    field(REG_USB_OVP, 0xE0, 0x60),
    // 0x11: set bits 3:2 and 6:4, preserving bit 7 and bits 1:0.
    field(REG_11, 0x0C, 0x0C),
    field(REG_11, 0x70, 0x70),
    // 0x12: set bit 7.
    field(REG_12, 0x80, 0x80),
    // 0x20: set bit 5.
    field(REG_20, 0x20, 0x20),
    // 0x0F: clear bit 3 -> 2:1 mode.
    field(REG_CHARGE_CTRL, 0x08, 0x00),
];

/// Read-modify-write `mask` to `value` in one register.
fn update_bits<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    reg: u8,
    mask: u8,
    value: u8,
) -> Result {
    let old = dev.smbus_read_byte_data(reg)?;
    let new = (old & !mask) | (value & mask);
    dev.smbus_write_byte_data(reg, new)
}

fn set_bits<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u8, bits: u8) -> Result {
    update_bits(dev, reg, bits, bits)
}

fn clear_bits<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u8, bits: u8) -> Result {
    update_bits(dev, reg, bits, 0)
}

fn program_safety_limits<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> Result {
    for update in &SAFETY_LIMITS {
        update_bits(dev, update.reg, update.mask, update.value)?;
    }
    // Open OVPGATE right after the safety thresholds are programmed, matching the
    // vendor `sc8541_init_device()`.  OVPGATE is the input isolation switch in
    // series between USB-IN and the PMIH010x main charger; leaving it closed
    // starves the main charger of VBUS.
    set_ovpgate(dev, true)?;
    Ok(())
}

/// Enable or disable OVPGATE following the vendor `sc8541_enable_ovpgate`
/// sequence: set the manual enable bit first, then set or clear the OVPGATE
/// enable bit and verify the readback.
fn set_ovpgate<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, enable: bool) -> Result {
    set_bits(dev, REG_OVPGATE_CTRL, OVPGATE_MANUAL_EN)?;
    if enable {
        set_bits(dev, REG_OVPGATE_CTRL, OVPGATE_EN)?;
    } else {
        clear_bits(dev, REG_OVPGATE_CTRL, OVPGATE_EN)?;
    }

    let value = dev.smbus_read_byte_data(REG_OVPGATE_CTRL)?;
    if (value & OVPGATE_EN != 0) != enable {
        dev_warn!(
            dev.as_ref(),
            "SC8541: OVPGATE readback mismatch: 0x40=0x{:02x}, expected enable={}\n",
            value,
            enable
        );
        return Err(EIO);
    }
    Ok(())
}

/// Decoded ADC measurements.
struct Telemetry {
    vbus_mv: u32,
    ibus_ma: u32,
    vbat_mv: u32,
    ibat_ma: u32,
    tdie_c: u16,
}

fn read_adc<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    high_reg: u8,
    low_reg: u8,
) -> Result<u16> {
    let high = dev.smbus_read_byte_data(high_reg)? as u16;
    let low = dev.smbus_read_byte_data(low_reg)? as u16;

    Ok((high << 8) | low)
}

fn read_telemetry<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> Result<Telemetry> {
    let vbus = read_adc(dev, REG_VBUS_ADC_H, REG_VBUS_ADC_L)?;
    let ibus = read_adc(dev, REG_IBUS_ADC_H, REG_IBUS_ADC_L)?;
    let vbat = read_adc(dev, REG_VBAT_ADC_H, REG_VBAT_ADC_L)?;
    let ibat = read_adc(dev, REG_IBAT_ADC_H, REG_IBAT_ADC_L)?;
    let tdie = read_adc(dev, REG_TDIE_ADC_H, REG_TDIE_ADC_L)?;

    Ok(Telemetry {
        // VBUS: raw * 375 / 100 mV; IBUS: raw * 25 / 10 mA;
        // VBAT: raw * 125 / 100 mV; IBAT: raw * 3125 / 1000 mA;
        // TDIE: raw >> 1 C.
        vbus_mv: u32::from(vbus) * 375 / 100,
        ibus_ma: u32::from(ibus) * 25 / 10,
        vbat_mv: u32::from(vbat) * 125 / 100,
        ibat_ma: u32::from(ibat) * 3125 / 1000,
        tdie_c: tdie >> 1,
    })
}

fn read_faults<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> Result<[u8; 4]> {
    Ok([
        dev.smbus_read_byte_data(REG_FAULT_15)?,
        dev.smbus_read_byte_data(REG_FAULT_17)?,
        dev.smbus_read_byte_data(REG_FAULT_18)?,
        dev.smbus_read_byte_data(REG_FAULT_19)?,
    ])
}

/// Log the registers and telemetry that can gate the 2:1 charge path after a
/// `CHARGE_ENABLE` readback mismatch, so one boot log pinpoints any remaining
/// interlock.
fn dump_cp_diagnostics<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, v_req_mv: u32, ma: u32) {
    let regs = [
        REG_FAULT_15,
        REG_FAULT_17,
        REG_FAULT_18,
        REG_FAULT_19,
        REG_FAULT_1A,
        REG_FAULT_1B,
        REG_05,
        REG_0B,
        REG_CHARGE_CTRL,
        REG_WDT_CTRL,
        REG_13,
        REG_14,
        REG_16,
        REG_1C,
        REG_21,
        REG_OVPGATE_CTRL,
    ];
    let mut vals = [0xffu8; 16];
    for (val, reg) in vals.iter_mut().zip(regs) {
        if let Ok(v) = dev.smbus_read_byte_data(reg) {
            *val = v;
        }
    }
    let telemetry = read_telemetry(dev);
    let (vbus_mv, vbat_mv) = telemetry
        .as_ref()
        .map(|t| (t.vbus_mv, t.vbat_mv))
        .unwrap_or((0, 0));
    let vout_mv = read_adc(dev, REG_VOUT_ADC_H, REG_VOUT_ADC_L)
        .map(|raw| u32::from(raw) * 125 / 100)
        .unwrap_or(0);
    dev_warn!(
        dev.as_ref(),
        "SC8541: CP mismatch state: PPS {} mV / {} mA, VBUS={} mV, VBAT={} mV, VOUT={} mV, 0x15=0x{:02x} 0x17=0x{:02x} 0x18=0x{:02x} 0x19=0x{:02x} 0x1a=0x{:02x} 0x1b=0x{:02x} 0x05=0x{:02x} 0x0b=0x{:02x} 0x0f=0x{:02x} 0x10=0x{:02x} 0x13=0x{:02x} 0x14=0x{:02x} 0x16=0x{:02x} 0x1c=0x{:02x} 0x21=0x{:02x} 0x40=0x{:02x}\n",
        v_req_mv,
        ma,
        vbus_mv,
        vbat_mv,
        vout_mv,
        vals[0],
        vals[1],
        vals[2],
        vals[3],
        vals[4],
        vals[5],
        vals[6],
        vals[7],
        vals[8],
        vals[9],
        vals[10],
        vals[11],
        vals[12],
        vals[13],
        vals[14],
        vals[15],
    );
    let mut low = [0xffu8; 19];
    for (i, slot) in low.iter_mut().enumerate() {
        if let Ok(v) = dev.smbus_read_byte_data(i as u8) {
            *slot = v;
        }
    }
    let r1d = dev.smbus_read_byte_data(REG_FAULT_1D).unwrap_or(0xff);
    let r1e = dev.smbus_read_byte_data(REG_FAULT_1E).unwrap_or(0xff);
    let r20 = dev.smbus_read_byte_data(REG_20).unwrap_or(0xff);
    let r22 = dev.smbus_read_byte_data(REG_DEVICE_ID).unwrap_or(0xff);
    let r23 = dev.smbus_read_byte_data(REG_ADC_CTRL).unwrap_or(0xff);
    let r24 = dev.smbus_read_byte_data(REG_24).unwrap_or(0xff);
    let r41 = dev.smbus_read_byte_data(REG_41).unwrap_or(0xff);
    let vac1_mv = read_adc(dev, REG_VAC1_ADC_H, REG_VAC1_ADC_L)
        .map(|raw| u32::from(raw) * 5)
        .unwrap_or(0);
    let vac2_mv = read_adc(dev, REG_VAC2_ADC_H, REG_VAC2_ADC_L)
        .map(|raw| u32::from(raw) * 5)
        .unwrap_or(0);
    let tsbus_raw = read_adc(dev, REG_TSBUS_ADC_H, REG_TSBUS_ADC_L).unwrap_or(0);
    let tsbat_raw = read_adc(dev, REG_TSBAT_ADC_H, REG_TSBAT_ADC_L).unwrap_or(0);
    dev_warn!(
        dev.as_ref(),
        "SC8541: regs 00..12: {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} | 1d={:02x} 1e={:02x} 20={:02x} 22={:02x} 23={:02x} 24={:02x} 41={:02x}\n",
        low[0], low[1], low[2], low[3], low[4], low[5], low[6], low[7], low[8], low[9],
        low[10], low[11], low[12], low[13], low[14], low[15], low[16], low[17], low[18],
        r1d, r1e, r20, r22, r23, r24, r41,
    );
    dev_warn!(
        dev.as_ref(),
        "SC8541: extra ADCs: VAC1={} mV, VAC2={} mV, TSBUS=0x{:04x} ({}), TSBAT=0x{:04x} ({})\n",
        vac1_mv,
        vac2_mv,
        tsbus_raw,
        tsbus_raw,
        tsbat_raw,
        tsbat_raw,
    );
}

/// Enable the ADC for one readout, log the result and disable it again.
fn report_telemetry<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, id: u8) -> Result {
    set_bits(dev, REG_ADC_CTRL, ADC_ENABLE)?;

    let telemetry = read_telemetry(dev);
    let faults = read_faults(dev);
    // Always switch the ADC back off, even when one of the reads failed.
    let adc_off = clear_bits(dev, REG_ADC_CTRL, ADC_ENABLE);
    let telemetry = telemetry?;
    let faults = faults?;
    adc_off?;

    dev_info!(
        dev.as_ref(),
        "SC8541 at 0x{:02x}: id=0x{:02x}, VBUS={} mV, IBUS={} mA, VBAT={} mV, IBAT={} mA, TDIE={} C, faults 0x15=0x{:02x} 0x17=0x{:02x} 0x18=0x{:02x} 0x19=0x{:02x}\n",
        dev.addr(),
        id,
        telemetry.vbus_mv,
        telemetry.ibus_ma,
        telemetry.vbat_mv,
        telemetry.ibat_ma,
        telemetry.tdie_c,
        faults[0],
        faults[1],
        faults[2],
        faults[3],
    );
    Ok(())
}

/// Put the charger into its safe state: charging off and ADC off.
fn quiesce<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) {
    // 0x0F &= ~0x10: clear the charge enable bit.
    if let Err(err) = clear_bits(dev, REG_CHARGE_CTRL, CHARGE_ENABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to disable charge: {:?}\n",
            err
        );
    }
    // 0x05 &= ~0x80: always leave BUSUCP enabled.
    if let Err(err) = clear_bits(dev, REG_05, BUSUCP_DISABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to re-enable BUSUCP: {:?}\n",
            err
        );
    }
    // 0x23 &= ~0x80: clear the ADC enable bit.
    if let Err(err) = clear_bits(dev, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(dev.as_ref(), "SC8541: failed to disable ADC: {:?}\n", err);
    }
}

kernel::sync::global_lock! {
    // SAFETY: Initialized once in `Sc8541Module::init` before registering the I2C driver.
    unsafe(uninit) static SLAVE_PUMP: Mutex<Option<ARef<i2c::I2cClient>>> = None;
}

fn register_slave(client: ARef<i2c::I2cClient>) {
    let mut slot = SLAVE_PUMP.lock();
    *slot = Some(client);
}

fn unregister_slave(addr: u16) {
    let mut slot = SLAVE_PUMP.lock();
    if matches!(slot.as_ref(), Some(client) if client.addr() == addr) {
        *slot = None;
    }
}

fn get_slave() -> Option<ARef<i2c::I2cClient>> {
    SLAVE_PUMP.lock().as_ref().cloned()
}

// Coordination helpers exported by `xiaomi_mca_chg` (EXPORT_SYMBOL_GPL).
extern "C" {
    fn xiamca_pps_get_status(
        pps_min_mv: *mut u32,
        pps_max_mv: *mut u32,
        pps_max_ma: *mut u32,
        vbus_uv: *mut u32,
        t_min: *mut i32,
        t_max: *mut i32,
    ) -> i32;
    fn xiamca_pps_select(mv: u32, ma: u32) -> i32;
    fn xiamca_buck_hold(hold: bool) -> i32;
    fn xiamca_read_cells(vbat_min_mv: *mut u32, vbat_max_mv: *mut u32, soc_max: *mut i32) -> i32;
}

/// Convert a C-style return value (0 or negative errno) into a [`Result`].
fn check_ret(ret: i32) -> Result {
    if ret == 0 {
        Ok(())
    } else {
        Err(Error::from_errno(if ret < 0 { ret } else { -ret }))
    }
}

struct PpsStatus {
    min_mv: u32,
    max_mv: u32,
    max_ma: u32,
    vbus_uv: u32,
    t_min: i32,
    t_max: i32,
}

fn pps_get_status() -> Result<PpsStatus> {
    let mut min_mv = 0;
    let mut max_mv = 0;
    let mut max_ma = 0;
    let mut vbus_uv = 0;
    let mut t_min = 0;
    let mut t_max = 0;

    // SAFETY: All output pointers are valid, writable and point to distinct local variables.
    // The exported helper only writes through them and may sleep.
    let ret = unsafe {
        xiamca_pps_get_status(
            &mut min_mv,
            &mut max_mv,
            &mut max_ma,
            &mut vbus_uv,
            &mut t_min,
            &mut t_max,
        )
    };
    check_ret(ret)?;

    Ok(PpsStatus {
        min_mv,
        max_mv,
        max_ma,
        vbus_uv,
        t_min,
        t_max,
    })
}

fn pps_select(mv: u32, ma: u32) -> Result {
    // SAFETY: The exported helper only reads its scalar arguments and may sleep.
    let ret = unsafe { xiamca_pps_select(mv, ma) };
    check_ret(ret)
}

fn buck_hold(hold: bool) -> Result {
    // SAFETY: The exported helper only reads its scalar argument and may sleep.
    let ret = unsafe { xiamca_buck_hold(hold) };
    check_ret(ret)
}

struct Cells {
    vbat_min_mv: u32,
    vbat_max_mv: u32,
    soc_max: i32,
}

fn read_cells() -> Result<Cells> {
    let mut vbat_min_mv = 0;
    let mut vbat_max_mv = 0;
    let mut soc_max = 0;

    // SAFETY: All output pointers are valid, writable and point to distinct local variables.
    let ret = unsafe { xiamca_read_cells(&mut vbat_min_mv, &mut vbat_max_mv, &mut soc_max) };
    check_ret(ret)?;

    Ok(Cells {
        vbat_min_mv,
        vbat_max_mv,
        soc_max,
    })
}

/// Loop state protected by the per-device mutex.
struct CpControl {
    /// Set by unbind/shutdown; prevents the loop from running or requeueing.
    stopped: bool,
    /// Whether the periodic work item was ever queued.
    started: bool,
    /// Whether the 2:1 charge pump is currently enabled.
    active: bool,
    /// Whether BUSUCP (`REG_05` bit 7) is currently enabled.
    busucp_enabled: bool,
    /// Whether the secondary (slave) pump is currently enabled in parallel.
    slave_active: bool,
    /// Whether BUSUCP (`REG_05` bit 7) is currently enabled on the slave pump.
    slave_busucp_enabled: bool,
    /// Remaining ticks before another slave start attempt is allowed.
    slave_cooldown_ticks: u32,
    /// Consecutive CV-taper ticks with total IBUS below `CP_TAPER_MIN_IBUS_MA`.
    taper_low_ibus_ticks: u32,
    /// Consecutive ticks with near-zero IBUS (<150 mA) while pump claims active.
    zero_ibus_ticks: u32,
    /// Latched once high-SOC CV taper hands off to 9V main buck until unplug or SOC <= 83%.
    taper_handoff_done: bool,
    /// Consecutive ticks above soft `CELL_VBAT_STOP_MV` while fast-tapering.
    ovp_guard_ticks: u32,
    /// Last requested PPS voltage (mV).
    v_req_mv: u32,
    /// Loop tick counter used to pace telemetry logs.
    ticks: u32,
    /// Remaining ticks before another start attempt is allowed.
    cooldown_ticks: u32,
    /// Last admission failure reason, used to avoid log spam.
    last_idle_reason: &'static str,
}

impl CpControl {
    const fn new() -> Self {
        Self {
            stopped: false,
            started: false,
            active: false,
            busucp_enabled: true,
            slave_active: false,
            slave_busucp_enabled: true,
            slave_cooldown_ticks: 0,
            taper_low_ibus_ticks: 0,
            zero_ibus_ticks: 0,
            taper_handoff_done: false,
            ovp_guard_ticks: 0,
            v_req_mv: 0,
            ticks: 0,
            cooldown_ticks: 0,
            last_idle_reason: "",
        }
    }
}

/// Per-device driver data.  The master pump's `Arc<Sc8541Data>` is also the
/// work item pointer, so the delayed work and teardown share one object
/// without any global I2C pointer.
#[pin_data]
struct Sc8541Data {
    idev: ARef<i2c::I2cClient>,
    #[pin]
    work: DelayedWork<Sc8541Data>,
    #[pin]
    control: Mutex<CpControl>,
}

impl_has_delayed_work! {
    impl HasDelayedWork<Sc8541Data> for Sc8541Data { self.work }
}

impl WorkItem for Sc8541Data {
    type Pointer = Arc<Sc8541Data>;

    fn run(this: Arc<Self>) {
        cp_tick(this);
    }
}

/// Snapshot of the admission inputs.
struct Admission {
    pps: PpsStatus,
    cells: Cells,
}

/// Check every admission condition before allowing the 2:1 charge pump to start.
fn check_admission() -> Result<Admission, &'static str> {
    if module_parameters::enable_cp.value() == 0 {
        return Err("enable_cp=0");
    }

    let pps = pps_get_status().map_err(|_| "xiamca_pps_get_status failed")?;
    if pps.max_mv < PPS_MIN_VOLTAGE_MV {
        return Err("PPS max voltage < 9000 mV");
    }
    if pps.max_ma < PPS_MIN_CURRENT_MA {
        return Err("PPS max current < 2000 mA");
    }

    let cells = read_cells().map_err(|_| "xiamca_read_cells failed")?;
    if cells.vbat_min_mv < CELL_VBAT_MIN_MV {
        return Err("vbat_min < 3300 mV");
    }
    if cells.vbat_max_mv > CELL_VBAT_MAX_MV {
        return Err("vbat_max > 4555 mV");
    }
    if cells.soc_max >= CELL_SOC_START_MAX {
        return Err("weighted soc >= 92%");
    }

    if pps.t_min < CELL_TEMP_MIN {
        return Err("cell temp < 13 C");
    }
    if pps.t_max > CELL_TEMP_MAX {
        return Err("cell temp > 45 C");
    }

    Ok(Admission { pps, cells })
}

/// Round a voltage down to the 20 mV PPS step.
fn round_down_pps_step(mv: u32) -> u32 {
    mv - mv % PPS_STEP_MV
}

/// Clear any latched interrupt flags (0x1A..0x1E, read-to-clear).
fn clear_latched_flags<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) {
    for _ in 0..2 {
        for reg in [
            REG_FAULT_1A,
            REG_FAULT_1B,
            REG_1C,
            REG_FAULT_1D,
            REG_FAULT_1E,
        ] {
            let _ = dev.smbus_read_byte_data(reg);
        }
    }
}

/// Safely disable the slave charge pump without touching OVPGATE.
fn disable_slave<Ctx: DeviceContext>(
    master: &i2c::I2cClient<Ctx>,
    slave: &i2c::I2cClient,
    ctrl: &mut CpControl,
    reason: &str,
) {
    // 0x0F &= ~0x10: disable the slave charge path first.
    if let Err(err) = clear_bits(slave, REG_CHARGE_CTRL, CHARGE_ENABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: failed to disable charge: {:?}\n",
            slave.addr(),
            err
        );
    }
    // 0x05 &= ~0x80: restore BUSUCP on exit.
    if let Err(err) = clear_bits(slave, REG_05, BUSUCP_DISABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: failed to re-enable BUSUCP: {:?}\n",
            slave.addr(),
            err
        );
    }
    ctrl.slave_busucp_enabled = true;
    // Never disable OVPGATE on the slave either.
    // 0x23 &= ~0x80: disable the slave ADC.
    if let Err(err) = clear_bits(slave, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: failed to disable ADC: {:?}\n",
            slave.addr(),
            err
        );
    }

    let was_active = ctrl.slave_active;
    ctrl.slave_active = false;
    if was_active {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x} stopped: {}\n",
            slave.addr(),
            reason
        );
    }
}

/// Smoothly bring the slave pump online in parallel with the active master.
fn try_enable_slave<Ctx: DeviceContext>(
    master: &i2c::I2cClient<Ctx>,
    slave: &i2c::I2cClient,
    ctrl: &mut CpControl,
) {
    let fail = |ctrl: &mut CpControl, msg: &str| {
        disable_slave(master, slave, ctrl, msg);
        ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x} enable failed (continuing single-pump): {}\n",
            slave.addr(),
            msg
        );
    };

    if let Err(err) = set_ovpgate(slave, true) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: OVPGATE enable failed: {:?}\n",
            slave.addr(),
            err
        );
        fail(ctrl, "OVPGATE enable failed");
        return;
    }
    if let Err(err) = set_bits(slave, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: ADC enable failed: {:?}\n",
            slave.addr(),
            err
        );
        fail(ctrl, "ADC enable failed");
        return;
    }
    if let Err(err) = set_bits(slave, REG_05, BUSUCP_DISABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: BUSUCP disable failed: {:?}\n",
            slave.addr(),
            err
        );
        fail(ctrl, "BUSUCP disable failed");
        return;
    }
    ctrl.slave_busucp_enabled = false;

    clear_latched_flags(slave);

    // Temporarily mask BUSUCP on the master pump before closing the slave path
    // so the instant 50/50 load-split step cannot trip master under-current
    // protection; active_tick() re-enables it once master IBUS >= 600 mA.
    if set_bits(master, REG_05, BUSUCP_DISABLE).is_ok() {
        ctrl.busucp_enabled = false;
    }

    if let Err(err) = set_bits(slave, REG_CHARGE_CTRL, CHARGE_ENABLE) {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x}: CHARGE_ENABLE failed: {:?}\n",
            slave.addr(),
            err
        );
        fail(ctrl, "CHARGE_ENABLE failed");
        return;
    }
    delay::fsleep(Delta::from_millis(CP_SLAVE_ENABLE_WAIT_MS));

    let r0f = match slave.smbus_read_byte_data(REG_CHARGE_CTRL) {
        Ok(v) => v,
        Err(err) => {
            dev_warn!(
                master.as_ref(),
                "SC8541: slave 0x{:02x}: 0x0f readback failed: {:?}\n",
                slave.addr(),
                err
            );
            fail(ctrl, "0x0f readback failed");
            return;
        }
    };
    let r17 = match slave.smbus_read_byte_data(REG_FAULT_17) {
        Ok(v) => v,
        Err(err) => {
            dev_warn!(
                master.as_ref(),
                "SC8541: slave 0x{:02x}: 0x17 readback failed: {:?}\n",
                slave.addr(),
                err
            );
            fail(ctrl, "0x17 readback failed");
            return;
        }
    };

    if r0f & CHARGE_ENABLE != 0 {
        ctrl.slave_active = true;
        ctrl.slave_busucp_enabled = false;
        ctrl.slave_cooldown_ticks = 0;
        dev_info!(
            master.as_ref(),
            "SC8541: slave 0x{:02x} joined dual 2:1 mode: 0x0f=0x{:02x} 0x17=0x{:02x}\n",
            slave.addr(),
            r0f,
            r17
        );
    } else {
        dev_warn!(
            master.as_ref(),
            "SC8541: slave 0x{:02x} enable rejected: 0x0f=0x{:02x} 0x17=0x{:02x}\n",
            slave.addr(),
            r0f,
            r17
        );
        fail(ctrl, "CHARGE_ENABLE readback clear");
    }
}

/// Stop the 2:1 charge pump and return the main charger to `xiaomi_mca_chg`.
fn stop_cp<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, ctrl: &mut CpControl, reason: &str) {
    // Always disable the slave pump before the master pump.
    if ctrl.slave_active {
        if let Some(slave) = get_slave() {
            disable_slave(dev, &slave, ctrl, reason);
        } else {
            ctrl.slave_active = false;
            ctrl.slave_busucp_enabled = true;
        }
    }

    // 0x0F &= ~0x10: disable the charge path first.
    if let Err(err) = clear_bits(dev, REG_CHARGE_CTRL, CHARGE_ENABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to disable charge: {:?}\n",
            err
        );
    }
    // 0x05 &= ~0x80: always leave BUSUCP enabled on exit.
    if let Err(err) = clear_bits(dev, REG_05, BUSUCP_DISABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to re-enable BUSUCP: {:?}\n",
            err
        );
    }
    ctrl.busucp_enabled = true;
    // Never disable OVPGATE here: it is the input isolation switch between
    // USB-IN and the PMIH010x main charger, so closing it would cut VBUS to
    // the main charger.  The vendor `mca_strategy_quickchg` exit path leaves
    // OVPGATE enabled as well.
    // 0x23 &= ~0x80: disable the ADC.
    if let Err(err) = clear_bits(dev, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(dev.as_ref(), "SC8541: failed to disable ADC: {:?}\n", err);
    }
    // Release the main buck back to xiaomi_mca_chg.
    if let Err(err) = buck_hold(false) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to release main buck: {:?}\n",
            err
        );
    }

    let was_active = ctrl.active;
    ctrl.active = false;
    ctrl.slave_cooldown_ticks = 0;
    ctrl.taper_low_ibus_ticks = 0;
    ctrl.zero_ibus_ticks = 0;
    ctrl.v_req_mv = 0;
    ctrl.last_idle_reason = "";
    ctrl.cooldown_ticks = CP_RESTART_COOLDOWN_TICKS;

    if was_active {
        dev_warn!(
            dev.as_ref(),
            "SC8541: 2:1 charge pump stopped: {}\n",
            reason
        );
    } else {
        dev_info!(
            dev.as_ref(),
            "SC8541: 2:1 charge pump start rolled back: {}\n",
            reason
        );
    }
}

/// Idle -> Active transition: hold the main buck, enable OVPGATE and the ADC,
/// measure the pump VBAT, negotiate PPS into the 2:1 VBUS window, verify
/// health and finally enable the 2:1 charge path.
fn start_cp<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    ctrl: &mut CpControl,
    adm: &Admission,
) -> Result<(), &'static str> {
    // 1. Hold the main buck so xiaomi_mca_chg leaves the buck alone.
    if let Err(err) = buck_hold(true) {
        dev_warn!(dev.as_ref(), "SC8541: buck hold failed: {:?}\n", err);
        stop_cp(dev, ctrl, "failed to hold main buck");
        return Err("failed to hold main buck");
    }

    // 2. Enable OVPGATE and the ADC, then wait for the conversions to settle.
    //    Sampling after the main buck is held avoids the inflated VBAT seen
    //    while the main charger is still pushing current.
    if let Err(err) = set_ovpgate(dev, true) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to enable OVPGATE: {:?}\n",
            err
        );
        stop_cp(dev, ctrl, "OVPGATE enable failed");
        return Err("OVPGATE enable failed");
    }
    if let Err(err) = set_bits(dev, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(dev.as_ref(), "SC8541: failed to enable ADC: {:?}\n", err);
        stop_cp(dev, ctrl, "ADC enable failed");
        return Err("ADC enable failed");
    }
    delay::fsleep(Delta::from_millis(CP_OPEN_PATH_SETTLE_MS));

    let mut telemetry = match read_telemetry(dev) {
        Ok(telemetry) => telemetry,
        Err(err) => {
            dev_warn!(
                dev.as_ref(),
                "SC8541: ADC read failed during start: {:?}\n",
                err
            );
            stop_cp(dev, ctrl, "ADC read failed during start");
            return Err("ADC read failed during start");
        }
    };

    // 3. Request the initial PPS voltage with 200 mV headroom above 2 * VBAT,
    //    using the pump VBAT, and the vendor open-path 2000 mA current.  The
    //    charge loop raises the current to at most 3500 mA once the charge
    //    path is closed.
    let hi = adm.pps.max_mv.min(PPS_CEIL_MV);
    let mut v_req = round_down_pps_step(
        (2 * telemetry.vbat_mv + PPS_START_OFFSET_MV).clamp(CP_VBUS_TUNE_FLOOR_MV, hi),
    );
    let ma = adm.pps.max_ma.min(CP_OPEN_PATH_CURRENT_MA);
    if let Err(err) = pps_select(v_req, ma) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: initial PPS select ({} mV / {} mA) failed: {:?}\n",
            v_req,
            ma,
            err
        );
        stop_cp(dev, ctrl, "initial PPS select failed");
        return Err("initial PPS select failed");
    }
    delay::fsleep(Delta::from_millis(CP_ADC_SETTLE_MS));

    // 4. Read the VBUS error flags and fine-tune the PPS voltage into the 2:1
    //    VBUS window: (0x17 & 0x18) == 0 and
    //    2 * VBAT + 100 mV <= VBUS <= 2 * VBAT + 420 mV.
    let mut f17 = match dev.smbus_read_byte_data(REG_FAULT_17) {
        Ok(f17) => f17,
        Err(err) => {
            dev_warn!(
                dev.as_ref(),
                "SC8541: 0x17 read failed during start: {:?}\n",
                err
            );
            stop_cp(dev, ctrl, "0x17 read failed during start");
            return Err("0x17 read failed during start");
        }
    };

    for attempt in 0..CP_VBUS_TUNE_ATTEMPTS {
        let window_low = 2 * telemetry.vbat_mv + CP_VBUS_WINDOW_LOW_MV;
        let window_high = 2 * telemetry.vbat_mv + CP_VBUS_WINDOW_HIGH_MV;
        if f17 & (VBUS_ERRORHI | VBUS_ERRORLO) == 0
            && telemetry.vbus_mv >= window_low
            && telemetry.vbus_mv <= window_high
        {
            break;
        }

        if f17 & VBUS_ERRORHI != 0 || telemetry.vbus_mv > window_high {
            v_req = v_req.saturating_sub(CP_VBUS_TUNE_STEP_MV);
        } else if f17 & VBUS_ERRORLO != 0 || telemetry.vbus_mv < window_low {
            v_req = v_req.saturating_add(CP_VBUS_TUNE_STEP_MV);
        }
        v_req = round_down_pps_step(v_req.clamp(CP_VBUS_TUNE_FLOOR_MV, hi));
        if let Err(err) = pps_select(v_req, ma) {
            dev_warn!(
                dev.as_ref(),
                "SC8541: PPS select during VBUS window tuning ({} mV / {} mA) failed: {:?}\n",
                v_req,
                ma,
                err
            );
            stop_cp(dev, ctrl, "PPS select during VBUS window tuning failed");
            return Err("PPS select during VBUS window tuning failed");
        }
        delay::fsleep(Delta::from_millis(CP_VBUS_TUNE_SETTLE_MS));
        telemetry = match read_telemetry(dev) {
            Ok(telemetry) => telemetry,
            Err(err) => {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: ADC read failed during VBUS window tuning: {:?}\n",
                    err
                );
                stop_cp(dev, ctrl, "ADC read failed during VBUS window tuning");
                return Err("ADC read failed during VBUS window tuning");
            }
        };
        f17 = match dev.smbus_read_byte_data(REG_FAULT_17) {
            Ok(f17) => f17,
            Err(err) => {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: 0x17 read failed during VBUS window tuning: {:?}\n",
                    err
                );
                stop_cp(dev, ctrl, "0x17 read failed during VBUS window tuning");
                return Err("0x17 read failed during VBUS window tuning");
            }
        };
        dev_info!(
            dev.as_ref(),
            "SC8541: VBUS window tune {}/{}: PPS {} mV, VBUS={} mV, VBAT={} mV (window {}..{} mV), 0x17=0x{:02x}\n",
            attempt + 1,
            CP_VBUS_TUNE_ATTEMPTS,
            v_req,
            telemetry.vbus_mv,
            telemetry.vbat_mv,
            2 * telemetry.vbat_mv + CP_VBUS_WINDOW_LOW_MV,
            2 * telemetry.vbat_mv + CP_VBUS_WINDOW_HIGH_MV,
            f17
        );
    }
    let window_low = 2 * telemetry.vbat_mv + CP_VBUS_WINDOW_LOW_MV;
    let window_high = 2 * telemetry.vbat_mv + CP_VBUS_WINDOW_HIGH_MV;
    if f17 & (VBUS_ERRORHI | VBUS_ERRORLO) != 0
        || telemetry.vbus_mv < window_low
        || telemetry.vbus_mv > window_high
    {
        dev_warn!(
            dev.as_ref(),
            "SC8541: VBUS window tuning failed after {} attempts: PPS {} mV, VBUS={} mV, VBAT={} mV (window {}..{} mV), 0x17=0x{:02x}\n",
            CP_VBUS_TUNE_ATTEMPTS,
            v_req,
            telemetry.vbus_mv,
            telemetry.vbat_mv,
            window_low,
            window_high,
            f17
        );
        stop_cp(dev, ctrl, "VBUS window tuning failed");
        return Err("VBUS window tuning failed");
    }

    let faults = match read_faults(dev) {
        Ok(faults) => faults,
        Err(err) => {
            dev_warn!(
                dev.as_ref(),
                "SC8541: fault read failed during start: {:?}\n",
                err
            );
            stop_cp(dev, ctrl, "fault read failed during start");
            return Err("fault read failed during start");
        }
    };
    if (faults[2] & FAULT_18_MASK) != 0 || (faults[3] & FAULT_19_MASK) != 0 {
        dev_warn!(
            dev.as_ref(),
            "SC8541: fault after OVPGATE enable: 0x17=0x{:02x} 0x18=0x{:02x} 0x19=0x{:02x}\n",
            faults[1],
            faults[2],
            faults[3]
        );
        stop_cp(dev, ctrl, "fault register non-zero before charge enable");
        return Err("fault register non-zero before charge enable");
    }
    if telemetry.tdie_c >= CP_TDIE_MAX_C {
        dev_warn!(
            dev.as_ref(),
            "SC8541: TDIE {} C >= 90 C before charge enable\n",
            telemetry.tdie_c
        );
        stop_cp(dev, ctrl, "TDIE too hot before charge enable");
        return Err("TDIE too hot before charge enable");
    }
    if !(CP_VBUS_MIN_MV..=CP_VBUS_MAX_MV).contains(&telemetry.vbus_mv) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: VBUS {} mV outside 6500..11500 mV before charge enable\n",
            telemetry.vbus_mv
        );
        stop_cp(dev, ctrl, "VBUS out of range before charge enable");
        return Err("VBUS out of range before charge enable");
    }

    // 5. Temporarily disable BUSUCP (0x05 bit 7 = 1) so the zero-current
    //    start-up transient cannot trip the under-current protection and
    //    clear CHARGE_ENABLE.  active_tick() re-enables it once IBUS >= 600 mA.
    if let Err(err) = set_bits(dev, REG_05, BUSUCP_DISABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to disable BUSUCP: {:?}\n",
            err
        );
        stop_cp(dev, ctrl, "BUSUCP disable failed");
        return Err("BUSUCP disable failed");
    }
    ctrl.busucp_enabled = false;

    // 6. Clear any latched interrupt flags (0x1A..0x1E, read-to-clear) such as
    //    VBUS_ERRORLO_FLAG (0x1C bit 3) latched while VBUS was at 5 V, matching
    //    the stock IRQ handler before enabling the 2:1 charge path.
    clear_latched_flags(dev);

    // 7. Replicate vendor `mca_quick_charge_open_path`: try up to 10 rounds
    //    of setting CHARGE_ENABLE, waiting 300 ms, and reading back 0x0F and
    //    0x17.  Keep BUSUCP disabled (0x05=0x80) for the first 5 rounds, then
    //    restore BUSUCP enabled (0x05=0x00, matching the stock active dump)
    //    for the remaining 5 rounds.  On each failure, step PPS up by 40 mV.
    let mut enabled = false;
    let mut enabled_r0f = 0u8;
    let mut enabled_r17 = 0u8;
    let mut enabled_attempt = 0u32;

    for attempt in 0..CP_OPEN_PATH_ATTEMPTS {
        if attempt == CP_OPEN_PATH_BUSUCP_RETRY_START {
            if let Err(err) = clear_bits(dev, REG_05, BUSUCP_DISABLE) {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: failed to restore BUSUCP for retry {}/{}: {:?}\n",
                    attempt + 1,
                    CP_OPEN_PATH_ATTEMPTS,
                    err
                );
                stop_cp(dev, ctrl, "BUSUCP restore failed during retry");
                return Err("BUSUCP restore failed during retry");
            }
            ctrl.busucp_enabled = true;
            dev_info!(
                dev.as_ref(),
                "SC8541: open_path retry {}/{}: restoring BUSUCP (0x05=0x00)\n",
                attempt + 1,
                CP_OPEN_PATH_ATTEMPTS
            );
        }

        if let Err(err) = set_bits(dev, REG_CHARGE_CTRL, CHARGE_ENABLE) {
            dev_warn!(
                dev.as_ref(),
                "SC8541: failed to enable charge path (attempt {}/{}): {:?}\n",
                attempt + 1,
                CP_OPEN_PATH_ATTEMPTS,
                err
            );
            stop_cp(dev, ctrl, "charge enable failed");
            return Err("charge enable failed");
        }
        delay::fsleep(Delta::from_millis(CP_OPEN_PATH_ENABLE_WAIT_MS));

        let r0f = match dev.smbus_read_byte_data(REG_CHARGE_CTRL) {
            Ok(value) => value,
            Err(err) => {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: charge enable readback failed (attempt {}/{}): {:?}\n",
                    attempt + 1,
                    CP_OPEN_PATH_ATTEMPTS,
                    err
                );
                stop_cp(dev, ctrl, "charge enable readback failed");
                return Err("charge enable readback failed");
            }
        };
        let r17 = match dev.smbus_read_byte_data(REG_FAULT_17) {
            Ok(value) => value,
            Err(err) => {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: 0x17 readback failed (attempt {}/{}): {:?}\n",
                    attempt + 1,
                    CP_OPEN_PATH_ATTEMPTS,
                    err
                );
                stop_cp(dev, ctrl, "0x17 readback failed");
                return Err("0x17 readback failed");
            }
        };

        if let Ok(fresh) = read_telemetry(dev) {
            telemetry = fresh;
        }

        if r0f & CHARGE_ENABLE != 0 {
            enabled = true;
            enabled_r0f = r0f;
            enabled_r17 = r17;
            enabled_attempt = attempt + 1;
            break;
        }

        dev_info!(
            dev.as_ref(),
            "SC8541: open_path retry {}/{}: PPS {} mV, VBUS={} mV, VBAT={} mV, 0x0f=0x{:02x}, 0x17=0x{:02x}, busucp={}\n",
            attempt + 1,
            CP_OPEN_PATH_ATTEMPTS,
            v_req,
            telemetry.vbus_mv,
            telemetry.vbat_mv,
            r0f,
            r17,
            ctrl.busucp_enabled,
        );

        if attempt + 1 < CP_OPEN_PATH_ATTEMPTS {
            v_req = round_down_pps_step(
                v_req
                    .saturating_add(CP_OPEN_PATH_RETRY_STEP_MV)
                    .clamp(CP_VBUS_TUNE_FLOOR_MV, hi),
            );
            if let Err(err) = pps_select(v_req, ma) {
                dev_warn!(
                    dev.as_ref(),
                    "SC8541: PPS select during open_path retry ({} mV / {} mA) failed: {:?}\n",
                    v_req,
                    ma,
                    err
                );
                stop_cp(dev, ctrl, "PPS select during open_path retry failed");
                return Err("PPS select during open_path retry failed");
            }
            delay::fsleep(Delta::from_millis(CP_OPEN_PATH_RETRY_SETTLE_MS));
        }
    }

    if !enabled {
        dev_warn!(
            dev.as_ref(),
            "SC8541: charge enable readback mismatch after {} attempts\n",
            CP_OPEN_PATH_ATTEMPTS
        );
        dump_cp_diagnostics(dev, v_req, ma);
        stop_cp(dev, ctrl, "charge enable readback mismatch");
        return Err("charge enable readback mismatch");
    }

    let vout_mv = read_adc(dev, REG_VOUT_ADC_H, REG_VOUT_ADC_L)
        .map(|raw| u32::from(raw) * 125 / 100)
        .unwrap_or(0);

    let target_ma = module_parameters::target_ibus_ma
        .value()
        .clamp(TARGET_IBUS_MIN_MA, TARGET_IBUS_MAX_MA)
        .min(adm.pps.max_ma.min(PPS_REQ_SINGLE_MAX_MA));

    ctrl.active = true;
    ctrl.taper_low_ibus_ticks = 0;
    ctrl.v_req_mv = v_req;
    ctrl.ticks = 0;
    ctrl.last_idle_reason = "";

    dev_info!(
        dev.as_ref(),
        "SC8541: 2:1 charge pump started (attempt {}/{}): 0x0f=0x{:02x} 0x17=0x{:02x} busucp={}, PPS {} mV / {} mA (range {}..{} mV, max {} mA), VBUS={} mV (ADSP {} uV), IBUS={} mA, VBAT(adc)={} mV, VOUT={} mV, IBAT={} mA, TDIE={} C, cells {}..{} mV, SOC={}%, cell temp {}..{} (0.1C), target IBUS={} mA\n",
        enabled_attempt,
        CP_OPEN_PATH_ATTEMPTS,
        enabled_r0f,
        enabled_r17,
        ctrl.busucp_enabled,
        v_req,
        ma,
        adm.pps.min_mv,
        adm.pps.max_mv,
        adm.pps.max_ma,
        telemetry.vbus_mv,
        adm.pps.vbus_uv,
        telemetry.ibus_ma,
        telemetry.vbat_mv,
        vout_mv,
        telemetry.ibat_ma,
        telemetry.tdie_c,
        adm.cells.vbat_min_mv,
        adm.cells.vbat_max_mv,
        adm.cells.soc_max,
        adm.pps.t_min,
        adm.pps.t_max,
        target_ma,
    );
    Ok(())
}

/// Active-state one-second control tick: verify all safety conditions and
/// steer the PPS voltage with multi-stage FFC step-down, smooth dual->single
/// pump transition and fine CV tapering before handing off to 9V main buck.
fn active_tick<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    ctrl: &mut CpControl,
) -> Result<(), &'static str> {
    let pps = pps_get_status().map_err(|_| "xiamca_pps_get_status failed")?;
    if pps.max_mv < PPS_MIN_VOLTAGE_MV {
        return Err("PPS max voltage < 9000 mV");
    }
    if pps.max_ma < PPS_MIN_CURRENT_MA {
        return Err("PPS max current < 2000 mA");
    }

    let cells = read_cells().map_err(|_| "xiamca_read_cells failed")?;
    let telemetry = read_telemetry(dev).map_err(|_| "ADC read failed")?;
    let r0f = dev
        .smbus_read_byte_data(REG_CHARGE_CTRL)
        .map_err(|_| "reg 0x0f read failed")?;
    let f18 = dev
        .smbus_read_byte_data(REG_FAULT_18)
        .map_err(|_| "fault 0x18 read failed")?;
    let f19 = dev
        .smbus_read_byte_data(REG_FAULT_19)
        .map_err(|_| "fault 0x19 read failed")?;

    if r0f & CHARGE_ENABLE == 0 {
        return Err("master converter stopped switching (0x0f CHARGE_ENABLE clear)");
    }
    if cells.vbat_max_mv >= CELL_VBAT_HARD_STOP_MV || telemetry.vbat_mv >= ADC_VBAT_HARD_STOP_MV {
        return Err("vbat_max >= 4605 mV hard guard");
    }
    if cells.vbat_max_mv >= CELL_VBAT_STOP_MV {
        ctrl.ovp_guard_ticks += 1;
        if ctrl.ovp_guard_ticks >= CP_OVP_GUARD_TICKS {
            return Err("vbat_max >= 4586 mV sustained");
        }
    } else {
        ctrl.ovp_guard_ticks = 0;
    }
    if cells.soc_max >= CELL_SOC_MAX {
        ctrl.taper_handoff_done = true;
        return Err("weighted soc >= 94%, handoff to 9V main buck");
    }
    if pps.t_min < CELL_TEMP_MIN {
        return Err("cell temp < 13 C");
    }
    if pps.t_max >= CELL_TEMP_MAX {
        return Err("cell temp >= 45 C");
    }
    if telemetry.tdie_c >= CP_TDIE_MAX_C {
        return Err("TDIE >= 90 C");
    }
    if (f18 & FAULT_18_MASK) != 0 || (f19 & FAULT_19_MASK) != 0 {
        return Err("fault register non-zero");
    }
    if telemetry.vbus_mv < CP_VBUS_MIN_MV || telemetry.vbus_mv > CP_VBUS_MAX_MV {
        return Err("VBUS out of 6500..11500 mV");
    }

    // In high-voltage CV taper (>=4.54V) as IBUS naturally decays below 780 mA
    // toward 380 mA (~97% SOC), mask BUSUCP so hardware under-current
    // protection does not trip prematurely and dump charging to the 4.40V buck.
    let in_cv_low_ibus = (cells.vbat_max_mv >= CELL_VBAT_CV_HOLD_MV - 15
        || telemetry.vbat_mv >= ADC_VBAT_CV_HOLD_MV - 15)
        && telemetry.ibus_ma < 780;
    if in_cv_low_ibus && ctrl.busucp_enabled {
        if set_bits(dev, REG_05, BUSUCP_DISABLE).is_ok() {
            ctrl.busucp_enabled = false;
        }
    } else if !in_cv_low_ibus
        && !ctrl.busucp_enabled
        && telemetry.ibus_ma >= CP_BUSUCP_ENABLE_IBUS_MA
    {
        clear_bits(dev, REG_05, BUSUCP_DISABLE).map_err(|_| "failed to re-enable BUSUCP")?;
        ctrl.busucp_enabled = true;
        dev_info!(
            dev.as_ref(),
            "SC8541: BUSUCP re-enabled: IBUS={} mA >= {} mA\n",
            telemetry.ibus_ma,
            CP_BUSUCP_ENABLE_IBUS_MA
        );
    }

    let enable_dual = module_parameters::enable_dual.value() != 0;
    let target_param = module_parameters::target_ibus_ma
        .value()
        .clamp(TARGET_IBUS_MIN_MA, TARGET_IBUS_MAX_MA);
    let pre_stage_cap = compute_stage_ibus_cap_ma(
        cells.vbat_max_mv,
        pps.t_min,
        pps.t_max,
        telemetry.tdie_c,
    );
    let slave_opt = get_slave();
    let mut slave_telemetry: Option<Telemetry> = None;
    let mut slave_f18 = 0u8;
    let mut slave_f19 = 0u8;

    if ctrl.slave_cooldown_ticks > 0 {
        ctrl.slave_cooldown_ticks -= 1;
    }

    if ctrl.slave_active {
        if !enable_dual {
            if let Some(slave) = slave_opt.as_ref() {
                disable_slave(dev, slave, ctrl, "enable_dual=0");
            } else {
                ctrl.slave_active = false;
                ctrl.slave_busucp_enabled = true;
            }
        } else if cells.vbat_max_mv >= CELL_VBAT_DUAL_EXIT_MV
            || telemetry.vbat_mv >= ADC_VBAT_CV_HOLD_MV
            || pre_stage_cap <= CP_DUAL_MIN_TARGET_MA
        {
            // Step down from dual parallel pumps to single master pump (~24W)
            // so the master pump carries the full ~2400 mA -> 850 mA CV load
            // without tripping per-pump BUSUCP under-current protection.
            if let Some(slave) = slave_opt.as_ref() {
                disable_slave(dev, slave, ctrl, "CV taper single-pump stage");
            } else {
                ctrl.slave_active = false;
                ctrl.slave_busucp_enabled = true;
            }
            ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
        } else if let Some(slave) = slave_opt.as_ref() {
            let s_res = (|| -> Result<(Telemetry, u8, u8, u8)> {
                Ok((
                    read_telemetry(slave)?,
                    slave.smbus_read_byte_data(REG_FAULT_18)?,
                    slave.smbus_read_byte_data(REG_FAULT_19)?,
                    slave.smbus_read_byte_data(REG_CHARGE_CTRL)?,
                ))
            })();
            match s_res {
                Ok((s_tel, sf18, sf19, s0f)) => {
                    if s_tel.tdie_c >= CP_TDIE_MAX_C {
                        disable_slave(dev, slave, ctrl, "slave TDIE >= 90 C");
                        ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
                    } else if (sf18 & FAULT_18_MASK) != 0 || (sf19 & FAULT_19_MASK) != 0 {
                        dev_warn!(
                            dev.as_ref(),
                            "SC8541: slave 0x{:02x} fault: 0x18=0x{:02x} 0x19=0x{:02x}\n",
                            slave.addr(),
                            sf18,
                            sf19
                        );
                        disable_slave(dev, slave, ctrl, "slave fault register non-zero");
                        ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
                    } else if s0f & CHARGE_ENABLE == 0 {
                        disable_slave(dev, slave, ctrl, "slave CHARGE_ENABLE cleared");
                        ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
                    } else {
                        if !ctrl.slave_busucp_enabled && s_tel.ibus_ma >= CP_BUSUCP_ENABLE_IBUS_MA {
                            if clear_bits(slave, REG_05, BUSUCP_DISABLE).is_ok() {
                                ctrl.slave_busucp_enabled = true;
                                dev_info!(
                                    dev.as_ref(),
                                    "SC8541: slave 0x{:02x}: BUSUCP re-enabled: IBUS={} mA >= {} mA\n",
                                    slave.addr(),
                                    s_tel.ibus_ma,
                                    CP_BUSUCP_ENABLE_IBUS_MA
                                );
                            }
                        }
                        slave_f18 = sf18;
                        slave_f19 = sf19;
                        slave_telemetry = Some(s_tel);
                    }
                }
                Err(err) => {
                    dev_warn!(
                        dev.as_ref(),
                        "SC8541: slave 0x{:02x} telemetry/fault read failed: {:?}\n",
                        slave.addr(),
                        err
                    );
                    disable_slave(dev, slave, ctrl, "slave read failed");
                    ctrl.slave_cooldown_ticks = CP_SLAVE_RETRY_COOLDOWN_TICKS;
                }
            }
        } else {
            dev_warn!(
                dev.as_ref(),
                "SC8541: slave disappeared, falling back to single-pump\n"
            );
            ctrl.slave_active = false;
            ctrl.slave_busucp_enabled = true;
        }
    } else if enable_dual
        && ctrl.slave_cooldown_ticks == 0
        && cells.vbat_max_mv < CELL_VBAT_DUAL_ENTER_MAX_MV
        && telemetry.vbat_mv < ADC_VBAT_CV_HOLD_MV
        && telemetry.ibus_ma >= CP_DUAL_MASTER_MIN_IBUS_MA
    {
        let desired_target = target_param.min(pps.max_ma).min(pre_stage_cap);
        if desired_target > CP_DUAL_MIN_TARGET_MA {
            if let Some(slave) = slave_opt.as_ref() {
                try_enable_slave(dev, slave, ctrl);
                if ctrl.slave_active {
                    if let Ok(s_tel) = read_telemetry(slave) {
                        slave_telemetry = Some(s_tel);
                    }
                }
            }
        }
    }

    let slave_ibus_ma = slave_telemetry.as_ref().map(|t| t.ibus_ma).unwrap_or(0);
    let slave_tdie_c = slave_telemetry.as_ref().map(|t| t.tdie_c).unwrap_or(0);
    let max_tdie_c = telemetry.tdie_c.max(slave_tdie_c);
    let stage_cap_ma =
        compute_stage_ibus_cap_ma(cells.vbat_max_mv, pps.t_min, pps.t_max, max_tdie_c);

    let pps_ma = if ctrl.slave_active {
        pps.max_ma.min(PPS_REQ_DUAL_MAX_MA)
    } else {
        pps.max_ma.min(PPS_REQ_SINGLE_MAX_MA)
    };
    let target_ma = target_param.min(pps_ma).min(stage_cap_ma);
    let total_ibus =
        telemetry
            .ibus_ma
            .saturating_add(if ctrl.slave_active { slave_ibus_ma } else { 0 });

    let cv_hold_mv = if pps.t_min < CELL_TEMP_COOL_MAX {
        CELL_VBAT_COOL_CV_TAPER_MV - 10
    } else {
        CELL_VBAT_CV_HOLD_MV
    };
    let cv_taper_mv = if pps.t_min < CELL_TEMP_COOL_MAX {
        CELL_VBAT_COOL_CV_TAPER_MV
    } else {
        CELL_VBAT_CV_TAPER_MV
    };

    if total_ibus < 150 {
        ctrl.zero_ibus_ticks += 1;
        if ctrl.zero_ibus_ticks >= 4 {
            return Err("charge pump zero-current stall (<150 mA)");
        }
    } else {
        ctrl.zero_ibus_ticks = 0;
    }

    if (cells.vbat_max_mv >= cv_hold_mv || telemetry.vbat_mv >= ADC_VBAT_CV_HOLD_MV)
        && total_ibus < CP_TAPER_MIN_IBUS_MA
    {
        ctrl.taper_low_ibus_ticks += 1;
        if ctrl.taper_low_ibus_ticks >= CP_TAPER_LOW_IBUS_TICKS {
            ctrl.taper_handoff_done = true;
            return Err("CV taper complete (<850 mA), handoff to 9V main buck");
        }
    } else {
        ctrl.taper_low_ibus_ticks = 0;
    }

    let mut v_req = ctrl.v_req_mv;
    // Lead-compensated CV control: combine zero-latency SC8541 VBAT(adc) with
    // fuel-gauge cell voltage and pace final approach (>=4.53V) to +20 mV/s.
    if cells.vbat_max_mv >= CELL_VBAT_CV_FAST_TAPER_MV
        || telemetry.vbat_mv >= ADC_VBAT_CV_FAST_TAPER_MV
    {
        v_req = v_req.saturating_sub(PPS_LOOP_STEP_MV);
    } else if cells.vbat_max_mv >= cv_taper_mv || telemetry.vbat_mv >= ADC_VBAT_CV_TAPER_MV {
        v_req = v_req.saturating_sub(PPS_STEP_MV);
    } else if cells.vbat_max_mv >= cv_hold_mv || telemetry.vbat_mv >= ADC_VBAT_CV_HOLD_MV {
        if total_ibus > target_ma {
            v_req = v_req.saturating_sub(PPS_STEP_MV);
        }
    } else if total_ibus < target_ma {
        if cells.vbat_max_mv >= CELL_VBAT_SLOW_RAMP_MV
            || telemetry.vbat_mv >= ADC_VBAT_SLOW_RAMP_MV
        {
            v_req = v_req.saturating_add(PPS_STEP_MV);
        } else {
            let step = if target_ma - total_ibus > PPS_LOOP_FAST_ERR_MA {
                PPS_LOOP_FAST_STEP_MV
            } else {
                PPS_LOOP_STEP_MV
            };
            v_req = v_req.saturating_add(step);
        }
    } else if total_ibus > target_ma {
        let step = if total_ibus - target_ma > PPS_LOOP_FAST_ERR_MA {
            PPS_LOOP_FAST_STEP_MV
        } else {
            PPS_LOOP_STEP_MV
        };
        v_req = v_req.saturating_sub(step);
    }

    let pps_hi = pps.max_mv.min(PPS_CEIL_MV);
    v_req = round_down_pps_step(v_req.clamp(PPS_LOOP_FLOOR_MV, pps_hi));
    ctrl.v_req_mv = v_req;

    pps_select(v_req, pps_ma).map_err(|_| "xiamca_pps_select failed")?;

    if ctrl.ticks % CP_TELEMETRY_INTERVAL_TICKS == 0 {
        dev_info!(
            dev.as_ref(),
            "SC8541: CP telemetry: PPS {} mV / {} mA (range {}..{} mV, max {} mA), VBUS={} mV (ADSP {} uV), IBUS={} mA (M={} + S={}, target {}, stage_cap {}, dual={}), VBAT(adc)={} mV, IBAT={} mA, M_TDIE={} C / S_TDIE={} C, cells {}..{} mV, weighted_SOC={}%, temp {}..{} (0.1C), faults M 0x18=0x{:02x} 0x19=0x{:02x} S 0x18=0x{:02x} 0x19=0x{:02x}\n",
            v_req,
            pps_ma,
            pps.min_mv,
            pps.max_mv,
            pps.max_ma,
            telemetry.vbus_mv,
            pps.vbus_uv,
            total_ibus,
            telemetry.ibus_ma,
            if ctrl.slave_active { slave_ibus_ma } else { 0 },
            target_ma,
            stage_cap_ma,
            ctrl.slave_active,
            telemetry.vbat_mv,
            telemetry.ibat_ma,
            telemetry.tdie_c,
            slave_tdie_c,
            cells.vbat_min_mv,
            cells.vbat_max_mv,
            cells.soc_max,
            pps.t_min,
            pps.t_max,
            f18,
            f19,
            slave_f18,
            slave_f19,
        );
    }

    Ok(())
}

/// Periodic delayed work callback.
fn cp_tick(data: Arc<Sc8541Data>) {
    let dev: &i2c::I2cClient = &data.idev;
    let mut ctrl = data.control.lock();

    if ctrl.stopped {
        return;
    }

    if module_parameters::enable_cp.value() == 0 {
        if ctrl.active {
            stop_cp(dev, &mut ctrl, "enable_cp=0");
        }
        ctrl.started = false;
        return;
    }

    if ctrl.active {
        if let Err(reason) = active_tick(dev, &mut ctrl) {
            stop_cp(dev, &mut ctrl, reason);
        }
    } else if ctrl.cooldown_ticks > 0 {
        ctrl.cooldown_ticks -= 1;
    } else {
        if ctrl.taper_handoff_done {
            if pps_get_status().is_err() {
                ctrl.taper_handoff_done = false;
            } else if let Ok(cells) = read_cells() {
                if cells.soc_max <= 83 {
                    ctrl.taper_handoff_done = false;
                }
            }
        }
        if ctrl.taper_handoff_done {
            let reason = "CV taper handed off to 9V main buck";
            if ctrl.last_idle_reason != reason {
                dev_info!(
                    dev.as_ref(),
                    "SC8541: waiting to start 2:1 charge pump: {}\n",
                    reason
                );
                ctrl.last_idle_reason = reason;
            }
        } else {
            match check_admission() {
                Ok(adm) => {
                    if let Err(reason) = start_cp(dev, &mut ctrl, &adm) {
                        ctrl.last_idle_reason = reason;
                    }
                }
                Err(reason) => {
                    if ctrl.last_idle_reason != reason {
                        dev_info!(
                            dev.as_ref(),
                            "SC8541: waiting to start 2:1 charge pump: {}\n",
                            reason
                        );
                        ctrl.last_idle_reason = reason;
                    }
                }
            }
        }
    }

    ctrl.ticks = ctrl.ticks.wrapping_add(1);

    // Requeue while still holding the lock so teardown cannot cancel between the check and
    // the enqueue.
    if !ctrl.stopped {
        let _ = workqueue::system_dfl()
            .enqueue_delayed(data.clone(), msecs_to_jiffies(CP_POLL_INTERVAL_MS));
    }
}

/// Cancel the embedded delayed work and wait for a running tick to finish.
fn cancel_delayed_work_sync(data: &Sc8541Data) {
    // SAFETY: `data.work` is a pinned, initialised `DelayedWork` that stays alive for the
    // duration of this call. `DelayedWork` is `#[repr(transparent)]` over
    // `bindings::delayed_work`, so the pointer cast is valid. This is only called from the
    // sleepable unbind/shutdown paths, never from the work item itself.
    let ptr = core::ptr::from_ref(&data.work)
        .cast_mut()
        .cast::<bindings::delayed_work>();
    unsafe {
        let _ = bindings::cancel_delayed_work_sync(ptr);
    }
}

/// Stop the periodic loop and put the pump into its safe state.
fn cp_teardown<'bound>(
    idev: &'bound i2c::I2cClient<Core<'_>>,
    this: Pin<&Arc<Sc8541Data>>,
    reason: &str,
) {
    let data: &Sc8541Data = &**this;

    let started = {
        let mut ctrl = data.control.lock();
        ctrl.stopped = true;
        ctrl.started
    };

    if started {
        cancel_delayed_work_sync(data);
    }

    let mut ctrl = data.control.lock();
    ctrl.started = false;
    if idev.addr() == SLAVE_PUMP_ADDR && idev.addr() != module_parameters::cp_addr.value() {
        unregister_slave(idev.addr());
    }
    if ctrl.active {
        stop_cp(idev, &mut ctrl, reason);
    } else {
        quiesce(idev);
    }
}

struct Sc8541Charger;

kernel::of_device_table! {
    OF_TABLE,
    <Sc8541Charger as i2c::Driver>::IdInfo,
    [
        (of::DeviceId::new(c"southchip,sc8541"), ()),
        (of::DeviceId::new(c"sc8541_master"), ()),
        (of::DeviceId::new(c"sc8541_slave"), ()),
    ]
}

impl i2c::Driver for Sc8541Charger {
    type IdInfo = ();
    type Data<'bound> = Arc<Sc8541Data>;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        idev: &'bound i2c::I2cClient<Core<'_>>,
        _id_info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev = idev.as_ref();

        let id = idev.smbus_read_byte_data(REG_DEVICE_ID)?;
        if id != SC8541_DEVICE_ID {
            dev_err!(
                dev,
                "SC8541: unexpected device id 0x{:02x} at 0x{:02x}\n",
                id,
                idev.addr(),
            );
            return Err(ENODEV);
        }

        program_safety_limits(idev)?;
        report_telemetry(idev, id)?;

        let selected_addr = module_parameters::cp_addr.value();
        let is_master = idev.addr() == selected_addr;
        let is_slave = idev.addr() == SLAVE_PUMP_ADDR && !is_master;
        let arm_loop = is_master && module_parameters::enable_cp.value() != 0;
        let target_ma = module_parameters::target_ibus_ma
            .value()
            .clamp(TARGET_IBUS_MIN_MA, TARGET_IBUS_MAX_MA);

        let client: ARef<i2c::I2cClient> = idev.into();
        if is_slave {
            register_slave(client.clone());
            dev_info!(
                dev,
                "SC8541 at 0x{:02x}: registered as slave pump for dual 2:1 mode\n",
                idev.addr(),
            );
        }
        let data = Arc::pin_init::<Error>(
            try_pin_init!(Sc8541Data {
                idev: client,
                work <- new_delayed_work!("Sc8541Data::cp_work"),
                control <- new_mutex!(CpControl::new(), "Sc8541Data::control"),
            }),
            GFP_KERNEL,
        )?;

        if arm_loop {
            workqueue::system_dfl()
                .enqueue_delayed(data.clone(), msecs_to_jiffies(CP_POLL_INTERVAL_MS))
                .map_err(|_| EIO)?;
            {
                let mut ctrl = data.control.lock();
                ctrl.started = true;
            }
            dev_info!(
                dev,
                "SC8541 at 0x{:02x}: 2:1 charge pump loop armed (enable_cp=1, enable_dual={}, target_ibus_ma={} mA)\n",
                idev.addr(),
                module_parameters::enable_dual.value(),
                target_ma,
            );
        } else if is_master {
            dev_info!(
                dev,
                "SC8541 at 0x{:02x}: 2:1 charge pump disabled (enable_cp=0), probe only\n",
                idev.addr(),
            );
        }

        Ok(data)
    }

    fn shutdown<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        cp_teardown(idev, this, "shutdown");
    }

    fn unbind<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        cp_teardown(idev, this, "unbind");
    }
}

#[pin_data]
struct Sc8541Module {
    #[pin]
    _driver: kernel::driver::Registration<i2c::Adapter<Sc8541Charger>>,
}

impl kernel::InPlaceModule for Sc8541Module {
    fn init(module: &'static ThisModule) -> impl PinInit<Self, Error> {
        // SAFETY: The module initializer runs exactly once before the I2C driver
        // is registered, so `SLAVE_PUMP` cannot be accessed beforehand.
        unsafe { SLAVE_PUMP.init() };

        try_pin_init!(Self {
            _driver <- kernel::driver::Registration::new(
                <Self as kernel::ModuleMetadata>::NAME,
                module,
            ),
        })
    }
}

kernel::prelude::module! {
    type: Sc8541Module,
    name: "sc8541_charger_rs",
    authors: ["bixi mainline"],
    description: "Southchip SC8541 charge pump driver (Rust)",
    license: "GPL v2",
    params: {
        enable_cp: u8 {
            default: 1,
            description: "Enable the 2:1 charge pump PPS fast-charge loop on the master pump (0 = probe only, 1 = enable, default 1)",
        },
        enable_dual: u8 {
            default: 1,
            description: "Enable dual-pump parallel operation with slave 0x6c (0 = single pump, 1 = dual pump)",
        },
        target_ibus_ma: u32 {
            default: 6200,
            description: "Target pump input current in mA for the closed loop (clamped to 1500..6200, capped by adapter PPS APDO)",
        },
        cp_addr: u16 {
            default: 0x6a,
            description: "I2C address of the pump to drive (default 0x6a, slave is 0x6c)",
        },
    },
}
