// SPDX-License-Identifier: GPL-2.0-only
//
// Southchip SC8541 charge pump driver (Rust).

//! Rust driver for the Southchip SC8541 dual 2:1 switched capacitor charge pump.
//!
//! Probe reproduces the fixed hardware safety limits the vendor driver writes
//! on a fresh device: protection thresholds, watchdog and 2:1 mode, with
//! direct charging left disabled (`charge_enable = 0`).  It then performs a
//! one-shot ADC readout of VBUS, VBAT and TDIE and logs the fault registers.
//! Enabling the charge pump is left to a dedicated charging policy driver.

use kernel::{device::Core, error::code::ENODEV, i2c, of, prelude::*};

/// Device identification register.
const REG_DEVICE_ID: u8 = 0x22;
/// Expected device identification value.
const SC8541_DEVICE_ID: u8 = 0x41;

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
const REG_20: u8 = 0x20;
const REG_ADC_CTRL: u8 = 0x23;

/// VBUS ADC result, high then low byte.
const REG_VBUS_ADC_H: u8 = 0x27;
const REG_VBUS_ADC_L: u8 = 0x28;
/// VBAT ADC result, high then low byte.
const REG_VBAT_ADC_H: u8 = 0x2F;
const REG_VBAT_ADC_L: u8 = 0x30;
/// TDIE ADC result, high then low byte.
const REG_TDIE_ADC_H: u8 = 0x37;
const REG_TDIE_ADC_L: u8 = 0x38;

/// Fault status registers sampled once at the end of probe.
const REG_FAULT_15: u8 = 0x15;
const REG_FAULT_17: u8 = 0x17;
const REG_FAULT_18: u8 = 0x18;
const REG_FAULT_19: u8 = 0x19;

/// Charge enable bit of `REG_CHARGE_CTRL` (bit 4).
const CHARGE_ENABLE: u8 = 0x10;
/// Charge pump enable bit of `REG_CHARGE_CTRL` (bit 7).
const CHARGE_PUMP_ENABLE: u8 = 0x80;
/// ADC enable bit of `REG_ADC_CTRL` (bit 7).
const ADC_ENABLE: u8 = 0x80;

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
const SAFETY_LIMITS: [FieldUpdate; 19] = [
    // 0x0F: clear bit 7 (charge pump enable) and bit 4 (charge enable).
    field(REG_CHARGE_CTRL, CHARGE_PUMP_ENABLE | CHARGE_ENABLE, 0x00),
    // 0x10: enable the watchdog timer (bit 2).
    field(REG_WDT_CTRL, 0x04, 0x04),
    // 0x00: Vbat OVP = 4950 mV -> (4950 - 3840) / 10 = 0x6f, bit 7 = 0.
    field(REG_VBAT_OVP, 0xFF, 0x6F),
    // 0x01: Vbat OVP alarm = 4600 mV -> (4600 - 3840) / 10 = 0x4c, bit 7 = 0.
    field(REG_VBAT_OVP_ALARM, 0xFF, 0x4C),
    field(REG_02, 0xFF, 0xD0),
    field(REG_03, 0xFF, 0xC4),
    // 0x05: clear bit 7.
    field(REG_05, 0x80, 0x00),
    // 0x06: Bus OVP = 13000 mV -> (13000 - 7000) / 50 = 0x78.
    field(REG_BUS_OVP, 0xFF, 0x78),
    field(REG_07, 0xFF, 0xA2),
    // 0x08: Bus OCP = 4000 mA -> (4000 - 1000) / 1000 = 0x03.
    field(REG_BUS_OCP, 0xFF, 0x03),
    // 0x0A: set bits 3:2.
    field(REG_0A, 0x0C, 0x0C),
    field(REG_0B, 0xFF, 0x82),
    field(REG_0C, 0xFF, 0x00),
    field(REG_0D, 0xFF, 0x00),
    // 0x0E: USB OVP = 14000 mV -> 0x60 in bits 7:5.
    field(REG_USB_OVP, 0xE0, 0x60),
    field(REG_11, 0xFF, 0x7C),
    // 0x12: set bit 7.
    field(REG_12, 0x80, 0x80),
    // 0x20: set bit 5.
    field(REG_20, 0x20, 0x20),
    // 0x0F: clear bit 3 -> 2:1 mode.
    field(REG_CHARGE_CTRL, 0x08, 0x00),
];

/// Read-modify-write `mask` to `value` in one register.
fn update_bits(dev: &i2c::I2cClient<Core<'_>>, reg: u8, mask: u8, value: u8) -> Result {
    let old = dev.smbus_read_byte_data(reg)?;
    let new = (old & !mask) | (value & mask);
    dev.smbus_write_byte_data(reg, new)
}

fn set_bits(dev: &i2c::I2cClient<Core<'_>>, reg: u8, bits: u8) -> Result {
    update_bits(dev, reg, bits, bits)
}

fn clear_bits(dev: &i2c::I2cClient<Core<'_>>, reg: u8, bits: u8) -> Result {
    update_bits(dev, reg, bits, 0)
}

fn program_safety_limits(dev: &i2c::I2cClient<Core<'_>>) -> Result {
    for update in &SAFETY_LIMITS {
        update_bits(dev, update.reg, update.mask, update.value)?;
    }
    Ok(())
}

/// Decoded one-shot ADC measurements.
struct Telemetry {
    vbus_mv: u32,
    vbat_mv: u32,
    tdie_c: u16,
}

fn read_adc(dev: &i2c::I2cClient<Core<'_>>, high_reg: u8, low_reg: u8) -> Result<u16> {
    let high = dev.smbus_read_byte_data(high_reg)? as u16;
    let low = dev.smbus_read_byte_data(low_reg)? as u16;

    Ok((high << 8) | low)
}

fn read_telemetry(dev: &i2c::I2cClient<Core<'_>>) -> Result<Telemetry> {
    let vbus = read_adc(dev, REG_VBUS_ADC_H, REG_VBUS_ADC_L)?;
    let vbat = read_adc(dev, REG_VBAT_ADC_H, REG_VBAT_ADC_L)?;
    let tdie = read_adc(dev, REG_TDIE_ADC_H, REG_TDIE_ADC_L)?;

    Ok(Telemetry {
        // VBUS: raw * 375 / 100 mV; VBAT: raw * 125 / 100 mV; TDIE: raw >> 1 C.
        vbus_mv: u32::from(vbus) * 375 / 100,
        vbat_mv: u32::from(vbat) * 125 / 100,
        tdie_c: tdie >> 1,
    })
}

fn read_faults(dev: &i2c::I2cClient<Core<'_>>) -> Result<[u8; 4]> {
    Ok([
        dev.smbus_read_byte_data(REG_FAULT_15)?,
        dev.smbus_read_byte_data(REG_FAULT_17)?,
        dev.smbus_read_byte_data(REG_FAULT_18)?,
        dev.smbus_read_byte_data(REG_FAULT_19)?,
    ])
}

/// Enable the ADC for one readout, log the result and disable it again.
fn report_telemetry(dev: &i2c::I2cClient<Core<'_>>, id: u8) -> Result {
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
        "SC8541 at 0x{:02x}: id=0x{:02x}, VBUS={} mV, VBAT={} mV, TDIE={} C, faults 0x15=0x{:02x} 0x17=0x{:02x} 0x18=0x{:02x} 0x19=0x{:02x}\n",
        dev.addr(),
        id,
        telemetry.vbus_mv,
        telemetry.vbat_mv,
        telemetry.tdie_c,
        faults[0],
        faults[1],
        faults[2],
        faults[3],
    );
    Ok(())
}

/// Put the charger into its safe state: charging off and ADC off.
fn quiesce(dev: &i2c::I2cClient<Core<'_>>) {
    // 0x0F &= ~0x10: clear the charge enable bit.
    if let Err(err) = clear_bits(dev, REG_CHARGE_CTRL, CHARGE_ENABLE) {
        dev_warn!(
            dev.as_ref(),
            "SC8541: failed to disable charge: {:?}\n",
            err
        );
    }
    // 0x23 &= ~0x80: clear the ADC enable bit.
    if let Err(err) = clear_bits(dev, REG_ADC_CTRL, ADC_ENABLE) {
        dev_warn!(dev.as_ref(), "SC8541: failed to disable ADC: {:?}\n", err);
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
    type Data<'bound> = Self;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        idev: &'bound i2c::I2cClient<Core<'_>>,
        _id_info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self, Error> + 'bound {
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

        Ok(Self)
    }

    fn shutdown<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, _this: Pin<&Self>) {
        // 0x0F &= ~0x10 (charge off) and 0x23 &= ~0x80 (ADC off).
        quiesce(idev);
    }

    fn unbind<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, _this: Pin<&Self>) {
        // 0x0F &= ~0x10 (charge off) and 0x23 &= ~0x80 (ADC off).
        quiesce(idev);
    }
}

kernel::module_i2c_driver! {
    type: Sc8541Charger,
    name: "sc8541_charger_rs",
    authors: ["bixi mainline"],
    description: "Southchip SC8541 charge pump driver (Rust)",
    license: "GPL v2",
}
