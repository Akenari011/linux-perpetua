// SPDX-License-Identifier: GPL-2.0-only
//
// Southchip SC7601 current-limiting load switch driver (Rust).

//! Rust driver for the Southchip SC7601 load switch on the MIX Flip 2
//! secondary cell path (`i2c6 @ 0x53`).
//!
//! The chip powers up with `IBAT_LIMIT` (`0x01`) set to `0x00` (50 mA), which
//! starves the secondary cell during charging.  Probe records the power-on
//! register defaults (`0x00..=0x08`), applies the vendor initialisation
//! sequence and configured current limit, and logs the readback.  On unbind
//! or shutdown it relaxes the limit to a moderate 1500 mA (`0x1d`) so the
//! secondary cell is neither starved nor left at a high fast-charge limit.

use kernel::{
    device::{Core, DeviceContext},
    i2c, of,
    prelude::*,
};

/// Number of initial registers dumped on probe (`0x00..=0x08`).
const DUMP_REG_COUNT: usize = 9;

/// SC7601 register addresses.
const REG_IBAT_LIMIT: u8 = 0x01;
const REG_CONFIG_02: u8 = 0x02;
const REG_CONFIG_03: u8 = 0x03;
const REG_CTRL_04: u8 = 0x04;
const REG_PRECHG_VFC_06: u8 = 0x06;
const REG_BAT_OVP_08: u8 = 0x08;

/// Fixed vendor configuration values for `0x02` and `0x03`.
const CONFIG_02_VALUE: u8 = 0x0b;
const CONFIG_03_VALUE: u8 = 0x90;

/// Low-power mode enable bit in `REG_CTRL_04` (bit 6).
const LOWPOWER_MODE_MASK: u8 = 0x40;

/// `REG_PRECHG_VFC_06`: pre-charge current 100 mA (bits 7:4 = 0x10) and
/// VFC threshold 3000 mV (bits 3:0 = 0x04).
const PRECHG_100MA_VFC_3000MV: u8 = 0x14;

/// `REG_BAT_OVP_08` bits 6:2: battery OVP threshold 5500 mV
/// (`((5500 - 4000) / 50) << 2 = 0x1e << 2 = 0x78`).
const BAT_OVP_MASK: u8 = 0x7c;
const BAT_OVP_5500MV: u8 = 0x78;

/// Charge current limit encoding for `REG_IBAT_LIMIT` (`0x01`).
const IBAT_LIMIT_MIN_MA: u32 = 50;
const IBAT_LIMIT_MAX_MA: u32 = 3500;
const IBAT_LIMIT_STEP_MA: u32 = 50;
/// Safe moderate limit restored on unbind/shutdown (`0x1d`).
const IBAT_LIMIT_SAFE_EXIT_MA: u32 = 1500;

/// Encode a current limit in mA into the `REG_IBAT_LIMIT` register value.
fn encode_ibat_limit_ma(limit_ma: u32) -> u8 {
    let clamped = limit_ma.clamp(IBAT_LIMIT_MIN_MA, IBAT_LIMIT_MAX_MA);
    ((clamped - IBAT_LIMIT_MIN_MA) / IBAT_LIMIT_STEP_MA) as u8
}

/// Decode a `REG_IBAT_LIMIT` register value back to mA.
fn decode_ibat_limit_ma(raw: u8) -> u32 {
    u32::from(raw) * IBAT_LIMIT_STEP_MA + IBAT_LIMIT_MIN_MA
}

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

/// Relax `IBAT_LIMIT` to 1500 mA on unbind/shutdown.
fn restore_safe_limit<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reason: &str) {
    let val = encode_ibat_limit_ma(IBAT_LIMIT_SAFE_EXIT_MA);
    match dev.smbus_write_byte_data(REG_IBAT_LIMIT, val) {
        Ok(()) => dev_info!(
            dev.as_ref(),
            "SC7601 at 0x{:02x}: {} set IBAT_LIMIT=0x{:02x} ({} mA)\n",
            dev.addr(),
            reason,
            val,
            decode_ibat_limit_ma(val),
        ),
        Err(err) => dev_warn!(
            dev.as_ref(),
            "SC7601 at 0x{:02x}: {} failed to set IBAT_LIMIT=0x{:02x}: {:?}\n",
            dev.addr(),
            reason,
            val,
            err,
        ),
    }
}

struct Sc7601LoadSwitch;

kernel::i2c_device_table! {
    I2C_TABLE,
    <Sc7601LoadSwitch as i2c::Driver>::IdInfo,
    [
        (i2c::DeviceId::new(c"sc7601"), ()),
    ]
}

kernel::of_device_table! {
    OF_TABLE,
    <Sc7601LoadSwitch as i2c::Driver>::IdInfo,
    [
        (of::DeviceId::new(c"southchip,sc7601"), ()),
        (of::DeviceId::new(c"sc7601"), ()),
    ]
}

impl i2c::Driver for Sc7601LoadSwitch {
    type IdInfo = ();
    type Data<'bound> = Self;

    const I2C_ID_TABLE: Option<i2c::IdTable<Self::IdInfo>> = Some(&I2C_TABLE);
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        idev: &'bound i2c::I2cClient<Core<'_>>,
        _id_info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev = idev.as_ref();

        let mut raw = [0u8; DUMP_REG_COUNT];
        for (reg, slot) in raw.iter_mut().enumerate() {
            *slot = idev.smbus_read_byte_data(reg as u8)?;
        }
        dev_info!(
            dev,
            "SC7601 at 0x{:02x}: default regs 00..08: {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} (IBAT_LIMIT={} mA)\n",
            idev.addr(),
            raw[0],
            raw[1],
            raw[2],
            raw[3],
            raw[4],
            raw[5],
            raw[6],
            raw[7],
            raw[8],
            decode_ibat_limit_ma(raw[1]),
        );

        let req_ma = module_parameters::ibat_limit_ma.value();
        let limit_val = encode_ibat_limit_ma(req_ma);

        // Vendor initialisation sequence from sc7601.ko.
        idev.smbus_write_byte_data(REG_IBAT_LIMIT, limit_val)?;
        idev.smbus_write_byte_data(REG_CONFIG_02, CONFIG_02_VALUE)?;
        idev.smbus_write_byte_data(REG_CONFIG_03, CONFIG_03_VALUE)?;
        update_bits(idev, REG_CTRL_04, LOWPOWER_MODE_MASK, LOWPOWER_MODE_MASK)?;
        update_bits(idev, REG_BAT_OVP_08, BAT_OVP_MASK, BAT_OVP_5500MV)?;
        idev.smbus_write_byte_data(REG_PRECHG_VFC_06, PRECHG_100MA_VFC_3000MV)?;

        let r01 = idev.smbus_read_byte_data(REG_IBAT_LIMIT)?;
        let r04 = idev.smbus_read_byte_data(REG_CTRL_04)?;
        let r06 = idev.smbus_read_byte_data(REG_PRECHG_VFC_06)?;
        let r08 = idev.smbus_read_byte_data(REG_BAT_OVP_08)?;
        dev_info!(
            dev,
            "SC7601 at 0x{:02x}: configured ibat_limit_ma={} mA (0x01=0x{:02x}, req={} mA), 0x04=0x{:02x}, 0x06=0x{:02x}, 0x08=0x{:02x}\n",
            idev.addr(),
            decode_ibat_limit_ma(r01),
            r01,
            req_ma,
            r04,
            r06,
            r08,
        );

        Ok(Self)
    }

    fn shutdown<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, _this: Pin<&Self::Data<'bound>>) {
        restore_safe_limit(idev, "shutdown");
    }

    fn unbind<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, _this: Pin<&Self::Data<'bound>>) {
        restore_safe_limit(idev, "unbind");
    }
}

kernel::module_i2c_driver! {
    type: Sc7601LoadSwitch,
    name: "sc7601_loadsw_rs",
    authors: ["bixi mainline"],
    description: "Southchip SC7601 flip-cell load switch driver (Rust)",
    license: "GPL v2",
    params: {
        ibat_limit_ma: u32 {
            default: 2950,
            description: "Secondary cell charge current limit in mA (clamped to 50..=3500)",
        },
    },
}
