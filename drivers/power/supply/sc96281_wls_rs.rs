// SPDX-License-Identifier: GPL-2.0-only
//
// Southchip SC96281 reverse wireless charger (TX) driver (Rust).

//! Rust driver for the Southchip SC96281 wireless charger in reverse (TX) mode.
//!
//! The driver exposes a small control/status interface at `/dev/sc96281_wls`:
//! writing `1` requests reverse wireless charging (TX), writing `0` requests a
//! clean stop, and reading returns a one-line `key=value` status snapshot
//! (`enable_tx`, `active`, `state`, `status`, `vout_mv`, `vrect_mv`,
//! `iout_raw`, `tdie_c`, `err_code`, `reason`).  `enable_tx` defaults to `0`
//! (off); the `enable_tx=1` module parameter only sets the initial request at
//! probe time.  The `/dev/sc96281_wls` interface is used instead of module
//! parameters because the current Rust module-parameter implementation does
//! not expose writable sysfs parameters.
//!
//! Enabling TX follows the vendor reverse-charging sequence: verify SOC and
//! battery temperature, close the SC8541 OVP gate (`0x40` bit 5), ramp the
//! PMIC reverse boost from 5.0 V to 9.0 V over the ADSP GLINK helpers exported
//! by `xiaomi_mca_chg`, self-check the SC96281 I2C link on scratch register
//! `0x01CF`, and finally write the enter-TX command to `0x0100`.  While active
//! the driver polls every 250 ms, acknowledges interrupts through `0x010C`,
//! enables TX FOD on `GET_RX`, reads telemetry, and performs the full shutdown
//! sequence on ping/CEP/EPT timeouts, FOD, protection errors, wired-charger
//! insertion, low battery SOC, high battery/cell temperature, high die
//! temperature, user disable, or driver unbind/shutdown.
//!
//! Firmware/MTP programming is intentionally impossible: every register write
//! goes through [`write_reg`], which rejects the MTP/firmware register ranges
//! (`0xFF00..=0xFFFF`, `0x7004`, `0x7008`, `0x03C0`, `0x0004`, `0x0008`) and
//! rejects any write to `0x0100` that is not one of the known safe TX command
//! words (in particular bit 31, the firmware-download entry bit, can never be
//! written).
//!
//! When no device-tree node is present yet, module load creates an I2C client
//! for `sc96281` at address `0x33` on the adapter that already carries the
//! `sc8541` master at `0x6a` (override with the `bus=` module parameter).  The
//! driver also matches the device-tree compatible
//! `"sc,sc96281-wireless-charger"` when a node is added later.

use core::fmt::Write as _;

use kernel::{
    bindings,
    device::{Core, DeviceContext},
    error::code::{EINVAL, EIO, ENODEV, EPERM},
    fs::{File, Kiocb},
    i2c,
    iov::{IovIterDest, IovIterSource},
    miscdevice::{MiscDevice, MiscDeviceOptions, MiscDeviceRegistration},
    of,
    prelude::*,
    str::Formatter,
    sync::{aref::ARef, new_mutex, Arc, Mutex},
    time::{delay, msecs_to_jiffies, Delta, Instant, Monotonic},
    workqueue::{self, impl_has_delayed_work, new_delayed_work, DelayedWork, WorkItem},
};

/// SC8541 charge pump master address on the shared I2C bus.
const SC8541_MASTER_ADDR: u16 = 0x6a;
/// SC8541 OVP gate control register.
const SC8541_REG_OVPGATE: u8 = 0x40;
/// SC8541 OVP gate enable bit (bit 5).
const SC8541_OVPGATE_EN: u8 = 0x20;

/// SC96281 chip ID register (read-only).
const WLS_REG_CHIP_ID: u16 = 0x0000;
/// SC96281 firmware version register (read-only, never written).
const WLS_REG_FW_VERSION: u16 = 0x0004;
/// SC96281 mode command register.
const WLS_REG_MODE_CMD: u16 = 0x0100;
/// SC96281 interrupt status register.
const WLS_REG_INT_STATUS: u16 = 0x0108;
/// SC96281 interrupt clear register.
const WLS_REG_INT_CLEAR: u16 = 0x010c;
/// SC96281 TX output voltage telemetry register (u16, mV).
const WLS_REG_VOUT: u16 = 0x0160;
/// SC96281 TX output current telemetry register (u16, raw).
const WLS_REG_IOUT: u16 = 0x0164;
/// SC96281 TX rectified voltage telemetry register (u16, raw).
const WLS_REG_VRECT: u16 = 0x0168;
/// SC96281 die temperature register (u16, 0.1 C).
const WLS_REG_TDIE: u16 = 0x0178;
/// SC96281 TX error/protection code register (u8).
const WLS_REG_ERR_CODE: u16 = 0x0191;
/// SC96281 I2C self-check scratch register.
const WLS_REG_SELF_CHECK: u16 = 0x01cf;

/// Enter Qi TX mode (`0x0100`).
const WLS_CMD_ENTER_TX: u32 = 0x0008_0000;
/// Exit TX mode (`0x0100`).
const WLS_CMD_EXIT_TX: u32 = 0x0004_0000;
/// Enable TX foreign-object detection (`0x0100`).
const WLS_CMD_TX_FOD_EN: u32 = 0x0100_0000;
/// Disable TX foreign-object detection (`0x0100`).
const WLS_CMD_TX_FOD_DIS: u32 = 0x0200_0000;

/// `0x0108` bit 21: `RTX_INT_PING`.
const WLS_INT_PING: u32 = 1 << 21;
/// `0x0108` bit 14: `RTX_INT_GET_RX`.
const WLS_INT_GET_RX: u32 = 1 << 14;
/// `0x0108` bit 19: `RTX_INT_CEP_TIMEOUT`.
const WLS_INT_CEP_TIMEOUT: u32 = 1 << 19;
/// `0x0108` bit 15: `RTX_INT_EPT`.
const WLS_INT_EPT: u32 = 1 << 15;
/// `0x0108` bit 18: `RTX_INT_GET_TX`.
const WLS_INT_GET_TX: u32 = 1 << 18;
/// `0x0108` bit 17: `RTX_INT_FOD`.
const WLS_INT_FOD: u32 = 1 << 17;
/// `0x0108` bit 9: `RTX_INT_EPT_PKT`.
const WLS_INT_EPT_PKT: u32 = 1 << 9;
/// `0x0108` bit 25: `RTX_INT_ERR_CODE`.
const WLS_INT_ERR_CODE: u32 = 1 << 25;

/// Polling period of the TX state machine (ms).
const POLL_INTERVAL_MS: u32 = 250;
/// Number of 250 ms ticks between battery SOC/temperature safety polls.
const SAFETY_POLL_TICKS: u32 = 4;
/// Number of 250 ms ticks between telemetry log lines.
const TELEMETRY_LOG_TICKS: u32 = 4;
/// Initial ping timeout: 20 s without any receiver activity.
const PING_TIMEOUT_MS: i64 = 20_000;
/// Transfer timeout after `RTX_INT_PING`: 25 s waiting for `GET_RX`.
const TRANSFER_TIMEOUT_MS: i64 = 25_000;
/// CEP/EPT removal timeout: 5 s.
const MOVE_TIMEOUT_MS: i64 = 5_000;

/// Minimum battery state of charge to start and keep TX enabled (%).
const SOC_MIN_PCT: i32 = 20;
/// Maximum cell temperature allowed to start TX (0.1 C).
const CELL_TEMP_START_MAX: i32 = 420;
/// Maximum cell temperature allowed while TX is active (0.1 C).
const CELL_TEMP_RUN_MAX: i32 = 450;
/// Maximum SC96281 die temperature allowed while TX is active (0.1 C).
const TDIE_MAX_RAW: u16 = 750;

/// Initial reverse boost voltage (mV).
const BOOST_INIT_MV: u32 = 5000;
/// Soft-start ramp start voltage (mV).
const BOOST_RAMP_START_MV: u32 = 5500;
/// Soft-start ramp step (mV).
const BOOST_STEP_MV: u32 = 500;
/// Maximum reverse boost voltage (mV).
const BOOST_MAX_MV: u32 = 9000;
/// Boost voltage used while shutting down (mV).
const BOOST_OFF_MV: u32 = 5200;
/// Delay after each boost ramp step (ms).
const BOOST_RAMP_STEP_MS: i64 = 20;
/// Delay between boost disable and OVP gate restore (ms).
const BOOST_OFF_SETTLE_MS: i64 = 100;
/// Delay after closing the SC8541 OVP gate before enabling the boost (ms).
const OVPGATE_SETTLE_MS: i64 = 100;
/// Delay after writing the self-check scratch register (ms).
const SELF_CHECK_DELAY_MS: i64 = 20;
/// Self-check scratch value written to `0x01CF`.
const SELF_CHECK_VALUE: u8 = 0x55;
/// Maximum I2C self-check attempts.
const SELF_CHECK_ATTEMPTS: u32 = 3;
/// Maximum SC8541 OVP gate read-back verify attempts.
const OVPGATE_ATTEMPTS: u32 = 10;
/// Delay between SC8541 OVP gate read-back attempts (ms).
const OVPGATE_RETRY_MS: i64 = 10;

/// `I2C_M_RD` flag of `struct i2c_msg`.
const I2C_M_RD_FLAG: u16 = 0x0001;

// Coordination helpers exported by `xiaomi_mca_chg` (`EXPORT_SYMBOL_GPL`).
extern "C" {
    fn xiaomi_mca_set_rev_boost_mv(mv: u32) -> i32;
    fn xiaomi_mca_set_rev_boost_enable(enable: bool) -> i32;
    fn xiaomi_mca_read_cell_temp(t_min: *mut i32, t_max: *mut i32) -> i32;
    fn xiaomi_mca_is_usb_online() -> bool;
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

fn boost_set_mv(mv: u32) -> Result {
    // SAFETY: The exported helper only reads its scalar argument and may sleep.
    let ret = unsafe { xiaomi_mca_set_rev_boost_mv(mv) };
    check_ret(ret)
}

fn boost_set_enable(enable: bool) -> Result {
    // SAFETY: The exported helper only reads its scalar argument and may sleep.
    let ret = unsafe { xiaomi_mca_set_rev_boost_enable(enable) };
    check_ret(ret)
}

fn usb_online() -> bool {
    // SAFETY: The exported helper takes no arguments and may sleep.
    unsafe { xiaomi_mca_is_usb_online() }
}

struct Cells {
    soc_max: i32,
}

fn read_cells() -> Result<Cells> {
    let mut vbat_min_mv = 0;
    let mut vbat_max_mv = 0;
    let mut soc_max = 0;

    // SAFETY: All output pointers are valid, writable and point to distinct local variables.
    let ret = unsafe { xiamca_read_cells(&mut vbat_min_mv, &mut vbat_max_mv, &mut soc_max) };
    check_ret(ret)?;

    Ok(Cells { soc_max })
}

struct CellTemp {
    t_max: i32,
}

fn read_cell_temp() -> Result<CellTemp> {
    let mut t_min = 0;
    let mut t_max = 0;

    // SAFETY: All output pointers are valid, writable and point to distinct local variables.
    let ret = unsafe { xiaomi_mca_read_cell_temp(&mut t_min, &mut t_max) };
    check_ret(ret)?;

    Ok(CellTemp { t_max })
}

/// Obtain the raw `struct i2c_client *` backing an [`i2c::I2cClient`].
fn raw_client<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> *mut bindings::i2c_client {
    // `i2c::I2cClient` is `#[repr(transparent)]` over `bindings::i2c_client`, so the
    // pointer cast preserves the address of the embedded C structure.
    core::ptr::from_ref(dev)
        .cast::<bindings::i2c_client>()
        .cast_mut()
}

fn adapter_of<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> *mut bindings::i2c_adapter {
    // SAFETY: `dev` is a live I2C client, so its `adapter` pointer is valid while `dev` exists.
    unsafe { (*raw_client(dev)).adapter }
}

/// Raw I2C write to an arbitrary address on the client's adapter.
fn i2c_write<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, addr: u16, payload: &[u8]) -> Result {
    let adap = adapter_of(dev);
    if adap.is_null() {
        return Err(ENODEV);
    }
    let len = u16::try_from(payload.len()).map_err(|_| EINVAL)?;
    let mut msg = bindings::i2c_msg {
        addr,
        flags: 0,
        len,
        buf: payload.as_ptr().cast_mut(),
    };
    // SAFETY: `adap` is valid, `msg` describes a single valid write buffer that outlives the
    // call, and `i2c_transfer()` may sleep.
    let ret = unsafe { bindings::i2c_transfer(adap, &mut msg, 1) };
    if ret == 1 {
        Ok(())
    } else if ret < 0 {
        Err(Error::from_errno(ret))
    } else {
        Err(EIO)
    }
}

/// Raw I2C read with a 16-bit big-endian register address (SC96281 protocol).
fn i2c_read_reg<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    addr: u16,
    reg: u16,
    out: &mut [u8],
) -> Result {
    let adap = adapter_of(dev);
    if adap.is_null() {
        return Err(ENODEV);
    }
    let len = u16::try_from(out.len()).map_err(|_| EINVAL)?;
    let mut regbuf = [(reg >> 8) as u8, (reg & 0xff) as u8];
    let mut msgs = [
        bindings::i2c_msg {
            addr,
            flags: 0,
            len: 2,
            buf: regbuf.as_mut_ptr(),
        },
        bindings::i2c_msg {
            addr,
            flags: I2C_M_RD_FLAG,
            len,
            buf: out.as_mut_ptr(),
        },
    ];
    // SAFETY: `adap` is valid, both messages describe valid buffers that outlive the call, and
    // `i2c_transfer()` may sleep.
    let ret = unsafe { bindings::i2c_transfer(adap, msgs.as_mut_ptr(), 2) };
    if ret == 2 {
        Ok(())
    } else if ret < 0 {
        Err(Error::from_errno(ret))
    } else {
        Err(EIO)
    }
}

/// Return whether a write to `reg` is part of the forbidden MTP/firmware surface.
fn is_forbidden_write(reg: u16, data: &[u8]) -> bool {
    // MTP command/status window (`0xFFE0..=0xFFE8` and the whole `0xFF00` page).
    if reg >= 0xff00 {
        return true;
    }
    match reg {
        // MTP unlock/config registers, firmware page buffer, version/CRC registers.
        0x7004 | 0x7008 | 0x03c0 | 0x0004 | 0x0008 => true,
        // Only the known safe TX command words may ever be written to `0x0100`.
        WLS_REG_MODE_CMD => {
            if data.len() != 4 {
                return true;
            }
            let cmd = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            if cmd & 0x8000_0000 != 0 {
                return true;
            }
            !matches!(
                cmd,
                WLS_CMD_ENTER_TX | WLS_CMD_EXIT_TX | WLS_CMD_TX_FOD_EN | WLS_CMD_TX_FOD_DIS
            )
        }
        _ => false,
    }
}

/// SC96281 register write using 4-byte aligned 32-bit word access (hardware
/// requires `addr & ~3` and 4-byte length; sub-word writes do read-modify-write).
fn write_reg<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16, data: &[u8]) -> Result {
    let aligned = reg & !3;
    let off = usize::from(reg & 3);
    if data.is_empty() || off + data.len() > 4 {
        return Err(EINVAL);
    }
    if is_forbidden_write(reg, data) || (aligned != reg && is_forbidden_write(aligned, data)) {
        dev_err!(
            dev.as_ref(),
            "SC96281: refusing write to protected MTP/firmware register 0x{:04x} (len {})\n",
            reg,
            data.len(),
        );
        return Err(EPERM);
    }
    let mut word = [0u8; 4];
    if off == 0 && data.len() == 4 {
        word.copy_from_slice(data);
    } else {
        i2c_read_reg(dev, dev.addr(), aligned, &mut word)?;
        word[off..off + data.len()].copy_from_slice(data);
        if is_forbidden_write(aligned, &word) {
            return Err(EPERM);
        }
    }
    let mut buf = [0u8; 6];
    buf[0] = (aligned >> 8) as u8;
    buf[1] = (aligned & 0xff) as u8;
    buf[2..6].copy_from_slice(&word);
    i2c_write(dev, dev.addr(), &buf)
}

/// SC96281 register read using 4-byte aligned 32-bit word access.
fn read_reg<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16, buf: &mut [u8]) -> Result {
    let aligned = reg & !3;
    let off = usize::from(reg & 3);
    if buf.is_empty() || off + buf.len() > 4 {
        return Err(EINVAL);
    }
    let mut word = [0u8; 4];
    i2c_read_reg(dev, dev.addr(), aligned, &mut word)?;
    buf.copy_from_slice(&word[off..off + buf.len()]);
    Ok(())
}

fn read_u32<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16) -> Result<u32> {
    let mut buf = [0u8; 4];
    read_reg(dev, reg, &mut buf)?;
    Ok(u32::from_le_bytes(buf))
}

fn read_u16<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16) -> Result<u16> {
    let mut buf = [0u8; 2];
    read_reg(dev, reg, &mut buf)?;
    Ok(u16::from_le_bytes(buf))
}

fn read_u8<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16) -> Result<u8> {
    let mut buf = [0u8; 1];
    read_reg(dev, reg, &mut buf)?;
    Ok(buf[0])
}

fn write_u32<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16, val: u32) -> Result {
    write_reg(dev, reg, &val.to_le_bytes())
}

fn write_u8<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u16, val: u8) -> Result {
    write_reg(dev, reg, &[val])
}

fn sc8541_read_u8<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u8) -> Result<u8> {
    let adap = adapter_of(dev);
    if adap.is_null() {
        return Err(ENODEV);
    }
    let mut regbuf = [reg];
    let mut val = [0u8; 1];
    let mut msgs = [
        bindings::i2c_msg {
            addr: SC8541_MASTER_ADDR,
            flags: 0,
            len: 1,
            buf: regbuf.as_mut_ptr(),
        },
        bindings::i2c_msg {
            addr: SC8541_MASTER_ADDR,
            flags: I2C_M_RD_FLAG,
            len: 1,
            buf: val.as_mut_ptr(),
        },
    ];
    // SAFETY: `adap` is valid, both messages describe valid buffers that outlive the call, and
    // `i2c_transfer()` may sleep.
    let ret = unsafe { bindings::i2c_transfer(adap, msgs.as_mut_ptr(), 2) };
    if ret == 2 {
        Ok(val[0])
    } else if ret < 0 {
        Err(Error::from_errno(ret))
    } else {
        Err(EIO)
    }
}

fn sc8541_write_u8<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reg: u8, val: u8) -> Result {
    let payload = [reg, val];
    i2c_write(dev, SC8541_MASTER_ADDR, &payload)
}

/// Read-modify-write the SC8541 master OVP gate bit with read-back verification.
fn sc8541_set_ovpgate<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, enable: bool) -> Result {
    let want = if enable { SC8541_OVPGATE_EN } else { 0 };
    for attempt in 1..=OVPGATE_ATTEMPTS {
        let cur = sc8541_read_u8(dev, SC8541_REG_OVPGATE)?;
        let new = (cur & !SC8541_OVPGATE_EN) | want;
        sc8541_write_u8(dev, SC8541_REG_OVPGATE, new)?;
        let readback = sc8541_read_u8(dev, SC8541_REG_OVPGATE)?;
        if readback & SC8541_OVPGATE_EN == want {
            dev_info!(
                dev.as_ref(),
                "SC8541 at 0x{:02x}: OVP gate {} (0x40=0x{:02x}, attempt {})\n",
                SC8541_MASTER_ADDR,
                if enable { "opened" } else { "closed" },
                readback,
                attempt,
            );
            return Ok(());
        }
        delay::fsleep(Delta::from_millis(OVPGATE_RETRY_MS));
    }
    dev_err!(
        dev.as_ref(),
        "SC8541 at 0x{:02x}: OVP gate {} verification failed\n",
        SC8541_MASTER_ADDR,
        if enable { "open" } else { "close" },
    );
    Err(EIO)
}

/// Unconditional TX shutdown sequence: exit TX, drop boost to 5.2 V, disable
/// boost, wait 100 ms, then restore the SC8541 OVP gate.
fn full_shutdown<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>, reason: &'static str) {
    dev_info!(
        dev.as_ref(),
        "SC96281: running TX shutdown sequence ({})\n",
        reason,
    );
    match write_u32(dev, WLS_REG_MODE_CMD, WLS_CMD_EXIT_TX) {
        Ok(()) => dev_info!(dev.as_ref(), "SC96281: exit TX mode success\n"),
        Err(err) => dev_warn!(dev.as_ref(), "SC96281: exit TX mode failed: {:?}\n", err),
    }
    if let Err(err) = boost_set_mv(BOOST_OFF_MV) {
        dev_warn!(
            dev.as_ref(),
            "SC96281: reverse boost 5200 mV failed: {:?}\n",
            err,
        );
    }
    if let Err(err) = boost_set_enable(false) {
        dev_warn!(
            dev.as_ref(),
            "SC96281: reverse boost disable failed: {:?}\n",
            err,
        );
    }
    delay::fsleep(Delta::from_millis(BOOST_OFF_SETTLE_MS));
    if let Err(err) = sc8541_set_ovpgate(dev, true) {
        dev_warn!(
            dev.as_ref(),
            "SC96281: SC8541 OVP gate restore failed: {:?}\n",
            err,
        );
    }
}

/// Hardware bring-up sequence for reverse wireless TX.
fn enable_hw<Ctx: DeviceContext>(dev: &i2c::I2cClient<Ctx>) -> Result<(), &'static str> {
    dev_info!(
        dev.as_ref(),
        "SC96281: closing SC8541 OVP gate and starting reverse boost ramp\n",
    );
    sc8541_set_ovpgate(dev, false).map_err(|_| "SC8541 OVP gate close failed")?;
    delay::fsleep(Delta::from_millis(OVPGATE_SETTLE_MS));

    boost_set_mv(BOOST_INIT_MV).map_err(|_| "reverse boost 5000 mV failed")?;
    boost_set_enable(true).map_err(|_| "reverse boost enable failed")?;

    let mut mv = BOOST_RAMP_START_MV;
    while mv <= BOOST_MAX_MV {
        boost_set_mv(mv).map_err(|_| "reverse boost ramp failed")?;
        delay::fsleep(Delta::from_millis(BOOST_RAMP_STEP_MS));
        mv += BOOST_STEP_MV;
    }

    delay::fsleep(Delta::from_millis(SELF_CHECK_DELAY_MS));
    let mut ok = false;
    for attempt in 1..=SELF_CHECK_ATTEMPTS {
        if let Err(err) = write_u8(dev, WLS_REG_SELF_CHECK, SELF_CHECK_VALUE) {
            dev_warn!(
                dev.as_ref(),
                "SC96281: i2c self-check write attempt {} failed: {:?}\n",
                attempt,
                err,
            );
            delay::fsleep(Delta::from_millis(SELF_CHECK_DELAY_MS));
            continue;
        }
        delay::fsleep(Delta::from_millis(SELF_CHECK_DELAY_MS));
        match read_u8(dev, WLS_REG_SELF_CHECK) {
            Ok(v) if v == SELF_CHECK_VALUE => {
                ok = true;
                break;
            }
            Ok(v) => dev_warn!(
                dev.as_ref(),
                "SC96281: i2c self-check attempt {} read 0x{:02x}\n",
                attempt,
                v,
            ),
            Err(err) => dev_warn!(
                dev.as_ref(),
                "SC96281: i2c self-check attempt {} failed: {:?}\n",
                attempt,
                err,
            ),
        }
    }
    if !ok {
        return Err("i2c self-check failed");
    }

    write_u32(dev, WLS_REG_MODE_CMD, WLS_CMD_ENTER_TX).map_err(|_| "enter TX mode write failed")?;
    dev_info!(dev.as_ref(), "SC96281: enter TX mode success\n");
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Off,
    WaitPing,
    Transfer,
}

fn phase_name(phase: Phase) -> &'static str {
    match phase {
        Phase::Off => "off",
        Phase::WaitPing => "wait_ping",
        Phase::Transfer => "transfer",
    }
}

/// Runtime state protected by the per-device mutex.
struct WlsState {
    stopped: bool,
    started: bool,
    req_enable: bool,
    active: bool,
    phase: Phase,
    ticks: u32,
    deadline: Option<Instant<Monotonic>>,
    deadline_reason: &'static str,
    last_reason: &'static str,
    err_code: u8,
    vout_mv: u16,
    vrect_mv: u16,
    iout_raw: u16,
    tdie_raw: u16,
}

impl WlsState {
    const fn new(req_enable: bool) -> Self {
        Self {
            stopped: false,
            started: false,
            req_enable,
            active: false,
            phase: Phase::Off,
            ticks: 0,
            deadline: None,
            deadline_reason: "",
            last_reason: "",
            err_code: 0,
            vout_mv: 0,
            vrect_mv: 0,
            iout_raw: 0,
            tdie_raw: 0,
        }
    }
}

/// Check admission conditions and run the full TX enable sequence.
fn start_tx<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    ctrl: &mut WlsState,
) -> Result<(), &'static str> {
    if !ctrl.req_enable {
        return Err("disabled");
    }
    if usb_online() {
        return Err("usb online");
    }
    let cells = read_cells().map_err(|_| "battery SOC unavailable")?;
    if cells.soc_max < SOC_MIN_PCT {
        return Err("battery SOC < 20%");
    }
    let temp = read_cell_temp().map_err(|_| "battery temperature unavailable")?;
    if temp.t_max > CELL_TEMP_START_MAX {
        return Err("battery temperature > 42 C");
    }

    dev_info!(
        dev.as_ref(),
        "SC96281: enabling reverse wireless TX (soc={}%, tmax={}.{} C)\n",
        cells.soc_max,
        temp.t_max / 10,
        (temp.t_max % 10).abs(),
    );

    if let Err(reason) = enable_hw(dev) {
        dev_warn!(dev.as_ref(), "SC96281: TX enable failed: {}\n", reason);
        full_shutdown(dev, reason);
        return Err(reason);
    }

    ctrl.active = true;
    ctrl.phase = Phase::WaitPing;
    ctrl.deadline = Some(Instant::now() + Delta::from_millis(PING_TIMEOUT_MS));
    ctrl.deadline_reason = "ping timeout";
    ctrl.err_code = 0;
    ctrl.vout_mv = 0;
    ctrl.vrect_mv = 0;
    ctrl.iout_raw = 0;
    ctrl.tdie_raw = 0;
    ctrl.last_reason = "";
    dev_info!(
        dev.as_ref(),
        "SC96281: reverse wireless TX active (ping timeout {} ms)\n",
        PING_TIMEOUT_MS,
    );
    Ok(())
}

/// One 250 ms tick while TX is active.  Returns the exit reason on failure.
fn active_tick<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    ctrl: &mut WlsState,
) -> Result<(), &'static str> {
    if !ctrl.req_enable {
        return Err("user disable");
    }
    if usb_online() {
        return Err("usb online");
    }
    if ctrl.ticks % SAFETY_POLL_TICKS == 0 {
        let cells = read_cells().map_err(|_| "battery SOC unavailable")?;
        if cells.soc_max < SOC_MIN_PCT {
            return Err("battery SOC < 20%");
        }
        let temp = read_cell_temp().map_err(|_| "battery temperature unavailable")?;
        if temp.t_max > CELL_TEMP_RUN_MAX {
            return Err("battery temperature > 45 C");
        }
    }

    let ints = read_u32(dev, WLS_REG_INT_STATUS).map_err(|_| "int status read failed")?;
    write_u32(dev, WLS_REG_INT_CLEAR, ints).map_err(|_| "int clear write failed")?;

    if ints & WLS_INT_FOD != 0 {
        dev_warn!(dev.as_ref(), "SC96281: RTX_INT_FOD: fod!!\n");
        return Err("FOD");
    }
    if ints & WLS_INT_GET_TX != 0 {
        dev_info!(dev.as_ref(), "SC96281: RTX_INT_GET_TX: get tx!!\n");
        return Err("GET_TX");
    }
    if ints & WLS_INT_GET_RX != 0 && ctrl.phase != Phase::Transfer {
        ctrl.phase = Phase::Transfer;
        ctrl.deadline = None;
        ctrl.deadline_reason = "";
        write_u32(dev, WLS_REG_MODE_CMD, WLS_CMD_TX_FOD_EN).map_err(|_| "enable TX FOD failed")?;
        dev_info!(
            dev.as_ref(),
            "SC96281: RTX_INT_GET_RX: TX FOD enabled, power transfer started\n",
        );
    }
    if ints & WLS_INT_PING != 0 && ctrl.deadline.is_none() && ctrl.phase == Phase::WaitPing {
        dev_info!(dev.as_ref(), "SC96281: RTX_INT_PING\n");
        ctrl.deadline = Some(Instant::now() + Delta::from_millis(TRANSFER_TIMEOUT_MS));
        ctrl.deadline_reason = "transfer timeout";
    }
    if ints & WLS_INT_CEP_TIMEOUT != 0 {
        dev_info!(dev.as_ref(), "SC96281: RTX_INT_CEP_TIMEOUT\n");
        ctrl.phase = Phase::WaitPing;
        ctrl.deadline = Some(Instant::now() + Delta::from_millis(MOVE_TIMEOUT_MS));
        ctrl.deadline_reason = "cep timeout";
    }
    if ints & WLS_INT_EPT != 0 {
        dev_info!(dev.as_ref(), "SC96281: RTX_INT_EPT\n");
        ctrl.phase = Phase::WaitPing;
        ctrl.deadline = Some(Instant::now() + Delta::from_millis(MOVE_TIMEOUT_MS));
        ctrl.deadline_reason = "ept timeout";
    }
    if ints & WLS_INT_EPT_PKT != 0 {
        dev_info!(dev.as_ref(), "SC96281: RTX_INT_EPT_PKT\n");
    }
    let err = read_u8(dev, WLS_REG_ERR_CODE).map_err(|_| "err code read failed")?;
    let prev_err = ctrl.err_code;
    ctrl.err_code = err;
    // Hardware/thermal/FOD protection faults are 0x01..=0x0b (OVP/OCP/LVP/OTP/FOD).
    // Codes >= 0x0c (e.g. 0x12 SS_TIMEOUT) are normal Qi ping/negotiation timeouts.
    if (0x01..=0x0b).contains(&err) {
        dev_warn!(
            dev.as_ref(),
            "SC96281: TX hardware protection fault 0x{:02x}\n",
            err,
        );
        return Err("tx protection error");
    }
    if (ints & WLS_INT_ERR_CODE != 0) && err != 0 && err != prev_err {
        dev_info!(
            dev.as_ref(),
            "SC96281: TX protocol status code 0x{:02x} (continuing ping)\n",
            err,
        );
    }

    let vout = read_u16(dev, WLS_REG_VOUT).map_err(|_| "vout read failed")?;
    let iout = read_u16(dev, WLS_REG_IOUT).map_err(|_| "iout read failed")?;
    let vrect = read_u16(dev, WLS_REG_VRECT).map_err(|_| "vrect read failed")?;
    let tdie = read_u16(dev, WLS_REG_TDIE).map_err(|_| "tdie read failed")?;
    ctrl.vout_mv = vout;
    ctrl.iout_raw = iout;
    ctrl.vrect_mv = vrect;
    ctrl.tdie_raw = tdie;

    if tdie > TDIE_MAX_RAW {
        dev_warn!(dev.as_ref(), "SC96281: tdie {} (0.1 C) > 75 C\n", tdie);
        return Err("tdie > 75 C");
    }

    if let Some(deadline) = ctrl.deadline {
        if !deadline.elapsed().is_negative() {
            return Err(ctrl.deadline_reason);
        }
    }

    if ctrl.ticks % TELEMETRY_LOG_TICKS == 0 {
        dev_info!(
            dev.as_ref(),
            "SC96281 TX: phase={} ints=0x{:08x} vout={} mV vrect={} mV iout_raw={} tdie={}.{} C err=0x{:02x}\n",
            phase_name(ctrl.phase),
            ints,
            vout,
            vrect,
            iout,
            tdie / 10,
            tdie % 10,
            err,
        );
    }
    Ok(())
}

/// Stop TX and always run the complete shutdown sequence.
fn stop_tx<Ctx: DeviceContext>(
    dev: &i2c::I2cClient<Ctx>,
    ctrl: &mut WlsState,
    reason: &'static str,
) {
    dev_info!(
        dev.as_ref(),
        "SC96281: stopping reverse wireless TX: {}\n",
        reason,
    );
    full_shutdown(dev, reason);
    ctrl.active = false;
    ctrl.req_enable = false;
    ctrl.phase = Phase::Off;
    ctrl.deadline = None;
    ctrl.deadline_reason = "";
    ctrl.last_reason = reason;
    ctrl.vout_mv = 0;
    ctrl.vrect_mv = 0;
    ctrl.iout_raw = 0;
    ctrl.tdie_raw = 0;
}

/// Periodic 250 ms delayed work callback.
fn wls_tick(data: Arc<WlsData>) {
    let dev: &i2c::I2cClient = &data.idev;
    let mut ctrl = data.control.lock();
    if ctrl.stopped {
        return;
    }

    ctrl.ticks = ctrl.ticks.wrapping_add(1);

    if ctrl.active {
        if let Err(reason) = active_tick(dev, &mut ctrl) {
            stop_tx(dev, &mut ctrl, reason);
        }
    } else {
        ctrl.phase = Phase::Off;
        if ctrl.req_enable {
            if let Err(reason) = start_tx(dev, &mut ctrl) {
                dev_warn!(
                    dev.as_ref(),
                    "SC96281: reverse wireless TX not started: {}\n",
                    reason,
                );
                ctrl.req_enable = false;
                ctrl.last_reason = reason;
            }
        }
    }

    // Requeue while still holding the lock so teardown cannot cancel between the check and
    // the enqueue.
    if !ctrl.stopped {
        let _ = workqueue::system_dfl()
            .enqueue_delayed(data.clone(), msecs_to_jiffies(POLL_INTERVAL_MS));
    }
}

/// Cancel the embedded delayed work and wait for a running tick to finish.
fn cancel_delayed_work_sync(data: &WlsData) {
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

/// Per-device driver data.  Also the delayed-work item pointer.
#[pin_data]
struct WlsData {
    idev: ARef<i2c::I2cClient>,
    #[pin]
    work: DelayedWork<WlsData>,
    #[pin]
    control: Mutex<WlsState>,
}

impl_has_delayed_work! {
    impl HasDelayedWork<WlsData> for WlsData { self.work }
}

impl WorkItem for WlsData {
    type Pointer = Arc<WlsData>;

    fn run(this: Arc<Self>) {
        wls_tick(this);
    }
}

kernel::sync::global_lock! {
    // SAFETY: Initialized once in `Sc96281Module::init` before any probe or misc open.
    unsafe(uninit) static WLS_DATA: Mutex<Option<Arc<WlsData>>> = None;
}

fn register_data(data: Arc<WlsData>) {
    let mut slot = WLS_DATA.lock();
    *slot = Some(data);
}

fn unregister_data(addr: u16) {
    let mut slot = WLS_DATA.lock();
    if matches!(slot.as_ref(), Some(data) if data.idev.addr() == addr) {
        *slot = None;
    }
}

fn current_data() -> Option<Arc<WlsData>> {
    let slot = WLS_DATA.lock();
    slot.as_ref().cloned()
}

/// Tear down the state machine: stop polling and run the shutdown sequence if TX is on.
fn wls_teardown<'bound>(
    dev: &'bound i2c::I2cClient<Core<'_>>,
    this: Pin<&Arc<WlsData>>,
    reason: &'static str,
) {
    let data: &WlsData = &**this;
    let (started, active) = {
        let mut ctrl = data.control.lock();
        let started = ctrl.started;
        let active = ctrl.active;
        ctrl.stopped = true;
        ctrl.req_enable = false;
        (started, active)
    };

    if started {
        cancel_delayed_work_sync(data);
    }

    if active {
        let mut ctrl = data.control.lock();
        stop_tx(dev, &mut ctrl, reason);
    }
}

/// `/dev/sc96281_wls` control/status misc device.
#[pin_data]
struct WlsDev {}

fn parse_enable(text: &str) -> Result<bool> {
    let value = if let Some(rest) = text.strip_prefix("enable_tx=") {
        rest.trim()
    } else {
        text
    };
    match value {
        "1" | "on" | "enable" | "true" | "yes" => Ok(true),
        "0" | "off" | "disable" | "false" | "no" => Ok(false),
        _ => Err(EINVAL),
    }
}

fn format_no_device(buf: &mut [u8]) -> usize {
    let mut f = Formatter::new(buf);
    let _ = write!(
        &mut f,
        "enable_tx=0 active=0 state=off status=no_device vout_mv=0 vrect_mv=0 iout_raw=0 tdie_c=0 err_code=0x00 reason=not_probed\n",
    );
    f.bytes_written()
}

fn format_status(ctrl: &WlsState, buf: &mut [u8]) -> usize {
    let (status, active) = if ctrl.active {
        match ctrl.phase {
            Phase::Transfer => ("power_transfer", 1u8),
            _ => ("pinging", 1u8),
        }
    } else {
        ("disabled", 0u8)
    };
    let reason = if ctrl.last_reason.is_empty() {
        "none"
    } else {
        ctrl.last_reason
    };
    let mut f = Formatter::new(buf);
    let _ = write!(
        &mut f,
        "enable_tx={} active={} state={} status={} vout_mv={} vrect_mv={} iout_raw={} tdie_c={} err_code=0x{:02x} reason={}\n",
        u8::from(ctrl.req_enable),
        active,
        phase_name(ctrl.phase),
        status,
        ctrl.vout_mv,
        ctrl.vrect_mv,
        ctrl.iout_raw,
        ctrl.tdie_raw / 10,
        ctrl.err_code,
        reason,
    );
    f.bytes_written()
}

#[vtable]
impl MiscDevice for WlsDev {
    type File = ();

    fn open(_file: &File, _misc: &MiscDeviceRegistration<Self>) -> Result<()> {
        Ok(())
    }

    fn read_iter(mut kiocb: Kiocb<'_, Self::File>, iov: &mut IovIterDest<'_>) -> Result<usize> {
        let mut buf = [0u8; 256];
        let len = match current_data() {
            Some(data) => {
                let ctrl = data.control.lock();
                format_status(&ctrl, &mut buf)
            }
            None => format_no_device(&mut buf),
        };
        iov.simple_read_from_buffer(kiocb.ki_pos_mut(), &buf[..len])
    }

    fn write_iter(mut kiocb: Kiocb<'_, Self::File>, iov: &mut IovIterSource<'_>) -> Result<usize> {
        let total = iov.len();
        let mut buf = [0u8; 32];
        if total == 0 || total > buf.len() {
            return Err(EINVAL);
        }
        let len = iov.copy_from_iter(&mut buf[..total]);
        let text = core::str::from_utf8(&buf[..len])
            .map_err(|_| EINVAL)?
            .trim();
        let enable = parse_enable(text)?;
        let data = current_data().ok_or(ENODEV)?;
        let mut ctrl = data.control.lock();
        if ctrl.stopped {
            return Err(ENODEV);
        }
        ctrl.req_enable = enable;
        if enable {
            ctrl.last_reason = "";
        } else {
            ctrl.last_reason = "user disable";
        }
        *kiocb.ki_pos_mut() = 0;
        Ok(len)
    }
}

struct FindAdapterState {
    want_addr: u16,
    adapter_nr: i32,
}

unsafe extern "C" fn find_adapter_cb(dev: *mut bindings::device, data: *mut c_void) -> c_int {
    // SAFETY: `data` points to the caller's `FindAdapterState` and `dev` is a valid device.
    let state = unsafe { &mut *data.cast::<FindAdapterState>() };
    // SAFETY: `dev` is a valid device pointer provided by the I2C bus iterator.
    let client = unsafe { bindings::i2c_verify_client(dev) };
    if client.is_null() {
        return 0;
    }
    // SAFETY: `i2c_verify_client()` returned a valid `i2c_client` pointer.
    let addr = unsafe { (*client).addr };
    if addr == state.want_addr {
        // SAFETY: A registered `i2c_client` always has a valid `adapter` pointer.
        let adap = unsafe { (*client).adapter };
        if !adap.is_null() {
            // SAFETY: `adap` is valid for the duration of the bus iteration.
            state.adapter_nr = unsafe { (*adap).nr };
            return 1;
        }
    }
    0
}

struct FindTargetState {
    adapter_nr: i32,
    target_addr: u16,
    found: bool,
}

unsafe extern "C" fn find_target_cb(dev: *mut bindings::device, data: *mut c_void) -> c_int {
    // SAFETY: `data` points to the caller's `FindTargetState` and `dev` is a valid device.
    let state = unsafe { &mut *data.cast::<FindTargetState>() };
    // SAFETY: `dev` is a valid device pointer provided by the I2C bus iterator.
    let client = unsafe { bindings::i2c_verify_client(dev) };
    if client.is_null() {
        return 0;
    }
    // SAFETY: `i2c_verify_client()` returned a valid `i2c_client` pointer.
    let addr = unsafe { (*client).addr };
    if addr == state.target_addr {
        // SAFETY: A registered `i2c_client` always has a valid `adapter` pointer.
        let adap = unsafe { (*client).adapter };
        if adap.is_null() {
            return 0;
        }
        // SAFETY: `adap` is valid for the duration of the bus iteration.
        let adap_nr = unsafe { (*adap).nr };
        if adap_nr == state.adapter_nr {
            state.found = true;
            return 1;
        }
    }
    0
}

/// Wrapper owning a manually created I2C client (unregistered on drop).
struct ManualClient(*mut bindings::i2c_client);

// SAFETY: The pointer is owned by this wrapper and only passed to C APIs that accept a valid
// `i2c_client` pointer.
unsafe impl Send for ManualClient {}
// SAFETY: See above; no mutable state is shared through this wrapper.
unsafe impl Sync for ManualClient {}

impl Drop for ManualClient {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: `self.0` came from a successful `i2c_new_client_device()` call and is
            // unregistered exactly once here.
            unsafe { bindings::i2c_unregister_device(self.0) };
        }
    }
}

/// Locate the adapter carrying `sc8541@0x6a` and create an I2C client for `sc96281`.
fn create_manual_client() -> Result<ManualClient> {
    let target_addr = module_parameters::addr.value();
    let bus_param = module_parameters::bus.value();

    let adapter_nr = if bus_param >= 0 {
        bus_param
    } else {
        let mut state = FindAdapterState {
            want_addr: SC8541_MASTER_ADDR,
            adapter_nr: -1,
        };
        // SAFETY: `state` is valid for the duration of the call and the callback only mutates it.
        unsafe {
            let _ = bindings::i2c_for_each_dev(
                core::ptr::from_mut(&mut state).cast::<c_void>(),
                Some(find_adapter_cb),
            );
        }
        if state.adapter_nr < 0 {
            pr_err!(
                "sc96281_wls_rs: no I2C client at 0x{:02x} (sc8541 master) found; load sc8541_charger_rs first or pass bus=<n>\n",
                SC8541_MASTER_ADDR,
            );
            return Err(ENODEV);
        }
        state.adapter_nr
    };

    let mut target = FindTargetState {
        adapter_nr,
        target_addr,
        found: false,
    };
    // SAFETY: `target` is valid for the duration of the call and the callback only mutates it.
    unsafe {
        let _ = bindings::i2c_for_each_dev(
            core::ptr::from_mut(&mut target).cast::<c_void>(),
            Some(find_target_cb),
        );
    }
    if target.found {
        pr_info!(
            "sc96281_wls_rs: I2C client at 0x{:02x} already exists on adapter {}; using it\n",
            target_addr,
            adapter_nr,
        );
        return Ok(ManualClient(core::ptr::null_mut()));
    }

    // SAFETY: `adapter_nr` identifies the adapter carrying the SC8541 master or a user override.
    let adap = unsafe { bindings::i2c_get_adapter(adapter_nr) };
    if adap.is_null() {
        pr_err!("sc96281_wls_rs: I2C adapter {} not found\n", adapter_nr);
        return Err(ENODEV);
    }

    // SAFETY: An all-zero `i2c_board_info` is a valid empty board info.
    let mut info: bindings::i2c_board_info = unsafe { core::mem::zeroed() };
    info.addr = target_addr;
    for (i, b) in b"sc96281\0".iter().enumerate() {
        info.type_[i] = *b;
    }

    // SAFETY: `adap` is a valid adapter and `info` is a valid board info; the call may sleep.
    let client = unsafe { bindings::i2c_new_client_device(adap, &info) };
    // SAFETY: `adap` was obtained from `i2c_get_adapter()` and is released here.
    unsafe { bindings::i2c_put_adapter(adap) };

    let raw = client as usize;
    if raw == 0 || raw >= usize::MAX - 4094 {
        let err = if raw == 0 {
            ENODEV
        } else {
            Error::from_errno(raw as isize as i32)
        };
        pr_err!(
            "sc96281_wls_rs: failed to create I2C client 0x{:02x} on adapter {}: {:?}\n",
            target_addr,
            adapter_nr,
            err,
        );
        return Err(err);
    }

    pr_info!(
        "sc96281_wls_rs: created I2C client sc96281 at 0x{:02x} on adapter {}\n",
        target_addr,
        adapter_nr,
    );
    Ok(ManualClient(client))
}

struct Sc96281Wls;

kernel::i2c_device_table! {
    I2C_TABLE,
    <Sc96281Wls as i2c::Driver>::IdInfo,
    [
        (i2c::DeviceId::new(c"sc96281"), ()),
    ]
}

kernel::of_device_table! {
    OF_TABLE,
    <Sc96281Wls as i2c::Driver>::IdInfo,
    [
        (of::DeviceId::new(c"sc,sc96281-wireless-charger"), ()),
        (of::DeviceId::new(c"sc96281"), ()),
    ]
}

impl i2c::Driver for Sc96281Wls {
    type IdInfo = ();
    type Data<'bound> = Arc<WlsData>;

    const I2C_ID_TABLE: Option<i2c::IdTable<Self::IdInfo>> = Some(&I2C_TABLE);
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        idev: &'bound i2c::I2cClient<Core<'_>>,
        _id_info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev = idev.as_ref();

        match read_u32(idev, WLS_REG_CHIP_ID) {
            Ok(chip_id) => {
                let fw = read_u32(idev, WLS_REG_FW_VERSION).unwrap_or(0);
                dev_info!(
                    dev,
                    "SC96281 at 0x{:02x}: chip_id=0x{:08x} fw boot=0x{:02x} rx=0x{:02x} tx=0x{:02x}\n",
                    idev.addr(),
                    chip_id,
                    (fw >> 16) & 0xff,
                    (fw >> 8) & 0xff,
                    fw & 0xff,
                );
            }
            Err(_) => {
                // SC96281 is unpowered while idle (no RX pad and TX boost off).
                // Stock sc96281_comp.ko defers I2C check until after TX boost ramps up.
                dev_info!(
                    dev,
                    "SC96281 at 0x{:02x}: unpowered at probe (normal until TX boost enabled)\n",
                    idev.addr(),
                );
            }
        }

        let initial_req = module_parameters::enable_tx.value() != 0;
        let client: ARef<i2c::I2cClient> = idev.into();
        let data = Arc::pin_init::<Error>(
            try_pin_init!(WlsData {
                idev: client,
                work <- new_delayed_work!("WlsData::wls_work"),
                control <- new_mutex!(WlsState::new(initial_req), "WlsData::control"),
            }),
            GFP_KERNEL,
        )?;

        register_data(data.clone());
        if workqueue::system_dfl()
            .enqueue_delayed(data.clone(), msecs_to_jiffies(POLL_INTERVAL_MS))
            .is_err()
        {
            unregister_data(idev.addr());
            return Err(EIO);
        }
        {
            let mut ctrl = data.control.lock();
            ctrl.started = true;
        }

        dev_info!(
            dev,
            "SC96281 at 0x{:02x}: reverse wireless TX driver ready (enable_tx={}, control /dev/sc96281_wls)\n",
            idev.addr(),
            u8::from(initial_req),
        );
        Ok(data)
    }

    fn shutdown<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        wls_teardown(idev, this, "shutdown");
    }

    fn unbind<'bound>(idev: &'bound i2c::I2cClient<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        wls_teardown(idev, this, "unbind");
        unregister_data(idev.addr());
    }
}

#[pin_data]
struct Sc96281Module {
    manual_client: ManualClient,
    #[pin]
    _miscdev: MiscDeviceRegistration<WlsDev>,
    #[pin]
    _driver: kernel::driver::Registration<i2c::Adapter<Sc96281Wls>>,
}

impl kernel::InPlaceModule for Sc96281Module {
    fn init(module: &'static ThisModule) -> impl PinInit<Self, Error> {
        // SAFETY: The module initializer runs exactly once before the driver can probe or the
        // misc device can be opened, so `WLS_DATA` cannot be accessed beforehand.
        unsafe { WLS_DATA.init() };

        let options = MiscDeviceOptions {
            name: c"sc96281_wls",
        };
        try_pin_init!(Self {
            manual_client: create_manual_client()?,
            // SAFETY: `_miscdev` is pinned inside `Sc96281Module` until module unload and
            // `mem::forget()` is never called on it.
            _miscdev <- unsafe {
                MiscDeviceRegistration::register(options, try_pin_init!(WlsDev {}))
            },
            _driver <- kernel::driver::Registration::new(
                <Self as kernel::ModuleMetadata>::NAME,
                module,
            ),
        })
    }
}

kernel::prelude::module! {
    type: Sc96281Module,
    name: "sc96281_wls_rs",
    authors: ["bixi mainline"],
    description: "Southchip SC96281 reverse wireless charger (TX) driver (Rust)",
    license: "GPL v2",
    params: {
        enable_tx: u8 {
            default: 0,
            description: "Initial reverse wireless TX request at probe (0 = off, 1 = enable, default 0); runtime control via /dev/sc96281_wls write 1/0",
        },
        bus: i32 {
            default: -1,
            description: "I2C adapter number for the SC96281 client (-1 = auto-detect the adapter carrying sc8541@0x6a)",
        },
        addr: u16 {
            default: 0x33,
            description: "I2C address of the SC96281 wireless charger (default 0x33)",
        },
    },
}
