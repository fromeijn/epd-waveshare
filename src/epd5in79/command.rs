//! SPI Commands for the Waveshare 5.79" E-Ink Display
//!
//! SSD1683-class command set. The panel is a cascade of a master ("M") and a
//! slave ("S") controller half behind a single chip select; the slave half is
//! addressed through its own register set at `master address | 0x80`
//! (0x24 -> 0xA4, 0x44 -> 0xC4, ...).

use crate::traits;

/// Epd5in79 commands
///
/// Should rarely (never?) be needed directly.
#[allow(dead_code)]
#[derive(Copy, Clone)]
pub(crate) enum Command {
    /// Enter deep sleep. Parameter 0x01 = deep sleep mode 1.
    /// Wake requires a hardware reset (re-init).
    DeepSleep = 0x10,

    /// Data entry mode: address counter direction.
    /// 0x01 = X increment, Y decrement (Waveshare reference value).
    DataEntryMode = 0x11,

    /// Software reset. BUSY goes high while executing.
    SwReset = 0x12,

    /// Temperature sensor control. 0x80 selects the internal sensor
    /// (used by the fast-refresh init).
    TemperatureSensorControl = 0x18,

    /// Write to the temperature register to force a waveform
    /// (fast refresh forces 0x64/0x00 = 100 degC).
    WriteTemperatureRegister = 0x1A,

    /// Master activation: execute the update sequence selected by
    /// DisplayUpdateControl2. BUSY needs >= 200 us to rise afterwards.
    MasterActivation = 0x20,

    /// Display update control 1 (RAM content bypass options).
    DisplayUpdateControl1 = 0x21,

    /// Display update control 2: selects the update sequence for
    /// MasterActivation.
    ///
    /// Bitfield (SSD168x): `[7] enable analog, [6] enable clock,
    /// [5] load temperature, [4] load LUT from OTP, [3] display mode 2
    /// (differential), [2] display, [1] disable analog, [0] disable clock`.
    ///
    /// Values used by the reference driver (`EPD_5in79.c`):
    ///
    /// | Value  | Reference name             | Meaning                          |
    /// |--------|----------------------------|----------------------------------|
    /// | `0xF7` | `TurnOnDisplay`            | full refresh (mode 1), loads temperature + OTP LUT |
    /// | `0xFF` | `TurnOnDisplay_Partial`    | differential refresh (mode 2), loads temperature + OTP LUT |
    /// | `0xC7` | `TurnOnDisplay_Fast`       | full refresh (mode 1), keeps the loaded LUT and voltages |
    /// | `0xCF` | `TurnOnDisplay_4GRAY`      | mode 2, keeps LUT and voltages (used with a custom 4-gray LUT) |
    /// | `0xB1` | `Init_Fast`                | read the sensor, load the OTP LUT, no display |
    /// | `0x91` | `Init_Fast`                | load the OTP LUT without re-reading the sensor |
    /// | `0xC0` | `Display_Partial`          | power up analog + clock only, no display |
    ///
    /// Only `0xF7` and `0xFF` are used here. Note that `0xCF` is the reference
    /// driver's 4-gray sequence, not a drop-in "differential without reload":
    /// pairing it with a `0xB1`/`0x91` load runs the mode-1 waveform over the
    /// differential pixel set, measured at 2.045 s against 0.715 s.
    DisplayUpdateControl2 = 0x22,

    /// Write B/W "new" RAM, master (left) half.
    WriteRamMaster = 0x24,
    /// Write "old"/previous-frame RAM, master (left) half.
    /// Differential (partial) updates transition from this plane.
    WriteRamOldMaster = 0x26,

    /// Border waveform control. 0x80 = follow VCOM (no border flash on
    /// partial refresh).
    BorderWaveformControl = 0x3C,

    /// RAM X start/end address, master half (byte units).
    SetRamXAddressMaster = 0x44,
    /// RAM Y start/end address, master half.
    SetRamYAddressMaster = 0x45,
    /// RAM X address counter, master half.
    SetRamXCounterMaster = 0x4E,
    /// RAM Y address counter, master half.
    SetRamYCounterMaster = 0x4F,

    /// Cascade/slave-access control, sent with 0x00 before configuring the
    /// slave half. Undocumented; replicated from the Waveshare reference C.
    CascadeControl = 0x91,

    /// Write B/W "new" RAM, slave (right) half.
    WriteRamSlave = 0xA4,
    /// Write "old"/previous-frame RAM, slave (right) half.
    WriteRamOldSlave = 0xA6,

    /// RAM X start/end address, slave half.
    SetRamXAddressSlave = 0xC4,
    /// RAM Y start/end address, slave half.
    SetRamYAddressSlave = 0xC5,
    /// RAM X address counter, slave half.
    SetRamXCounterSlave = 0xCE,
    /// RAM Y address counter, slave half.
    SetRamYCounterSlave = 0xCF,
}

impl traits::Command for Command {
    /// Returns the address of the command
    fn address(self) -> u8 {
        self as u8
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::traits::Command as CommandTrait;

    #[test]
    fn command_addr() {
        assert_eq!(Command::SwReset.address(), 0x12);
        assert_eq!(Command::WriteRamMaster.address(), 0x24);
        assert_eq!(Command::WriteRamSlave.address(), 0xA4);
        assert_eq!(Command::SetRamXCounterSlave.address(), 0xCE);
    }
}
