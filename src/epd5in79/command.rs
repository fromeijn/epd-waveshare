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
    /// MasterActivation. 0xF7 full, 0xC7 fast, 0xFF partial/differential.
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
