//! A simple Driver for the Waveshare 5.79" E-Ink Display via SPI
//!
//! # References
//!
//! - [Product wiki](https://www.waveshare.com/wiki/5.79inch_e-Paper_Module)
//! - [Waveshare C driver](https://github.com/waveshareteam/e-Paper/blob/master/RaspberryPi_JetsonNano/c/lib/e-Paper/EPD_5in79.c)
//! - [GxEPD2 driver for the same panel (GDEY0579T93)](https://github.com/ZinggJM/GxEPD2/blob/master/src/gdey/GxEPD2_579_GDEY0579T93.cpp)
//!
//! # Panel notes
//!
//! The 792x272 panel is driven by an SSD1683-class controller pair: a master
//! ("M", left) and a slave ("S", right) half behind a **single chip select**.
//! The slave half is addressed via its own register set at
//! `master address | 0x80` (0x24 -> 0xA4, 0x44 -> 0xC4, ...).
//!
//! Each half displays 396 columns but its RAM window is 50 bytes (400 pixels)
//! wide, so 396 pixels is not byte aligned and the two halves **share the
//! overlap byte 49** of each 99-byte framebuffer row: the master half is sent
//! `row[0..50]`, the slave half `row[49..99]` (exactly like the reference C
//! driver's `Image[j*Width1 + i]` / `Image[j*Width1 + i + Width - 1]`).
//!
//! RAM polarity is 1 = white, matching [`Color::get_bit_value`], so the
//! framebuffer is written raw — no inversion anywhere (unlike `epd7in5_v2`).
//!
//! The controller keeps a "new" B/W RAM (0x24/0xA4) and an "old" previous-frame
//! RAM (0x26/0xA6). Differential (partial) refreshes transition pixels that
//! differ between the two; the old RAM is host-maintained (there is no
//! automatic new->old copy), so this driver rewrites it after every refresh.

use embedded_hal::{
    delay::DelayNs,
    digital::{InputPin, OutputPin},
    spi::SpiDevice,
};

use crate::color::Color;
use crate::interface::DisplayInterface;
use crate::traits::{InternalWiAdditions, RefreshLut, WaveshareDisplay};

pub(crate) mod command;
use self::command::Command;
use crate::buffer_len;

/// Full size buffer for use with the 5in79 EPD
#[cfg(feature = "graphics")]
pub type Display5in79 = crate::graphics::Display<
    WIDTH,
    HEIGHT,
    false,
    { buffer_len(WIDTH as usize, HEIGHT as usize) },
    Color,
>;

/// Width of the display
pub const WIDTH: u32 = 792;
/// Height of the display
pub const HEIGHT: u32 = 272;
/// Default Background Color
pub const DEFAULT_BACKGROUND_COLOR: Color = Color::White;
/// SSD1683: BUSY pin is high while the controller is busy
const IS_BUSY_LOW: bool = false;
const SINGLE_BYTE_WRITE: bool = false;

/// Bytes per framebuffer row: ceil(792 / 8)
const BYTES_PER_ROW: usize = buffer_len(WIDTH as usize, 1);
/// Bytes per row sent to each controller half (50-byte / 400-pixel RAM window)
const HALF_BYTES_PER_ROW: usize = 50;
/// Bytes per RAM plane per controller half
const HALF_PLANE_BYTES: u32 = HALF_BYTES_PER_ROW as u32 * HEIGHT;

/// Full refresh (mode 1), reloading temperature + OTP LUT.
const CTRL2_FULL_OTP: u8 = 0xF7;
/// Differential refresh (mode 2), reloading temperature + OTP LUT.
const CTRL2_PARTIAL_OTP: u8 = 0xFF;
// Deliberately no "display without reloading the LUT" pair (0xC7 / 0xCF): the
// waveform such a load leaves resident is the mode-1 one, and displaying it in
// mode 2 was measured at 2.045 s per refresh against 0.715 s, with a visible
// blink. Bit 3 has to be set in the very byte that loads the waveform, which is
// why the reference driver never separates the two for a differential update.

/// Copy `src` into `dst` bitwise-complemented. `dst` is a reused scratch row
/// buffer, so only its first `src.len()` bytes are written.
fn invert_into(dst: &mut [u8; HALF_BYTES_PER_ROW], src: &[u8]) {
    debug_assert_eq!(src.len(), HALF_BYTES_PER_ROW);
    for (out, byte) in dst.iter_mut().zip(src) {
        *out = !byte;
    }
}

/// Epd5in79 driver
pub struct Epd5in79<SPI, BUSY, DC, RST, DELAY> {
    /// Connection Interface
    interface: DisplayInterface<SPI, BUSY, DC, RST, DELAY, SINGLE_BYTE_WRITE>,
    /// Background Color
    color: Color,
}

impl<SPI, BUSY, DC, RST, DELAY> InternalWiAdditions<SPI, BUSY, DC, RST, DELAY>
    for Epd5in79<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    fn init(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        // Sequence and values verbatim from EPD_5in79.c::EPD_5in79_Init.
        // Reset: high 200 ms (settle), low 1 ms, high (+200 ms inside reset()).
        self.interface.reset(delay, 200_000, 1_000);
        self.wait_until_idle(spi, delay)?;
        self.command(spi, Command::SwReset)?;
        self.wait_until_idle(spi, delay)?;

        // X increment, Y decrement
        self.cmd_with_data(spi, Command::DataEntryMode, &[0x01])?;
        // Master half: X window bytes 0..=0x31 (50 bytes), Y window 271..=0
        self.cmd_with_data(spi, Command::SetRamXAddressMaster, &[0x00, 0x31])?;
        self.cmd_with_data(
            spi,
            Command::SetRamYAddressMaster,
            &[0x0F, 0x01, 0x00, 0x00],
        )?;
        self.cmd_with_data(spi, Command::SetRamXCounterMaster, &[0x00])?;
        self.cmd_with_data(spi, Command::SetRamYCounterMaster, &[0x0F, 0x01])?;
        self.wait_until_idle(spi, delay)?;

        self.cmd_with_data(spi, Command::CascadeControl, &[0x00])?;
        // Slave half: X window mirrored 0x31..=0, Y window 271..=0
        self.cmd_with_data(spi, Command::SetRamXAddressSlave, &[0x31, 0x00])?;
        self.cmd_with_data(spi, Command::SetRamYAddressSlave, &[0x0F, 0x01, 0x00, 0x00])?;
        self.cmd_with_data(spi, Command::SetRamXCounterSlave, &[0x31])?;
        self.cmd_with_data(spi, Command::SetRamYCounterSlave, &[0x0F, 0x01])?;
        self.wait_until_idle(spi, delay)?;
        Ok(())
    }
}

impl<SPI, BUSY, DC, RST, DELAY> WaveshareDisplay<SPI, BUSY, DC, RST, DELAY>
    for Epd5in79<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    type DisplayColor = Color;
    fn new(
        spi: &mut SPI,
        busy: BUSY,
        dc: DC,
        rst: RST,
        delay: &mut DELAY,
        delay_us: Option<u32>,
    ) -> Result<Self, SPI::Error> {
        let interface = DisplayInterface::new(busy, dc, rst, delay_us);
        let color = DEFAULT_BACKGROUND_COLOR;

        let mut epd = Epd5in79 { interface, color };

        epd.init(spi, delay)?;

        Ok(epd)
    }

    fn wake_up(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        // Deep sleep can only be left through a hardware reset, which init does.
        self.init(spi, delay)
    }

    fn sleep(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        // No PowerOff command on the SSD1683; deep sleep mode 1, per the
        // reference C driver.
        self.cmd_with_data(spi, Command::DeepSleep, &[0x01])?;
        Ok(())
    }

    fn update_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        // Mirrors EPD_5in79.c::EPD_5in79_Display: new frame raw into the B/W
        // RAM, old RAM zeroed so the full refresh transitions from a known
        // state.
        self.write_plane(spi, Command::WriteRamMaster, Command::WriteRamSlave, buffer)?;
        self.fill_plane(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            0x00,
        )?;
        Ok(())
    }

    fn update_partial_frame(
        &mut self,
        _spi: &mut SPI,
        _delay: &mut DELAY,
        _buffer: &[u8],
        _x: u32,
        _y: u32,
        _width: u32,
        _height: u32,
    ) -> Result<(), SPI::Error> {
        // Windowed partial updates are possible (see the reference C driver)
        // but not implemented; note its spanning-both-halves branch has an
        // off-by-one (slave data taken from byte 50 instead of the shared
        // byte 49). Use `display_refresh_all` for full-window quick refreshes.
        unimplemented!();
    }

    fn display_frame(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.trigger_refresh(spi, delay, CTRL2_FULL_OTP)
    }

    fn update_and_display_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.update_frame(spi, buffer, delay)?;
        self.display_frame(spi, delay)?;
        // Leave the old RAM holding this frame, as EPD_5in79_Display_Base does.
        // Nothing in this driver reads it back — `display_refresh_all` overwrites
        // it — but it keeps the trait method faithful to the reference driver.
        self.write_plane(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            buffer,
        )?;
        Ok(())
    }

    fn clear_frame(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        // EPD_5in79_Clear: all-white new RAM, zeroed old RAM, full refresh.
        self.fill_plane(spi, Command::WriteRamMaster, Command::WriteRamSlave, 0xFF)?;
        self.fill_plane(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            0x00,
        )?;
        self.trigger_refresh(spi, delay, CTRL2_FULL_OTP)?;
        Ok(())
    }

    fn set_background_color(&mut self, color: Color) {
        self.color = color;
    }

    fn background_color(&self) -> &Color {
        &self.color
    }

    fn width(&self) -> u32 {
        WIDTH
    }

    fn height(&self) -> u32 {
        HEIGHT
    }

    fn set_lut(
        &mut self,
        _spi: &mut SPI,
        _delay: &mut DELAY,
        _refresh_rate: Option<RefreshLut>,
    ) -> Result<(), SPI::Error> {
        // Custom LUTs are only needed for the 4-gray mode, which this driver
        // doesn't support.
        unimplemented!();
    }

    fn wait_until_idle(&mut self, _spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        // Plain pin poll; no status command needed (unlike the UC8179).
        self.interface.wait_until_idle(delay, IS_BUSY_LOW);
        Ok(())
    }
}

impl<SPI, BUSY, DC, RST, DELAY> Epd5in79<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    /// Quick (differential) refresh that drives **every** pixel, ~0.7 s.
    ///
    /// The controller's differential waveform only transitions pixels that differ
    /// between the old plane (0x26/0xA6) and the new one (0x24/0xA4), so a plain
    /// differential refresh leaves unchanged content undriven and it fades. No
    /// register changes that — the selection rule is the RAM comparison itself.
    /// Writing the *inverse* of the frame into the old plane makes every pixel
    /// differ, so every pixel gets driven.
    ///
    /// Still update mode 0xFF, so it costs a quick refresh rather than a full one
    /// (~2 s) and avoids mode 1's multi-pass black/white flash. Each pixel does
    /// get one full transition to its target level, so the pass is somewhat
    /// visible.
    ///
    /// Leaves the old plane holding the inverse of `buffer`, which is harmless
    /// because every refresh this driver offers overwrites it before reading it:
    /// this method with the next inverse, and
    /// [`update_frame`](WaveshareDisplay::update_frame) with zeroes.
    pub fn display_refresh_all(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        self.cmd_with_data(spi, Command::BorderWaveformControl, &[0x80])?;
        self.write_plane_inverted(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            buffer,
        )?;
        self.write_plane(spi, Command::WriteRamMaster, Command::WriteRamSlave, buffer)?;
        self.trigger_refresh(spi, delay, CTRL2_PARTIAL_OTP)?;
        Ok(())
    }

    fn command(&mut self, spi: &mut SPI, command: Command) -> Result<(), SPI::Error> {
        self.interface.cmd(spi, command)
    }

    fn cmd_with_data(
        &mut self,
        spi: &mut SPI,
        command: Command,
        data: &[u8],
    ) -> Result<(), SPI::Error> {
        self.interface.cmd_with_data(spi, command, data)
    }

    /// Reset the RAM address counters of both halves to the window origin.
    /// Done before every plane write instead of relying on counter wraparound.
    fn set_ram_counters(&mut self, spi: &mut SPI) -> Result<(), SPI::Error> {
        self.cmd_with_data(spi, Command::SetRamXCounterMaster, &[0x00])?;
        self.cmd_with_data(spi, Command::SetRamYCounterMaster, &[0x0F, 0x01])?;
        self.cmd_with_data(spi, Command::SetRamXCounterSlave, &[0x31])?;
        self.cmd_with_data(spi, Command::SetRamYCounterSlave, &[0x0F, 0x01])?;
        Ok(())
    }

    /// Stream a full 792x272 framebuffer into one RAM plane (new or old) of
    /// both halves, slicing each 99-byte row into the two 50-byte half rows
    /// that share overlap byte 49.
    fn write_plane(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        buffer: &[u8],
    ) -> Result<(), SPI::Error> {
        debug_assert_eq!(buffer.len(), buffer_len(WIDTH as usize, HEIGHT as usize));
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            self.interface.data(spi, &row[..HALF_BYTES_PER_ROW])?;
        }
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            self.interface.data(spi, &row[HALF_BYTES_PER_ROW - 1..])?;
        }
        Ok(())
    }

    /// Like [`Self::write_plane`], but writes the bitwise complement of the
    /// framebuffer. Used to make every pixel differ from the frame about to be
    /// displayed, so the differential waveform drives all of them.
    fn write_plane_inverted(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        buffer: &[u8],
    ) -> Result<(), SPI::Error> {
        debug_assert_eq!(buffer.len(), buffer_len(WIDTH as usize, HEIGHT as usize));
        let mut inverted = [0u8; HALF_BYTES_PER_ROW];
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            invert_into(&mut inverted, &row[..HALF_BYTES_PER_ROW]);
            self.interface.data(spi, &inverted)?;
        }
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            invert_into(&mut inverted, &row[HALF_BYTES_PER_ROW - 1..]);
            self.interface.data(spi, &inverted)?;
        }
        Ok(())
    }

    /// Fill one RAM plane of both halves with a constant byte.
    fn fill_plane(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        byte: u8,
    ) -> Result<(), SPI::Error> {
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        self.interface.data_x_times(spi, byte, HALF_PLANE_BYTES)?;
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        self.interface.data_x_times(spi, byte, HALF_PLANE_BYTES)?;
        Ok(())
    }

    /// Run the update sequence selected by `ctrl2` (see
    /// [`Command::DisplayUpdateControl2`]) and wait for it to finish.
    fn trigger_refresh(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        ctrl2: u8,
    ) -> Result<(), SPI::Error> {
        self.cmd_with_data(spi, Command::DisplayUpdateControl2, &[ctrl2])?;
        self.command(spi, Command::MasterActivation)?;
        // BUSY needs >= 200 us to rise after MasterActivation; polling too
        // early would see "idle" while the refresh is still starting.
        delay.delay_ms(1);
        self.wait_until_idle(spi, delay)?;
        Ok(())
    }
}

/// Async variants of the methods that wait on the panel's BUSY pin.
///
/// These behave exactly like their blocking counterparts on the
/// [`WaveshareDisplay`] trait / the inherent [`display_refresh_all`], but `.await`
/// the BUSY-pin wait and stream the framebuffer over the async (DMA) SPI, so
/// the caller's async executor can run other tasks (e.g. a CAN receiver)
/// during the refresh. Requires a delay that is both a blocking and an async
/// `DelayNs` (e.g. `embassy_time::Delay`).
impl<SPI, BUSY, DC, RST, DELAY> Epd5in79<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice + embedded_hal_async::spi::SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs + embedded_hal_async::delay::DelayNs,
{
    /// Async variant of [`WaveshareDisplay::wait_until_idle`].
    async fn wait_until_idle_async(&mut self, delay: &mut DELAY) {
        self.interface
            .wait_until_idle_async(delay, IS_BUSY_LOW)
            .await;
    }

    /// Async variant of the private `init` (see [`InternalWiAdditions::init`]).
    async fn init_async(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.interface.reset_async(delay, 200_000, 1_000).await;
        self.wait_until_idle_async(delay).await;
        self.command(spi, Command::SwReset)?;
        self.wait_until_idle_async(delay).await;

        self.cmd_with_data(spi, Command::DataEntryMode, &[0x01])?;
        self.cmd_with_data(spi, Command::SetRamXAddressMaster, &[0x00, 0x31])?;
        self.cmd_with_data(
            spi,
            Command::SetRamYAddressMaster,
            &[0x0F, 0x01, 0x00, 0x00],
        )?;
        self.cmd_with_data(spi, Command::SetRamXCounterMaster, &[0x00])?;
        self.cmd_with_data(spi, Command::SetRamYCounterMaster, &[0x0F, 0x01])?;
        self.wait_until_idle_async(delay).await;

        self.cmd_with_data(spi, Command::CascadeControl, &[0x00])?;
        self.cmd_with_data(spi, Command::SetRamXAddressSlave, &[0x31, 0x00])?;
        self.cmd_with_data(spi, Command::SetRamYAddressSlave, &[0x0F, 0x01, 0x00, 0x00])?;
        self.cmd_with_data(spi, Command::SetRamXCounterSlave, &[0x31])?;
        self.cmd_with_data(spi, Command::SetRamYCounterSlave, &[0x0F, 0x01])?;
        self.wait_until_idle_async(delay).await;
        Ok(())
    }

    /// Async variant of [`WaveshareDisplay::new`].
    pub async fn new_async(
        spi: &mut SPI,
        busy: BUSY,
        dc: DC,
        rst: RST,
        delay: &mut DELAY,
        delay_us: Option<u32>,
    ) -> Result<Self, SPI::Error> {
        let interface = DisplayInterface::new(busy, dc, rst, delay_us);
        let color = DEFAULT_BACKGROUND_COLOR;

        let mut epd = Epd5in79 { interface, color };

        epd.init_async(spi, delay).await?;

        Ok(epd)
    }

    /// Async variant of [`WaveshareDisplay::wake_up`].
    pub async fn wake_up_async(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.init_async(spi, delay).await
    }

    /// Async variant of [`WaveshareDisplay::sleep`].
    pub async fn sleep_async(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle_async(delay).await;
        self.cmd_with_data(spi, Command::DeepSleep, &[0x01])?;
        Ok(())
    }

    /// Async variant of the private `write_plane`.
    async fn write_plane_async(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        buffer: &[u8],
    ) -> Result<(), SPI::Error> {
        debug_assert_eq!(buffer.len(), buffer_len(WIDTH as usize, HEIGHT as usize));
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            self.interface
                .data_async(spi, &row[..HALF_BYTES_PER_ROW])
                .await?;
        }
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            self.interface
                .data_async(spi, &row[HALF_BYTES_PER_ROW - 1..])
                .await?;
        }
        Ok(())
    }

    /// Async variant of the private `write_plane_inverted`.
    async fn write_plane_inverted_async(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        buffer: &[u8],
    ) -> Result<(), SPI::Error> {
        debug_assert_eq!(buffer.len(), buffer_len(WIDTH as usize, HEIGHT as usize));
        let mut inverted = [0u8; HALF_BYTES_PER_ROW];
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            invert_into(&mut inverted, &row[..HALF_BYTES_PER_ROW]);
            self.interface.data_async(spi, &inverted).await?;
        }
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        for row in buffer.chunks_exact(BYTES_PER_ROW) {
            invert_into(&mut inverted, &row[HALF_BYTES_PER_ROW - 1..]);
            self.interface.data_async(spi, &inverted).await?;
        }
        Ok(())
    }

    /// Async variant of the private `fill_plane`.
    async fn fill_plane_async(
        &mut self,
        spi: &mut SPI,
        master: Command,
        slave: Command,
        byte: u8,
    ) -> Result<(), SPI::Error> {
        self.set_ram_counters(spi)?;
        self.command(spi, master)?;
        self.interface
            .data_x_times_async(spi, byte, HALF_PLANE_BYTES)
            .await?;
        self.set_ram_counters(spi)?;
        self.command(spi, slave)?;
        self.interface
            .data_x_times_async(spi, byte, HALF_PLANE_BYTES)
            .await?;
        Ok(())
    }

    /// Async variant of the private `trigger_refresh`.
    async fn trigger_refresh_async(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        ctrl2: u8,
    ) -> Result<(), SPI::Error> {
        self.cmd_with_data(spi, Command::DisplayUpdateControl2, &[ctrl2])?;
        self.command(spi, Command::MasterActivation)?;
        // BUSY needs >= 200 us to rise after MasterActivation.
        embedded_hal_async::delay::DelayNs::delay_ms(delay, 1).await;
        self.wait_until_idle_async(delay).await;
        Ok(())
    }

    /// Async variant of [`WaveshareDisplay::update_and_display_frame`].
    pub async fn update_and_display_frame_async(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle_async(delay).await;
        self.write_plane_async(spi, Command::WriteRamMaster, Command::WriteRamSlave, buffer)
            .await?;
        self.fill_plane_async(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            0x00,
        )
        .await?;
        self.trigger_refresh_async(spi, delay, CTRL2_FULL_OTP)
            .await?;
        // Leave the old RAM holding this frame, as EPD_5in79_Display_Base does.
        self.write_plane_async(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            buffer,
        )
        .await?;
        Ok(())
    }

    /// Async variant of [`display_refresh_all`](Self::display_refresh_all).
    pub async fn display_refresh_all_async(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle_async(delay).await;
        self.cmd_with_data(spi, Command::BorderWaveformControl, &[0x80])?;
        self.write_plane_inverted_async(
            spi,
            Command::WriteRamOldMaster,
            Command::WriteRamOldSlave,
            buffer,
        )
        .await?;
        self.write_plane_async(spi, Command::WriteRamMaster, Command::WriteRamSlave, buffer)
            .await?;
        self.trigger_refresh_async(spi, delay, CTRL2_PARTIAL_OTP)
            .await?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn epd_size() {
        assert_eq!(WIDTH, 792);
        assert_eq!(HEIGHT, 272);
        assert_eq!(DEFAULT_BACKGROUND_COLOR, Color::White);
        assert_eq!(buffer_len(WIDTH as usize, HEIGHT as usize), 26_928);
        assert_eq!(BYTES_PER_ROW, 99);
        assert_eq!(HALF_PLANE_BYTES, 13_600);
    }

    #[test]
    fn refresh_bytes_are_the_reference_driver_s() {
        // Both refreshes reload temperature (bit 5) and the OTP LUT (bit 4), and
        // both display (bit 2); only the differential one sets mode 2 (bit 3).
        // Displaying *without* the reload (0xC7 / 0xCF) was measured to run the
        // full-refresh waveform over the differential pixel set — see the
        // comment on these constants.
        assert_eq!(CTRL2_FULL_OTP, 0xF7);
        assert_eq!(CTRL2_PARTIAL_OTP, 0xFF);
        for ctrl2 in [CTRL2_FULL_OTP, CTRL2_PARTIAL_OTP] {
            assert_eq!(ctrl2 & 0x34, 0x34);
        }
        assert_eq!(CTRL2_FULL_OTP & 0x08, 0x00);
        assert_eq!(CTRL2_PARTIAL_OTP & 0x08, 0x08);
    }

    #[test]
    fn inverted_plane_flips_every_bit() {
        // `display_refresh_all` relies on this making every pixel differ from the
        // frame, which is what gets the differential waveform to drive all of them.
        let row: [u8; HALF_BYTES_PER_ROW] = core::array::from_fn(|i| i as u8);
        let mut inverted = [0u8; HALF_BYTES_PER_ROW];
        invert_into(&mut inverted, &row);
        for (i, (plain, flipped)) in row.iter().zip(&inverted).enumerate() {
            assert_eq!(plain & flipped, 0, "byte {i} shares a set bit");
            assert_eq!(plain | flipped, 0xFF, "byte {i} leaves a bit clear");
        }
    }

    #[test]
    fn row_slicing_shares_overlap_byte() {
        // Master half sends bytes 0..=49, slave half bytes 49..=98 of each
        // 99-byte row; byte 49 (pixels 392..=399) goes to both halves.
        let row: [u8; BYTES_PER_ROW] = core::array::from_fn(|i| i as u8);
        let master = &row[..HALF_BYTES_PER_ROW];
        let slave = &row[HALF_BYTES_PER_ROW - 1..];
        assert_eq!(master.len(), 50);
        assert_eq!(slave.len(), 50);
        assert_eq!(master[49], slave[0]);
        assert_eq!(slave[49], 98);
    }
}
