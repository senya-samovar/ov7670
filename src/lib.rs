//! Platform-agnostic driver for the OmniVision OV7670/OV7171 image sensor,
//! covering configuration over SCCB (an I2C-compatible control bus).
//!
//! This driver is responsible **only** for configuring the sensor over SCCB
//! (via [`embedded_hal::i2c::I2c`]). Frame capture over the parallel bus
//! (`D[7:0]`, `PCLK`, `HREF`, `VSYNC`) is not abstracted by `embedded-hal`
//! and must be implemented separately on the application side (e.g. via PIO
//! on RP2040).
//!
//! # Example
//! ```ignore
//! let mut cam = Ov7670::new(i2c);
//! cam.soft_reset()?;
//! // a ~1ms delay is required here (tS:RESET per the datasheet),
//! // provided by the caller
//! cam.disable_agc()?;
//! cam.disable_awb()?;
//! cam.disable_aec()?;
//! cam.set_gain(0)?;
//! cam.set_exposure(500)?;
//! cam.set_output_format(OutputFormat::BayerRaw)?;
//! cam.set_resolution(Resolution::Vga)?;
//! ```

#![cfg_attr(not(test), no_std)]

use embedded_hal::i2c::I2c;
mod registers;

/// 7-bit SCCB address of the OV7670/OV7171 on the bus.
///
/// The datasheet specifies the address in 8-bit form (`0x42` write / `0x43`
/// read, with the low bit as the R/W flag); this is the already shifted
/// 7-bit address expected by `embedded-hal::i2c::I2c`.
const ADDR: u8 = 0x21;

/// Official output window values for full VGA (640x480), as documented by
/// the manufacturer (see the Linux kernel driver `ov7670.c`, marked there as
/// values from OmniVision rather than empirically determined).
const VGA_WINDOW: FrameRegs = FrameRegs { hstart: 158, hstop: 14, vstart: 10, vstop: 490 };

/// Output window values for QVGA (320x240), taken from widely used
/// community practice (empirically determined, not officially documented by
/// the manufacturer).
///
/// Not available with [`OutputFormat::BayerRaw`] — the sensor only supports
/// QVGA in Processed Bayer RGB, YUV/YCbCr, GRB and RGB555/565 formats.
const QVGA_WINDOW: FrameRegs = FrameRegs { hstart: 168, hstop: 24, vstart: 12, vstop: 492 };

/// Pixel data format produced by the sensor.
///
/// Controlled by bits `COM7[2]` (RGB selection) and `COM7[0]` (RAW RGB).
///
/// [`OutputFormat::BayerRaw`] provides the rawest possible signal with
/// minimal ISP processing — recommended for use cases where linearity and
/// repeatability matter (e.g. spectrometry), but only available at VGA
/// resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputFormat {
    /// YUV 4:2:2 / YCbCr — the default format.
    Yuv,
    /// RGB (GRB 4:2:2, or RGB565/555 depending on `COM15`).
    Rgb,
    /// Raw Bayer data without color interpolation. Only available at VGA
    /// resolution.
    BayerRaw,
    /// Bayer data that has gone through part of the ISP pipeline. The only
    /// RAW-like mode that supports QVGA.
    ProcessedBayerRaw,
}

impl OutputFormat {
    fn bits(self) -> u8 {
        match self {
            Self::Yuv => 0b0000_0000,
            Self::Rgb => registers::com7::RGB_SELECTION,
            Self::BayerRaw => registers::com7::RAW_RGB,
            Self::ProcessedBayerRaw => registers::com7::RAW_RGB | registers::com7::RGB_SELECTION,
        }
    }
    fn from_bits(bits: u8) -> Self {
        let bits = bits & 0b0000_0101;
        match bits {
            0u8 => Self::Yuv,
            0b0000_0100 => Self::Rgb,
            0b0000_0001 => Self::BayerRaw,
            0b0000_0101 => Self::ProcessedBayerRaw,
            _ => unreachable!(),
        }
    }
}

/// Raw register values describing the output window (start/stop positions
/// along the horizontal and vertical axes).
///
/// Each field is a full logical coordinate value (11 bits horizontally, 10
/// bits vertically), not a single register value directly — splitting it
/// across the actual registers (`HSTART`/`HSTOP`/`HREF`/`VSTRT`/`VSTOP`/`VREF`)
/// is handled internally by [`Ov7670::set_resolution`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameRegs {
    /// Start column of the output window (11 bits, 0..2047; physically
    /// limited by the sensor's pixel array size).
    pub hstart: u16,
    /// End column of the output window (11 bits).
    pub hstop: u16,
    /// Start row of the output window (10 bits).
    pub vstart: u16,
    /// End row of the output window (10 bits).
    pub vstop: u16,
}

/// Sensor resolution and output window.
///
/// [`Resolution::Vga`] and [`Resolution::Qvga`] are ready-made presets,
/// either officially confirmed or widely validated by the community.
/// [`Resolution::Custom`] allows an arbitrary window — see [`FrameRegs`].
///
/// When reading the current resolution via [`Ov7670::resolution`], the
/// driver compares the values read from the registers against the known
/// presets and returns [`Resolution::Vga`] / [`Resolution::Qvga`] if they
/// match, or [`Resolution::Custom`] otherwise — regardless of which method
/// was originally used to set the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resolution {
    /// Full 640x480 resolution. The only option available with
    /// [`OutputFormat::BayerRaw`].
    Vga,
    /// 320x240 resolution.
    Qvga,
    /// An arbitrary output window.
    Custom(FrameRegs),
}

impl Resolution {
    fn regs(self) -> FrameRegs {
        match self {
            Self::Vga => VGA_WINDOW,
            Self::Qvga => QVGA_WINDOW,
            Self::Custom(frame) => frame,
        }
    }
    fn from_regs(regs: FrameRegs) -> Self {
        if regs == VGA_WINDOW {
            Self::Vga
        } else if regs == QVGA_WINDOW {
            Self::Qvga
        } else {
            Self::Custom(regs)
        }
    }
}

/// Driver for the OmniVision OV7670/OV7171 sensor, covering SCCB
/// configuration.
///
/// Generic over `I2C`, which must implement [`embedded_hal::i2c::I2c`] — the
/// driver is not tied to any particular platform.
///
/// Frame capture over the parallel bus is out of scope — see the module-level
/// documentation.
pub struct Ov7670<I2C> {
    i2c: I2C,
}

impl<I2C: I2c> Ov7670<I2C> {
    /// Creates a driver on top of an already configured I2C bus.
    ///
    /// Performs no I2C transactions and cannot fail — actual communication
    /// with the sensor is verified separately, e.g. via [`Ov7670::pid`].
    pub fn new(i2c: I2C) -> Self {
        Self { i2c }
    }

    /// Releases the driver and returns the underlying I2C peripheral.
    pub fn release(self) -> I2C {
        self.i2c
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, I2C::Error> {
        let mut buf = [0u8];
        self.i2c.write_read(ADDR, &[reg], &mut buf)?;
        Ok(buf[0])
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), I2C::Error> {
        self.i2c.write(ADDR, &[reg, val])?;
        Ok(())
    }

    /// Reads the Product ID MSB register (`PID`, 0x0A). Expected value: `0x76`.
    pub fn pid(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::PID)
    }

    /// Reads the Product ID LSB register (`VER`, 0x0B). Expected value:
    /// `0x73` for OV7670.
    pub fn ver(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::VER)
    }

    /// Reads the Manufacturer ID High register (`MIDH`, 0x1C). Expected
    /// value: `0x7F`.
    pub fn midh(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::MIDH)
    }

    /// Reads the Manufacturer ID Low register (`MIDL`, 0x1D). Expected
    /// value: `0xA2`.
    pub fn midl(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::MIDL)
    }

    /// Performs a software reset of all sensor registers to their default
    /// values (writes bit `COM7[7]`).
    ///
    /// After the reset, the datasheet requires a `tS:RESET` delay of ~1ms
    /// before touching other registers — this delay must be provided by the
    /// caller (e.g. via `embassy_time::Timer`).
    pub fn soft_reset(&mut self) -> Result<(), I2C::Error> {
        self.write_reg(registers::COM7, registers::com7::RESET)
    }

    /// Sets the overall AGC gain, a 10-bit value (0..1023) split across the
    /// `GAIN` (0x00) and `VREF[7:6]` (0x03) registers.
    ///
    /// Only has a predictable effect while automatic gain control is
    /// disabled — call [`Ov7670::disable_agc`] first, otherwise the sensor
    /// will overwrite the value on the next frame.
    pub fn set_gain(&mut self, val: u16) -> Result<(), I2C::Error> {
        let gain = val & 0x03FF;
        let low = (gain & 0xFF) as u8;
        let high = ((gain >> 8) & 0b11) as u8;

        self.write_reg(registers::GAIN, low)?;

        let vref = self.read_reg(registers::VREF)?;
        let vref = (vref & 0b0011_1111) | (high << 6);
        self.write_reg(registers::VREF, vref)?;

        Ok(())
    }

    /// Reads the current overall gain, reassembled from the `GAIN` and
    /// `VREF[7:6]` registers. See [`Ov7670::set_gain`].
    pub fn gain(&mut self) -> Result<u16, I2C::Error> {
        let gain = self.read_reg(registers::GAIN)?;
        let vref = self.read_reg(registers::VREF)?;
        let vref = (vref >> 6) & 0b11;

        Ok(((vref as u16) << 8) | gain as u16)
    }

    /// Sets the blue channel AWB correction factor, register `BLUE` (0x01).
    /// A value of `0x80` is the neutral point (no correction).
    ///
    /// Only has a predictable effect while auto white balance is disabled —
    /// see [`Ov7670::disable_awb`].
    pub fn set_blue_gain(&mut self, val: u8) -> Result<(), I2C::Error> {
        self.write_reg(registers::BLUE, val)
    }

    /// Reads the current blue channel AWB correction factor.
    pub fn blue_gain(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::BLUE)
    }

    /// Sets the red channel AWB correction factor, register `RED` (0x02).
    /// A value of `0x80` is the neutral point (no correction).
    ///
    /// Only has a predictable effect while auto white balance is disabled —
    /// see [`Ov7670::disable_awb`].
    pub fn set_red_gain(&mut self, val: u8) -> Result<(), I2C::Error> {
        self.write_reg(registers::RED, val)
    }

    /// Reads the current red channel AWB correction factor.
    pub fn red_gain(&mut self) -> Result<u8, I2C::Error> {
        self.read_reg(registers::RED)
    }

    fn write_to_com8(&mut self, bits: u8, enabled: bool) -> Result<(), I2C::Error> {
        let com8 = self.read_reg(registers::COM8)?;
        let val = (com8 & !bits) | (bits * enabled as u8);
        self.write_reg(registers::COM8, val)
    }

    /// Disables automatic exposure control (AEC), preserving the other bits
    /// of `COM8`.
    ///
    /// Required before using [`Ov7670::set_exposure`] to get a predictable,
    /// repeatable result.
    pub fn disable_aec(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AEC, false)
    }

    /// Enables automatic exposure control (AEC), preserving the other bits
    /// of `COM8`.
    pub fn enable_aec(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AEC, true)
    }

    /// Disables auto white balance (AWB), preserving the other bits of `COM8`.
    ///
    /// Required before using [`Ov7670::set_blue_gain`] /
    /// [`Ov7670::set_red_gain`] to get a predictable result.
    pub fn disable_awb(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AWB, false)
    }

    /// Enables auto white balance (AWB), preserving the other bits of `COM8`.
    pub fn enable_awb(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AWB, true)
    }

    /// Disables automatic gain control (AGC), preserving the other bits of
    /// `COM8`.
    ///
    /// Required before using [`Ov7670::set_gain`] to get a predictable,
    /// repeatable result.
    pub fn disable_agc(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AGC, false)
    }

    /// Enables automatic gain control (AGC), preserving the other bits of
    /// `COM8`.
    pub fn enable_agc(&mut self) -> Result<(), I2C::Error> {
        self.write_to_com8(registers::com8::AGC, true)
    }

    /// Sets the pixel data output format, preserving the other bits of
    /// `COM7` (resolution presets, color bar, etc.).
    ///
    /// See [`OutputFormat`] for resolution availability constraints.
    pub fn set_output_format(&mut self, format: OutputFormat) -> Result<(), I2C::Error> {
        let com7 = self.read_reg(registers::COM7)?;
        let val =
            (com7 & !(registers::com7::RGB_SELECTION | registers::com7::RAW_RGB)) | format.bits();
        self.write_reg(registers::COM7, val)
    }

    /// Reads the current pixel data output format from `COM7`.
    pub fn output_format(&mut self) -> Result<OutputFormat, I2C::Error> {
        let com7 = self.read_reg(registers::COM7)?;
        Ok(OutputFormat::from_bits(com7))
    }

    /// Reads the current exposure (AEC) value, a 16-bit value reassembled
    /// from the `COM1[1:0]`, `AECH` and `AECHH[5:0]` registers.
    pub fn exposure(&mut self) -> Result<u16, I2C::Error> {
        let mut com1 = self.read_reg(registers::COM1)?;
        let aech = self.read_reg(registers::AECH)?;
        let mut aechh = self.read_reg(registers::AECHH)?;

        com1 &= 3u8;
        aechh &= 0b0011_1111;

        let exposure = ((aechh as u16) << 10) | ((aech as u16) << 2) | com1 as u16;

        Ok(exposure)
    }

    /// Sets the exposure (AEC), a 16-bit value split across the
    /// `COM1[1:0]`, `AECH` and `AECHH[5:0]` registers.
    ///
    /// Only has a predictable effect while automatic exposure control is
    /// disabled — call [`Ov7670::disable_aec`] first, otherwise the sensor
    /// will overwrite the value on the next frame.
    pub fn set_exposure(&mut self, val: u16) -> Result<(), I2C::Error> {
        let for_com1 = (val & 3u16) as u8;
        let for_aech = ((val & 0b0000_0011_1111_1100) >> 2) as u8;
        let for_aechh = ((val & 0b1111_1100_0000_0000) >> 10) as u8;

        let com1 = self.read_reg(registers::COM1)?;
        let com1_new_val = (com1 & 0b1111_1100) | for_com1;
        self.write_reg(registers::COM1, com1_new_val)?;

        self.write_reg(registers::AECH, for_aech)?;

        let aechh = self.read_reg(registers::AECHH)?;
        let aechh_new_val = (aechh & 0b1100_0000) | for_aechh;
        self.write_reg(registers::AECHH, aechh_new_val)?;

        Ok(())
    }

    /// Sets the output window (resolution and position), writing
    /// `HSTART`/`HSTOP`/`HREF`/`VSTRT`/`VSTOP`/`VREF` while preserving the
    /// unrelated bits in `HREF` and `VREF` (which also store AGC[9:8] and
    /// the HREF edge offset — see [`Ov7670::set_gain`]).
    ///
    /// See [`Resolution`] for availability constraints depending on the
    /// selected [`OutputFormat`].
    pub fn set_resolution(&mut self, val: Resolution) -> Result<(), I2C::Error> {
        let regs = val.regs();

        let hstart_low = (regs.hstart & 0b0000_0000_0000_0111) as u8;
        let hstart_high = ((regs.hstart & 0b1111_1111_1111_1000) >> 3) as u8;

        let hstop_low = (regs.hstop & 0b0000_0000_0000_0111) as u8;
        let hstop_high = ((regs.hstop & 0b1111_1111_1111_1000) >> 3) as u8;

        let vstart_low = (regs.vstart & 0b0000_0000_0000_0011) as u8;
        let vstart_high = ((regs.vstart & 0b1111_1111_1111_1100) >> 2) as u8;

        let vstop_low = (regs.vstop & 0b0000_0000_0000_0011) as u8;
        let vstop_high = ((regs.vstop & 0b1111_1111_1111_1100) >> 2) as u8;

        let href = self.read_reg(registers::HREF)?;
        let href_new_val = (href & 0b1100_0000) | hstart_low | (hstop_low << 3);
        self.write_reg(registers::HREF, href_new_val)?;
        self.write_reg(registers::HSTART, hstart_high)?;
        self.write_reg(registers::HSTOP, hstop_high)?;

        let vref = self.read_reg(registers::VREF)?;
        let vref_new_val = (vref & 0b1111_0000) | vstart_low | (vstop_low << 2);
        self.write_reg(registers::VREF, vref_new_val)?;
        self.write_reg(registers::VSTRT, vstart_high)?;
        self.write_reg(registers::VSTOP, vstop_high)?;

        Ok(())
    }

    /// Reads the current output window and determines whether it matches
    /// one of the known presets ([`Resolution::Vga`] / [`Resolution::Qvga`]),
    /// otherwise returns [`Resolution::Custom`] with the raw values.
    pub fn resolution(&mut self) -> Result<Resolution, I2C::Error> {
        let href = self.read_reg(registers::HREF)?;
        let vref = self.read_reg(registers::VREF)?;
        let hstart_high = self.read_reg(registers::HSTART)?;
        let hstop_high = self.read_reg(registers::HSTOP)?;
        let vstart_high = self.read_reg(registers::VSTRT)?;
        let vstop_high = self.read_reg(registers::VSTOP)?;

        let hstart_low = href & 0b0000_0111;
        let hstop_low = (href & 0b0011_1000) >> 3;
        let vstart_low = vref & 0b0000_0011;
        let vstop_low = (vref & 0b0000_1100) >> 2;

        let hstart = ((hstart_high as u16) << 3) | hstart_low as u16;
        let hstop = ((hstop_high as u16) << 3) | hstop_low as u16;
        let vstart = ((vstart_high as u16) << 2) | vstart_low as u16;
        let vstop = ((vstop_high as u16) << 2) | vstop_low as u16;

        Ok(Resolution::from_regs(FrameRegs { hstart, hstop, vstart, vstop }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction};

    #[test]
    fn pid_reads_correct_register() {
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::PID], vec![0x76]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        assert_eq!(cam.pid().unwrap(), 0x76);
        cam.release().done();
    }

    #[test]
    fn midh_and_midl_read_correct_registers() {
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::MIDH], vec![0x7F]),
            Transaction::write_read(ADDR, vec![registers::MIDL], vec![0xA2]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        assert_eq!(cam.midh().unwrap(), 0x7F);
        assert_eq!(cam.midl().unwrap(), 0xA2);
        cam.release().done();
    }

    #[test]
    fn soft_reset_writes_reset_bit_only() {
        let expectations = [
            Transaction::write(ADDR, vec![registers::COM7, registers::com7::RESET]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.soft_reset().unwrap();
        cam.release().done();
    }

    #[test]
    fn set_gain_splits_value_across_gain_and_vref_preserving_other_bits() {
        let gain: u16 = 0b10_1111_0011;
        let low = 0b1111_0011u8;
        let high = 0b10u8;
        let existing_vref = 0b0010_1010u8;
        let expected_vref = (existing_vref & 0b0011_1111) | (high << 6);

        let expectations = [
            Transaction::write(ADDR, vec![registers::GAIN, low]),
            Transaction::write_read(ADDR, vec![registers::VREF], vec![existing_vref]),
            Transaction::write(ADDR, vec![registers::VREF, expected_vref]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.set_gain(gain).unwrap();
        cam.release().done();
    }

    #[test]
    fn gain_reassembles_value_from_two_registers() {
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::GAIN], vec![0b1111_0011]),
            Transaction::write_read(ADDR, vec![registers::VREF], vec![0b1000_0000]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        let gain = cam.gain().unwrap();
        assert_eq!(gain, 0b10_1111_0011);
        cam.release().done();
    }

    #[test]
    fn enable_aec_sets_only_aec_bit() {
        let existing_com8 = 0b0000_0000u8;
        let expected = existing_com8 | registers::com8::AEC;
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM8], vec![existing_com8]),
            Transaction::write(ADDR, vec![registers::COM8, expected]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.enable_aec().unwrap();
        cam.release().done();
    }

    #[test]
    fn disable_aec_clears_only_aec_bit_preserving_others() {
        let existing_com8 = 0b1111_1111u8;
        let expected = existing_com8 & !registers::com8::AEC;
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM8], vec![existing_com8]),
            Transaction::write(ADDR, vec![registers::COM8, expected]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.disable_aec().unwrap();
        cam.release().done();
    }

    #[test]
    fn enable_awb_does_not_touch_aec_or_agc_bits() {
        let existing_com8 = registers::com8::AEC | registers::com8::AGC;
        let expected = existing_com8 | registers::com8::AWB;
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM8], vec![existing_com8]),
            Transaction::write(ADDR, vec![registers::COM8, expected]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.enable_awb().unwrap();
        cam.release().done();
    }

    #[test]
    fn set_output_format_preserves_unrelated_com7_bits() {
        let existing_com7 = 0b0011_0000u8;
        let expected = (existing_com7 & !(registers::com7::RGB_SELECTION | registers::com7::RAW_RGB))
            | OutputFormat::Rgb.bits();
        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM7], vec![existing_com7]),
            Transaction::write(ADDR, vec![registers::COM7, expected]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.set_output_format(OutputFormat::Rgb).unwrap();
        cam.release().done();
    }

    #[test]
    fn output_format_round_trip_for_all_variants() {
        let variants = [
            OutputFormat::Yuv,
            OutputFormat::Rgb,
            OutputFormat::BayerRaw,
            OutputFormat::ProcessedBayerRaw,
        ];
        for variant in variants {
            let bits = variant.bits();
            let expectations = [
                Transaction::write_read(ADDR, vec![registers::COM7], vec![bits]),
            ];
            let mut cam = Ov7670::new(I2cMock::new(&expectations));
            assert_eq!(cam.output_format().unwrap(), variant);
            cam.release().done();
        }
    }

    #[test]
    fn set_exposure_splits_value_across_three_registers() {
        let val: u16 = 0b1010_1111_0011_0110;
        let for_com1 = (val & 0b11) as u8;
        let for_aech = ((val & 0b0000_0011_1111_1100) >> 2) as u8;
        let for_aechh = ((val & 0b1111_1100_0000_0000) >> 10) as u8;

        let existing_com1 = 0b0100_0000u8;
        let expected_com1 = (existing_com1 & 0b1111_1100) | for_com1;
        let existing_aechh = 0b1100_0000u8;
        let expected_aechh = (existing_aechh & 0b1100_0000) | for_aechh;

        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM1], vec![existing_com1]),
            Transaction::write(ADDR, vec![registers::COM1, expected_com1]),
            Transaction::write(ADDR, vec![registers::AECH, for_aech]),
            Transaction::write_read(ADDR, vec![registers::AECHH], vec![existing_aechh]),
            Transaction::write(ADDR, vec![registers::AECHH, expected_aechh]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        cam.set_exposure(val).unwrap();
        cam.release().done();
    }

    #[test]
    fn exposure_reassembles_value_from_three_registers() {
        let com1 = 0b1111_1101u8;
        let aech = 0b1010_0101u8;
        let aechh = 0b1111_0110u8;

        let expected = (((aechh & 0b0011_1111) as u16) << 10)
            | ((aech as u16) << 2)
            | ((com1 & 3) as u16);

        let expectations = [
            Transaction::write_read(ADDR, vec![registers::COM1], vec![com1]),
            Transaction::write_read(ADDR, vec![registers::AECH], vec![aech]),
            Transaction::write_read(ADDR, vec![registers::AECHH], vec![aechh]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        assert_eq!(cam.exposure().unwrap(), expected);
        cam.release().done();
    }

    #[test]
    fn set_resolution_then_resolution_round_trips_to_vga() {
        let regs = VGA_WINDOW;

        let hstart_low = (regs.hstart & 0b111) as u8;
        let hstart_high = (regs.hstart >> 3) as u8;
        let hstop_low = (regs.hstop & 0b111) as u8;
        let hstop_high = (regs.hstop >> 3) as u8;
        let vstart_low = (regs.vstart & 0b11) as u8;
        let vstart_high = (regs.vstart >> 2) as u8;
        let vstop_low = (regs.vstop & 0b11) as u8;
        let vstop_high = (regs.vstop >> 2) as u8;

        let existing_href = 0b1100_0000u8;
        let expected_href = (existing_href & 0b1100_0000) | hstart_low | (hstop_low << 3);
        let existing_vref = 0b1111_0000u8;
        let expected_vref = (existing_vref & 0b1111_0000) | vstart_low | (vstop_low << 2);

        let set_expectations = [
            Transaction::write_read(ADDR, vec![registers::HREF], vec![existing_href]),
            Transaction::write(ADDR, vec![registers::HREF, expected_href]),
            Transaction::write(ADDR, vec![registers::HSTART, hstart_high]),
            Transaction::write(ADDR, vec![registers::HSTOP, hstop_high]),
            Transaction::write_read(ADDR, vec![registers::VREF], vec![existing_vref]),
            Transaction::write(ADDR, vec![registers::VREF, expected_vref]),
            Transaction::write(ADDR, vec![registers::VSTRT, vstart_high]),
            Transaction::write(ADDR, vec![registers::VSTOP, vstop_high]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&set_expectations));
        cam.set_resolution(Resolution::Vga).unwrap();
        cam.release().done();

        let get_expectations = [
            Transaction::write_read(ADDR, vec![registers::HREF], vec![expected_href]),
            Transaction::write_read(ADDR, vec![registers::VREF], vec![expected_vref]),
            Transaction::write_read(ADDR, vec![registers::HSTART], vec![hstart_high]),
            Transaction::write_read(ADDR, vec![registers::HSTOP], vec![hstop_high]),
            Transaction::write_read(ADDR, vec![registers::VSTRT], vec![vstart_high]),
            Transaction::write_read(ADDR, vec![registers::VSTOP], vec![vstop_high]),
        ];
        let mut cam2 = Ov7670::new(I2cMock::new(&get_expectations));
        assert_eq!(cam2.resolution().unwrap(), Resolution::Vga);
        cam2.release().done();
    }

    #[test]
    fn resolution_returns_custom_when_regs_do_not_match_presets() {
        let hstart_high = 5u8;
        let hstart_low = 3u8;
        let hstop_high = 7u8;
        let hstop_low = 1u8;
        let vstart_high = 2u8;
        let vstart_low = 1u8;
        let vstop_high = 9u8;
        let vstop_low = 2u8;

        let href = hstart_low | (hstop_low << 3);
        let vref = vstart_low | (vstop_low << 2);

        let expectations = [
            Transaction::write_read(ADDR, vec![registers::HREF], vec![href]),
            Transaction::write_read(ADDR, vec![registers::VREF], vec![vref]),
            Transaction::write_read(ADDR, vec![registers::HSTART], vec![hstart_high]),
            Transaction::write_read(ADDR, vec![registers::HSTOP], vec![hstop_high]),
            Transaction::write_read(ADDR, vec![registers::VSTRT], vec![vstart_high]),
            Transaction::write_read(ADDR, vec![registers::VSTOP], vec![vstop_high]),
        ];
        let mut cam = Ov7670::new(I2cMock::new(&expectations));
        let expected = FrameRegs {
            hstart: ((hstart_high as u16) << 3) | hstart_low as u16,
            hstop: ((hstop_high as u16) << 3) | hstop_low as u16,
            vstart: ((vstart_high as u16) << 2) | vstart_low as u16,
            vstop: ((vstop_high as u16) << 2) | vstop_low as u16,
        };
        assert_eq!(cam.resolution().unwrap(), Resolution::Custom(expected));
        cam.release().done();
    }
}