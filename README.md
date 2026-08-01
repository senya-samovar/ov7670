# ov7670

[![Crates.io](https://img.shields.io/crates/v/ov7670.svg)](https://crates.io/crates/ov7670)
[![Docs.rs](https://docs.rs/ov7670/badge.svg)](https://docs.rs/ov7670)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

A `no_std`, platform-agnostic driver for the OmniVision OV7670/OV7171 CMOS
image sensor, built on top of [`embedded-hal`](https://docs.rs/embedded-hal).

This crate covers **SCCB configuration only** (an I2C-compatible control
bus): gain, exposure, output format, resolution/window, and AGC/AWB/AEC
control. It does **not** capture frames over the sensor's parallel data bus
(`D[7:0]`, `PCLK`, `HREF`, `VSYNC`) — that side is inherently
platform-specific (DCMI on STM32, PIO on RP2040, I2S-based capture on ESP32,
etc.) and is left to the application.

## Why split it this way

`embedded-hal` provides a portable `I2c` trait, so the configuration side of
this driver works unmodified across any MCU with an `embedded-hal`
implementation. There is no equivalent portable abstraction for parallel
video capture, so bundling it into this crate would either tie the whole
driver to one platform or require inventing a new, largely untested trait.
Keeping capture in application code (or a separate, platform-specific crate)
keeps this driver small and genuinely portable.

## Usage

```rust
use ov7670::{Ov7670, OutputFormat, Resolution};

let mut cam = Ov7670::new(i2c);

cam.soft_reset()?;
// tS:RESET ~1ms per the datasheet — provide the delay yourself
delay.delay_ms(1);

// Verify identity before trusting anything else
assert_eq!(cam.pid()?, 0x76);

// Disable automatic controls before setting values manually —
// otherwise the sensor overwrites them on the next frame.
cam.disable_agc()?;
cam.disable_awb()?;
cam.disable_aec()?;

cam.set_gain(0)?;
cam.set_exposure(500)?;
cam.set_output_format(OutputFormat::BayerRaw)?;
cam.set_resolution(Resolution::Vga)?; // BayerRaw only supports VGA

// tS:REG ~300ms (10 frames) per the datasheet before the image stabilizes
delay.delay_ms(300);
```

Frame capture is up to you — see your platform's parallel-capture mechanism
(e.g. PIO + DMA on RP2040).

## Features

- Device identification (`PID`/`VER`/`MIDH`/`MIDL`)
- Software reset
- Overall gain (10-bit, split across `GAIN`/`VREF[7:6]`) and per-channel
  (blue/red) AWB gain
- AGC / AWB / AEC enable/disable, without disturbing unrelated bits in `COM8`
- Output pixel format: YUV, RGB, raw Bayer, processed Bayer
- Exposure (16-bit, split across `COM1`/`AECH`/`AECHH`)
- Resolution/window presets (VGA, QVGA) plus arbitrary custom windows

## Status

The register-level logic is covered by unit tests using
[`embedded-hal-mock`](https://docs.rs/embedded-hal-mock), but the driver has
not yet been extensively validated against real hardware across different
firmware revisions of the sensor. Some default register values (particularly
around resolution windows) are taken from community reverse-engineering
rather than official OmniVision documentation — see doc comments on
[`Resolution`] for details. Feedback and hardware reports are welcome.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or
  <http://opensource.org/licenses/MIT>)

at your option.
