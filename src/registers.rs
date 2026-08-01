#![allow(dead_code)]

pub const PID: u8 = 0x0A;
pub const VER: u8 = 0x0B;
pub const MIDH: u8 = 0x1C;
pub const MIDL: u8 = 0x1D;
pub const COM7: u8 = 0x12;
pub const GAIN: u8 = 0x00;
pub const VREF: u8 = 0x03;
pub const BLUE: u8 = 0x01;
pub const RED: u8 = 0x02;
pub const COM8: u8 = 0x13;
pub const COM1: u8 = 0x04;
pub const AECHH: u8 = 0x07;
pub const AECH: u8 = 0x10;
pub const HSTART: u8 = 0x17;
pub const HSTOP: u8 = 0x18;
pub const VSTRT: u8 = 0x19;
pub const VSTOP: u8 = 0x1A;
pub const HREF: u8 = 0x32;
pub mod com7 {
    pub const RESET: u8 = 0b1000_0000;
    pub const RAW_RGB: u8 = 0b0000_0001;
    pub const RGB_SELECTION: u8 = 0b0000_0100;
}
pub mod com8 {
    pub const AEC: u8 = 0b0000_0001;
    pub const AWB: u8 = 0b0000_0010;
    pub const AGC: u8 = 0b0000_0100;
    pub const FAST_AGC_AEC_ALG: u8 = 0b1000_0000;
}
