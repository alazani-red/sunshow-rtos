#![no_std]
//! `sunshow-drivers`: 特定のマイコン（STM32 等）や特定の応用製品基板に一切依存せず、
//! `sunshow-hal` の抽象ポートのみを介して動作する汎用外部デバイスドライバ群。

#[cfg(test)]
extern crate std;

pub mod bg95;
pub mod cellular_modem;
pub mod i2c_temp_sensor;
pub mod spi_flash;
