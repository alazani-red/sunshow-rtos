//! `i2c_temp_sensor`: LM75B / TMP102 互換の汎用 I2C デジタル温度センサドライバ。
//!
//! - 特定のマイコンに一切依存せず、[`sunshow_hal::I2cBus`]（同期）および [`sunshow_hal::AsyncI2cBus`]（非同期）の双方に対応
//! - FPU 非搭載の Cortex-M0+ でも高速・決定論的に扱えるミリ摂氏（`1/1000 °C` 単位 `i32`）固定小数点表現を採用

use sunshow_hal::{AsyncI2cBus, HalError, I2cBus};

/// LM75B / TMP102 系の標準ベース 7-bit スレーブアドレス（A2=A1=A0=0 時 `0x48`）。
pub const LM75_DEFAULT_ADDR: u8 = 0x48;

const REG_TEMP: u8 = 0x00;
const REG_CONF: u8 = 0x01;
const REG_THYST: u8 = 0x02;
const REG_TOS: u8 = 0x03;

/// MCU 非依存の LM75B 互換 I2C デジタル温度センサドライバ。
#[derive(Debug, Clone, Copy)]
pub struct Lm75TempSensor {
    addr_7bit: u8,
}

impl Default for Lm75TempSensor {
    fn default() -> Self {
        Self {
            addr_7bit: LM75_DEFAULT_ADDR,
        }
    }
}

impl Lm75TempSensor {
    /// スレーブアドレス（通常 `0x48..=0x4F`）を指定してセンサドライバを生成する。
    pub const fn new(addr_7bit: u8) -> Result<Self, HalError> {
        if addr_7bit > 0x7F {
            return Err(HalError::InvalidConfig);
        }
        Ok(Self { addr_7bit })
    }

    #[inline]
    pub const fn address(&self) -> u8 {
        self.addr_7bit
    }

    /// LM75B 11-bit 左詰め 2 の補数生データ（上位 11 bits, 分解能 `0.125 °C = 125 m°C`）をミリ摂氏（`m°C`）へ変換する。
    #[inline]
    pub const fn decode_11bit_to_milli_celsius(raw: [u8; 2]) -> i32 {
        let signed_word = i16::from_be_bytes(raw);
        let steps_0_125c = (signed_word >> 5) as i32;
        steps_0_125c * 125
    }

    /// ミリ摂氏温度を LM75B `Tos` / `Thyst` レジスタ用の 9-bit 左詰め（`0.5 °C = 500 m°C` 分解能）2 バイト表現へ変換する。
    #[inline]
    pub const fn encode_threshold_milli_celsius(milli_celsius: i32) -> [u8; 2] {
        let raw = milli_celsius / 500;
        let clamped = if raw < -256 {
            -256
        } else if raw > 255 {
            255
        } else {
            raw
        };
        let half_deg = clamped as i16;
        (half_deg << 7).to_be_bytes()
    }

    /// 同期 [`I2cBus`] 経由で現在の温度（ミリ摂氏 `m°C`）を読み取る。
    pub fn read_milli_celsius<B: I2cBus>(&self, bus: &mut B) -> Result<i32, HalError> {
        let mut raw = [0u8; 2];
        bus.write_read(self.addr_7bit, &[REG_TEMP], &mut raw)?;
        Ok(Self::decode_11bit_to_milli_celsius(raw))
    }

    /// 非同期 [`AsyncI2cBus`]（共有 [`PriorityMutex`](../../sunshow_kernel/sync/struct.PriorityMutex.html) バス等）経由で現在の温度（`m°C`）を読み取る。
    pub async fn read_milli_celsius_async<B: AsyncI2cBus>(
        &self,
        bus: &mut B,
    ) -> Result<i32, HalError> {
        let mut raw = [0u8; 2];
        bus.write_read(self.addr_7bit, &[REG_TEMP], &mut raw)
            .await?;
        Ok(Self::decode_11bit_to_milli_celsius(raw))
    }

    /// 省電力シャットダウンモード（`CONF.SHUTDOWN = bit 0`）を非同期で切り替える。
    pub async fn set_shutdown_async<B: AsyncI2cBus>(
        &self,
        bus: &mut B,
        shutdown: bool,
    ) -> Result<(), HalError> {
        let conf = u8::from(shutdown);
        bus.write(self.addr_7bit, &[REG_CONF, conf]).await
    }

    /// 過熱遮断アラート閾値（`Tos` およびヒステリシス `Thyst`）を非同期で設定する。
    pub async fn configure_overtemp_window_async<B: AsyncI2cBus>(
        &self,
        bus: &mut B,
        hyst_milli_c: i32,
        overtemp_milli_c: i32,
    ) -> Result<(), HalError> {
        if hyst_milli_c > overtemp_milli_c {
            return Err(HalError::InvalidConfig);
        }
        let [h_hi, h_lo] = Self::encode_threshold_milli_celsius(hyst_milli_c);
        let [o_hi, o_lo] = Self::encode_threshold_milli_celsius(overtemp_milli_c);
        bus.write(self.addr_7bit, &[REG_THYST, h_hi, h_lo]).await?;
        bus.write(self.addr_7bit, &[REG_TOS, o_hi, o_lo]).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lm75_11bit_two_complement_conversion_and_thresholds() {
        // +25.125 °C => 201 * 0.125 => 201 << 5 = 0x1920 => 25,125 m°C
        assert_eq!(
            Lm75TempSensor::decode_11bit_to_milli_celsius([0x19, 0x20]),
            25_125
        );
        // -25.000 °C => -200 * 0.125 => (-200i16 << 5) = 0xE700 => -25,000 m°C
        assert_eq!(
            Lm75TempSensor::decode_11bit_to_milli_celsius([0xE7, 0x00]),
            -25_000
        );
        // +80.5 °C threshold => 161 half-degrees => 161 << 7 = 0x5080
        assert_eq!(
            Lm75TempSensor::encode_threshold_milli_celsius(80_500),
            [0x50, 0x80]
        );
    }
}
