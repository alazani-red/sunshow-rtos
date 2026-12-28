#![no_std]
//! `sunshow-hal`: 所有権によるピン二重使用防止モデルと、同期・非同期（`async/await`）双方をカバーする
//! ハードウェア抽象トレイト基盤（`embedded-hal` v1.0 / `embedded-hal-async` v1.0 セマンティクス準拠・ゼロ外部依存）。
//!
//! - **GPIO**: 型状態ピン [`Pin`]、[`DigitalOutput`]、[`DigitalInput`]、[`AsyncWaitPin`]
//! - **UART / Serial**: [`SerialPort`]、ISR 直結用非ブロッキング [`NonBlockingSerialHw`]、[`AsyncSerialRead`] / [`AsyncSerialWrite`]
//! - **SPI**: [`SpiMode`]、[`SpiOperation`]、[`SpiBus`]、CS 自動制御付き [`SpiDevice`] / [`AsyncSpiDevice`]
//! - **I2C**: [`I2cOperation`]、[`I2cBus`]、[`AsyncI2cBus`]
//! - **Flash / Storage**: [`NorFlash`]、[`AsyncNorFlash`]、[`ByteEeprom`]、ゼロコスト境界保護 [`FlashPartition`]
//! - **ADC**: 同期単発変換 [`AdcOneShot`]、非ブロッキング変換 [`NonBlockingAdc`]
//! - **Watchdog & Power & Reset**: [`HardwareWatchdog`]、Tickless Idle 用 [`TicklessTimer`]、[`ResetReason`]、[`ResetController`]

#[cfg(test)]
extern crate std;

use core::future::Future;
use core::marker::PhantomData;

/// HAL 操作で発生しうる共通エラー（`panic!` を使わず `Result` で返却する）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HalError {
    BusBusy,
    Timeout,
    Overrun,
    Framing,
    Parity,
    /// I2C スレーブからアドレスまたはデータに対する NACK を受信した。
    Nack,
    /// マルチマスタバスで調停負け（Arbitration Loss）が発生した。
    ArbitrationLoss,
    InvalidConfig,
    HardwareFault,
}

/// ピンの未構成状態を表す型状態マーカー。
pub struct Unconfigured;
/// プッシュプル出力状態を表す型状態マーカー。
pub struct OutputPushPull;
/// オープンドレイン出力状態を表す型状態マーカー。
pub struct OutputOpenDrain;
/// 入力状態を表す型状態マーカー。
pub struct Input;
/// ペリフェラル機能（プッシュプル Alternate Function）割り当て状態を表す型状態マーカー。
pub struct Alternate<const AF: u8>;
/// ペリフェラル機能（オープンドレイン Alternate Function：I2C SDA/SCL 等）割り当て状態を表す型状態マーカー。
pub struct AlternateOpenDrain<const AF: u8>;

/// 所有権によって二重割り当てをコンパイル時に防止する型安全なゼロサイズ（0 バイト）ピン表現。
///
/// 1つのピンインスタンスをドライバへムーブすると、他箇所での再利用は所有権エラーとなる。
pub struct Pin<const PORT: char, const NUM: u8, Mode = Unconfigured> {
    _mode: PhantomData<Mode>,
}

impl<const PORT: char, const NUM: u8> Pin<PORT, NUM, Unconfigured> {
    /// ボード初期化層からのみ呼び出すピン生成関数。
    ///
    /// # Safety
    /// 同一 `(PORT, NUM)` のピンインスタンスをシステム内で重複生成してはならない。
    #[inline]
    pub const unsafe fn summon() -> Self {
        Self { _mode: PhantomData }
    }

    /// プッシュプル出力モードへ型状態を遷移させる。
    #[inline]
    pub const fn into_push_pull_output(self) -> Pin<PORT, NUM, OutputPushPull> {
        Pin { _mode: PhantomData }
    }

    /// オープンドレイン出力モードへ型状態を遷移させる。
    #[inline]
    pub const fn into_open_drain_output(self) -> Pin<PORT, NUM, OutputOpenDrain> {
        Pin { _mode: PhantomData }
    }

    /// 入力モードへ型状態を遷移させる。
    #[inline]
    pub const fn into_input(self) -> Pin<PORT, NUM, Input> {
        Pin { _mode: PhantomData }
    }

    /// 指定プッシュプル Alternate Function モードへ型状態を遷移させる。
    #[inline]
    pub const fn into_alternate<const AF: u8>(self) -> Pin<PORT, NUM, Alternate<AF>> {
        Pin { _mode: PhantomData }
    }

    /// 指定オープンドレイン Alternate Function モード（I2C 等）へ型状態を遷移させる。
    #[inline]
    pub const fn into_alternate_open_drain<const AF: u8>(
        self,
    ) -> Pin<PORT, NUM, AlternateOpenDrain<AF>> {
        Pin { _mode: PhantomData }
    }
}

impl<const PORT: char, const NUM: u8, Mode> Pin<PORT, NUM, Mode> {
    #[inline]
    pub const fn port(&self) -> char {
        PORT
    }

    #[inline]
    pub const fn pin_number(&self) -> u8 {
        NUM
    }
}

/// デジタル出力の基本トレイト（`embedded-hal::digital::OutputPin` / `StatefulOutputPin` 相当）。
pub trait DigitalOutput {
    fn set_high(&mut self) -> Result<(), HalError>;
    fn set_low(&mut self) -> Result<(), HalError>;
    fn toggle(&mut self) -> Result<(), HalError>;

    #[inline]
    fn set_state(&mut self, high: bool) -> Result<(), HalError> {
        if high {
            self.set_high()
        } else {
            self.set_low()
        }
    }
}

/// デジタル入力の基本トレイト（`embedded-hal::digital::InputPin` 相当）。
pub trait DigitalInput {
    fn is_high(&self) -> Result<bool, HalError>;

    #[inline]
    fn is_low(&self) -> Result<bool, HalError> {
        self.is_high().map(|high| !high)
    }
}

/// GPIO 入力ピンの内部プル抵抗構成。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioPull {
    None,
    PullUp,
    PullDown,
}

/// EXTI（外部割り込みコントローラ）のトリガエッジ種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtiEdge {
    Rising,
    Falling,
    Both,
}

impl ExtiEdge {
    #[inline]
    pub const fn includes_rising(self) -> bool {
        matches!(self, Self::Rising | Self::Both)
    }

    #[inline]
    pub const fn includes_falling(self) -> bool {
        matches!(self, Self::Falling | Self::Both)
    }
}

/// ハードウェア外部割り込みライン（EXTI）のエッジ構成・保留クリア抽象トレイト。
pub trait ExtiLineHw {
    /// 指定エッジでの外部割り込み発生を有効化する。
    fn enable_edge(&mut self, edge: ExtiEdge) -> Result<(), HalError>;

    /// このピンの外部割り込みマスクを無効化する。
    fn disable_exti(&mut self);

    /// ISR 等から保留フラグを検査して Write-1-to-Clear で消去し、`(rising_fired, falling_fired)` を返す。
    fn check_and_clear_pending(&mut self) -> (bool, bool);
}

/// EXTI 等のハードウェア外部割り込みでピンレベル／エッジ遷移を非同期待機するトレイト（`embedded-hal-async::digital::Wait` 相当）。
pub trait AsyncWaitPin {
    fn wait_for_high(&mut self) -> impl Future<Output = Result<(), HalError>>;
    fn wait_for_low(&mut self) -> impl Future<Output = Result<(), HalError>>;
    fn wait_for_rising_edge(&mut self) -> impl Future<Output = Result<(), HalError>>;
    fn wait_for_falling_edge(&mut self) -> impl Future<Output = Result<(), HalError>>;
    fn wait_for_any_edge(&mut self) -> impl Future<Output = Result<(), HalError>>;
}

/// シリアル（UART 等）バイト送受信の同期トレイト。
pub trait SerialPort {
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError>;
    fn read_byte(&mut self) -> Result<Option<u8>, HalError>;
}

/// 割り込み駆動の非同期 UART パイプがハードウェア FIFO / データレジスタをゼロスピンで操作するための低レベル HAL トレイト。
pub trait NonBlockingSerialHw {
    /// 受信レジスタ／FIFO に到着済みデータがあれば 1 バイト取り出し、なければスピンせず即 `Ok(None)` を返す。
    /// オーバーランやフレーミングエラーのハードウェアラッチがある場合は自動解除して `Err` を返す。
    fn try_read_byte(&mut self) -> Result<Option<u8>, HalError>;

    /// 送信レジスタ／FIFO に空きがあれば 1 バイト書き込んで `Ok(true)` を返し、満杯ならスピンせず即 `Ok(false)` を返す。
    fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError>;

    /// シフトレジスタを含め物理送信が完了しているか（`TC` 等）を返す。
    fn is_tx_complete(&self) -> bool;

    /// 受信データ到着割り込み（`RXNEIE` / `RXFNEIE` / `RX_INTEN`）の有効・無効を切り替える。
    fn set_rx_interrupt(&mut self, enabled: bool);

    /// 送信レジスタ／FIFO 空き割り込み（`TXEIE` / `TXFNFIE` / `TX_INTEN`）の有効・無効を切り替える。
    fn set_tx_empty_interrupt(&mut self, enabled: bool);
}

/// 非同期シリアル読み取りトレイト（`embedded-hal-async::io::Read` 相当）。
pub trait AsyncSerialRead {
    /// `buf` が空でない場合、少なくとも 1 バイト以上受信するまで非同期待機し、読み取ったバイト数を返す。
    fn read(&mut self, buf: &mut [u8]) -> impl Future<Output = Result<usize, HalError>>;

    /// `buf` 全体が埋まるまで非同期待機して読み取る。
    fn read_exact(&mut self, buf: &mut [u8]) -> impl Future<Output = Result<(), HalError>> {
        async move {
            let mut offset = 0usize;
            while offset < buf.len() {
                let n = self.read(&mut buf[offset..]).await?;
                if n == 0 {
                    return Err(HalError::Timeout);
                }
                offset += n;
            }
            Ok(())
        }
    }
}

/// 非同期シリアル書き込みトレイト（`embedded-hal-async::io::Write` 相当）。
pub trait AsyncSerialWrite {
    /// 全バイトを送信キュー／ハードウェアへ非同期送出する（バッファ満杯時はビジースピンせずバックプレッシャ待機）。
    fn write_all(&mut self, bytes: &[u8]) -> impl Future<Output = Result<(), HalError>>;

    /// 送信キューの排出完了まで非同期待機する。
    fn flush(&mut self) -> impl Future<Output = Result<(), HalError>>;
}

/// SPI クロック極性（CPOL）・位相（CPHA）モード定義。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiMode {
    /// CPOL = 0, CPHA = 0
    Mode0,
    /// CPOL = 0, CPHA = 1
    Mode1,
    /// CPOL = 1, CPHA = 0
    Mode2,
    /// CPOL = 1, CPHA = 1
    Mode3,
}

impl SpiMode {
    #[inline]
    pub const fn cpol_high(self) -> bool {
        matches!(self, Self::Mode2 | Self::Mode3)
    }

    #[inline]
    pub const fn cpha_second_edge(self) -> bool {
        matches!(self, Self::Mode1 | Self::Mode3)
    }
}

/// `SpiDevice::transaction` で単一 CS アサート区間内に連続実行する SPI トランザクション要素（`embedded-hal::spi::Operation` 相当）。
pub enum SpiOperation<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
    Transfer(&'a mut [u8], &'a [u8]),
    TransferInPlace(&'a mut [u8]),
}

/// 物理 SPI バス全体（CS 制御を含まないマスタコントローラ）の同期トレイト（`embedded-hal::spi::SpiBus` 相当）。
pub trait SpiBus {
    /// 全二重同時送受信（`read` と `write` の長さが異なる場合は長い方に合わせ、余剰送信は `0x00`、余剰受信は破棄）。
    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), HalError>;

    /// 同一バッファ上でのインプレース全二重送受信。
    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), HalError> {
        for slot in words.iter_mut() {
            let tx = [*slot];
            let mut rx = [0u8; 1];
            self.transfer(&mut rx, &tx)?;
            *slot = rx[0];
        }
        Ok(())
    }

    /// ダミーバイト（`0x00`）を送出しながら `words` へ読み取る。
    fn read(&mut self, words: &mut [u8]) -> Result<(), HalError> {
        self.transfer(words, &[])
    }

    /// 受信データを破棄しながら `words` を送出する。
    fn write(&mut self, words: &[u8]) -> Result<(), HalError> {
        self.transfer(&mut [], words)
    }

    /// 保留中のシフトレジスタ転送が完全に終了するまで待機する。
    fn flush(&mut self) -> Result<(), HalError>;
}

/// 個別の CS ピンとバス排他調停を含むスレーブデバイス単位の同期 SPI トレイト（`embedded-hal::spi::SpiDevice` 相当）。
pub trait SpiDevice {
    fn transaction(&mut self, operations: &mut [SpiOperation<'_>]) -> Result<(), HalError>;

    fn read(&mut self, buf: &mut [u8]) -> Result<(), HalError> {
        self.transaction(&mut [SpiOperation::Read(buf)])
    }

    fn write(&mut self, buf: &[u8]) -> Result<(), HalError> {
        self.transaction(&mut [SpiOperation::Write(buf)])
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), HalError> {
        self.transaction(&mut [SpiOperation::Transfer(read, write)])
    }

    fn transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), HalError> {
        self.transaction(&mut [SpiOperation::TransferInPlace(buf)])
    }
}

/// 複数タスク間で共有 SPI バスを非同期調停してトランザクションを実行するトレイト（`embedded-hal-async::spi::SpiDevice` 相当）。
pub trait AsyncSpiDevice {
    fn transaction(
        &mut self,
        operations: &mut [SpiOperation<'_>],
    ) -> impl Future<Output = Result<(), HalError>>;

    fn read(&mut self, buf: &mut [u8]) -> impl Future<Output = Result<(), HalError>> {
        async move { self.transaction(&mut [SpiOperation::Read(buf)]).await }
    }

    fn write(&mut self, buf: &[u8]) -> impl Future<Output = Result<(), HalError>> {
        async move { self.transaction(&mut [SpiOperation::Write(buf)]).await }
    }

    fn transfer<'a>(
        &'a mut self,
        read: &'a mut [u8],
        write: &'a [u8],
    ) -> impl Future<Output = Result<(), HalError>> + 'a {
        async move {
            self.transaction(&mut [SpiOperation::Transfer(read, write)])
                .await
        }
    }
}

/// I2C トランザクション操作要素（`embedded-hal::i2c::Operation` 相当）。
pub enum I2cOperation<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}

/// 7-bit アドレス I2C マスタの同期トレイト（`embedded-hal::i2c::I2c` 相当）。
pub trait I2cBus {
    fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError>;
    fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError>;
    fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError>;

    fn transaction(
        &mut self,
        addr_7bit: u8,
        operations: &mut [I2cOperation<'_>],
    ) -> Result<(), HalError> {
        for op in operations.iter_mut() {
            match op {
                I2cOperation::Read(buf) => self.read(addr_7bit, buf)?,
                I2cOperation::Write(bytes) => self.write(addr_7bit, bytes)?,
            }
        }
        Ok(())
    }
}

/// 7-bit アドレス I2C マスタの非同期トレイト（`embedded-hal-async::i2c::I2c` 相当）。
pub trait AsyncI2cBus {
    fn write(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
    ) -> impl Future<Output = Result<(), HalError>>;
    fn read(
        &mut self,
        addr_7bit: u8,
        buffer: &mut [u8],
    ) -> impl Future<Output = Result<(), HalError>>;
    fn write_read<'a>(
        &'a mut self,
        addr_7bit: u8,
        bytes: &'a [u8],
        buffer: &'a mut [u8],
    ) -> impl Future<Output = Result<(), HalError>> + 'a;
}

/// 最終防衛線の独立ハードウェアウォッチドッグ（IWDG 等）抽象トレイト。
pub trait HardwareWatchdog {
    /// ハードウェアウォッチドッグのカウンタをリロード（フィード）する。
    fn feed(&mut self);

    /// 設定されているハードウェアリセットタイムアウト（ミリ秒概算値）を返す。
    fn timeout_ms(&self) -> u32;
}

/// Tickless Idle 省電力制御向けの動的インターバルタイマ（Cortex-M `SysTick` / 低消費電力 `LPTIM` 等）抽象トレイト。
pub trait TicklessTimer {
    /// ハードウェアカウンタが 1 回で連続抑制可能な最大ティック数を返す（24-bit `SysTick` 等の上限）。
    fn max_suppress_ticks(&self) -> u64;

    /// 通常の 1-tick 周期割り込みを一時延長し、最大 `target_ticks` 後に割り込みが発生するよう再プログラムする。
    /// 実際にハードウェアへ設定された抑制ティック数を返す。
    fn arm_suppress_ticks(&mut self, target_ticks: u64) -> Result<u64, HalError>;

    /// `WFI`（省電力スリープ）起床直後に呼び出し、実際に経過した整数ティック数を算出するとともに
    /// 通常の 1-tick 周期タイマ動作へ復帰させる（サブティック端数も内部で保全する）。
    fn complete_sleep_and_restore(&mut self) -> u64;
}

/// 内蔵 Flash や外部 SPI NOR Flash を統一的に扱う同期 NOR Flash 抽象トレイト。
///
/// `NvsStore`、`FlashRingLog`、`OtaSlotManager` などのストレージ・更新基盤から利用される。
pub trait NorFlash {
    /// セクタ消去の最小単位バイト数（例: `4096`）。
    fn erase_size(&self) -> usize;

    /// 書き込みオフセットおよびデータ長の最小整列単位バイト数（例: `1`, `4`, `8`, `16`）。
    fn write_granularity(&self) -> usize;

    /// この Flash ボリュームまたはパーティションの総容量（バイト数）。
    fn capacity(&self) -> usize;

    /// 相対オフセット `offset` から `out.len()` バイトを読み出す。
    fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError>;

    /// 相対オフセット `offset` から `len` バイト分（`erase_size()` の整数倍）を消去（`0xFF` 化）する。
    fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError>;

    /// 相対オフセット `offset` へ `bytes`（`write_granularity()` の整数倍）を書き込む。
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError>;
}

/// 共有 SPI バス上の外部 NOR Flash 等を非同期に扱う `async/await` NOR Flash 抽象トレイト。
pub trait AsyncNorFlash {
    /// セクタ消去の最小単位バイト数。
    fn erase_size(&self) -> usize;

    /// 書き込みオフセットおよびデータ長の最小整列単位バイト数。
    fn write_granularity(&self) -> usize;

    /// この Flash ボリュームまたはパーティションの総容量（バイト数）。
    fn capacity(&self) -> usize;

    /// 相対オフセット `offset` から `out.len()` バイトを非同期で読み出す。
    fn read<'a>(
        &'a mut self,
        offset: u32,
        out: &'a mut [u8],
    ) -> impl Future<Output = Result<(), HalError>> + 'a;

    /// 相対オフセット `offset` から `len` バイト分を非同期でセクタ消去する。
    fn erase(
        &mut self,
        offset: u32,
        len: u32,
    ) -> impl Future<Output = Result<(), HalError>>;

    /// 相対オフセット `offset` へ `bytes` を非同期で書き込む。
    fn write<'a>(
        &'a mut self,
        offset: u32,
        bytes: &'a [u8],
    ) -> impl Future<Output = Result<(), HalError>> + 'a;
}

/// 物理 Flash デバイスの一部分（`[base_offset, base_offset + size)`）のみを切り出し、
/// 境界外アクセスや非整列消去・書込をハードに遮断するゼロコストパーティションラッパー（Zephyr `Flash Map` 相当）。
pub struct FlashPartition<'a, F> {
    flash: &'a mut F,
    base_offset: u32,
    size: u32,
}

impl<'a, F> FlashPartition<'a, F> {
    fn from_validated_bounds(
        flash: &'a mut F,
        flash_capacity: usize,
        erase_sz: usize,
        base_offset: u32,
        size: u32,
    ) -> Result<Self, HalError> {
        if size == 0
            || erase_sz == 0
            || !(base_offset as usize).is_multiple_of(erase_sz)
            || !(size as usize).is_multiple_of(erase_sz)
        {
            return Err(HalError::InvalidConfig);
        }
        let end = base_offset
            .checked_add(size)
            .ok_or(HalError::InvalidConfig)?;
        if (end as usize) > flash_capacity {
            return Err(HalError::InvalidConfig);
        }
        Ok(Self {
            flash,
            base_offset,
            size,
        })
    }

    /// 同期 [`NorFlash`] 上にセクタ整列・容量境界検査済みのパーティションビューを生成する。
    pub fn new(flash: &'a mut F, base_offset: u32, size: u32) -> Result<Self, HalError>
    where
        F: NorFlash,
    {
        let cap = flash.capacity();
        let es = flash.erase_size();
        Self::from_validated_bounds(flash, cap, es, base_offset, size)
    }

    /// 非同期 [`AsyncNorFlash`] 上にセクタ整列・容量境界検査済みのパーティションビューを生成する。
    pub fn new_async(flash: &'a mut F, base_offset: u32, size: u32) -> Result<Self, HalError>
    where
        F: AsyncNorFlash,
    {
        let cap = flash.capacity();
        let es = flash.erase_size();
        Self::from_validated_bounds(flash, cap, es, base_offset, size)
    }

    /// 基底 Flash 先頭からのパーティション開始バイトオフセットを返す。
    #[inline]
    pub const fn base_offset(&self) -> u32 {
        self.base_offset
    }

    /// パーティションのバイトサイズを返す。
    #[inline]
    pub const fn size(&self) -> u32 {
        self.size
    }

    #[inline]
    fn translate_range(&self, offset: u32, len: u32) -> Result<u32, HalError> {
        let end = offset.checked_add(len).ok_or(HalError::InvalidConfig)?;
        if end > self.size {
            return Err(HalError::InvalidConfig);
        }
        self.base_offset
            .checked_add(offset)
            .ok_or(HalError::InvalidConfig)
    }
}

impl<F: NorFlash> NorFlash for FlashPartition<'_, F> {
    #[inline]
    fn erase_size(&self) -> usize {
        self.flash.erase_size()
    }

    #[inline]
    fn write_granularity(&self) -> usize {
        self.flash.write_granularity()
    }

    #[inline]
    fn capacity(&self) -> usize {
        self.size as usize
    }

    fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
        let len = u32::try_from(out.len()).map_err(|_| HalError::InvalidConfig)?;
        let abs = self.translate_range(offset, len)?;
        if out.is_empty() {
            return Ok(());
        }
        self.flash.read(abs, out)
    }

    fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
        let es = self.erase_size();
        if es == 0
            || !(offset as usize).is_multiple_of(es)
            || !(len as usize).is_multiple_of(es)
        {
            return Err(HalError::InvalidConfig);
        }
        let abs = self.translate_range(offset, len)?;
        if len == 0 {
            return Ok(());
        }
        self.flash.erase(abs, len)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
        let wg = self.write_granularity();
        if wg == 0
            || !(offset as usize).is_multiple_of(wg)
            || !bytes.len().is_multiple_of(wg)
        {
            return Err(HalError::InvalidConfig);
        }
        let len = u32::try_from(bytes.len()).map_err(|_| HalError::InvalidConfig)?;
        let abs = self.translate_range(offset, len)?;
        if bytes.is_empty() {
            return Ok(());
        }
        self.flash.write(abs, bytes)
    }
}

impl<F: AsyncNorFlash> AsyncNorFlash for FlashPartition<'_, F> {
    #[inline]
    fn erase_size(&self) -> usize {
        self.flash.erase_size()
    }

    #[inline]
    fn write_granularity(&self) -> usize {
        self.flash.write_granularity()
    }

    #[inline]
    fn capacity(&self) -> usize {
        self.size as usize
    }

    async fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
        let len = u32::try_from(out.len()).map_err(|_| HalError::InvalidConfig)?;
        let abs = self.translate_range(offset, len)?;
        if out.is_empty() {
            return Ok(());
        }
        self.flash.read(abs, out).await
    }

    async fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
        let es = self.erase_size();
        if es == 0
            || !(offset as usize).is_multiple_of(es)
            || !(len as usize).is_multiple_of(es)
        {
            return Err(HalError::InvalidConfig);
        }
        let abs = self.translate_range(offset, len)?;
        if len == 0 {
            return Ok(());
        }
        self.flash.erase(abs, len).await
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
        let wg = self.write_granularity();
        if wg == 0
            || !(offset as usize).is_multiple_of(wg)
            || !bytes.len().is_multiple_of(wg)
        {
            return Err(HalError::InvalidConfig);
        }
        let len = u32::try_from(bytes.len()).map_err(|_| HalError::InvalidConfig)?;
        let abs = self.translate_range(offset, len)?;
        if bytes.is_empty() {
            return Ok(());
        }
        self.flash.write(abs, bytes).await
    }
}

/// 同期単発変換を行う汎用 ADC 抽象トレイト。
pub trait AdcOneShot {
    type Channel: Copy;

    /// 指定チャネルの単発変換を実行し、生の量子化値を返す。
    fn read_raw(&mut self, channel: Self::Channel) -> Result<u16, HalError>;

    /// 変換結果の分解能（ビット数、例: 10 / 12）を返す。
    fn resolution_bits(&self) -> u8;
}

/// 時刻ベース・非ブロッキング単発変換を行う汎用 ADC 抽象トレイト（AVR / Cortex-M / RISC-V 共通）。
pub trait NonBlockingAdc {
    type Channel: Copy;

    /// 指定チャネルの単発変換を開始する（`now_ms` 基準、`timeout_ms` 期限）。
    fn start_conversion(
        &mut self,
        channel: Self::Channel,
        now_ms: u16,
        timeout_ms: u16,
    ) -> Result<(), HalError>;

    /// 進行中の単発変換をポーリングし、完了時は `Ok(Some(raw))`、未完了時は `Ok(None)` を返す。
    fn poll_conversion(&mut self, now_ms: u16) -> Result<Option<u16>, HalError>;

    /// 変換結果の分解能（ビット数、例: 10 / 12）を返す。
    fn resolution_bits(&self) -> u8;
}

/// 1 バイト単位の非同期更新・検証読み戻しに対応する内蔵／外付け EEPROM 抽象トレイト。
pub trait ByteEeprom {
    /// 利用可能な総バイト容量を返す。
    fn capacity(&self) -> usize;

    /// ハードウェアまたは保留中の書き込み処理が進行中かを返す。
    /// 物理完了後も未検証なら true。`Pending` を受けたら false になるのを待たずに
    /// [`Self::poll_write`] を呼び、読戻し検証まで進める。
    fn is_busy(&self) -> bool;

    /// `offset` から `dest.len()` バイトを読み出す。
    fn read(&self, offset: usize, dest: &mut [u8]) -> Result<(), HalError>;

    /// 1 バイト更新を開始する。既に同値なら `Ok(Poll::Ready(()))`、更新開始時は `Ok(Poll::Pending)` を返す。
    fn start_write_byte(
        &mut self,
        offset: usize,
        value: u8,
        now_ms: u16,
        timeout_ms: u16,
    ) -> Result<core::task::Poll<()>, HalError>;

    /// 進行中の 1 バイト更新をポーリングし、完了および読み戻し検証に成功したら `Ok(Poll::Ready(()))` を返す。
    fn poll_write(&mut self, now_ms: u16) -> Result<core::task::Poll<()>, HalError>;
}

/// アーキテクチャ非依存のリセット要因ビットフラグ。
///
/// 1 回のリセットで複数要因が同時記録される場合がある（例: 電源投入時の `POWER_ON | EXTERNAL_PIN`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct ResetReason(u16);

impl ResetReason {
    /// リセット要因なし。
    pub const NONE: Self = Self(0);
    /// 電源投入／電源断（POR/PDR）リセット。
    pub const POWER_ON: Self = Self(1 << 0);
    /// 電圧低下（BOR）リセット。
    pub const BROWN_OUT: Self = Self(1 << 1);
    /// 外部リセットピン（NRST 等）リセット。
    pub const EXTERNAL_PIN: Self = Self(1 << 2);
    /// ウォッチドッグ（IWDG / WWDG / WDT）リセット。
    pub const WATCHDOG: Self = Self(1 << 3);
    /// ソフトウェア要求によるリセット。
    pub const SOFTWARE: Self = Self(1 << 4);
    /// デバッグプローブ（UPDI / SWD 等）経由のリセット。
    pub const DEBUG_PROBE: Self = Self(1 << 5);
    /// 低消費電力モード管理違反によるリセット。
    pub const LOW_POWER: Self = Self(1 << 6);
    /// オプションバイト再読み込み（OBL）によるリセット。
    pub const OPTION_BYTE: Self = Self(1 << 7);

    const DEFINED_MASK: u16 = 0x00FF;

    /// 未定義ビットを切り捨てて [`ResetReason`] を生成する。
    #[inline]
    pub const fn from_bits_truncate(bits: u16) -> Self {
        Self(bits & Self::DEFINED_MASK)
    }

    /// 生ビット表現を返す。
    #[inline]
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// 要因が 1 つも記録されていないかを返す。
    #[inline]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// `other` の全要因ビットが含まれているかを返す。
    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// 2 つのリセット要因の論理和を返す。
    #[inline]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

impl core::ops::BitOr for ResetReason {
    type Output = Self;

    #[inline]
    fn bitor(self, rhs: Self) -> Self {
        self.union(rhs)
    }
}

impl core::ops::BitOrAssign for ResetReason {
    #[inline]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

/// マイコン共通のリセット要因取得・クリア・ソフトウェアリセット要求抽象トレイト。
pub trait ResetController {
    /// 未クリアのハードウェアリセット要因を非破壊で取得する。
    fn reset_reason(&self) -> ResetReason;

    /// ラッチされたハードウェアリセット要因フラグをクリアする。
    fn clear_reset_reason(&mut self);

    /// ソフトウェアリセットを要求する。
    ///
    /// 実機では直後にリセットが発生しうるため、必要な永続化処理は事前に完了させること。
    /// ホスト模擬テストでレジスタ書き込みを検証できるよう返り値型は `()` とする。
    fn request_software_reset(&mut self);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    struct DummyFlash {
        mem: Vec<u8>,
    }

    impl NorFlash for DummyFlash {
        fn erase_size(&self) -> usize {
            256
        }
        fn write_granularity(&self) -> usize {
            4
        }
        fn capacity(&self) -> usize {
            self.mem.len()
        }
        fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
            let s = offset as usize;
            out.copy_from_slice(&self.mem[s..s + out.len()]);
            Ok(())
        }
        fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
            let s = offset as usize;
            self.mem[s..s + len as usize].fill(0xFF);
            Ok(())
        }
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
            let s = offset as usize;
            for (dst, &src) in self.mem[s..s + bytes.len()].iter_mut().zip(bytes) {
                *dst &= src;
            }
            Ok(())
        }
    }

    #[test]
    fn flash_partition_enforces_bounds_and_alignment() {
        let mut raw = DummyFlash {
            mem: vec![0xAA; 1024],
        };

        // 非セクタ整列や容量超過パーティションは生成時点で拒否
        assert!(FlashPartition::new(&mut raw, 128, 256).is_err());
        assert!(FlashPartition::new(&mut raw, 512, 768).is_err());

        {
            let mut part = FlashPartition::new(&mut raw, 256, 512).unwrap();
            assert_eq!(part.capacity(), 512);
            assert_eq!(part.base_offset(), 256);
            assert_eq!(part.size(), 512);

            // 非セクタ整列消去・境界越え消去の拒否
            assert_eq!(part.erase(16, 256), Err(HalError::InvalidConfig));
            assert_eq!(part.erase(256, 512), Err(HalError::InvalidConfig));

            // 正常消去・書き込み
            part.erase(0, 512).unwrap();
            assert_eq!(part.write(2, &[1, 2, 3, 4]), Err(HalError::InvalidConfig)); // 4B 粒度違反
            assert_eq!(part.write(512, &[1, 2, 3, 4]), Err(HalError::InvalidConfig)); // 境界越え
            part.write(0, &[0x11, 0x22, 0x33, 0x44]).unwrap();

            let mut rd = [0u8; 4];
            part.read(0, &mut rd).unwrap();
            assert_eq!(rd, [0x11, 0x22, 0x33, 0x44]);
            assert_eq!(part.read(510, &mut rd), Err(HalError::InvalidConfig));
        }

        // 前後の隣接パーティション領域 (0..256, 768..1024) が 1 バイトも汚染されていないこと
        assert!(raw.mem[..256].iter().all(|&b| b == 0xAA));
        assert!(raw.mem[768..].iter().all(|&b| b == 0xAA));
    }

    #[test]
    fn pin_typestate_transition_is_zero_sized() {
        assert_eq!(core::mem::size_of::<Pin<'A', 2, Unconfigured>>(), 0);
        // SAFETY: テスト内で単一生成のみ行う。
        let pa2 = unsafe { Pin::<'A', 2>::summon() };
        let pa2_tx = pa2.into_alternate::<7>();
        assert_eq!(pa2_tx.port(), 'A');
        assert_eq!(pa2_tx.pin_number(), 2);
        assert_eq!(core::mem::size_of_val(&pa2_tx), 0);

        let pb8 = unsafe { Pin::<'B', 8>::summon() }.into_alternate_open_drain::<4>();
        assert_eq!(pb8.port(), 'B');
        assert_eq!(pb8.pin_number(), 8);
        assert_eq!(core::mem::size_of_val(&pb8), 0);
        assert!(SpiMode::Mode3.cpol_high());
        assert!(SpiMode::Mode3.cpha_second_edge());
        assert!(!SpiMode::Mode0.cpol_high());
    }

    #[test]
    fn reset_reason_bitflags_operations() {
        assert!(ResetReason::NONE.is_empty());
        assert_eq!(ResetReason::default(), ResetReason::NONE);
        let truncated = ResetReason::from_bits_truncate(0xFF00 | ResetReason::WATCHDOG.bits());
        assert_eq!(truncated, ResetReason::WATCHDOG);

        let mut combined = ResetReason::POWER_ON | ResetReason::EXTERNAL_PIN;
        assert!(!combined.is_empty());
        assert!(combined.contains(ResetReason::POWER_ON));
        assert!(combined.contains(ResetReason::EXTERNAL_PIN));
        assert!(!combined.contains(ResetReason::SOFTWARE));

        combined |= ResetReason::SOFTWARE;
        assert!(combined.contains(ResetReason::POWER_ON.union(ResetReason::SOFTWARE)));
        assert_eq!(
            combined.bits(),
            ResetReason::POWER_ON.bits()
                | ResetReason::EXTERNAL_PIN.bits()
                | ResetReason::SOFTWARE.bits()
        );
    }
}
