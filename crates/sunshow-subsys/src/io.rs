//! `sunshow_subsys::io`: 割り込み駆動・ゼロビジースピンの非同期 UART パイプ（[`InterruptUartPipe`] / [`AsyncUartPort`]）、
//! 外部割り込み駆動の非同期 GPIO エッジ待機（[`InterruptEdgePin`]）、および
//! [`PriorityMutex`] の優先度継承を用いた共有 SPI / I2C バス調停アダプタ（[`SharedSpiDevice`] / [`SharedI2cBus`]）。
//!
//! - 完全 `#![no_std]`・`no-alloc`（ヒープ 0 バイト）・`panic!` 不使用
//! - CAS 命令を使わず ARMv6-M（Cortex-M0+）から ARMv8-M（Cortex-M33）まで全ターゲットで動作

use core::sync::atomic::{AtomicU8, Ordering};
use sunshow_hal::{
    AsyncI2cBus, AsyncSerialRead, AsyncSerialWrite, AsyncSpiDevice, AsyncWaitPin, DigitalInput,
    DigitalOutput, HalError, I2cBus, NonBlockingSerialHw, SpiBus, SpiDevice, SpiOperation,
};
use sunshow_kernel::{
    Arch, AsyncChannel, AsyncSignal, CriticalCell, DEFAULT_MAX_TIMERS, KernelError, PriorityMutex,
};

#[derive(Default)]
struct TxPipeMeta {
    /// チャネルからポップした直後に HW FIFO が満杯だった場合の 1 バイト退避ラッチ（取りこぼしゼロ保証）。
    staged_byte: Option<u8>,
    rx_errors: u32,
}

/// ハードウェア UART ISR とタスク内 `async/await` をゼロビジースピンで直結する双方向非同期シリアルパイプ。
///
/// - 受信側：ISR（[`Self::on_interrupt`]）がハードウェア FIFO から吸い上げて内部 [`AsyncChannel`] へ投入し、
///   待機中の最高優先度 `read().await` タスクを 0ms で起床させる。
/// - 送信側：タスクが `write_all().await` で送信チャネルへ積み、バッファ満杯時はビジースピンせずバックプレッシャで CPU を他タスクへ譲る。
///   全バイト送出完了と同時に ISR が自動的に TX 空き割り込み（`TXEIE` / `TXFNFIE`）をマスクして割り込みストームを防ぐ。
pub struct InterruptUartPipe<A: Arch, const TX_CAP: usize = 64, const RX_CAP: usize = 64> {
    tx_ch: AsyncChannel<A, u8, TX_CAP>,
    rx_ch: AsyncChannel<A, u8, RX_CAP>,
    tx_drained: AsyncSignal<A, ()>,
    meta: CriticalCell<A, TxPipeMeta>,
}

impl<A: Arch, const TX_CAP: usize, const RX_CAP: usize> Default
    for InterruptUartPipe<A, TX_CAP, RX_CAP>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, const TX_CAP: usize, const RX_CAP: usize> InterruptUartPipe<A, TX_CAP, RX_CAP> {
    pub const fn new() -> Self {
        Self {
            tx_ch: AsyncChannel::new(),
            rx_ch: AsyncChannel::new(),
            tx_drained: AsyncSignal::new(),
            meta: CriticalCell::new(TxPipeMeta {
                staged_byte: None,
                rx_errors: 0,
            }),
        }
    }

    /// 累積された受信ハードウェアエラー（Overrun / Framing 等）の件数を返す。
    pub fn rx_error_count(&self) -> u32 {
        self.meta.with(|m| m.rx_errors)
    }

    /// 現在送信待ち（チャネル＋ステージングラッチ）のバイトが存在するかを返す。
    pub fn has_pending_tx(&self) -> bool {
        self.meta.with(|m| m.staged_byte.is_some()) || !self.tx_ch.is_empty()
    }

    /// 送信キューのデータをハードウェア TX FIFO / レジスタへ可能な限り詰め込み、TX 空き割り込み状態を自動制御する。
    pub fn pump_tx<H: NonBlockingSerialHw>(&self, hw: &mut H) {
        let max_burst = if TX_CAP > 16 { TX_CAP } else { 16 };
        let mut still_pending = false;

        self.meta.with(|m| {
            for _ in 0..max_burst {
                let next_byte = if let Some(b) = m.staged_byte {
                    b
                } else if let Ok(b) = self.tx_ch.try_recv() {
                    b
                } else {
                    still_pending = false;
                    break;
                };

                match hw.try_write_byte(next_byte) {
                    Ok(true) => {
                        m.staged_byte = None;
                        still_pending = !self.tx_ch.is_empty();
                    }
                    Ok(false) | Err(_) => {
                        // ハードウェア TX レジスタ／FIFO が満杯：1 バイトをラッチ保持して次回の TX 空き割り込みを待つ
                        m.staged_byte = Some(next_byte);
                        still_pending = true;
                        break;
                    }
                }
            }

            if still_pending {
                hw.set_tx_empty_interrupt(true);
            } else {
                hw.set_tx_empty_interrupt(false);
            }
        });

        if !still_pending {
            self.tx_drained.signal(());
        }
    }

    /// ハードウェア UART 割り込みハンドラ（RX 到着・TX 空き共通 ISR）から呼び出すゼロスピン I/O ポンプ。
    pub fn on_interrupt<H: NonBlockingSerialHw>(&self, hw: &mut H) {
        let max_rx_burst = if RX_CAP > 16 { RX_CAP } else { 16 };
        for _ in 0..max_rx_burst {
            match hw.try_read_byte() {
                Ok(Some(byte)) => {
                    let _ = self.rx_ch.try_send(byte);
                }
                Ok(None) => break,
                Err(_) => {
                    self.meta.with(|m| {
                        m.rx_errors = m.rx_errors.saturating_add(1);
                    });
                }
            }
        }

        self.pump_tx(hw);
    }

    /// 非ブロッキングで受信済み 1 バイトを取り出す。
    #[inline]
    pub fn try_read_byte(&self) -> Option<u8> {
        self.rx_ch.try_recv().ok()
    }
}

/// [`InterruptUartPipe`] と共有ハードウェアハンドル [`CriticalCell`] を束ね、
/// [`AsyncSerialRead`] および [`AsyncSerialWrite`] を提供するタスク側非同期シリアルポート。
pub struct AsyncUartPort<
    'a,
    A: Arch,
    H: NonBlockingSerialHw,
    const TX_CAP: usize = 64,
    const RX_CAP: usize = 64,
> {
    pipe: &'a InterruptUartPipe<A, TX_CAP, RX_CAP>,
    hw: &'a CriticalCell<A, Option<H>>,
}

impl<'a, A: Arch, H: NonBlockingSerialHw, const TX_CAP: usize, const RX_CAP: usize>
    AsyncUartPort<'a, A, H, TX_CAP, RX_CAP>
{
    pub const fn new(
        pipe: &'a InterruptUartPipe<A, TX_CAP, RX_CAP>,
        hw: &'a CriticalCell<A, Option<H>>,
    ) -> Self {
        Self { pipe, hw }
    }

    /// ハードウェアの RX 割り込みを有効化して非同期送受信を開始する。
    pub fn enable_rx(&self) -> Result<(), HalError> {
        self.hw.with(|slot| {
            let hw = slot.as_mut().ok_or(HalError::InvalidConfig)?;
            hw.set_rx_interrupt(true);
            Ok(())
        })
    }

    fn kick_hw_tx(&self) -> Result<(), HalError> {
        self.hw.with(|slot| {
            let hw = slot.as_mut().ok_or(HalError::InvalidConfig)?;
            self.pipe.pump_tx(hw);
            Ok(())
        })
    }
}

impl<A: Arch, H: NonBlockingSerialHw, const TX_CAP: usize, const RX_CAP: usize> AsyncSerialRead
    for AsyncUartPort<'_, A, H, TX_CAP, RX_CAP>
{
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, HalError> {
        if buf.is_empty() {
            return Ok(0);
        }
        // 最初の 1 バイトが到着するまで CPU 消費ゼロでイベント待機
        buf[0] = self.pipe.rx_ch.recv().await;
        let mut count = 1usize;
        // 既にリングバッファへ到着している後続バイトがあれば一括ドレインする
        while count < buf.len() {
            if let Ok(b) = self.pipe.rx_ch.try_recv() {
                buf[count] = b;
                count += 1;
            } else {
                break;
            }
        }
        Ok(count)
    }
}

impl<A: Arch, H: NonBlockingSerialHw, const TX_CAP: usize, const RX_CAP: usize> AsyncSerialWrite
    for AsyncUartPort<'_, A, H, TX_CAP, RX_CAP>
{
    async fn write_all(&mut self, bytes: &[u8]) -> Result<(), HalError> {
        if bytes.is_empty() {
            return Ok(());
        }
        for &byte in bytes {
            if self.pipe.tx_ch.try_send(byte).is_err() {
                // チャネル満杯時：先にハードウェア TX ポンプを起動してから、空きができるまでバックプレッシャ待機
                self.kick_hw_tx()?;
                self.pipe.tx_ch.send(byte).await;
            }
        }
        self.kick_hw_tx()
    }

    async fn flush(&mut self) -> Result<(), HalError> {
        while self.pipe.has_pending_tx() {
            let _ = self.pipe.tx_drained.try_take();
            self.kick_hw_tx()?;
            if !self.pipe.has_pending_tx() {
                break;
            }
            self.pipe.tx_drained.wait().await;
        }
        Ok(())
    }
}

/// EXTI 等の外部ピン割り込みとタスク内 `async/await` を直結する非同期エッジ通知チャネル。
pub struct InterruptEdgeNotifier<A: Arch> {
    last_edges: AtomicU8,
    signal: AsyncSignal<A, u8>,
}

impl<A: Arch> Default for InterruptEdgeNotifier<A> {
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch> InterruptEdgeNotifier<A> {
    const EDGE_RISING: u8 = 1 << 0;
    const EDGE_FALLING: u8 = 1 << 1;

    pub const fn new() -> Self {
        Self {
            last_edges: AtomicU8::new(0),
            signal: AsyncSignal::new(),
        }
    }

    /// GPIO 外部割り込みハンドラ（EXTI ISR）から立ち上がり／立ち下がり検知を通知する。
    pub fn notify_edge_in_isr(&self, rising: bool, falling: bool) {
        let mut mask = 0u8;
        if rising {
            mask |= Self::EDGE_RISING;
        }
        if falling {
            mask |= Self::EDGE_FALLING;
        }
        if mask != 0 {
            A::with_critical(|| {
                let prev = self.last_edges.load(Ordering::Relaxed);
                self.last_edges.store(prev | mask, Ordering::Release);
            });
            self.signal.signal(mask);
        }
    }

    fn take_matching_edge(&self, required_mask: u8) -> bool {
        A::with_critical(|| {
            let cur = self.last_edges.load(Ordering::Acquire);
            if (cur & required_mask) != 0 {
                self.last_edges
                    .store(cur & !required_mask, Ordering::Release);
                true
            } else {
                false
            }
        })
    }
}

/// [`DigitalInput`] ピンと [`InterruptEdgeNotifier`] を束ね、ポーリング不要の [`AsyncWaitPin`] を実装するアダプタ。
pub struct InterruptEdgePin<'a, A: Arch, P: DigitalInput> {
    pin: P,
    notifier: &'a InterruptEdgeNotifier<A>,
}

impl<'a, A: Arch, P: DigitalInput> InterruptEdgePin<'a, A, P> {
    pub const fn new(pin: P, notifier: &'a InterruptEdgeNotifier<A>) -> Self {
        Self { pin, notifier }
    }

    #[inline]
    pub fn pin(&self) -> &P {
        &self.pin
    }
}

impl<A: Arch, P: DigitalInput> AsyncWaitPin for InterruptEdgePin<'_, A, P> {
    async fn wait_for_high(&mut self) -> Result<(), HalError> {
        while !self.pin.is_high()? {
            let _ = self.notifier.signal.wait().await;
        }
        Ok(())
    }

    async fn wait_for_low(&mut self) -> Result<(), HalError> {
        while !self.pin.is_low()? {
            let _ = self.notifier.signal.wait().await;
        }
        Ok(())
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), HalError> {
        let _ = self
            .notifier
            .take_matching_edge(InterruptEdgeNotifier::<A>::EDGE_RISING);
        loop {
            let _ = self.notifier.signal.wait().await;
            if self
                .notifier
                .take_matching_edge(InterruptEdgeNotifier::<A>::EDGE_RISING)
            {
                return Ok(());
            }
        }
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), HalError> {
        let _ = self
            .notifier
            .take_matching_edge(InterruptEdgeNotifier::<A>::EDGE_FALLING);
        loop {
            let _ = self.notifier.signal.wait().await;
            if self
                .notifier
                .take_matching_edge(InterruptEdgeNotifier::<A>::EDGE_FALLING)
            {
                return Ok(());
            }
        }
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), HalError> {
        let any =
            InterruptEdgeNotifier::<A>::EDGE_RISING | InterruptEdgeNotifier::<A>::EDGE_FALLING;
        let _ = self.notifier.take_matching_edge(any);
        loop {
            let _ = self.notifier.signal.wait().await;
            if self.notifier.take_matching_edge(any) {
                return Ok(());
            }
        }
    }
}

/// [`PriorityMutex`] で保護された 1 本の共有 [`SpiBus`] と個別チップセレクト（CS）ピンを組み合わせ、
/// 優先度逆転防止＋エラー時の確実な CS デアサート（High 復帰）を保証する SPI スレーブデバイスハンドル。
pub struct SharedSpiDevice<
    'a,
    A: Arch + 'static,
    B: SpiBus,
    CS: DigitalOutput,
    const MAX_TASKS: usize = 8,
    const MAX_WAITERS: usize = 4,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
> {
    bus: &'a PriorityMutex<A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>,
    cs: CS,
}

impl<
    'a,
    A: Arch + 'static,
    B: SpiBus,
    CS: DigitalOutput,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> SharedSpiDevice<'a, A, B, CS, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    pub const fn new(
        bus: &'a PriorityMutex<A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>,
        cs: CS,
    ) -> Self {
        Self { bus, cs }
    }

    fn run_ops_on_locked_bus(
        cs: &mut CS,
        bus: &mut B,
        operations: &mut [SpiOperation<'_>],
    ) -> Result<(), HalError> {
        cs.set_low()?;
        let mut op_res = Ok(());
        for op in operations.iter_mut() {
            let step = match op {
                SpiOperation::Read(buf) => bus.read(buf),
                SpiOperation::Write(buf) => bus.write(buf),
                SpiOperation::Transfer(rd, wr) => bus.transfer(rd, wr),
                SpiOperation::TransferInPlace(buf) => bus.transfer_in_place(buf),
            };
            if let Err(e) = step {
                op_res = Err(e);
                break;
            }
        }
        if op_res.is_ok() {
            op_res = bus.flush();
        }
        // トランザクション途中でエラーが発生した場合でも必ず CS を High（非選択）へ戻してバス占有故障を防ぐ
        let cs_res = cs.set_high();
        op_res.and(cs_res)
    }
}

impl<
    A: Arch + 'static,
    B: SpiBus,
    CS: DigitalOutput,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> SpiDevice for SharedSpiDevice<'_, A, B, CS, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    fn transaction(&mut self, operations: &mut [SpiOperation<'_>]) -> Result<(), HalError> {
        let mut guard = self.bus.try_lock().map_err(|err| match err {
            KernelError::MutexBusy => HalError::BusBusy,
            _ => HalError::HardwareFault,
        })?;
        Self::run_ops_on_locked_bus(&mut self.cs, &mut *guard, operations)
    }
}

impl<
    A: Arch + 'static,
    B: SpiBus,
    CS: DigitalOutput,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> AsyncSpiDevice for SharedSpiDevice<'_, A, B, CS, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    async fn transaction(&mut self, operations: &mut [SpiOperation<'_>]) -> Result<(), HalError> {
        // ロック競合時は低優先度オーナーへ優先度継承（Priority Inheritance）が自動適用される
        let mut guard = self.bus.lock().await;
        Self::run_ops_on_locked_bus(&mut self.cs, &mut *guard, operations)
    }
}

/// [`PriorityMutex`] で保護された 1 本の共有 [`I2cBus`] を複数タスクへ複製配布し、
/// 優先度継承付きで調停アクセスする共有 I2C バスハンドル。
pub struct SharedI2cBus<
    'a,
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize = 8,
    const MAX_WAITERS: usize = 4,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
> {
    bus: &'a PriorityMutex<A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>,
}

impl<
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> Clone for SharedI2cBus<'_, A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    fn clone(&self) -> Self {
        *self
    }
}

impl<
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> Copy for SharedI2cBus<'_, A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
}

impl<
    'a,
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> SharedI2cBus<'a, A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    pub const fn new(bus: &'a PriorityMutex<A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>) -> Self {
        Self { bus }
    }
}

impl<
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> I2cBus for SharedI2cBus<'_, A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError> {
        let mut guard = self.bus.try_lock().map_err(|_| HalError::BusBusy)?;
        guard.write(addr_7bit, bytes)
    }

    fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError> {
        let mut guard = self.bus.try_lock().map_err(|_| HalError::BusBusy)?;
        guard.read(addr_7bit, buffer)
    }

    fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError> {
        let mut guard = self.bus.try_lock().map_err(|_| HalError::BusBusy)?;
        guard.write_read(addr_7bit, bytes, buffer)
    }
}

impl<
    A: Arch + 'static,
    B: I2cBus,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
> AsyncI2cBus for SharedI2cBus<'_, A, B, MAX_TASKS, MAX_WAITERS, MAX_TIMERS>
{
    async fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError> {
        let mut guard = self.bus.lock().await;
        guard.write(addr_7bit, bytes)
    }

    async fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError> {
        let mut guard = self.bus.lock().await;
        guard.read(addr_7bit, buffer)
    }

    async fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError> {
        let mut guard = self.bus.lock().await;
        guard.write_read(addr_7bit, bytes, buffer)
    }
}
