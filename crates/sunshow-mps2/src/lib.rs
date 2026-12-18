#![no_std]
//! `sunshow-mps2`: Arm MPS2+ FPGA プロトタイピング基板（AN505 / CoreLink SSE-200 / QEMU `mps2-an505`）向け
//! レジスタレベル汎用 HAL ドライバ。
//!
//! - CMSDK APB UART（`0x5020_0000` Secure / `0x4020_0000` Non-Secure）送受信・受信割り込み制御
//! - QEMU 自動テスト連携向けの ARM Semihosting 終了要求（`SYS_EXIT`）
//! - カーネル規約に従い `panic!` 不使用・完全 `no-alloc`。

#[cfg(test)]
extern crate std;

use sunshow_hal::{Alternate, HalError, NonBlockingSerialHw, Pin, SerialPort};

/// Arm MPS2+ AN505 の標準メインシステムクロック（25 MHz）。
pub const AN505_SYSTEM_CLOCK_HZ: u32 = 25_000_000;

/// ARM CMSDK APB UART レジスタマップ（ARM DDI 0479C Section 4.2）。
#[repr(C)]
pub struct CmsdkApbUartRegs {
    /// `0x00`: Data Register (Read: RX byte, Write: TX byte).
    pub data: u32,
    /// `0x04`: Status Register (`bit0 = TXFULL`, `bit1 = RXFULL`).
    pub state: u32,
    /// `0x08`: Control Register (`bit0 = TX_EN`, `bit1 = RX_EN`, `bit3 = RX_INTEN`).
    pub ctrl: u32,
    /// `0x0C`: Interrupt Status (Read) / Clear (Write-1-to-Clear) (`bit0 = TX_INT`, `bit1 = RX_INT`).
    pub intstatus_clear: u32,
    /// `0x10`: Baudrate Divider Register (`minimum = 16`).
    pub bauddiv: u32,
}

impl CmsdkApbUartRegs {
    /// AN505 Secure 空間における UART0 ベースアドレス。
    pub const UART0_SECURE_BASE: usize = 0x5020_0000;
    /// AN505 Non-Secure 空間における UART0 ベースアドレス。
    pub const UART0_NONSECURE_BASE: usize = 0x4020_0000;
    /// AN505 における UART0 RX 外部割り込み番号（IRQ 32）。
    pub const UART0_RX_IRQN: u8 = 32;
    /// AN505 における UART0 TX 外部割り込み番号（IRQ 33）。
    pub const UART0_TX_IRQN: u8 = 33;

    pub const STATE_TX_FULL: u32 = 1 << 0;
    pub const STATE_RX_FULL: u32 = 1 << 1;

    pub const CTRL_TX_EN: u32 = 1 << 0;
    pub const CTRL_RX_EN: u32 = 1 << 1;
    pub const CTRL_TX_INTEN: u32 = 1 << 2;
    pub const CTRL_RX_INTEN: u32 = 1 << 3;

    pub const INT_TX: u32 = 1 << 0;
    pub const INT_RX: u32 = 1 << 1;
}

/// ピン所有権を保持する CMSDK APB UART ドライバ。
pub struct CmsdkUart<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> {
    regs: *mut CmsdkApbUartRegs,
    tx_spin_limit: u32,
    _tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
    _rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
}

// SAFETY: レジスタ操作は単一のシリアルコンソール所有者またはクリティカルセクション内で直列化される。
unsafe impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> Send for CmsdkUart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> CmsdkUart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    /// 指定されたレジスタベースで CMSDK APB UART を初期化する。
    ///
    /// # Safety
    /// `regs` は有効な `CmsdkApbUartRegs`（実機/QEMU MMIO またはテスト用模擬構造体）を指していること。
    pub unsafe fn new_at(
        regs: *mut CmsdkApbUartRegs,
        tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
        rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
        pclk_hz: u32,
        baudrate: u32,
        tx_spin_limit: u32,
    ) -> Result<Self, HalError> {
        if baudrate == 0 || pclk_hz < baudrate * 16 {
            return Err(HalError::InvalidConfig);
        }
        let div = pclk_hz / baudrate;

        // SAFETY: 呼び出し元が `regs` の有効性を保証している。
        unsafe {
            core::ptr::write_volatile(&raw mut (*regs).ctrl, 0);
            core::ptr::write_volatile(&raw mut (*regs).bauddiv, div);
            core::ptr::write_volatile(
                &raw mut (*regs).intstatus_clear,
                CmsdkApbUartRegs::INT_TX | CmsdkApbUartRegs::INT_RX,
            );
            core::ptr::write_volatile(
                &raw mut (*regs).ctrl,
                CmsdkApbUartRegs::CTRL_TX_EN | CmsdkApbUartRegs::CTRL_RX_EN,
            );
        }

        Ok(Self {
            regs,
            tx_spin_limit: if tx_spin_limit == 0 { 1 } else { tx_spin_limit },
            _tx: tx,
            _rx: rx,
        })
    }

    /// 受信割り込み（`RX_INTEN`）を有効化する。
    pub fn enable_rx_interrupt(&mut self) {
        // SAFETY: `self.regs` はコンストラクタで検証済みのレジスタポインタ。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).ctrl);
            core::ptr::write_volatile(
                &raw mut (*self.regs).ctrl,
                prev | CmsdkApbUartRegs::CTRL_RX_INTEN,
            );
        }
    }

    /// UART 受信 ISR 内から 1 バイトを読み出し、RX 割り込みフラグをクリアする。
    ///
    /// # Safety
    /// `regs` は有効な `CmsdkApbUartRegs` を指し、UART RX 割り込みコンテキストから呼び出されること。
    pub unsafe fn read_byte_in_isr(regs: *mut CmsdkApbUartRegs) -> Option<u8> {
        // SAFETY: ISR 内で RXFULL 確認・DATA 読取・INTCLEAR (Write-1-to-Clear) を行う。
        unsafe {
            let state = core::ptr::read_volatile(&raw const (*regs).state);
            core::ptr::write_volatile(&raw mut (*regs).intstatus_clear, CmsdkApbUartRegs::INT_RX);
            if (state & CmsdkApbUartRegs::STATE_RX_FULL) != 0 {
                let raw = core::ptr::read_volatile(&raw const (*regs).data);
                Some((raw & 0xFF) as u8)
            } else {
                None
            }
        }
    }

    /// TX 割り込みペンディングフラグ（`INT_TX`）をクリアする。
    #[inline]
    pub fn clear_tx_interrupt(&mut self) {
        // SAFETY: Write-1-to-Clear レジスタへの INT_TX 書き込み。
        unsafe {
            core::ptr::write_volatile(
                &raw mut (*self.regs).intstatus_clear,
                CmsdkApbUartRegs::INT_TX,
            );
        }
    }
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> NonBlockingSerialHw for CmsdkUart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    #[inline]
    fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
        self.read_byte()
    }

    #[inline]
    fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
        // SAFETY: STATE_TX_FULL を検査し、空きがある場合のみスピンせず 1 バイト書き込む。
        unsafe {
            let state = core::ptr::read_volatile(&raw const (*self.regs).state);
            if (state & CmsdkApbUartRegs::STATE_TX_FULL) != 0 {
                return Ok(false);
            }
            core::ptr::write_volatile(
                &raw mut (*self.regs).intstatus_clear,
                CmsdkApbUartRegs::INT_TX,
            );
            core::ptr::write_volatile(&raw mut (*self.regs).data, byte as u32);
            Ok(true)
        }
    }

    #[inline]
    fn is_tx_complete(&self) -> bool {
        // SAFETY: `state` レジスタの読み取り専用検査。
        let state = unsafe { core::ptr::read_volatile(&raw const (*self.regs).state) };
        (state & CmsdkApbUartRegs::STATE_TX_FULL) == 0
    }

    #[inline]
    fn set_rx_interrupt(&mut self, enabled: bool) {
        // SAFETY: `ctrl` レジスタの RX_INTEN ビットを更新する。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).ctrl);
            let next = if enabled {
                prev | CmsdkApbUartRegs::CTRL_RX_INTEN
            } else {
                prev & !CmsdkApbUartRegs::CTRL_RX_INTEN
            };
            core::ptr::write_volatile(&raw mut (*self.regs).ctrl, next);
        }
    }

    #[inline]
    fn set_tx_empty_interrupt(&mut self, enabled: bool) {
        // SAFETY: `ctrl` レジスタの TX_INTEN ビットを更新し、無効化時はペンディングもクリアする。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).ctrl);
            let next = if enabled {
                prev | CmsdkApbUartRegs::CTRL_TX_INTEN
            } else {
                core::ptr::write_volatile(
                    &raw mut (*self.regs).intstatus_clear,
                    CmsdkApbUartRegs::INT_TX,
                );
                prev & !CmsdkApbUartRegs::CTRL_TX_INTEN
            };
            core::ptr::write_volatile(&raw mut (*self.regs).ctrl, next);
        }
    }
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> SerialPort for CmsdkUart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
        for &b in bytes {
            let mut spins = 0u32;
            loop {
                // SAFETY: `self.regs` の `state` レジスタ読み取り。
                let state = unsafe { core::ptr::read_volatile(&raw const (*self.regs).state) };
                if (state & CmsdkApbUartRegs::STATE_TX_FULL) == 0 {
                    break;
                }
                spins += 1;
                if spins >= self.tx_spin_limit {
                    return Err(HalError::Timeout);
                }
            }
            // SAFETY: TX バッファ空き確認後の 1 バイト送信。
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).data, b as u32);
            }
        }
        Ok(())
    }

    fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
        // SAFETY: `self.regs` の `state` / `data` レジスタ読み取り。
        unsafe {
            let state = core::ptr::read_volatile(&raw const (*self.regs).state);
            if (state & CmsdkApbUartRegs::STATE_RX_FULL) != 0 {
                let raw = core::ptr::read_volatile(&raw const (*self.regs).data);
                core::ptr::write_volatile(
                    &raw mut (*self.regs).intstatus_clear,
                    CmsdkApbUartRegs::INT_RX,
                );
                Ok(Some((raw & 0xFF) as u8))
            } else {
                Ok(None)
            }
        }
    }
}

/// QEMU Semihosting (`-semihosting-config enable=on,target=native`) 経由でエミュレータを終了する。
/// `success == true` の場合は終了コード `0`、`false` の場合は非ゼロ（`1`）をホストへ返す。
#[inline]
pub fn semihosting_exit(success: bool) {
    #[cfg(target_arch = "arm")]
    {
        const SYS_EXIT: u32 = 0x18;
        const ADP_STOPPED_APPLICATION_EXIT: u32 = 0x0002_0026;
        const ADP_STOPPED_RUN_TIME_ERROR: u32 = 0x0002_0023;
        let reason = if success {
            ADP_STOPPED_APPLICATION_EXIT
        } else {
            ADP_STOPPED_RUN_TIME_ERROR
        };
        // SAFETY: QEMU Semihosting 有効時にプロセス終了を要求する標準 Thumb `bkpt 0xAB` 呼び出し。
        unsafe {
            core::arch::asm!(
                "bkpt 0xAB",
                in("r0") SYS_EXIT,
                in("r1") reason,
                options(nomem, nostack)
            );
        }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        let _ = success;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::offset_of;

    #[test]
    fn cmsdk_apb_uart_register_offsets_and_tx_rx() {
        assert_eq!(offset_of!(CmsdkApbUartRegs, data), 0x00);
        assert_eq!(offset_of!(CmsdkApbUartRegs, state), 0x04);
        assert_eq!(offset_of!(CmsdkApbUartRegs, ctrl), 0x08);
        assert_eq!(offset_of!(CmsdkApbUartRegs, intstatus_clear), 0x0C);
        assert_eq!(offset_of!(CmsdkApbUartRegs, bauddiv), 0x10);

        let mut regs = CmsdkApbUartRegs {
            data: 0,
            state: 0,
            ctrl: 0,
            intstatus_clear: 0,
            bauddiv: 0,
        };

        let tx = unsafe { Pin::<'A', 0>::summon().into_alternate::<1>() };
        let rx = unsafe { Pin::<'A', 1>::summon().into_alternate::<1>() };

        // 不正ボーレート (0 Hz) は panic せず Err(InvalidConfig) を返す
        let bad_tx = unsafe { Pin::<'A', 2>::summon().into_alternate::<1>() };
        let bad_rx = unsafe { Pin::<'A', 3>::summon().into_alternate::<1>() };
        assert!(matches!(
            unsafe { CmsdkUart::new_at(&raw mut regs, bad_tx, bad_rx, AN505_SYSTEM_CLOCK_HZ, 0, 10) },
            Err(HalError::InvalidConfig)
        ));

        let mut uart = unsafe {
            CmsdkUart::new_at(
                &raw mut regs,
                tx,
                rx,
                AN505_SYSTEM_CLOCK_HZ,
                115_200,
                16,
            )
            .unwrap()
        };
        assert_eq!(regs.bauddiv, AN505_SYSTEM_CLOCK_HZ / 115_200);
        assert_eq!(
            regs.ctrl,
            CmsdkApbUartRegs::CTRL_TX_EN | CmsdkApbUartRegs::CTRL_RX_EN
        );

        // 1バイト送信とタイムアウト保護の確認
        uart.write_bytes(b"K").unwrap();
        assert_eq!(regs.data, b'K' as u32);

        regs.state = CmsdkApbUartRegs::STATE_TX_FULL;
        assert_eq!(uart.write_bytes(b"!"), Err(HalError::Timeout));

        // 受信確認と ISR 読み出し確認
        regs.state = CmsdkApbUartRegs::STATE_RX_FULL;
        regs.data = b'?' as u32;
        assert_eq!(uart.read_byte(), Ok(Some(b'?')));
        assert_eq!(regs.intstatus_clear, CmsdkApbUartRegs::INT_RX);

        uart.enable_rx_interrupt();
        assert_ne!(regs.ctrl & CmsdkApbUartRegs::CTRL_RX_INTEN, 0);
        regs.data = b'Z' as u32;
        assert_eq!(unsafe { CmsdkUart::<'A', 0, 'A', 1, 1>::read_byte_in_isr(&raw mut regs) }, Some(b'Z'));
    }
}
