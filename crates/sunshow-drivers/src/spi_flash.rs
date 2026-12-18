//! `spi_flash`: JEDEC 標準（Winbond W25Qxx / Macronix MX25L 等）SPI NOR Flash ドライバ。
//!
//! - [`sunshow_hal::SpiDevice`]（同期）および [`sunshow_hal::AsyncSpiDevice`]（非同期・共有バス調停対応）の双方に対応
//! - [`JedecFlashVolume`] により 256B ページ境界折り返しを自動分割保護した [`sunshow_hal::NorFlash`] / [`sunshow_hal::AsyncNorFlash`] を実装
//! - OTA ファームウェア格納や不揮発ログ保存の基盤として利用可能（`no-alloc`・`no-panic`）

use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};
use sunshow_hal::{
    AsyncNorFlash, AsyncSpiDevice, HalError, NorFlash, SpiDevice, SpiOperation,
};

/// `wait_ready_async` の各ビジー確認反復間で 1 回だけ `Poll::Pending` を返し、
/// 共有 SPI バスの待機コルーチンや同一タスク内の兄弟コルーチンへ実行権を譲るゼロコスト Future。
struct YieldOnce {
    yielded: bool,
}

impl YieldOnce {
    #[inline]
    const fn new() -> Self {
        Self { yielded: false }
    }
}

impl Future for YieldOnce {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        if self.yielded {
            Poll::Ready(())
        } else {
            self.yielded = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }
}

const CMD_WRITE_STATUS_ENABLE: u8 = 0x06;
const CMD_READ_STATUS_1: u8 = 0x05;
const CMD_READ_DATA: u8 = 0x03;
const CMD_PAGE_PROGRAM: u8 = 0x02;
const CMD_SECTOR_ERASE_4K: u8 = 0x20;
const CMD_JEDEC_ID: u8 = 0x9F;

const SR1_BUSY: u8 = 1 << 0;

/// JEDEC 製造元・メモリ種別・容量識別子（`0x9F` コマンド応答 3 バイト）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JedecFlashId {
    pub manufacturer: u8,
    pub memory_type: u8,
    pub capacity_code: u8,
}

/// MCU 非依存の JEDEC SPI NOR Flash ドライバ。
#[derive(Debug, Clone, Copy)]
pub struct JedecSpiFlash {
    max_busy_polls: u32,
}

impl Default for JedecSpiFlash {
    fn default() -> Self {
        Self::new(10_000)
    }
}

impl JedecSpiFlash {
    pub const PAGE_SIZE: usize = 256;
    pub const SECTOR_SIZE: usize = 4096;

    pub const fn new(max_busy_polls: u32) -> Self {
        Self {
            max_busy_polls: if max_busy_polls == 0 {
                1
            } else {
                max_busy_polls
            },
        }
    }

    #[inline]
    const fn cmd_and_addr24(cmd: u8, addr: u32) -> [u8; 4] {
        [
            cmd,
            ((addr >> 16) & 0xFF) as u8,
            ((addr >> 8) & 0xFF) as u8,
            (addr & 0xFF) as u8,
        ]
    }

    /// 同期 [`SpiDevice`] 経由で 3 バイトの JEDEC ID を読み取る。
    pub fn read_jedec_id<D: SpiDevice>(&self, dev: &mut D) -> Result<JedecFlashId, HalError> {
        let mut id = [0u8; 3];
        dev.transaction(&mut [SpiOperation::Write(&[CMD_JEDEC_ID]), SpiOperation::Read(&mut id)])?;
        if id == [0x00, 0x00, 0x00] || id == [0xFF, 0xFF, 0xFF] {
            return Err(HalError::HardwareFault);
        }
        Ok(JedecFlashId {
            manufacturer: id[0],
            memory_type: id[1],
            capacity_code: id[2],
        })
    }

    /// 非同期 [`AsyncSpiDevice`] 経由で 3 バイトの JEDEC ID を読み取る。
    pub async fn read_jedec_id_async<D: AsyncSpiDevice>(
        &self,
        dev: &mut D,
    ) -> Result<JedecFlashId, HalError> {
        let mut id = [0u8; 3];
        dev.transaction(&mut [
            SpiOperation::Write(&[CMD_JEDEC_ID]),
            SpiOperation::Read(&mut id),
        ])
        .await?;
        if id == [0x00, 0x00, 0x00] || id == [0xFF, 0xFF, 0xFF] {
            return Err(HalError::HardwareFault);
        }
        Ok(JedecFlashId {
            manufacturer: id[0],
            memory_type: id[1],
            capacity_code: id[2],
        })
    }

    /// 非同期で 24-bit アドレス `addr` から `out` スライスへデータを読み出す。
    pub async fn read_data_async<D: AsyncSpiDevice>(
        &self,
        dev: &mut D,
        addr: u32,
        out: &mut [u8],
    ) -> Result<(), HalError> {
        if addr > 0x00FF_FFFF {
            return Err(HalError::InvalidConfig);
        }
        let hdr = Self::cmd_and_addr24(CMD_READ_DATA, addr);
        dev.transaction(&mut [SpiOperation::Write(&hdr), SpiOperation::Read(out)])
            .await
    }

    /// Flash 内部の書き込み・消去 `BUSY` ビットがクリアされるまで上限回数内で非同期確認する。
    ///
    /// 各ステータス確認トランザクション完了後に SPI バスロックを解放した状態で協調イールド（`Poll::Pending`）を行うため、
    /// セクタ消去中も同一 SPI バス上の他スレーブ通信や兄弟 `async` コルーチンを餓死させない。
    pub async fn wait_ready_async<D: AsyncSpiDevice>(&self, dev: &mut D) -> Result<(), HalError> {
        self.wait_ready_with_delay_async(dev, YieldOnce::new).await
    }

    /// 任意の非同期遅延クロージャ `delay_fn`（例: `|| KERNEL.delay_ticks(1)` や `|| syscall_delay_ticks(1)`）を
    /// 各ビジーポーリング間に挟みながら `BUSY` ビットのクリアを待機する（CPU スピン 0・Tickless `WFI` 連動可能）。
    pub async fn wait_ready_with_delay_async<D, F, Fut>(
        &self,
        dev: &mut D,
        mut delay_fn: F,
    ) -> Result<(), HalError>
    where
        D: AsyncSpiDevice,
        F: FnMut() -> Fut,
        Fut: Future<Output = ()>,
    {
        for poll_idx in 0..self.max_busy_polls {
            let mut sr1 = [0u8; 1];
            dev.transaction(&mut [
                SpiOperation::Write(&[CMD_READ_STATUS_1]),
                SpiOperation::Read(&mut sr1),
            ])
            .await?;
            if (sr1[0] & SR1_BUSY) == 0 {
                return Ok(());
            }
            if poll_idx + 1 < self.max_busy_polls {
                delay_fn().await;
            }
        }
        Err(HalError::Timeout)
    }

    /// 任意の非同期ポーリング間隔 `delay_fn` を用いて 4 KB セクタを非同期消去する。
    pub async fn erase_sector_4k_with_delay_async<D, F, Fut>(
        &self,
        dev: &mut D,
        sector_addr: u32,
        delay_fn: F,
    ) -> Result<(), HalError>
    where
        D: AsyncSpiDevice,
        F: FnMut() -> Fut,
        Fut: Future<Output = ()>,
    {
        if sector_addr > 0x00FF_FFFF || !(sector_addr as usize).is_multiple_of(Self::SECTOR_SIZE) {
            return Err(HalError::InvalidConfig);
        }
        dev.write(&[CMD_WRITE_STATUS_ENABLE]).await?;
        let hdr = Self::cmd_and_addr24(CMD_SECTOR_ERASE_4K, sector_addr);
        dev.write(&hdr).await?;
        self.wait_ready_with_delay_async(dev, delay_fn).await
    }

    /// 4 KB セクタ（`SECTOR_SIZE` 整列アドレス）を非同期消去する。
    pub async fn erase_sector_4k_async<D: AsyncSpiDevice>(
        &self,
        dev: &mut D,
        sector_addr: u32,
    ) -> Result<(), HalError> {
        self.erase_sector_4k_with_delay_async(dev, sector_addr, YieldOnce::new)
            .await
    }

    /// 任意の非同期ポーリング間隔 `delay_fn` を用いて単一ページ内データを非同期ページプログラムする。
    pub async fn write_page_with_delay_async<D, F, Fut>(
        &self,
        dev: &mut D,
        addr: u32,
        data: &[u8],
        delay_fn: F,
    ) -> Result<(), HalError>
    where
        D: AsyncSpiDevice,
        F: FnMut() -> Fut,
        Fut: Future<Output = ()>,
    {
        if data.is_empty() || data.len() > Self::PAGE_SIZE || addr > 0x00FF_FFFF {
            return Err(HalError::InvalidConfig);
        }
        let page_offset = (addr as usize) & (Self::PAGE_SIZE - 1);
        if page_offset + data.len() > Self::PAGE_SIZE {
            // 256B ページ境界折り返し上書き事故を事前拒否
            return Err(HalError::InvalidConfig);
        }
        dev.write(&[CMD_WRITE_STATUS_ENABLE]).await?;
        let hdr = Self::cmd_and_addr24(CMD_PAGE_PROGRAM, addr);
        dev.transaction(&mut [SpiOperation::Write(&hdr), SpiOperation::Write(data)])
            .await?;
        self.wait_ready_with_delay_async(dev, delay_fn).await
    }

    /// 単一ページ境界を跨がない範囲（最大 256 バイト）のデータを非同期ページプログラムする。
    pub async fn write_page_async<D: AsyncSpiDevice>(
        &self,
        dev: &mut D,
        addr: u32,
        data: &[u8],
    ) -> Result<(), HalError> {
        self.write_page_with_delay_async(dev, addr, data, YieldOnce::new)
            .await
    }

    /// 同期 [`SpiDevice`] 経由で 24-bit アドレス `addr` から `out` スライスへデータを読み出す。
    pub fn read_data<D: SpiDevice>(
        &self,
        dev: &mut D,
        addr: u32,
        out: &mut [u8],
    ) -> Result<(), HalError> {
        if addr > 0x00FF_FFFF {
            return Err(HalError::InvalidConfig);
        }
        let hdr = Self::cmd_and_addr24(CMD_READ_DATA, addr);
        dev.transaction(&mut [SpiOperation::Write(&hdr), SpiOperation::Read(out)])
    }

    /// 同期 [`SpiDevice`] 経由で内部書き込み・消去 `BUSY` ビットのクリアを待機する。
    pub fn wait_ready<D: SpiDevice>(&self, dev: &mut D) -> Result<(), HalError> {
        for _ in 0..self.max_busy_polls {
            let mut sr1 = [0u8; 1];
            dev.transaction(&mut [
                SpiOperation::Write(&[CMD_READ_STATUS_1]),
                SpiOperation::Read(&mut sr1),
            ])?;
            if (sr1[0] & SR1_BUSY) == 0 {
                return Ok(());
            }
        }
        Err(HalError::Timeout)
    }

    /// 同期 [`SpiDevice`] 経由で 4 KB セクタを消去する。
    pub fn erase_sector_4k<D: SpiDevice>(
        &self,
        dev: &mut D,
        sector_addr: u32,
    ) -> Result<(), HalError> {
        if sector_addr > 0x00FF_FFFF || !(sector_addr as usize).is_multiple_of(Self::SECTOR_SIZE) {
            return Err(HalError::InvalidConfig);
        }
        dev.write(&[CMD_WRITE_STATUS_ENABLE])?;
        let hdr = Self::cmd_and_addr24(CMD_SECTOR_ERASE_4K, sector_addr);
        dev.write(&hdr)?;
        self.wait_ready(dev)
    }

    /// 同期 [`SpiDevice`] 経由で単一ページ内（最大 256B）のデータをページプログラムする。
    pub fn write_page<D: SpiDevice>(
        &self,
        dev: &mut D,
        addr: u32,
        data: &[u8],
    ) -> Result<(), HalError> {
        if data.is_empty() || data.len() > Self::PAGE_SIZE || addr > 0x00FF_FFFF {
            return Err(HalError::InvalidConfig);
        }
        let page_offset = (addr as usize) & (Self::PAGE_SIZE - 1);
        if page_offset + data.len() > Self::PAGE_SIZE {
            return Err(HalError::InvalidConfig);
        }
        dev.write(&[CMD_WRITE_STATUS_ENABLE])?;
        let hdr = Self::cmd_and_addr24(CMD_PAGE_PROGRAM, addr);
        dev.transaction(&mut [SpiOperation::Write(&hdr), SpiOperation::Write(data)])?;
        self.wait_ready(dev)
    }
}

/// [`JedecSpiFlash`] と SPI デバイスハンドルを束ね、256B ページ境界の自動チャンク分割と
/// 4KB セクタ単位ループ消去を備えた [`NorFlash`] / [`AsyncNorFlash`] ボリュームアダプタ。
pub struct JedecFlashVolume<'a, D> {
    flash: JedecSpiFlash,
    dev: &'a mut D,
    capacity_bytes: u32,
}

impl<'a, D> JedecFlashVolume<'a, D> {
    /// 24-bit アドレッシング範囲（最大 16 MiB）かつ 4 KB セクタ整列の容量を指定してボリュームを構築する。
    pub fn new(flash: JedecSpiFlash, dev: &'a mut D, capacity_bytes: u32) -> Result<Self, HalError> {
        if capacity_bytes == 0
            || capacity_bytes > 0x0100_0000
            || !(capacity_bytes as usize).is_multiple_of(JedecSpiFlash::SECTOR_SIZE)
        {
            return Err(HalError::InvalidConfig);
        }
        Ok(Self {
            flash,
            dev,
            capacity_bytes,
        })
    }

    #[inline]
    fn check_bounds(&self, offset: u32, len: usize) -> Result<(), HalError> {
        let len_u32 = u32::try_from(len).map_err(|_| HalError::InvalidConfig)?;
        let end = offset.checked_add(len_u32).ok_or(HalError::InvalidConfig)?;
        if end > self.capacity_bytes {
            return Err(HalError::InvalidConfig);
        }
        Ok(())
    }
}

impl<D: SpiDevice> NorFlash for JedecFlashVolume<'_, D> {
    fn erase_size(&self) -> usize {
        JedecSpiFlash::SECTOR_SIZE
    }

    fn write_granularity(&self) -> usize {
        1
    }

    fn capacity(&self) -> usize {
        self.capacity_bytes as usize
    }

    fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
        self.check_bounds(offset, out.len())?;
        if out.is_empty() {
            return Ok(());
        }
        self.flash.read_data(self.dev, offset, out)
    }

    fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
        if !(offset as usize).is_multiple_of(JedecSpiFlash::SECTOR_SIZE)
            || !(len as usize).is_multiple_of(JedecSpiFlash::SECTOR_SIZE)
        {
            return Err(HalError::InvalidConfig);
        }
        self.check_bounds(offset, len as usize)?;
        let mut cur = offset;
        let end = offset + len;
        while cur < end {
            self.flash.erase_sector_4k(self.dev, cur)?;
            cur += JedecSpiFlash::SECTOR_SIZE as u32;
        }
        Ok(())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
        self.check_bounds(offset, bytes.len())?;
        let mut cur_addr = offset;
        let mut remaining = bytes;
        while !remaining.is_empty() {
            let page_rem =
                JedecSpiFlash::PAGE_SIZE - ((cur_addr as usize) & (JedecSpiFlash::PAGE_SIZE - 1));
            let chunk_len = remaining.len().min(page_rem);
            let (chunk, rest) = remaining.split_at(chunk_len);
            self.flash.write_page(self.dev, cur_addr, chunk)?;
            cur_addr += chunk_len as u32;
            remaining = rest;
        }
        Ok(())
    }
}

impl<D: AsyncSpiDevice> AsyncNorFlash for JedecFlashVolume<'_, D> {
    fn erase_size(&self) -> usize {
        JedecSpiFlash::SECTOR_SIZE
    }

    fn write_granularity(&self) -> usize {
        1
    }

    fn capacity(&self) -> usize {
        self.capacity_bytes as usize
    }

    async fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
        self.check_bounds(offset, out.len())?;
        if out.is_empty() {
            return Ok(());
        }
        self.flash.read_data_async(self.dev, offset, out).await
    }

    async fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
        if !(offset as usize).is_multiple_of(JedecSpiFlash::SECTOR_SIZE)
            || !(len as usize).is_multiple_of(JedecSpiFlash::SECTOR_SIZE)
        {
            return Err(HalError::InvalidConfig);
        }
        self.check_bounds(offset, len as usize)?;
        let mut cur = offset;
        let end = offset + len;
        while cur < end {
            self.flash.erase_sector_4k_async(self.dev, cur).await?;
            cur += JedecSpiFlash::SECTOR_SIZE as u32;
        }
        Ok(())
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
        self.check_bounds(offset, bytes.len())?;
        let mut cur_addr = offset;
        let mut remaining = bytes;
        while !remaining.is_empty() {
            let page_rem =
                JedecSpiFlash::PAGE_SIZE - ((cur_addr as usize) & (JedecSpiFlash::PAGE_SIZE - 1));
            let chunk_len = remaining.len().min(page_rem);
            let (chunk, rest) = remaining.split_at(chunk_len);
            self.flash
                .write_page_async(self.dev, cur_addr, chunk)
                .await?;
            cur_addr += chunk_len as u32;
            remaining = rest;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    use core::task::Poll;
    use std::vec::Vec;

    struct MockAsyncFlashDevice {
        tx_history: Vec<Vec<u8>>,
        busy_polls_left: u8,
    }

    impl AsyncSpiDevice for MockAsyncFlashDevice {
        async fn transaction(&mut self, operations: &mut [SpiOperation<'_>]) -> Result<(), HalError> {
            let mut first_cmd = 0u8;
            for op in operations.iter_mut() {
                match op {
                    SpiOperation::Write(bytes) => {
                        if first_cmd == 0 && !bytes.is_empty() {
                            first_cmd = bytes[0];
                        }
                        self.tx_history.push(bytes.to_vec());
                    }
                    SpiOperation::Read(buf) => match first_cmd {
                        CMD_JEDEC_ID => buf.copy_from_slice(&[0xEF, 0x40, 0x18]), // Winbond W25Q128
                        CMD_READ_STATUS_1 => {
                            if self.busy_polls_left > 0 {
                                self.busy_polls_left -= 1;
                                buf[0] = SR1_BUSY;
                            } else {
                                buf[0] = 0x00;
                            }
                        }
                        CMD_READ_DATA => {
                            for (i, b) in buf.iter_mut().enumerate() {
                                *b = (0xA0 + i) as u8;
                            }
                        }
                        _ => buf.fill(0),
                    },
                    _ => {}
                }
            }
            Ok(())
        }
    }

    fn poll_to_completion_with_yields<F: core::future::Future>(
        mut fut: core::pin::Pin<&mut F>,
    ) -> (F::Output, usize) {
        use core::sync::atomic::{AtomicBool, Ordering};
        use core::task::{Context, RawWaker, RawWakerVTable, Waker};

        static WOKEN: AtomicBool = AtomicBool::new(false);
        const VTABLE: RawWakerVTable = RawWakerVTable::new(
            |p| RawWaker::new(p, &VTABLE),
            |_| WOKEN.store(true, Ordering::SeqCst),
            |_| WOKEN.store(true, Ordering::SeqCst),
            |_| {},
        );
        let waker = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) };
        let mut cx = Context::from_waker(&waker);
        let mut yields = 0usize;
        for _ in 0..64 {
            WOKEN.store(false, Ordering::SeqCst);
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return (v, yields),
                Poll::Pending => {
                    assert!(
                        WOKEN.load(Ordering::SeqCst),
                        "cooperative yield must self-wake or arm timer"
                    );
                    yields += 1;
                }
            }
        }
        panic!("future exceeded expected cooperative yield bound");
    }

    fn poll_ready<F: core::future::Future>(fut: core::pin::Pin<&mut F>) -> F::Output {
        poll_to_completion_with_yields(fut).0
    }

    #[test]
    fn jedec_spi_flash_id_page_boundary_guard_and_busy_polling() {
        let flash = JedecSpiFlash::new(5);
        let mut dev = MockAsyncFlashDevice {
            tx_history: Vec::new(),
            busy_polls_left: 2,
        };

        let id = poll_ready(pin!(flash.read_jedec_id_async(&mut dev))).unwrap();
        assert_eq!(
            id,
            JedecFlashId {
                manufacturer: 0xEF,
                memory_type: 0x40,
                capacity_code: 0x18,
            }
        );

        // 256B ページ境界を跨ぐ書き込みは折り返し破損を防ぐため Err(InvalidConfig) で拒否されること
        assert_eq!(
            poll_ready(pin!(flash.write_page_async(&mut dev, 0x0000_00FE, &[1, 2, 3]))),
            Err(HalError::InvalidConfig)
        );

        // 正当なページ書き込み（busy_polls_left=2 の間、スピン独占せず正確に 2 回協調イールドして完了すること！）
        let (write_res, yield_count) =
            poll_to_completion_with_yields(pin!(flash.write_page_async(
                &mut dev,
                0x0000_1000,
                &[0x11, 0x22]
            )));
        assert_eq!(write_res, Ok(()));
        assert_eq!(yield_count, 2);
        assert_eq!(dev.busy_polls_left, 0);

        // カスタムタイマ遅延フック (wait_ready_with_delay_async) でも指定回数スリープ関数が呼ばれることを検証
        dev.busy_polls_left = 3;
        let mut delay_calls = 0usize;
        let (erase_res, custom_yields) = poll_to_completion_with_yields(pin!(
            flash.erase_sector_4k_with_delay_async(&mut dev, 0x0000_2000, || {
                delay_calls += 1;
                YieldOnce::new()
            })
        ));
        assert_eq!(erase_res, Ok(()));
        assert_eq!(delay_calls, 3);
        assert_eq!(custom_yields, 3);

        let mut rd = [0u8; 4];
        poll_ready(pin!(flash.read_data_async(&mut dev, 0x0000_1000, &mut rd))).unwrap();
        assert_eq!(rd, [0xA0, 0xA1, 0xA2, 0xA3]);

        // JedecFlashVolume が 256B ページ境界 (0x00F0..0x0118 = 40B) を自動的に 16B + 24B の 2 ページ書込へ分割することを検証
        dev.tx_history.clear();
        {
            let mut vol = JedecFlashVolume::new(flash, &mut dev, 64 * 1024).unwrap();
            let cross_page = [0x5Au8; 40];
            poll_ready(pin!(AsyncNorFlash::write(&mut vol, 0x0000_00F0, &cross_page))).unwrap();
        }
        // 各ページプログラムで [0x06], [0x02, addr..], [data..], [0x05] が送出される
        let prog_cmds: Vec<&Vec<u8>> = dev
            .tx_history
            .iter()
            .filter(|pkt| pkt.len() == 4 && pkt[0] == CMD_PAGE_PROGRAM)
            .collect();
        assert_eq!(prog_cmds.len(), 2);
        assert_eq!(prog_cmds[0].as_slice(), &[CMD_PAGE_PROGRAM, 0x00, 0x00, 0xF0]);
        assert_eq!(prog_cmds[1].as_slice(), &[CMD_PAGE_PROGRAM, 0x00, 0x01, 0x00]);
    }
}
