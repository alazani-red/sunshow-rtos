//! `sunshow_kernel::ipc`: 非特権（Unprivileged + MPU 隔離）タスクからも `svc #0` システムコール経由で
//! OS 標準の [`AsyncChannel`]・[`AsyncSignal`]・非同期タイマ・イベント起床待機を型安全かつゼロスピンで利用するための IPC 基盤。
//!
//! - **Confused Deputy 完全防御**：非特権タスクが渡すすべての送受信バッファ・トークン・タイマ要求ポインタを
//!   カーネルが呼び出し元タスクの MPU 許可領域と照合してから読み書きする。
//! - **特権／ISR とのシームレス相互運用**：特権タスクや ISR 側は既存の [`AsyncChannel`] / [`AsyncSignal`] をそのままゼロコストで操作でき、
//!   非特権タスク側からはポインタを持たない軽量ハンドル（[`TypedIpcChannel`] / [`TypedIpcSignal`]）経由で双方向通信・優先度順起床が可能。
//! - **信頼済みカーネル内 `Waker` 生成**：ユーザー空間の関数ポインタをカーネルが決して実行せず、カーネル内部の静的 VTable と
//!   呼び出し元 [`crate::TaskId`] のみから起床 [`Waker`] を構築するため、偽装 `Waker` による特権昇格が構造的に不可能。

use crate::runtime::{SyscallNumber, decode_syscall_result};
use crate::sync::{AsyncChannel, AsyncSignal};
use crate::{KernelError, Priority};
use core::future::Future;
use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::pin::Pin;
#[cfg(not(target_arch = "avr"))]
use core::sync::atomic::AtomicBool;
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
use sunshow_arch::cortex_m::{SvcallFrame, issue_svcall_frame};
use sunshow_arch::{Arch, PortableAtomicBool};

/// [`crate::KernelRuntime`] が標準で登録可能なシステムコール IPC エンドポイント最大数。
pub const DEFAULT_MAX_IPC_ENDPOINTS: usize = 8;

/// `SyscallNumber::IpcOp` のサブオペレーション種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum IpcSubOp {
    TrySend = 0,
    PollSend = 1,
    CancelSend = 2,
    TryRecv = 3,
    PollRecv = 4,
    CancelRecv = 5,
}

impl IpcSubOp {
    #[inline]
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::TrySend),
            1 => Some(Self::PollSend),
            2 => Some(Self::CancelSend),
            3 => Some(Self::TryRecv),
            4 => Some(Self::PollRecv),
            5 => Some(Self::CancelRecv),
            _ => None,
        }
    }
}

/// `SyscallNumber::TimerCtl` のサブオペレーション種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum TimerSubOp {
    PollOrArm = 1,
    Cancel = 2,
}

/// 非特権タスクのスタック／許可領域上に置かれ、`SyscallNumber::TimerCtl` でカーネルと受け渡すタイマ要求ブロック（16 バイト）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct SyscallTimerReq {
    pub duration_or_deadline: u64,
    pub is_absolute: u32,
    pub token: u32,
}

/// `IpcOp` の `arg0` に `(handle, sub_op, item_size)` を 32-bit パックする。
#[inline]
pub const fn pack_ipc_arg0(handle: IpcHandle, op: IpcSubOp, item_size: usize) -> usize {
    let packed: u32 =
        (handle.0 as u32) | ((op as u32) << 8) | (((item_size as u32) & 0xFFFF) << 16);
    packed as usize
}

/// `IpcOp` の `arg0` から `(handle_idx, sub_op, item_size)` を展開する。
#[inline]
pub const fn unpack_ipc_arg0(arg0: usize) -> (usize, Option<IpcSubOp>, usize) {
    let raw = arg0 as u32;
    let handle = (raw & 0xFF) as usize;
    let op = IpcSubOp::from_u8(((raw >> 8) & 0xFF) as u8);
    let size = ((raw >> 16) & 0xFFFF) as usize;
    (handle, op, size)
}

/// カーネルの IPC テーブルへ静的に登録される型消去エンドポイント抽象（ヒープ 0 バイト）。
pub trait KernelIpcEndpoint: Sync {
    /// 送受信される要素 `T` のバイトサイズ（`size_of::<T>()`）。
    fn item_size(&self) -> usize;

    /// 境界検証済みの `src_ptr` から要素を読み取って送信し、満杯時は必要に応じて送信ウェイタを登録する。
    ///
    /// # Safety
    /// `item_size() > 0` の場合、`src_ptr` は最低 `item_size()` バイトの有効な読み取り可能領域を指していること。
    unsafe fn try_send_erased(
        &self,
        src_ptr: *const u8,
        wait_on_full: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>);

    /// 要素の受信を試みて境界検証済みの `dst_ptr` へ書き込み、空時は必要に応じて受信ウェイタを登録する。
    ///
    /// # Safety
    /// `item_size() > 0` の場合、`dst_ptr` は最低 `item_size()` バイトの有効な書き込み可能領域を指していること。
    unsafe fn try_recv_erased(
        &self,
        dst_ptr: *mut u8,
        wait_on_empty: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>);

    /// 送信待機トークンをキャンセルし、必要ならバトンパス先 [`Waker`] を返す。
    fn cancel_send_wait(&self, token: u32) -> Option<Waker>;

    /// 受信待機トークンをキャンセルし、必要ならバトンパス先 [`Waker`] を返す。
    fn cancel_recv_wait(&self, token: u32) -> Option<Waker>;
}

impl<A: Arch + 'static, T: Copy + Send + 'static, const N: usize, const MAX_WAITERS: usize>
    KernelIpcEndpoint for AsyncChannel<A, T, N, MAX_WAITERS>
{
    #[inline]
    fn item_size(&self) -> usize {
        core::mem::size_of::<T>()
    }

    unsafe fn try_send_erased(
        &self,
        src_ptr: *const u8,
        wait_on_full: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>) {
        // SAFETY: 呼び出し元（SVCall 境界検査）が `src_ptr` から `size_of::<T>()` バイトの読み取り権限を保証している。
        let item = if core::mem::size_of::<T>() == 0 {
            unsafe { MaybeUninit::<T>::zeroed().assume_init() }
        } else {
            unsafe { core::ptr::read_unaligned(src_ptr as *const T) }
        };
        self.try_send_or_register(item, wait_on_full)
    }

    unsafe fn try_recv_erased(
        &self,
        dst_ptr: *mut u8,
        wait_on_empty: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>) {
        let (res, waker) = self.try_recv_or_register(wait_on_empty);
        match res {
            Ok(val) => {
                if core::mem::size_of::<T>() > 0 {
                    // SAFETY: 呼び出し元（SVCall 境界検査）が `dst_ptr` への `size_of::<T>()` バイト書き込み権限を保証している。
                    unsafe {
                        core::ptr::write_unaligned(dst_ptr as *mut T, val);
                    }
                }
                (Ok(()), waker)
            }
            Err(e) => (Err(e), waker),
        }
    }

    fn cancel_send_wait(&self, token: u32) -> Option<Waker> {
        self.cancel_send_wait_token(token)
    }

    fn cancel_recv_wait(&self, token: u32) -> Option<Waker> {
        self.cancel_recv_wait_token(token)
    }
}

impl<A: Arch + 'static, T: Copy + Send + 'static, const MAX_WAITERS: usize> KernelIpcEndpoint
    for AsyncSignal<A, T, MAX_WAITERS>
{
    #[inline]
    fn item_size(&self) -> usize {
        core::mem::size_of::<T>()
    }

    unsafe fn try_send_erased(
        &self,
        src_ptr: *const u8,
        _wait_on_full: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>) {
        // SAFETY: 呼び出し元（SVCall 境界検査）が `src_ptr` の妥当性を検証済み。AsyncSignal は常に最新値を上書きセットする。
        let item = if core::mem::size_of::<T>() == 0 {
            unsafe { MaybeUninit::<T>::zeroed().assume_init() }
        } else {
            unsafe { core::ptr::read_unaligned(src_ptr as *const T) }
        };
        (Ok(()), self.signal_collect_waker(item))
    }

    unsafe fn try_recv_erased(
        &self,
        dst_ptr: *mut u8,
        wait_on_empty: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>) {
        let (res, waker) = self.try_take_or_register(wait_on_empty);
        match res {
            Ok(val) => {
                if core::mem::size_of::<T>() > 0 {
                    // SAFETY: 呼び出し元（SVCall 境界検査）が `dst_ptr` の書き込み権限を検証済み。
                    unsafe {
                        core::ptr::write_unaligned(dst_ptr as *mut T, val);
                    }
                }
                (Ok(()), waker)
            }
            Err(e) => (Err(e), waker),
        }
    }

    fn cancel_send_wait(&self, _token: u32) -> Option<Waker> {
        None
    }

    fn cancel_recv_wait(&self, token: u32) -> Option<Waker> {
        self.cancel_wait_token(token)
    }
}

/// カーネルに登録された IPC エンドポイントを指す特権フリーの整数識別子。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IpcHandle(pub u8);

/// 非特権隔離タスクへ安全にコピー配布でき、`svc #0` 経由で [`AsyncChannel`] を操作する型安全なチャネルハンドル。
#[derive(Debug)]
pub struct TypedIpcChannel<T: Copy> {
    handle: IpcHandle,
    _marker: PhantomData<T>,
}

impl<T: Copy> Clone for TypedIpcChannel<T> {
    #[inline]
    fn clone(&self) -> Self {
        *self
    }
}
impl<T: Copy> Copy for TypedIpcChannel<T> {}

impl<T: Copy> TypedIpcChannel<T> {
    #[inline]
    pub const fn from_handle(handle: IpcHandle) -> Self {
        Self {
            handle,
            _marker: PhantomData,
        }
    }

    #[inline]
    pub const fn raw_handle(&self) -> IpcHandle {
        self.handle
    }

    /// `svc #0` システムコール経由で非ブロッキング送信する（非特権タスクから安全に呼出可）。
    pub fn try_send(&self, item: &T) -> Result<(), KernelError> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TrySend, core::mem::size_of::<T>()),
            arg1: (item as *const T) as usize,
            arg2: 0,
        });
        decode_syscall_result(code)
    }

    /// 指定した生ポインタ `src_ptr` から送信する低レベルシステムコール（境界検査テスト用）。
    pub fn try_send_from_ptr(&self, src_ptr: *const T) -> Result<(), KernelError> {
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TrySend, core::mem::size_of::<T>()),
            arg1: src_ptr as usize,
            arg2: 0,
        });
        decode_syscall_result(code)
    }

    /// `svc #0` システムコール経由で非ブロッキング受信する（非特権タスクから安全に呼出可）。
    pub fn try_recv(&self) -> Result<T, KernelError> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let mut out = MaybeUninit::<T>::uninit();
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TryRecv, core::mem::size_of::<T>()),
            arg1: out.as_mut_ptr() as usize,
            arg2: 0,
        });
        decode_syscall_result(code)?;
        // SAFETY: カーネル側で `Ok(())` 返却前に `out` へ `size_of::<T>()` バイトの有効値が書き込まれている。
        Ok(unsafe { out.assume_init() })
    }

    /// 指定した生ポインタ `dst_ptr` へ受信書き込みを要求する低レベルシステムコール（Confused Deputy 検証用）。
    pub fn try_recv_to_ptr(&self, dst_ptr: *mut T) -> Result<(), KernelError> {
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TryRecv, core::mem::size_of::<T>()),
            arg1: dst_ptr as usize,
            arg2: 0,
        });
        decode_syscall_result(code)
    }

    /// チャネルに空きができるまでバックプレッシャ待機して送信する非特権対応 `Future` を返す。
    #[inline]
    pub const fn send(&self, item: T) -> IpcSendFuture<T> {
        IpcSendFuture {
            channel: *self,
            pending_item: Some(item),
            wait_token: 0,
        }
    }

    /// アイテムが到着するまでゼロスピン待機して受信する非特権対応 `Future` を返す。
    #[inline]
    pub const fn recv(&self) -> IpcRecvFuture<T> {
        IpcRecvFuture {
            channel: *self,
            wait_token: 0,
        }
    }
}

/// 非特権隔離タスクから `svc #0` 経由で [`AsyncSignal`] を送受信・待機する型安全なシグナルハンドル。
#[derive(Debug)]
pub struct TypedIpcSignal<T: Copy> {
    handle: IpcHandle,
    _marker: PhantomData<T>,
}

impl<T: Copy> Clone for TypedIpcSignal<T> {
    #[inline]
    fn clone(&self) -> Self {
        *self
    }
}
impl<T: Copy> Copy for TypedIpcSignal<T> {}

impl<T: Copy> TypedIpcSignal<T> {
    #[inline]
    pub const fn from_handle(handle: IpcHandle) -> Self {
        Self {
            handle,
            _marker: PhantomData,
        }
    }

    #[inline]
    pub const fn raw_handle(&self) -> IpcHandle {
        self.handle
    }

    /// `svc #0` 経由でシグナル値をセットし、最高優先度の待機タスクを起床させる。
    pub fn signal(&self, val: &T) -> Result<(), KernelError> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TrySend, core::mem::size_of::<T>()),
            arg1: (val as *const T) as usize,
            arg2: 0,
        });
        decode_syscall_result(code)
    }

    /// `svc #0` 経由で非ブロッキングにシグナル値を取り出す（未セットなら `Err(KernelError::ChannelEmpty)`）。
    pub fn try_take(&self) -> Result<T, KernelError> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let mut out = MaybeUninit::<T>::uninit();
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(self.handle, IpcSubOp::TryRecv, core::mem::size_of::<T>()),
            arg1: out.as_mut_ptr() as usize,
            arg2: 0,
        });
        decode_syscall_result(code)?;
        // SAFETY: カーネル側で `out` への書き込みが完了している。
        Ok(unsafe { out.assume_init() })
    }

    /// シグナルが届くまでゼロスピン待機する非特権対応 `Future` を返す。
    #[inline]
    pub const fn wait(&self) -> IpcSignalWaitFuture<T> {
        IpcSignalWaitFuture {
            signal: *self,
            wait_token: 0,
        }
    }
}

/// [`TypedIpcChannel::send`] が返すキャンセル安全なシステムコール送信 `Future`。
pub struct IpcSendFuture<T: Copy> {
    channel: TypedIpcChannel<T>,
    pending_item: Option<T>,
    wait_token: u32,
}

impl<T: Copy> Unpin for IpcSendFuture<T> {}

impl<T: Copy> Future for IpcSendFuture<T> {
    type Output = Result<(), KernelError>;

    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<Self::Output> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let this = self.get_mut();
        let Some(item) = this.pending_item else {
            return Poll::Ready(Ok(()));
        };
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(
                this.channel.handle,
                IpcSubOp::PollSend,
                core::mem::size_of::<T>(),
            ),
            arg1: (&raw const item) as usize,
            arg2: (&raw mut this.wait_token) as usize,
        });
        match decode_syscall_result(code) {
            Ok(()) => {
                this.pending_item = None;
                this.wait_token = 0;
                Poll::Ready(Ok(()))
            }
            Err(KernelError::ChannelFull | KernelError::WouldBlock) => Poll::Pending,
            Err(err) => {
                this.pending_item = None;
                this.wait_token = 0;
                Poll::Ready(Err(err))
            }
        }
    }
}

impl<T: Copy> Drop for IpcSendFuture<T> {
    fn drop(&mut self) {
        if self.pending_item.is_some() && self.wait_token != 0 {
            let tok = self.wait_token;
            self.wait_token = 0;
            let _ = issue_svcall_frame(SvcallFrame {
                id: SyscallNumber::IpcOp as u32,
                arg0: pack_ipc_arg0(self.channel.handle, IpcSubOp::CancelSend, 0),
                arg1: tok as usize,
                arg2: 0,
            });
        }
    }
}

/// [`TypedIpcChannel::recv`] が返すキャンセル安全なシステムコール受信 `Future`。
pub struct IpcRecvFuture<T: Copy> {
    channel: TypedIpcChannel<T>,
    wait_token: u32,
}

impl<T: Copy> Unpin for IpcRecvFuture<T> {}

impl<T: Copy> Future for IpcRecvFuture<T> {
    type Output = Result<T, KernelError>;

    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<Self::Output> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let this = self.get_mut();
        let mut out = MaybeUninit::<T>::uninit();
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(
                this.channel.handle,
                IpcSubOp::PollRecv,
                core::mem::size_of::<T>(),
            ),
            arg1: out.as_mut_ptr() as usize,
            arg2: (&raw mut this.wait_token) as usize,
        });
        match decode_syscall_result(code) {
            Ok(()) => {
                this.wait_token = 0;
                // SAFETY: カーネルが `out` への書き込みを完了して `Ok(())` を返却した。
                Poll::Ready(Ok(unsafe { out.assume_init() }))
            }
            Err(KernelError::ChannelEmpty | KernelError::WouldBlock) => Poll::Pending,
            Err(err) => {
                this.wait_token = 0;
                Poll::Ready(Err(err))
            }
        }
    }
}

impl<T: Copy> Drop for IpcRecvFuture<T> {
    fn drop(&mut self) {
        if self.wait_token != 0 {
            let tok = self.wait_token;
            self.wait_token = 0;
            let _ = issue_svcall_frame(SvcallFrame {
                id: SyscallNumber::IpcOp as u32,
                arg0: pack_ipc_arg0(self.channel.handle, IpcSubOp::CancelRecv, 0),
                arg1: tok as usize,
                arg2: 0,
            });
        }
    }
}

/// [`TypedIpcSignal::wait`] が返すキャンセル安全なシステムコールシグナル待機 `Future`。
pub struct IpcSignalWaitFuture<T: Copy> {
    signal: TypedIpcSignal<T>,
    wait_token: u32,
}

impl<T: Copy> Unpin for IpcSignalWaitFuture<T> {}

impl<T: Copy> Future for IpcSignalWaitFuture<T> {
    type Output = Result<T, KernelError>;

    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<Self::Output> {
        const { assert!(core::mem::size_of::<T>() <= u16::MAX as usize) };
        let this = self.get_mut();
        let mut out = MaybeUninit::<T>::uninit();
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::IpcOp as u32,
            arg0: pack_ipc_arg0(
                this.signal.handle,
                IpcSubOp::PollRecv,
                core::mem::size_of::<T>(),
            ),
            arg1: out.as_mut_ptr() as usize,
            arg2: (&raw mut this.wait_token) as usize,
        });
        match decode_syscall_result(code) {
            Ok(()) => {
                this.wait_token = 0;
                // SAFETY: カーネルが `out` への書き込みを完了して `Ok(())` を返却した。
                Poll::Ready(Ok(unsafe { out.assume_init() }))
            }
            Err(KernelError::ChannelEmpty | KernelError::WouldBlock) => Poll::Pending,
            Err(err) => {
                this.wait_token = 0;
                Poll::Ready(Err(err))
            }
        }
    }
}

impl<T: Copy> Drop for IpcSignalWaitFuture<T> {
    fn drop(&mut self) {
        if self.wait_token != 0 {
            let tok = self.wait_token;
            self.wait_token = 0;
            let _ = issue_svcall_frame(SvcallFrame {
                id: SyscallNumber::IpcOp as u32,
                arg0: pack_ipc_arg0(self.signal.handle, IpcSubOp::CancelRecv, 0),
                arg1: tok as usize,
                arg2: 0,
            });
        }
    }
}

/// 非特権隔離タスク内からカーネルの [`crate::TimerTable`]（Tickless Idle 統合）を利用して非同期スリープする `Future`。
pub struct SyscallDelayFuture {
    req: SyscallTimerReq,
    completed: bool,
}

impl Unpin for SyscallDelayFuture {}

impl SyscallDelayFuture {
    #[inline]
    pub const fn new_relative(duration_ticks: u64) -> Self {
        Self {
            req: SyscallTimerReq {
                duration_or_deadline: duration_ticks,
                is_absolute: 0,
                token: 0,
            },
            completed: false,
        }
    }

    #[inline]
    pub const fn new_absolute(deadline_tick: u64) -> Self {
        Self {
            req: SyscallTimerReq {
                duration_or_deadline: deadline_tick,
                is_absolute: 1,
                token: 0,
            },
            completed: false,
        }
    }

    pub(crate) fn cancel_now(&mut self) {
        self.completed = true;
        if self.req.token != 0 {
            let tok = self.req.token;
            self.req.token = 0;
            let _ = issue_svcall_frame(SvcallFrame {
                id: SyscallNumber::TimerCtl as u32,
                arg0: TimerSubOp::Cancel as usize,
                arg1: tok as usize,
                arg2: 0,
            });
        }
    }
}

impl Future for SyscallDelayFuture {
    type Output = ();

    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = self.get_mut();
        if this.completed {
            return Poll::Ready(());
        }
        let code = issue_svcall_frame(SvcallFrame {
            id: SyscallNumber::TimerCtl as u32,
            arg0: TimerSubOp::PollOrArm as usize,
            arg1: (&raw mut this.req) as usize,
            arg2: 0,
        });
        match decode_syscall_result(code) {
            Ok(()) => {
                this.completed = true;
                this.req.token = 0;
                Poll::Ready(())
            }
            Err(KernelError::WouldBlock) => Poll::Pending,
            Err(_) => {
                this.completed = true;
                this.req.token = 0;
                Poll::Ready(())
            }
        }
    }
}

impl Drop for SyscallDelayFuture {
    fn drop(&mut self) {
        if !self.completed && self.req.token != 0 {
            let tok = self.req.token;
            self.req.token = 0;
            let _ = issue_svcall_frame(SvcallFrame {
                id: SyscallNumber::TimerCtl as u32,
                arg0: TimerSubOp::Cancel as usize,
                arg1: tok as usize,
                arg2: 0,
            });
        }
    }
}

/// 非特権隔離タスクから `duration_ticks` の非同期タイマ待機を行う [`SyscallDelayFuture`] を返す。
#[inline]
pub const fn syscall_delay_ticks(duration_ticks: u64) -> SyscallDelayFuture {
    SyscallDelayFuture::new_relative(duration_ticks)
}

/// 非特権隔離タスクから絶対システムティック `deadline_tick` までジッタ蓄積なしで非同期待機する [`SyscallDelayFuture`] を返す。
#[inline]
pub const fn syscall_sleep_until(deadline_tick: u64) -> SyscallDelayFuture {
    SyscallDelayFuture::new_absolute(deadline_tick)
}

/// 非特権隔離タスク内の任意の非同期 `Future` に `timeout_ticks` のデッドラインを付与するタイムアウトコンビネータ。
pub struct SyscallTimeoutFuture<F: Future> {
    future: F,
    delay: SyscallDelayFuture,
}

impl<F: Future> Future for SyscallTimeoutFuture<F> {
    type Output = Result<F::Output, KernelError>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `future` は構造的に Pin 投影されムーブされない。`delay` は `Unpin`。
        let (future_pin, delay_mut) = unsafe {
            let this = self.get_unchecked_mut();
            (Pin::new_unchecked(&mut this.future), &mut this.delay)
        };
        if let Poll::Ready(out) = future_pin.poll(cx) {
            delay_mut.cancel_now();
            return Poll::Ready(Ok(out));
        }
        if Pin::new(delay_mut).poll(cx).is_ready() {
            return Poll::Ready(Err(KernelError::Timeout));
        }
        Poll::Pending
    }
}

/// 非特権隔離タスク向けの任意の `future` を最大 `timeout_ticks` でラップした [`SyscallTimeoutFuture`] を返す。
#[inline]
pub const fn with_syscall_timeout<F: Future>(
    future: F,
    timeout_ticks: u64,
) -> SyscallTimeoutFuture<F> {
    SyscallTimeoutFuture {
        future,
        delay: SyscallDelayFuture::new_relative(timeout_ticks),
    }
}

/// カーネル側の IPC／タイマ通知が届いていない場合のみ、クリティカルセクション内でアトミックに自タスクをサスペンドする（Lost-Wakeup ゼロ保証）。
#[inline]
pub fn syscall_wait_notification(timeout_ticks: Option<u32>) -> Result<(), KernelError> {
    let (ticks, has_to) = match timeout_ticks {
        Some(t) => (t as usize, 1usize),
        None => (0usize, 0usize),
    };
    decode_syscall_result(issue_svcall_frame(SvcallFrame {
        id: SyscallNumber::WaitNotification as u32,
        arg0: 0,
        arg1: ticks,
        arg2: has_to,
    }))
}

/// 非特権タスクの許可メモリ上の `flag`（`AtomicBool`）およびカーネル通知を `SVCall` 内でアトミック検査し、
/// 未通知なら `Blocked` / `Sleeping` へ遷移する（TOCTOU 競合ゼロ）。
#[cfg(not(target_arch = "avr"))]
#[inline]
pub fn syscall_wait_until_flag(
    flag: &AtomicBool,
    timeout_ticks: Option<u32>,
) -> Result<(), KernelError> {
    syscall_wait_until_flag_addr((flag as *const AtomicBool) as usize, timeout_ticks)
}

/// 非特権タスクの許可メモリ上の [`PortableAtomicBool`] およびカーネル通知を `SVCall` 内でアトミック検査し、
/// 未通知なら `Blocked` / `Sleeping` へ遷移する（TOCTOU 競合ゼロ）。
#[inline]
pub fn syscall_wait_until_portable_flag(
    flag: &PortableAtomicBool,
    timeout_ticks: Option<u32>,
) -> Result<(), KernelError> {
    syscall_wait_until_flag_addr((flag as *const PortableAtomicBool) as usize, timeout_ticks)
}

#[inline]
fn syscall_wait_until_flag_addr(
    flag_addr: usize,
    timeout_ticks: Option<u32>,
) -> Result<(), KernelError> {
    let (ticks, has_to) = match timeout_ticks {
        Some(t) => (t as usize, 1usize),
        None => (0usize, 0usize),
    };
    decode_syscall_result(issue_svcall_frame(SvcallFrame {
        id: SyscallNumber::WaitNotification as u32,
        arg0: flag_addr,
        arg1: ticks,
        arg2: has_to,
    }))
}

/// ユーザー空間ポーリング用のダミー [`Waker`] を返す（実起床 `Waker` はカーネルの `SVCall` 内部で安全に生成される）。
#[inline]
pub fn noop_syscall_waker() -> Waker {
    unsafe fn clone_noop(_: *const ()) -> RawWaker {
        RawWaker::new(core::ptr::null(), &VTABLE)
    }
    unsafe fn noop(_: *const ()) {}
    static VTABLE: RawWakerVTable = RawWakerVTable::new(clone_noop, noop, noop, noop);
    // SAFETY: 全関数が状態を持たない純粋な no-op でありスレッド安全。
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
}

/// 非特権隔離タスク内で任意の `async/await` `Future`（IPC 送受信・`syscall_delay_ticks`・`with_syscall_timeout` 等）を
/// ビジーポーリング一切なしの完全イベント駆動で完了まで実行するランタイムヘルパ。
pub fn syscall_block_on<F: Future>(future: F) -> F::Output {
    let waker = noop_syscall_waker();
    let mut cx = Context::from_waker(&waker);
    let mut fut = core::pin::pin!(future);
    loop {
        if let Poll::Ready(output) = fut.as_mut().poll(&mut cx) {
            return output;
        }
        let _ = syscall_wait_notification(None);
    }
}
