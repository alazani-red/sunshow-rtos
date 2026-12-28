//! `sunshow_kernel::sync`: 優先度順起床・キャンセル安全な共通 [`WaitQueue`]、
//! 双方向バックプレッシャ対応 [`AsyncChannel`]、マルチウェイタ [`AsyncSignal`]、
//! および優先度逆転（Priority Inversion）を防止する優先度継承付き [`PriorityMutex`]。
//!
//! - 完全 `#![no_std]`・ヒープ 0 バイト（`no-alloc`）・`panic!` 不使用
//! - ウェイタスロット満杯時も最低優先度スロットを Spurious Wake 退去させることで Lost-Wakeup を数学的にゼロ保証
//! - `Future` の途中キャンセル（`Drop`）時に起床バトンを次の待機者へ自動転送する Cancellation Safety を完備

use crate::runtime::{FaultInbox, FaultStorage, KernelCell};
use crate::timer::DEFAULT_MAX_TIMERS;
use crate::{FixedChannel, KernelError, Priority, TaskId};
use core::cell::UnsafeCell;
use core::future::Future;
use core::marker::PhantomData;
use core::ops::{Deref, DerefMut};
use core::pin::Pin;
use core::task::{Context, Poll, Waker};
use sunshow_arch::Arch;

/// 優先度指定なしの標準非同期ポーリング時に用いる中間優先度ヒント。
pub const DEFAULT_WAIT_PRIORITY: Priority = Priority(128);

#[derive(Clone)]
struct WaitEntry {
    token: u32,
    priority: Priority,
    waker: Waker,
}

/// 固定長・`no-alloc`・優先度順（同優先度は FIFO）の汎用非同期待機キュー。
pub struct WaitQueue<const MAX_WAITERS: usize = 4> {
    entries: [Option<WaitEntry>; MAX_WAITERS],
    next_token: u32,
}

impl<const MAX_WAITERS: usize> Default for WaitQueue<MAX_WAITERS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_WAITERS: usize> WaitQueue<MAX_WAITERS> {
    pub const fn new() -> Self {
        Self {
            entries: [const { None }; MAX_WAITERS],
            next_token: 1,
        }
    }

    #[inline]
    fn alloc_token(&mut self) -> u32 {
        let tok = self.next_token;
        let next = tok.wrapping_add(1);
        self.next_token = if next == 0 { 1 } else { next };
        tok
    }

    /// 現在登録されているウェイタ数を返す。
    pub fn len(&self) -> usize {
        self.entries.iter().flatten().count()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.entries.iter().all(Option::is_none)
    }

    /// 待機中ウェイタの中で最も高い優先度（最小数値）を返す。
    pub fn highest_priority(&self) -> Option<Priority> {
        let mut best: Option<Priority> = None;
        for entry in self.entries.iter().flatten() {
            best = Some(match best {
                Some(p) if p <= entry.priority => p,
                _ => entry.priority,
            });
        }
        best
    }

    /// ウェイタを登録または既存トークンで `O(MAX_WAITERS)` 更新する。
    ///
    /// 全スロットが埋まっている場合は最も優先度の低い既存スロットを退去させてその [`Waker`] を返す。
    /// 呼び出し元がクリティカルセクション外で返却 `Waker` を `wake()` することで、固定長でも Lost-Wakeup が絶対に発生しない。
    pub fn register_or_update(
        &mut self,
        slot_token: &mut Option<u32>,
        priority: Priority,
        waker: &Waker,
    ) -> Option<Waker> {
        if MAX_WAITERS == 0 {
            return Some(waker.clone());
        }

        if let Some(existing_tok) = *slot_token {
            for entry in self.entries.iter_mut().flatten() {
                if entry.token == existing_tok {
                    entry.priority = priority;
                    if !entry.waker.will_wake(waker) {
                        entry.waker = waker.clone();
                    }
                    return None;
                }
            }
        }

        let tok = self.alloc_token();
        for slot in &mut self.entries {
            if slot.is_none() {
                *slot = Some(WaitEntry {
                    token: tok,
                    priority,
                    waker: waker.clone(),
                });
                *slot_token = Some(tok);
                return None;
            }
        }

        // 全スロット使用中：最も優先度が低い（数値が大きい、同値なら最も古い）エントリを退去させて Spurious Wake する
        let mut evict_idx = 0usize;
        for idx in 1..MAX_WAITERS {
            if let (Some(curr_evict), Some(cand)) = (&self.entries[evict_idx], &self.entries[idx]) {
                let lower_prio = cand.priority > curr_evict.priority;
                let same_prio_older = cand.priority == curr_evict.priority
                    && curr_evict.token.wrapping_sub(cand.token) < (u32::MAX / 2);
                if lower_prio || same_prio_older {
                    evict_idx = idx;
                }
            }
        }

        if let Some(weakest) = &self.entries[evict_idx]
            && priority < weakest.priority
        {
            let evicted = self.entries[evict_idx].take().map(|e| e.waker);
            self.entries[evict_idx] = Some(WaitEntry {
                token: tok,
                priority,
                waker: waker.clone(),
            });
            *slot_token = Some(tok);
            evicted
        } else {
            // 既存ウェイタの方がすべて高優先度（または同優先度で先着）の場合は、既存を保護して新規側を Spurious Wake する
            *slot_token = None;
            Some(waker.clone())
        }
    }

    /// 最も優先度が高い（同優先度なら FIFO 登録順）ウェイタを 1 つ取り出して返す。
    pub fn pop_highest(&mut self) -> Option<Waker> {
        let mut best_idx: Option<usize> = None;
        for (idx, slot) in self.entries.iter().enumerate() {
            let Some(cand) = slot else {
                continue;
            };
            match best_idx {
                None => best_idx = Some(idx),
                Some(b_idx) => {
                    if let Some(best) = &self.entries[b_idx] {
                        let higher_prio = cand.priority < best.priority;
                        let same_prio_older = cand.priority == best.priority
                            && best.token.wrapping_sub(cand.token) < (u32::MAX / 2);
                        if higher_prio || same_prio_older {
                            best_idx = Some(idx);
                        }
                    }
                }
            }
        }
        best_idx.and_then(|idx| self.entries[idx].take().map(|e| e.waker))
    }

    /// 指定トークンのウェイタがまだ待機中であれば削除して `true` を返す（すでに起床選出済みなら `false`）。
    pub fn remove(&mut self, token: u32) -> bool {
        for slot in &mut self.entries {
            if let Some(entry) = slot
                && entry.token == token
            {
                *slot = None;
                return true;
            }
        }
        false
    }
}

/// 割り込み（ISR）や別スレッドから複数の `async` ウェイタへ優先度順に値を通知できる統合同期シグナル（`no-alloc`）。
pub struct AsyncSignal<A: Arch, T: Copy, const MAX_WAITERS: usize = 4> {
    inner: UnsafeCell<SignalInner<T, MAX_WAITERS>>,
    _arch: PhantomData<A>,
}

struct SignalInner<T: Copy, const MAX_WAITERS: usize> {
    value: Option<T>,
    waiters: WaitQueue<MAX_WAITERS>,
}

// SAFETY: 内部状態へのアクセスはすべて `A::with_critical`（割り込みマスク）で排他保護される。
unsafe impl<A: Arch, T: Copy + Send, const MAX_WAITERS: usize> Sync
    for AsyncSignal<A, T, MAX_WAITERS>
{
}
unsafe impl<A: Arch, T: Copy + Send, const MAX_WAITERS: usize> Send
    for AsyncSignal<A, T, MAX_WAITERS>
{
}

impl<A: Arch, T: Copy, const MAX_WAITERS: usize> Default for AsyncSignal<A, T, MAX_WAITERS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, T: Copy, const MAX_WAITERS: usize> AsyncSignal<A, T, MAX_WAITERS> {
    pub const fn new() -> Self {
        Self {
            inner: UnsafeCell::new(SignalInner {
                value: None,
                waiters: WaitQueue::new(),
            }),
            _arch: PhantomData,
        }
    }

    /// 非ブロッキングで値をセットし、起床対象となった最高優先度ウェイタの [`Waker`] があれば返す。
    #[cfg(feature = "syscall")]
    pub(crate) fn signal_collect_waker(&self, val: T) -> Option<Waker> {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            state.value = Some(val);
            state.waiters.pop_highest()
        })
    }

    /// 値の非ブロッキング取得を試み、空かつ `wait` が指定されていれば同クリティカルセクション内でアトミックにウェイタ登録する。
    #[cfg(feature = "syscall")]
    pub(crate) fn try_take_or_register(
        &self,
        wait: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<T, KernelError>, Option<Waker>) {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            if let Some(val) = state.value.take() {
                if let Some((slot_tok, _, _)) = wait
                    && let Some(tok) = slot_tok.take()
                {
                    let _ = state.waiters.remove(tok);
                }
                (Ok(val), None)
            } else if let Some((slot_tok, prio, waker)) = wait {
                let evicted = state.waiters.register_or_update(slot_tok, prio, waker);
                (Err(KernelError::ChannelEmpty), evicted)
            } else {
                (Err(KernelError::ChannelEmpty), None)
            }
        })
    }

    /// 登録済みウェイタトークンをキャンセルし、必要なら次ウェイタへのバトンパス [`Waker`] を返す。
    #[cfg(feature = "syscall")]
    pub(crate) fn cancel_wait_token(&self, token: u32) -> Option<Waker> {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内でキャンセルとバトンパス判定を行う。
            let state = unsafe { &mut *self.inner.get() };
            let was_queued = state.waiters.remove(token);
            if !was_queued && state.value.is_some() {
                state.waiters.pop_highest()
            } else {
                None
            }
        })
    }

    /// 値をセットし、待機中の最高優先度 `async` ウェイタがあれば即座に起床させる（ISR からも呼出可）。
    pub fn signal(&self, val: T) {
        let waker_to_wake = A::with_critical(|| {
            // SAFETY: クリティカルセクション内でのみ可変参照を取得し、スコープ外へ漏らさない。
            let state = unsafe { &mut *self.inner.get() };
            state.value = Some(val);
            state.waiters.pop_highest()
        });
        if let Some(w) = waker_to_wake {
            w.wake();
        }
    }

    /// 非ブロッキングで値を取り出す。
    pub fn try_take(&self) -> Option<T> {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            state.value.take()
        })
    }

    /// 値が届くまで `.await` で待機する `Future` を返す。
    pub fn wait(&self) -> SignalWaitFuture<'_, A, T, MAX_WAITERS> {
        self.wait_with_priority(DEFAULT_WAIT_PRIORITY)
    }

    /// 明示的なタスク優先度ヒントを指定して `.await` 待機する `Future` を返す。
    pub fn wait_with_priority(
        &self,
        priority: Priority,
    ) -> SignalWaitFuture<'_, A, T, MAX_WAITERS> {
        SignalWaitFuture {
            signal: self,
            priority,
            wait_token: None,
        }
    }
}

pub struct SignalWaitFuture<'a, A: Arch, T: Copy, const MAX_WAITERS: usize = 4> {
    signal: &'a AsyncSignal<A, T, MAX_WAITERS>,
    priority: Priority,
    wait_token: Option<u32>,
}

impl<A: Arch, T: Copy, const MAX_WAITERS: usize> Future
    for SignalWaitFuture<'_, A, T, MAX_WAITERS>
{
    type Output = T;

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = &mut *self;
        let (result, evicted) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *this.signal.inner.get() };
            if let Some(val) = state.value.take() {
                if let Some(tok) = this.wait_token.take() {
                    let _ = state.waiters.remove(tok);
                }
                (Poll::Ready(val), None)
            } else {
                let ev =
                    state
                        .waiters
                        .register_or_update(&mut this.wait_token, this.priority, cx.waker());
                (Poll::Pending, ev)
            }
        });
        if let Some(w) = evicted {
            w.wake();
        }
        result
    }
}

impl<A: Arch, T: Copy, const MAX_WAITERS: usize> Drop for SignalWaitFuture<'_, A, T, MAX_WAITERS> {
    fn drop(&mut self) {
        let Some(tok) = self.wait_token.take() else {
            return;
        };
        let baton_waker = A::with_critical(|| {
            // SAFETY: クリティカルセクション内でキャンセルされたトークンを除去し、必要に応じてバトンパスする。
            let state = unsafe { &mut *self.signal.inner.get() };
            let was_queued = state.waiters.remove(tok);
            if !was_queued && state.value.is_some() {
                state.waiters.pop_highest()
            } else {
                None
            }
        });
        if let Some(w) = baton_waker {
            w.wake();
        }
    }
}

/// スレッド・ISR・複数 `async` タスク間で安全に送受信でき、送信バックプレッシャ（[`AsyncChannel::send`]）と
/// 受信待機（[`AsyncChannel::recv`]）の双方向 [`WaitQueue`] を備えた割り込み安全な非同期固定長チャネル。
pub struct AsyncChannel<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize = 4> {
    inner: UnsafeCell<AsyncChannelInner<T, N, MAX_WAITERS>>,
    _arch: PhantomData<A>,
}

struct AsyncChannelInner<T: Copy, const N: usize, const MAX_WAITERS: usize> {
    queue: FixedChannel<T, N>,
    recv_waiters: WaitQueue<MAX_WAITERS>,
    send_waiters: WaitQueue<MAX_WAITERS>,
}

// SAFETY: 内部キューおよび待機リストへのアクセスはすべて `A::with_critical` により保護される。
unsafe impl<A: Arch, T: Copy + Send, const N: usize, const MAX_WAITERS: usize> Sync
    for AsyncChannel<A, T, N, MAX_WAITERS>
{
}
unsafe impl<A: Arch, T: Copy + Send, const N: usize, const MAX_WAITERS: usize> Send
    for AsyncChannel<A, T, N, MAX_WAITERS>
{
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Default
    for AsyncChannel<A, T, N, MAX_WAITERS>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize>
    AsyncChannel<A, T, N, MAX_WAITERS>
{
    pub const fn new() -> Self {
        Self {
            inner: UnsafeCell::new(AsyncChannelInner {
                queue: FixedChannel::new(),
                recv_waiters: WaitQueue::new(),
                send_waiters: WaitQueue::new(),
            }),
            _arch: PhantomData,
        }
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    pub fn len(&self) -> usize {
        A::with_critical(|| unsafe { (*self.inner.get()).queue.len() })
    }

    pub fn is_empty(&self) -> bool {
        A::with_critical(|| unsafe { (*self.inner.get()).queue.is_empty() })
    }

    pub fn is_full(&self) -> bool {
        A::with_critical(|| unsafe { (*self.inner.get()).queue.is_full() })
    }

    /// 非ブロッキング送信を試み、満杯かつ `wait` が指定されていれば同クリティカルセクション内で送信ウェイタ登録する。
    #[cfg(feature = "syscall")]
    pub(crate) fn try_send_or_register(
        &self,
        item: T,
        wait: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<(), KernelError>, Option<Waker>) {
        if N == 0 {
            return (Err(KernelError::ChannelFull), None);
        }
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            match state.queue.try_send(item) {
                Ok(()) => {
                    if let Some((slot_tok, _, _)) = wait
                        && let Some(tok) = slot_tok.take()
                    {
                        let _ = state.send_waiters.remove(tok);
                    }
                    (Ok(()), state.recv_waiters.pop_highest())
                }
                Err(err) => {
                    if let Some((slot_tok, prio, waker)) = wait {
                        let ev = state.send_waiters.register_or_update(slot_tok, prio, waker);
                        (Err(err), ev)
                    } else {
                        (Err(err), None)
                    }
                }
            }
        })
    }

    /// 非ブロッキング受信を試み、空かつ `wait` が指定されていれば同クリティカルセクション内で受信ウェイタ登録する。
    #[cfg(feature = "syscall")]
    pub(crate) fn try_recv_or_register(
        &self,
        wait: Option<(&mut Option<u32>, Priority, &Waker)>,
    ) -> (Result<T, KernelError>, Option<Waker>) {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            match state.queue.try_recv() {
                Ok(val) => {
                    if let Some((slot_tok, _, _)) = wait
                        && let Some(tok) = slot_tok.take()
                    {
                        let _ = state.recv_waiters.remove(tok);
                    }
                    (Ok(val), state.send_waiters.pop_highest())
                }
                Err(err) => {
                    if let Some((slot_tok, prio, waker)) = wait {
                        let ev = state.recv_waiters.register_or_update(slot_tok, prio, waker);
                        (Err(err), ev)
                    } else {
                        (Err(err), None)
                    }
                }
            }
        })
    }

    /// 送信待機トークンをキャンセルし、必要ならバトンパス [`Waker`] を返す。
    #[cfg(feature = "syscall")]
    pub(crate) fn cancel_send_wait_token(&self, token: u32) -> Option<Waker> {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で送信ウェイタ除去とバトンパス判定を行う。
            let state = unsafe { &mut *self.inner.get() };
            let was_queued = state.send_waiters.remove(token);
            if !was_queued && !state.queue.is_full() {
                state.send_waiters.pop_highest()
            } else {
                None
            }
        })
    }

    /// 受信待機トークンをキャンセルし、必要ならバトンパス [`Waker`] を返す。
    #[cfg(feature = "syscall")]
    pub(crate) fn cancel_recv_wait_token(&self, token: u32) -> Option<Waker> {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で受信ウェイタ除去とバトンパス判定を行う。
            let state = unsafe { &mut *self.inner.get() };
            let was_queued = state.recv_waiters.remove(token);
            if !was_queued && !state.queue.is_empty() {
                state.recv_waiters.pop_highest()
            } else {
                None
            }
        })
    }

    /// 非ブロッキングで送信し、待機中の最高優先度受信 `Future` があれば起床させる（ISR 呼出可）。
    pub fn try_send(&self, item: T) -> Result<(), KernelError> {
        let waker = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            state.queue.try_send(item)?;
            Ok(state.recv_waiters.pop_highest())
        })?;
        if let Some(w) = waker {
            w.wake();
        }
        Ok(())
    }

    /// 非ブロッキングで受信し、空き待ちでブロックしていた最高優先度送信 `Future` があれば起床させる（ISR 呼出可）。
    pub fn try_recv(&self) -> Result<T, KernelError> {
        let (item, send_waker) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *self.inner.get() };
            let val = state.queue.try_recv()?;
            Ok((val, state.send_waiters.pop_highest()))
        })?;
        if let Some(w) = send_waker {
            w.wake();
        }
        Ok(item)
    }

    /// チャネルに空きができるまでバックプレッシャ待機して送信を完了させる `Future` を返す。
    pub fn send(&self, item: T) -> ChannelSendFuture<'_, A, T, N, MAX_WAITERS> {
        self.send_with_priority(item, DEFAULT_WAIT_PRIORITY)
    }

    /// 明示的な優先度ヒント付きでバックプレッシャ送信待機する `Future` を返す。
    pub fn send_with_priority(
        &self,
        item: T,
        priority: Priority,
    ) -> ChannelSendFuture<'_, A, T, N, MAX_WAITERS> {
        ChannelSendFuture {
            channel: self,
            pending_item: Some(item),
            priority,
            wait_token: None,
        }
    }

    /// アイテムが届くまで `.await` で待機する `Future` を返す。
    pub fn recv(&self) -> ChannelRecvFuture<'_, A, T, N, MAX_WAITERS> {
        self.recv_with_priority(DEFAULT_WAIT_PRIORITY)
    }

    /// 明示的な優先度ヒント付きで受信待機する `Future` を返す。
    pub fn recv_with_priority(
        &self,
        priority: Priority,
    ) -> ChannelRecvFuture<'_, A, T, N, MAX_WAITERS> {
        ChannelRecvFuture {
            channel: self,
            priority,
            wait_token: None,
        }
    }
}

pub struct ChannelSendFuture<'a, A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize = 4> {
    channel: &'a AsyncChannel<A, T, N, MAX_WAITERS>,
    pending_item: Option<T>,
    priority: Priority,
    wait_token: Option<u32>,
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Unpin
    for ChannelSendFuture<'_, A, T, N, MAX_WAITERS>
{
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Future
    for ChannelSendFuture<'_, A, T, N, MAX_WAITERS>
{
    type Output = ();

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = self.get_mut();
        let Some(item) = this.pending_item else {
            return Poll::Ready(());
        };
        if N == 0 {
            return Poll::Pending;
        }

        let (outcome, recv_waker, evicted_waker) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *this.channel.inner.get() };
            match state.queue.try_send(item) {
                Ok(()) => {
                    this.pending_item = None;
                    if let Some(tok) = this.wait_token.take() {
                        let _ = state.send_waiters.remove(tok);
                    }
                    (Poll::Ready(()), state.recv_waiters.pop_highest(), None)
                }
                Err(_) => {
                    let ev = state.send_waiters.register_or_update(
                        &mut this.wait_token,
                        this.priority,
                        cx.waker(),
                    );
                    (Poll::Pending, None, ev)
                }
            }
        });

        if let Some(w) = evicted_waker {
            w.wake();
        }
        if let Some(w) = recv_waker {
            w.wake();
        }
        outcome
    }
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Drop
    for ChannelSendFuture<'_, A, T, N, MAX_WAITERS>
{
    fn drop(&mut self) {
        if self.pending_item.is_none() {
            return;
        }
        let Some(tok) = self.wait_token.take() else {
            return;
        };
        let baton = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で送信ウェイタ登録解除と必要に応じたバトンパスを行う。
            let state = unsafe { &mut *self.channel.inner.get() };
            let was_queued = state.send_waiters.remove(tok);
            if !was_queued && !state.queue.is_full() {
                state.send_waiters.pop_highest()
            } else {
                None
            }
        });
        if let Some(w) = baton {
            w.wake();
        }
    }
}

pub struct ChannelRecvFuture<'a, A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize = 4> {
    channel: &'a AsyncChannel<A, T, N, MAX_WAITERS>,
    priority: Priority,
    wait_token: Option<u32>,
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Future
    for ChannelRecvFuture<'_, A, T, N, MAX_WAITERS>
{
    type Output = T;

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = &mut *self;
        let (outcome, send_waker, evicted_waker) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスする。
            let state = unsafe { &mut *this.channel.inner.get() };
            match state.queue.try_recv() {
                Ok(item) => {
                    if let Some(tok) = this.wait_token.take() {
                        let _ = state.recv_waiters.remove(tok);
                    }
                    (Poll::Ready(item), state.send_waiters.pop_highest(), None)
                }
                Err(_) => {
                    let ev = state.recv_waiters.register_or_update(
                        &mut this.wait_token,
                        this.priority,
                        cx.waker(),
                    );
                    (Poll::Pending, None, ev)
                }
            }
        });

        if let Some(w) = evicted_waker {
            w.wake();
        }
        if let Some(w) = send_waker {
            w.wake();
        }
        outcome
    }
}

impl<A: Arch, T: Copy, const N: usize, const MAX_WAITERS: usize> Drop
    for ChannelRecvFuture<'_, A, T, N, MAX_WAITERS>
{
    fn drop(&mut self) {
        let Some(tok) = self.wait_token.take() else {
            return;
        };
        let baton = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で受信ウェイタ登録解除と必要に応じたバトンパスを行う。
            let state = unsafe { &mut *self.channel.inner.get() };
            let was_queued = state.recv_waiters.remove(tok);
            if !was_queued && !state.queue.is_empty() {
                state.recv_waiters.pop_highest()
            } else {
                None
            }
        });
        if let Some(w) = baton {
            w.wake();
        }
    }
}

struct MutexMeta<const MAX_WAITERS: usize> {
    locked: bool,
    owner: Option<TaskId>,
    waiters: WaitQueue<MAX_WAITERS>,
}

/// 優先度逆転（Priority Inversion）を防止する優先度継承（Priority Inheritance）付き統合ミューテックス（`no-alloc`）。
///
/// - `T` に `Copy` 制約を持たないため、共有バスドライバ（SPI / I2C / UART 等）や任意の状態構造体を直接保護可能。
/// - [`PriorityMutex::with_kernel`] で [`KernelCell`] と紐付けると、高優先度タスクがロック待ちに入った瞬間に
///   低優先度オーナーの実効優先度を自動引き上げ（Priority Boost）し、ガード解放時に本来の基本優先度へ自動復元する。
pub struct PriorityMutex<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize = 8,
    const MAX_WAITERS: usize = 4,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    kernel: Option<&'static KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>>,
    meta: UnsafeCell<MutexMeta<MAX_WAITERS>>,
    data: UnsafeCell<T>,
}

// SAFETY: メタデータは `A::with_critical` で直列化され、`data` は単一の `PriorityMutexGuard` 保有中のみアクセス可能。
unsafe impl<
    A: Arch + 'static,
    T: Send,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Sync for PriorityMutex<A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
}
unsafe impl<
    A: Arch + 'static,
    T: Send,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Send for PriorityMutex<A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
}

impl<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> PriorityMutex<A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    /// カーネル非連動のスタンドアロン非同期排他ロックとして初期化する。
    pub const fn new(value: T) -> Self {
        Self {
            kernel: None,
            meta: UnsafeCell::new(MutexMeta {
                locked: false,
                owner: None,
                waiters: WaitQueue::new(),
            }),
            data: UnsafeCell::new(value),
        }
    }

    /// [`KernelCell`] と連携し、ロック競合時に OS スケジューラの優先度継承（Priority Inheritance）を自動発動するインスタンスを生成する。
    pub const fn with_kernel(
        kernel: &'static KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
        value: T,
    ) -> Self {
        Self {
            kernel: Some(kernel),
            meta: UnsafeCell::new(MutexMeta {
                locked: false,
                owner: None,
                waiters: WaitQueue::new(),
            }),
            data: UnsafeCell::new(value),
        }
    }

    #[inline]
    fn mutex_key(&self) -> usize {
        self as *const Self as usize
    }

    /// 現在ロックが保持されているかを返す。
    pub fn is_locked(&self) -> bool {
        A::with_critical(|| unsafe { (*self.meta.get()).locked })
    }

    /// 現在ロックを保持しているオーナー [`TaskId`]（存在する場合）を返す。
    pub fn owner(&self) -> Option<TaskId> {
        A::with_critical(|| unsafe { (*self.meta.get()).owner })
    }

    /// 現在実行中タスクとして非ブロッキングでロック獲得を試みる。
    pub fn try_lock(
        &self,
    ) -> Result<PriorityMutexGuard<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>, KernelError>
    {
        let caller = self.kernel.and_then(|k| k.active_task());
        self.try_lock_for(caller)
    }

    /// 指定タスク ID `caller` として非ブロッキングでロック獲得を試みる。
    pub fn try_lock_for(
        &self,
        caller: Option<TaskId>,
    ) -> Result<PriorityMutexGuard<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>, KernelError>
    {
        let (acquired, initial_ceiling) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で `meta` を排他検査・更新する。
            let meta = unsafe { &mut *self.meta.get() };
            if meta.locked {
                (false, None)
            } else {
                meta.locked = true;
                meta.owner = caller;
                (true, meta.waiters.highest_priority())
            }
        });

        if !acquired {
            return Err(KernelError::MutexBusy);
        }

        if let (Some(k), Some(owner)) = (self.kernel, caller) {
            k.notify_mutex_acquired_keyed(owner, self.mutex_key(), initial_ceiling);
        }
        Ok(PriorityMutexGuard { mutex: self })
    }

    /// ロックが解放されるまで `.await` で待機し、競合中はオーナーへ優先度を自動継承させる `Future` を返す。
    pub fn lock(&self) -> MutexLockFuture<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS> {
        MutexLockFuture {
            mutex: self,
            explicit_caller: None,
            wait_token: None,
            acquired: false,
        }
    }

    /// 明示的な呼び出し元 [`TaskId`] を指定して `.await` ロック待機する `Future` を返す（テスト・委譲用）。
    pub fn lock_for(
        &self,
        caller: TaskId,
    ) -> MutexLockFuture<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS> {
        MutexLockFuture {
            mutex: self,
            explicit_caller: Some(caller),
            wait_token: None,
            acquired: false,
        }
    }

    /// フォルト封じ込めや Watchdog により強制停止されたタスク `faulted_task` がロックを握ったままだった場合、
    /// スーパーバイザからロックを強制解除して待機中の最高優先度タスクへ引き渡す。
    ///
    /// # Safety
    /// `faulted_task` がすでに停止（`Faulted` 等）しており、保護対象データへ並行アクセスしていないことを呼び出し元が保証すること。
    pub unsafe fn force_unlock_faulted_task(&self, faulted_task: TaskId) -> bool {
        let (released, next_waker) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内でオーナー一致を確認してロック解除する。
            let meta = unsafe { &mut *self.meta.get() };
            if meta.locked && meta.owner == Some(faulted_task) {
                meta.locked = false;
                meta.owner = None;
                (true, meta.waiters.pop_highest())
            } else {
                (false, None)
            }
        });

        if released {
            if let Some(w) = next_waker {
                w.wake();
            }
            if let Some(k) = self.kernel {
                k.notify_mutex_released_keyed(faulted_task, self.mutex_key());
            }
        }
        released
    }
}

/// [`PriorityMutex`] の RAII ロックガード（スコープ離脱時に自動アンロック・次ウェイタ起床・優先度復元を実行）。
pub struct PriorityMutexGuard<
    'a,
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize = 8,
    const MAX_WAITERS: usize = 4,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    mutex: &'a PriorityMutex<A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>,
}

impl<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Deref for PriorityMutexGuard<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    type Target = T;

    #[inline]
    fn deref(&self) -> &Self::Target {
        // SAFETY: ロック保持中につき本ガードのみが内部データへの参照権を持つ。
        unsafe { &*self.mutex.data.get() }
    }
}

impl<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> DerefMut for PriorityMutexGuard<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    #[inline]
    fn deref_mut(&mut self) -> &mut Self::Target {
        // SAFETY: ロック保持中につき本ガードのみが内部データへの排他可変参照権を持つ。
        unsafe { &mut *self.mutex.data.get() }
    }
}

impl<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Drop for PriorityMutexGuard<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    fn drop(&mut self) {
        let (prev_owner, next_waker) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内でロック解放と最高優先度次ウェイタ選出をアトミックに行う。
            let meta = unsafe { &mut *self.mutex.meta.get() };
            let owner = meta.owner.take();
            meta.locked = false;
            (owner, meta.waiters.pop_highest())
        });

        // 1. 先に最高優先度の待機タスク/Future を起床させる（Ready 遷移）
        if let Some(w) = next_waker {
            w.wake();
        }
        // 2. 旧オーナーの当該ロック分の優先度継承を解除し、より高い優先度の Ready タスクがいれば即座に PendSV を起票する
        if let (Some(k), Some(owner)) = (self.mutex.kernel, prev_owner) {
            k.notify_mutex_released_keyed(owner, self.mutex.mutex_key());
        }
    }
}

/// [`PriorityMutex::lock`] が返す優先度継承・キャンセル安全対応の待機 `Future`。
pub struct MutexLockFuture<
    'a,
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize = 8,
    const MAX_WAITERS: usize = 4,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    mutex: &'a PriorityMutex<A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>,
    explicit_caller: Option<TaskId>,
    wait_token: Option<u32>,
    acquired: bool,
}

impl<
    'a,
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Future for MutexLockFuture<'a, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    type Output = PriorityMutexGuard<'a, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>;

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = &mut *self;
        let caller_id = this
            .explicit_caller
            .or_else(|| this.mutex.kernel.and_then(|k| k.active_task()));
        let caller_prio = match (this.mutex.kernel, caller_id) {
            (Some(k), Some(id)) => k.task_effective_priority(id).unwrap_or(DEFAULT_WAIT_PRIORITY),
            _ => DEFAULT_WAIT_PRIORITY,
        };

        let (acquired, current_owner, ceiling, evicted) = A::with_critical(|| {
            // SAFETY: クリティカルセクション内で `meta` を排他更新する。
            let meta = unsafe { &mut *this.mutex.meta.get() };
            if !meta.locked {
                meta.locked = true;
                meta.owner = caller_id;
                if let Some(tok) = this.wait_token.take() {
                    let _ = meta.waiters.remove(tok);
                }
                this.acquired = true;
                (true, None, meta.waiters.highest_priority(), None)
            } else {
                let ev = meta.waiters.register_or_update(
                    &mut this.wait_token,
                    caller_prio,
                    cx.waker(),
                );
                (false, meta.owner, meta.waiters.highest_priority(), ev)
            }
        });

        if let Some(w) = evicted {
            w.wake();
        }

        if acquired {
            if let (Some(k), Some(owner)) = (this.mutex.kernel, caller_id) {
                k.notify_mutex_acquired_keyed(owner, this.mutex.mutex_key(), ceiling);
            }
            Poll::Ready(PriorityMutexGuard { mutex: this.mutex })
        } else {
            // 優先度継承（Priority Inheritance）：現在の全待機ウェイタ天井優先度をオーナーへ同期する
            if let (Some(k), Some(owner)) = (this.mutex.kernel, current_owner)
                && Some(owner) != caller_id
            {
                k.sync_mutex_priority_ceiling(owner, this.mutex.mutex_key(), ceiling);
            }
            Poll::Pending
        }
    }
}

impl<
    A: Arch + 'static,
    T,
    const MAX_TASKS: usize,
    const MAX_WAITERS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Drop for MutexLockFuture<'_, A, T, MAX_TASKS, MAX_WAITERS, MAX_TIMERS, FS>
{
    fn drop(&mut self) {
        if self.acquired {
            return;
        }
        let Some(tok) = self.wait_token.take() else {
            return;
        };
        let (baton, owner_recalc) = A::with_critical(|| {
            // SAFETY: キャンセル時に自分のウェイタを除去し、既にアンロック通知を受領していた場合は次ウェイタへバトンパスする。
            // まだロック保持中の場合は残存ウェイタの最高優先度を算出してオーナー優先度を再計算する。
            let meta = unsafe { &mut *self.mutex.meta.get() };
            let was_queued = meta.waiters.remove(tok);
            let baton = if !was_queued && !meta.locked {
                meta.waiters.pop_highest()
            } else {
                None
            };
            let owner_recalc = if was_queued && meta.locked {
                meta.owner.map(|o| (o, meta.waiters.highest_priority()))
            } else {
                None
            };
            (baton, owner_recalc)
        });
        if let Some(w) = baton {
            w.wake();
        }
        if let (Some(k), Some((owner, ceiling))) = (self.mutex.kernel, owner_recalc) {
            k.sync_mutex_priority_ceiling(owner, self.mutex.mutex_key(), ceiling);
        }
    }
}
