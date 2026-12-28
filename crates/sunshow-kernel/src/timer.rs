//! `sunshow_kernel::timer`: カーネル時刻（`SysTick` / Tickless `advance_ticks`）と直結した
//! 完全 `no-alloc` 非同期タイマ（[`DelayFuture`]）およびタイムアウトコンビネータ（[`TimeoutFuture`]）。
//!
//! - ヒープ 0 バイト・`panic!` 不使用・`AtomicU64` 不使用（ARMv6-M Cortex-M0+ 完全対応）
//! - `Future` の途中キャンセル（`Drop`）時にタイマスロットを即座に自動解放し、スロットリークや不要な起床を防止
//! - [`TimerTable`] 飽和時も期限切れ回収および最遠タイマの Spurious Wake 退去により、最短起床時刻（`next_due_tick`）の正確性と Lost-Wakeup ゼロを同時保証

use crate::KernelError;
use crate::runtime::{FaultInbox, FaultStorage, KernelCell};
use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll, Waker};
use sunshow_arch::Arch;

/// [`KernelRuntime`](crate::KernelRuntime) および [`KernelCell`] が標準で保持する同時アクティブ非同期タイマスロット数。
pub const DEFAULT_MAX_TIMERS: usize = 8;

#[derive(Clone)]
struct TimerEntry {
    token: u32,
    wake_tick: u64,
    waker: Waker,
}

/// 固定長・`no-alloc` のカーネル非同期タイマテーブル。
pub struct TimerTable<const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS> {
    entries: [Option<TimerEntry>; MAX_TIMERS],
    last_token: u32,
}

impl<const MAX_TIMERS: usize> Default for TimerTable<MAX_TIMERS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_TIMERS: usize> TimerTable<MAX_TIMERS> {
    pub const fn new() -> Self {
        Self {
            entries: [const { None }; MAX_TIMERS],
            last_token: 0,
        }
    }

    #[inline]
    fn alloc_token(&mut self) -> u32 {
        // 未発行は 0。初回と周回直後はいずれも 1 から開始する。
        self.last_token = self.last_token.wrapping_add(1).max(1);
        self.last_token
    }

    /// 現在登録されているアクティブなタイマ数を返す。
    pub fn len(&self) -> usize {
        self.entries.iter().flatten().count()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.entries.iter().all(Option::is_none)
    }

    /// 登録されている全タイマの中で最も早く到来する目標 `wake_tick` を返す（Tickless Idle 算出用）。
    pub fn next_due_tick(&self) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        for entry in self.entries.iter().flatten() {
            earliest = Some(match earliest {
                Some(prev) if prev <= entry.wake_tick => prev,
                _ => entry.wake_tick,
            });
        }
        earliest
    }

    /// タイマを登録または既存トークンで目標時刻・`Waker` を更新する。
    ///
    /// 全スロットが埋まっている場合：
    /// 1. すでに期限到来済み（`wake_tick <= now_tick`）のスロットがあれば優先回収してその [`Waker`] を返す。
    /// 2. 全スロットが未来のタイマで埋まっている場合は、最も `wake_tick` が遠いスロットと比較し、
    ///    新規タイマの方が早ければ入れ替えて退去側の [`Waker`] を返し、新規タイマの方が遅ければ新規側の [`Waker`] を返す。
    /// これにより [`TimerTable::next_due_tick`] の最短時刻精度を維持したまま Lost-Wakeup をゼロ保証する。
    pub fn register_or_update(
        &mut self,
        now_tick: u64,
        slot_token: &mut Option<u32>,
        wake_tick: u64,
        waker: &Waker,
    ) -> Option<Waker> {
        if MAX_TIMERS == 0 {
            return Some(waker.clone());
        }

        if let Some(existing_tok) = *slot_token {
            for entry in self.entries.iter_mut().flatten() {
                if entry.token == existing_tok {
                    entry.wake_tick = wake_tick;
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
                *slot = Some(TimerEntry {
                    token: tok,
                    wake_tick,
                    waker: waker.clone(),
                });
                *slot_token = Some(tok);
                return None;
            }
        }

        // 1. すでに期限到来済みの未回収スロットがあればそれを回収して新タイマを格納する
        for slot in &mut self.entries {
            let is_expired = matches!(slot, Some(e) if now_tick >= e.wake_tick);
            if is_expired {
                let expired_waker = slot.take().map(|e| e.waker);
                *slot = Some(TimerEntry {
                    token: tok,
                    wake_tick,
                    waker: waker.clone(),
                });
                *slot_token = Some(tok);
                return expired_waker;
            }
        }

        // 2. 全スロットが未来の未満了タイマ：最も期限が遠いスロットを探す
        let mut farthest_idx = 0usize;
        for idx in 1..MAX_TIMERS {
            if let (Some(curr_far), Some(cand)) =
                (&self.entries[farthest_idx], &self.entries[idx])
                && cand.wake_tick >= curr_far.wake_tick
            {
                farthest_idx = idx;
            }
        }

        if let Some(farthest) = &self.entries[farthest_idx]
            && wake_tick < farthest.wake_tick
        {
            let evicted = self.entries[farthest_idx].take().map(|e| e.waker);
            self.entries[farthest_idx] = Some(TimerEntry {
                token: tok,
                wake_tick,
                waker: waker.clone(),
            });
            *slot_token = Some(tok);
            evicted
        } else {
            *slot_token = None;
            Some(waker.clone())
        }
    }

    /// 指定トークンのタイマが登録中であればキャンセル解放して `true` を返す。
    pub fn cancel(&mut self, token: u32) -> bool {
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

    #[inline]
    fn take_if_due(slot: &mut Option<TimerEntry>, now_tick: u64) -> Option<Waker> {
        if slot.as_ref()?.wake_tick > now_tick {
            return None;
        }
        slot.take().map(|entry| entry.waker)
    }

    // 割り込みからの回収は各スロットの位置を保つ。詰め直しや個数の管理が不要。
    pub(super) fn take_due(&mut self, now_tick: u64) -> [Option<Waker>; MAX_TIMERS] {
        let mut slots = self.entries.iter_mut();
        core::array::from_fn(|_| Self::take_if_due(slots.next()?, now_tick))
    }

    /// 現在時刻 `now_tick` に到達した全タイマエントリを回収し、`out` の先頭から詰めて件数を返す。
    ///
    /// 返却された [`Waker`] はクリティカルセクション外で `wake()` を呼び出すこと。
    pub fn collect_expired(
        &mut self,
        now_tick: u64,
        out: &mut [Option<Waker>; MAX_TIMERS],
    ) -> usize {
        let mut count = 0usize;
        for slot in &mut self.entries {
            if let Some(waker) = Self::take_if_due(slot, now_tick)
                && let Some(dst) = out.get_mut(count)
            {
                *dst = Some(waker);
                count += 1;
            }
        }
        count
    }
}

#[derive(Clone, Copy)]
enum DelayDeadline {
    Relative(u64),
    Absolute(u64),
    Completed,
}

/// 指定ティック期間または目標ティック時刻まで非同期スリープする `no-alloc` `Future`。
///
/// - 同一 OS タスク内で複数の `DelayFuture` を並行ポーリング可能（各インスタンスが独立したタイマトークンを保持）。
/// - 途中キャンセル（`Drop`）時にカーネルの [`TimerTable`] から自動登録解除される。
pub struct DelayFuture<
    'a,
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    kernel: &'a KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
    deadline: DelayDeadline,
    timer_token: Option<u32>,
}

impl<
    'a,
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> DelayFuture<'a, A, MAX_TASKS, MAX_TIMERS, FS>
{
    pub(crate) const fn new_relative(
        kernel: &'a KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
        duration_ticks: u64,
    ) -> Self {
        Self {
            kernel,
            deadline: DelayDeadline::Relative(duration_ticks),
            timer_token: None,
        }
    }

    pub(crate) const fn new_absolute(
        kernel: &'a KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
        deadline_tick: u64,
    ) -> Self {
        Self {
            kernel,
            deadline: DelayDeadline::Absolute(deadline_tick),
            timer_token: None,
        }
    }

    /// 登録済みのタイマスロットがあれば即座に解除して完了状態へ遷移させる。
    pub(crate) fn cancel_now(&mut self) {
        self.deadline = DelayDeadline::Completed;
        if let Some(tok) = self.timer_token.take() {
            let _ = self.kernel.cancel_timer(tok);
        }
    }
}

impl<
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Future for DelayFuture<'_, A, MAX_TASKS, MAX_TIMERS, FS>
{
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let this = &mut *self;
        let (outcome, evicted) = this.kernel.with_runtime(|rt| {
            let now = rt.now_ticks();
            let target = match this.deadline {
                DelayDeadline::Completed => return (Poll::Ready(()), None),
                DelayDeadline::Relative(duration) => {
                    let t = now.saturating_add(duration);
                    this.deadline = DelayDeadline::Absolute(t);
                    t
                }
                DelayDeadline::Absolute(t) => t,
            };

            if now >= target {
                if let Some(tok) = this.timer_token.take() {
                    let _ = rt.timers_mut().cancel(tok);
                }
                this.deadline = DelayDeadline::Completed;
                (Poll::Ready(()), None)
            } else {
                let ev = rt.timers_mut().register_or_update(
                    now,
                    &mut this.timer_token,
                    target,
                    cx.waker(),
                );
                (Poll::Pending, ev)
            }
        });

        if let Some(w) = evicted {
            w.wake();
        }
        outcome
    }
}

impl<
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Drop for DelayFuture<'_, A, MAX_TASKS, MAX_TIMERS, FS>
{
    fn drop(&mut self) {
        if let Some(tok) = self.timer_token.take() {
            let _ = self.kernel.cancel_timer(tok);
        }
    }
}

/// 任意の `Future` にティック単位のデッドライン制限を付与する `no-alloc` タイムアウトコンビネータ。
///
/// - 期限内に `future` が完了すれば `Ok(output)` を返し、内部の [`DelayFuture`] タイマスロットを即座に自動解放する。
/// - `timeout_ticks` 経過が先に到来すれば `Err(KernelError::Timeout)` を返し、ドロップ時に `future` の待機キュー登録もキャンセルされる。
pub struct TimeoutFuture<
    'a,
    A: Arch + 'static,
    F: Future,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    future: F,
    delay: DelayFuture<'a, A, MAX_TASKS, MAX_TIMERS, FS>,
}

impl<
    A: Arch + 'static,
    F: Future,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> Future for TimeoutFuture<'_, A, F, MAX_TASKS, MAX_TIMERS, FS>
{
    type Output = Result<F::Output, KernelError>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `TimeoutFuture` はカスタム `Drop` や無条件 `Unpin` を実装せず、`future` を決してムーブしない
        // （標準的な構造的 Pin 投影）。`delay` は `Unpin` のため通常の可変参照として扱える。
        let (future_pin, delay_mut) = unsafe {
            let this = self.get_unchecked_mut();
            (Pin::new_unchecked(&mut this.future), &mut this.delay)
        };

        // 1. 本体 Future を優先評価する（初回即時完了時は TimerTable 登録すら行わずゼロオーバーヘッドで完了）
        if let Poll::Ready(output) = future_pin.poll(cx) {
            delay_mut.cancel_now();
            return Poll::Ready(Ok(output));
        }

        // 2. デッドライン到達判定およびタイマ登録
        if Pin::new(delay_mut).poll(cx).is_ready() {
            return Poll::Ready(Err(KernelError::Timeout));
        }

        Poll::Pending
    }
}

/// 任意の `future` を最大 `timeout_ticks` でラップした [`TimeoutFuture`] を生成する。
#[inline]
pub const fn with_timeout<
    'a,
    A: Arch + 'static,
    F: Future,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
>(
    kernel: &'a KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
    future: F,
    timeout_ticks: u64,
) -> TimeoutFuture<'a, A, F, MAX_TASKS, MAX_TIMERS, FS> {
    TimeoutFuture {
        future,
        delay: DelayFuture::new_relative(kernel, timeout_ticks),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::sync::atomic::{AtomicU32, Ordering};
    use std::sync::Arc;
    use std::task::Wake;
    use sunshow_arch::HostArch;

    #[test]
    fn token_sequence_starts_at_one_and_skips_zero_after_wrap() {
        let mut timers = TimerTable::<1>::new();
        assert_eq!(timers.alloc_token(), 1);
        assert_eq!(timers.alloc_token(), 2);
        timers.last_token = u32::MAX - 1;
        assert_eq!(timers.alloc_token(), u32::MAX);
        assert_eq!(timers.alloc_token(), 1);
        assert_eq!(timers.alloc_token(), 2);
    }

    #[test]
    fn collect_expired_handles_zero_capacity_and_a_full_table() {
        let waker = Waker::noop();
        let mut disabled = TimerTable::<0>::new();
        let mut token = None;
        assert!(disabled.register_or_update(0, &mut token, 1, waker).is_some());
        assert_eq!(token, None);
        assert_eq!(disabled.collect_expired(1, &mut []), 0);

        let mut timers = TimerTable::<4>::new();
        let mut out = [const { None }; 4];
        for i in 1..=4 {
            let mut token = None;
            assert!(timers.register_or_update(0, &mut token, i, waker).is_none());
            // 登録済みのトークンで全枠を同一の期限に更新する。
            assert!(timers.register_or_update(0, &mut token, 5, waker).is_none());
            assert_eq!(token, Some(i as u32));
        }
        assert_eq!(timers.collect_expired(4, &mut out), 0);
        assert!(out.iter().all(Option::is_none));
        assert_eq!(timers.collect_expired(5, &mut out), 4);
        assert!(timers.is_empty());
        assert_eq!(timers.collect_expired(5, &mut out), 0);
        assert!(out.iter().all(Option::is_some));
    }

    #[test]
    fn sparse_expirations_wake_once_in_slot_order_outside_critical_section() {
        // ホスト試験専用。コールバックの実行順を十進の各桁に記録する。
        struct Probe {
            id: u32,
            order: Arc<AtomicU32>,
        }
        impl Wake for Probe {
            fn wake(self: Arc<Self>) {
                assert!(!HostArch::is_in_critical());
                let order = self.order.load(Ordering::Relaxed);
                self.order.store(order * 10 + self.id, Ordering::Relaxed);
            }
        }

        let kernel = KernelCell::<HostArch, 1, 4>::new();
        let order = Arc::new(AtomicU32::new(0));
        let mut tokens = [None; 4];
        kernel.with(|rt| {
            assert!(HostArch::is_in_critical());
            // 2 番を取り消し、3 番を未来に残す。1 番と 4 番は期限の逆順に配置する。
            for (i, deadline) in [5, 2, 6, 3].into_iter().enumerate() {
                let waker = Waker::from(Arc::new(Probe {
                    id: i as u32 + 1,
                    order: Arc::clone(&order),
                }));
                let evicted = rt
                    .timers_mut()
                    .register_or_update(0, &mut tokens[i], deadline, &waker);
                assert!(evicted.is_none());
            }
        });
        assert!(kernel.cancel_timer(tokens[1].unwrap()));
        kernel.advance_ticks(5);
        assert_eq!(order.load(Ordering::Relaxed), 14);
        assert_eq!(kernel.with(|rt| rt.timers().len()), 1);
        assert_eq!(kernel.with(|rt| rt.timers().next_due_tick()), Some(6));
        assert!(!kernel.cancel_timer(tokens[0].unwrap()));
        assert!(!kernel.cancel_timer(tokens[3].unwrap()));
        kernel.on_tick();
        assert_eq!(order.load(Ordering::Relaxed), 143);
        assert!(kernel.with(|rt| rt.timers().is_empty()));
        kernel.on_tick();
        assert_eq!(order.load(Ordering::Relaxed), 143);
    }
}
