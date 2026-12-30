//! `no-alloc`・`panic!` 不使用の非同期コンビネータ（[`select2`] / [`join2`]）。
//!
//! 小容量 MCU でタスク本数（スタック RAM）を増やさずに複数イベント（受信・通知・タイムアウト等）を
//! 1 タスク内で多重待機するために使用する。

use core::future::Future;
use core::mem;
use core::pin::Pin;
use core::task::{Context, Poll};

/// [`select2`] の完了結果。先に完了した側を返す。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Either<A, B> {
    First(A),
    Second(B),
}

/// 2 つの `Future` のうち先に完了した方の結果を返す `Future`。
pub struct Select2<F1, F2> {
    first: F1,
    second: F2,
}

/// 2 つの `Future` を競合待機する [`Select2`] を生成する。
#[inline]
pub const fn select2<F1: Future, F2: Future>(first: F1, second: F2) -> Select2<F1, F2> {
    Select2 { first, second }
}

impl<F1: Future, F2: Future> Future for Select2<F1, F2> {
    type Output = Either<F1::Output, F2::Output>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `Select2` はカスタム `Drop` や無条件 `Unpin` を実装せず、
        // `first` / `second` をムーブしない標準的な構造的 Pin 投影。
        let (first, second) = unsafe {
            let this = self.get_unchecked_mut();
            (
                Pin::new_unchecked(&mut this.first),
                Pin::new_unchecked(&mut this.second),
            )
        };

        if let Poll::Ready(val) = first.poll(cx) {
            return Poll::Ready(Either::First(val));
        }
        if let Poll::Ready(val) = second.poll(cx) {
            return Poll::Ready(Either::Second(val));
        }
        Poll::Pending
    }
}

enum JoinSlot<F: Future> {
    Pending(F),
    Ready(F::Output),
    Taken,
}

/// 2 つの `Future` が両方とも完了するまで待機し、結果をタプルで返す `Future`。
pub struct Join2<F1: Future, F2: Future> {
    first: JoinSlot<F1>,
    second: JoinSlot<F2>,
}

/// 2 つの `Future` を並列待機する [`Join2`] を生成する。
#[inline]
pub const fn join2<F1: Future, F2: Future>(first: F1, second: F2) -> Join2<F1, F2> {
    Join2 {
        first: JoinSlot::Pending(first),
        second: JoinSlot::Pending(second),
    }
}

impl<F1: Future, F2: Future> Future for Join2<F1, F2> {
    type Output = (F1::Output, F2::Output);

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `Join2` はカスタム `Drop` や無条件 `Unpin` を実装せず、
        // `Pending(f)` 状態の `f` は完了してドロップされるまで決してムーブしない。
        let (first, second) = unsafe {
            let this = self.get_unchecked_mut();
            (&mut this.first, &mut this.second)
        };

        if let JoinSlot::Pending(fut) = first {
            // SAFETY: `first` が `JoinSlot::Pending` である間は決してムーブしない。
            let polled = unsafe { Pin::new_unchecked(fut) }.poll(cx);
            if let Poll::Ready(val) = polled {
                *first = JoinSlot::Ready(val);
            }
        }
        if let JoinSlot::Pending(fut) = second {
            // SAFETY: `second` が `JoinSlot::Pending` である間は決してムーブしない。
            let polled = unsafe { Pin::new_unchecked(fut) }.poll(cx);
            if let Poll::Ready(val) = polled {
                *second = JoinSlot::Ready(val);
            }
        }

        if matches!(first, JoinSlot::Ready(_)) && matches!(second, JoinSlot::Ready(_)) {
            let a = match mem::replace(first, JoinSlot::Taken) {
                JoinSlot::Ready(v) => v,
                _ => return Poll::Pending,
            };
            let b = match mem::replace(second, JoinSlot::Taken) {
                JoinSlot::Ready(v) => v,
                _ => return Poll::Pending,
            };
            return Poll::Ready((a, b));
        }

        Poll::Pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        AsyncChannel, AsyncSignal, KernelCell, Priority, PrivilegeLevel, PrivilegedKernelCell,
        TaskWakeBinding, prepare_arch_task_stack,
    };
    use core::pin::pin;
    use core::task::Waker;
    use sunshow_arch::HostArch;

    #[test]
    fn select2_channel_wins_cancels_timer_and_timeout_wins_otherwise() {
        let kernel = KernelCell::<HostArch, 2, 2>::new();
        let ch: AsyncChannel<HostArch, u32, 2, 2> = AsyncChannel::new();
        let waker = Waker::noop();
        let mut cx = Context::from_waker(waker);

        // チャネル先行完了: select2 の drop により DelayFuture のタイマスロットが自動解放される。
        {
            let mut fut = pin!(select2(ch.recv(), kernel.delay_ticks(10)));
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(kernel.with(|rt| rt.timers().len()), 1);

            ch.try_send(42).unwrap();
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Either::First(42)));
        }
        assert_eq!(kernel.with(|rt| rt.timers().len()), 0);

        // タイムアウト先行完了: Either::Second(()) が返る。
        {
            let mut fut = pin!(select2(ch.recv(), kernel.delay_ticks(5)));
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(kernel.with(|rt| rt.timers().len()), 1);

            kernel.advance_ticks(5);
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Either::Second(())));
        }
        assert_eq!(kernel.with(|rt| rt.timers().len()), 0);
    }

    #[test]
    fn join2_completes_in_any_order() {
        let sig_a: AsyncSignal<HostArch, u8, 2> = AsyncSignal::new();
        let sig_b: AsyncSignal<HostArch, u16, 2> = AsyncSignal::new();
        let waker = Waker::noop();
        let mut cx = Context::from_waker(waker);

        // 1 -> 2 の順で完了
        let mut j1 = pin!(join2(sig_a.wait(), sig_b.wait()));
        assert_eq!(j1.as_mut().poll(&mut cx), Poll::Pending);
        sig_a.signal(7);
        assert_eq!(j1.as_mut().poll(&mut cx), Poll::Pending);
        sig_b.signal(99);
        assert_eq!(j1.as_mut().poll(&mut cx), Poll::Ready((7, 99)));

        // 2 -> 1 の順で完了
        let mut j2 = pin!(join2(sig_a.wait(), sig_b.wait()));
        assert_eq!(j2.as_mut().poll(&mut cx), Poll::Pending);
        sig_b.signal(1234);
        assert_eq!(j2.as_mut().poll(&mut cx), Poll::Pending);
        sig_a.signal(3);
        assert_eq!(j2.as_mut().poll(&mut cx), Poll::Ready((3, 1234)));

        // 同時完了
        sig_a.signal(11);
        sig_b.signal(22);
        let mut j3 = pin!(join2(sig_a.wait(), sig_b.wait()));
        assert_eq!(j3.as_mut().poll(&mut cx), Poll::Ready((11, 22)));
    }

    #[test]
    fn task_wake_binding_step_or_wait_and_block_on_drive_select2() {
        static KERNEL: PrivilegedKernelCell<HostArch, 2, 2> = PrivilegedKernelCell::new();
        static WAKE: TaskWakeBinding<HostArch, 2, 2, ()> = TaskWakeBinding::new(&KERNEL);
        let ch: AsyncChannel<HostArch, u32, 2, 2> = AsyncChannel::new();

        fn dummy_task() -> ! {
            loop {
                core::hint::spin_loop();
            }
        }
        fn fatal(_: crate::TaskId) -> ! {
            panic!("unexpected stack overflow")
        }

        let _ = HostArch::take_pended_switch();
        KERNEL.reset();
        let mut buf = [0u8; 256];
        let init = prepare_arch_task_stack::<HostArch>(&mut buf, dummy_task, 0).unwrap();
        let task = KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, init)
            .unwrap();
        WAKE.bind_task(task);
        assert_eq!(KERNEL.on_context_switch(0, fatal).unwrap().id, task);

        let mut fut = pin!(select2(ch.recv(), KERNEL.delay_ticks(5)));
        assert_eq!(WAKE.step_or_wait(fut.as_mut(), None), Poll::Pending);
        assert!(HostArch::take_pended_switch());
        ch.try_send(77).unwrap();
        assert_eq!(
            WAKE.step_or_wait(fut.as_mut(), None),
            Poll::Ready(Either::First(77))
        );

        // 自己起床型 Future で block_on がハングせず完了することを確認
        struct YieldOnce(bool);
        impl Future for YieldOnce {
            type Output = u32;
            fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<u32> {
                if self.0 {
                    Poll::Ready(55)
                } else {
                    self.0 = true;
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
            }
        }
        assert_eq!(WAKE.block_on(core::future::ready(9)), 9);
        assert_eq!(WAKE.block_on(YieldOnce(false)), 55);
    }
}
