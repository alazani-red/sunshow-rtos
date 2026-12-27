# 特権タスク専用カーネル

制御タスクと Idle タスクを周期 tick で動かすなど、すべてのタスクを信頼できる小規模なシステム向けに `PrivilegedKernelCell` を用意している。アプリケーションの起動コードでカーネルの型を選ぶ。既存の `KernelCell` がボードの `mpu_enabled` や Cargo の feature によって自動で切り替わることはない。

| 機能 | `KernelCell` | `PrivilegedKernelCell` |
| --- | --- | --- |
| 優先度、同優先度の順番交代、休眠・起床 | 共通のスケジューラ | 共通のスケジューラ |
| タスク登録 | 特権・非特権 | 特権のみ |
| 周期 tick | タスクと非同期タイマーの期限を判定 | タスクの期限と切替要否を判定 |
| カーネルの非同期タイマー表・隔離通知キュー | あり | なし |
| 切替時のスタック下限違反 | 非特権タスクを隔離、特権タスクは致命停止 | 違反タスクの ID を停止フックに通知 |

タスク間のメモリ保護、非特権タスクの個別復旧、システムコール、`delay_ticks` などの非同期タイマー、Tickless Idle、FPU 拡張フレームの退避が必要な場合は通常版と対応するアーキテクチャ機能を選ぶ。

## 組み込み方

1. アーキテクチャ型 `A` とタスク数の上限を指定し、`PrivilegedKernelCell::<A, 2>::new()` で静的に初期化する。Idle も 1 枠使う。通常版と同じ第 3 型引数 `MAX_TIMERS` も指定できるが、値にかかわらずタイマー領域は確保しない。
2. `prepare_arch_task_stack` などで専用スタックを用意し、`spawn_task` に `PrivilegeLevel::Privileged` を渡す。`Unprivileged` は枠を消費せず `KernelError::MemoryAccessDenied` を返す。待機用タスクは `spawn_idle_task` で登録する。
3. 初回は `on_context_switch(0, stop)` で実行タスクを取得する。以後は整数レジスタの退避後のスタックポインタを渡し、返った `DispatchedTask` のコンテキストを復元する。0 は退避と検査を省く初回用の予約値。実行可能なタスクがなければ `None` が返る。
4. タイマー割り込みごとに `on_tick()` を 1 回呼ぶ。`sleep_current(n)` の期限はスケジューラがタスクごとに管理する。0 を渡すと実行権を譲る。切り替えが必要なときは排他区間を抜けてから `Arch::pend_context_switch()` を呼ぶ。
5. `stop` は `fn(TaskId) -> !` として実装する。保存するスタックポインタが下限を割ると、次のタスクを選ぶ前に排他を解除して呼び出す。停止処理やリセットはアプリケーションが決める。下限の検査は切替時に行うため、先に発生したメモリ破壊は防げない。

[公開 API と登録例](../crates/sunshow-kernel/src/runtime/privileged.rs) と [通常版と共有する処理](../crates/sunshow-kernel/src/runtime/tasks.rs) を参照。非同期タイマーを将来追加する場合は、登録と合わせて期限の回収・起床処理も実装する必要がある。

## ホストでの確認

```sh
cargo test -p sunshow-kernel
cargo test -p sunshow-kernel --no-default-features
```

[回帰試験](../crates/sunshow-kernel/src/runtime/privileged_tests.rs) ではタイマー枠数を 1、4、8 と変えたときの起床期限、同優先度の切り替え、スタック下限、停止フックを呼ぶタイミング、通常版の非同期タイマー動作を確認する。
