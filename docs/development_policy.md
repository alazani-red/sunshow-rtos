# sunshow-rtos 開発方針・基本アーキテクチャ設計書

本ドキュメントは、Rust 製組み込みリアルタイム OS **sunshow-rtos** の目的、設計哲学、コアアーキテクチャ、および初期開発ロードマップを定義します。

> [!IMPORTANT]
> **現在の開発段階（Pre-1.0 / `v0.x` 開発途上）について**：
> `sunshow-rtos` は現在 `v1.0.0` 到達前の初期開発フェーズ（Alpha）にあります。`v1.0.0` 安定版のリリースまでは、後方互換性の維持よりも安全性不変条件・最小フットプリント・アーキテクチャの洗練を優先するため、公開 API・システムコール境界・`board.toml` スキーマ・Flash 保存データ形式等に破壊的変更が入る場合があります。また、第三者セキュリティ監査や長期フィールド実績は未完了であるため、商用量産・ミッションクリティカル／安全クリティカル用途への適用にあたっては十分な独自検証が必要です。

---

## 1. プロジェクトの目的と設計哲学

### 1.1 ビジョン
**「軽量・堅牢・開発が楽しい」** 汎用組み込みリアルタイム OS（RTOS）を構築する。

### 1.2 背景と解決したい課題
ネットワークに接続される IoT デバイスや制御機器においてセキュリティと長期信頼性の重要度が増す一方、AI によるコード生成が普及した現代では、C 言語特有の微細なメモリ破壊・データ競合・未定義動作を人間がレビュー・保守し続けることに限界が見え始めています。

一方で、現在の Rust 組み込みエコシステムには以下のギャップ（ミッシングピース）が存在します。
- **ベアメタル非同期ランタイム系**：軽量で記述しやすい反面、実態は単一アプリ向けライブラリであり、OS としてのタスク保護・障害封じ込め・セキュリティ境界や、大規模開発を支える体系的なサブシステム基盤を持たない。
- **高セキュリティ特化マイクロカーネル系**：厳格な隔離を持つ反面、制約やオーバーヘッドが大きく、小容量マイコンから高機能 IoT マイコンまで軽快・汎用に使える柔軟性に欠ける。

**sunshow-rtos** は、本格的な汎用組み込み RTOS に求められる高い汎用性・スケーラビリティ・拡張性を備えつつ、Rust のコンパイル時安全性と極小の実行時カーネル統治を組み合わせた **次世代の汎用組み込みリアルタイム OS** となることを目指します。

### 1.3 OS としての 3 つの本質的責務
単なるベアメタル用ライブラリではなく「オペレーティングシステム」として、最小構成から一貫して以下の責務を担います。
1. **ハードウェア資源の抽象化（Abstraction）**：マイコンごとのレジスタや割り込みの差異を隠蔽し、時間・タスク・デバイス・通信路の一貫したモデルを提供する。
2. **計算機資源の多重化と調停（Multiplexing & Arbitration）**：CPU 時間、メモリ、共有バス（UART / SPI / I2C 等）、電力を優先度と秩序に従って配分・調停する。
3. **保護・隔離とシステム全体の統治（Protection & Governance）**：一部のタスクの遅延・バグ・異常がシステム全体を道連れにしないよう、時間的・空間的に保護し、異常時に安全側へ制御する。

---

## 2. ターゲット範囲とフットプリント目標

### 2.1 最小フットプリント目標（極小カーネル構成）
- **ROM（Flash）**：最小カーネル構成で **6〜8 KB 以下**
- **RAM**：最小カーネル構成で **1〜2 KB 以下**
- 最適化方針：`#![no_std]`、`opt-level = "z"`、Fat LTO、Cargo feature 分割、および `core::fmt`（重い文字列フォーマット処理）の排除により、未使用機能がバイナリに一切残らない設計を徹底する。

`cargo xtask size`（`cargo xtask verify` でも実行）は、ARM の最小構成に ROM 8 KiB、静的 RAM 2 KiB の上限を適用する。
対象は従来の `minimal_fw`（M0+ / M4F、Shell なし）と、`kernel_cell_fw`（M0+、通常版・特権限定版）。Shell・MPU 付き構成とサンプルアプリは参考値とする。

`kernel_cell_fw` は制御と Idle の 2 タスク（各 256 B）、タイマー 1 枠、周期 tick による 2 tick の非同期待機を共通条件にする。
障害隔離キューを持たない `PrivilegedKernelCell` の静的 RAM が `KernelCell` 未満であることも検査する。
M0+ は既存の最小計測と同じ F401RE のリンク設定を使い、ARMv6-M 向けに生成したコードを比較する。
計測対象はリンク済み ELF の ROM（text + data）と静的 RAM（data + bss）で、実行時のスタック最大使用量は含まない。

### 2.2 対応マイコンのスケーラビリティ
| クラス | 代表ターゲット | CPU アーキテクチャ | 主な役割・検証内容 |
| :--- | :--- | :--- | :--- |
| **最小基準ライン** | 小型 Cortex-M0+ 相当 | ARMv6-M (`thumbv6m-none-eabi`) | 最小 ROM/RAM サイズ監視、CAS 命令非依存の検証 |
| **8-bit 極小マイコン** | **ATmega4809 Curiosity Nano** | AVR (`megaAVR 0-series`, 48KB Flash / 6KB RAM) | ソフトウェア・スタックカナリア、ADC/EEPROM、`probe_mailbox` 診断検証 |
| **標準ターゲット** | **NUCLEO-F401RE** (STM32F401RE) | ARMv7E-M (Cortex-M4, 512KB Flash / 96KB RAM) | 第1実機ブリングアップ、基本ドライバ・Shell 実証 |
| **高機能 IoT / 制御** | **NUCLEO-U5A5ZJ-Q** (STM32U5A5) | ARMv8-M Mainline (Cortex-M33, 4MB Flash / 2.5MB RAM) | MPU タスク隔離、ネットワーク通信・リアルタイム制御等の実践運用 |

---

## 3. カーネル・アーキテクチャ方針

### 3.1 ハイブリッド実行モデル（極小プリエンプティブ・カーネル ＋ タスク内 `async`）
OS の最下層には常に **極小の優先度付きプリエンプティブ・カーネル** が常駐し、各タスク（スレッド）の内部で軽量な **`async/await` Executor** をネイティブに動かせるハイブリッド構成を採用します。

```mermaid
flowchart TD
    subgraph HW["ハードウェア / CPU (ARM Cortex-M0+ / M4 / M33, 将来 RISC-V)"]
        ISR["ハードウェア割り込み (ISR: Timer / DMA / UART / GPIO)"]
        MPU["MPU / スタック境界保護 (PSPLIM 等)"]
    end

    subgraph Kernel["sunshow-rtos 極小プリエンプティブ・カーネル"]
        Sched["優先度付きスケジューラ (PendSV / Time Slice)"]
        IPC["統合同期プリミティブ (Channel / Mutex / Signal / Timer)"]
        Fault["フォルト統治 & 論理タスク Watchdog"]
    end

    subgraph Tasks["タスク層 (Thread モード / 個別 PSP スタック)"]
        T1["高優先度制御タスク (特権 / ハードリアルタイム制御)"]
        T2["通信・I/O タスク (タスク内 async Executor で多数の非同期処理を省RAM相乗り / 選択的MPU隔離可)"]
        T3["低優先度ワーカータスク (暗号計算・OTA検証等のブロッキング処理 / 選択的MPU隔離可)"]
    end

    ISR --> Sched
    ISR --> IPC
    MPU --- Fault
    Sched --> T1
    Sched --> T2
    Sched --> T3
    T1 <--> IPC
    T2 <--> IPC
    T3 <--> IPC
```

- **優先度とリアルタイム性の保証**：低優先度タスクで重い同期計算（暗号処理や Flash 書込等）が走っていても、高優先度の制御タスクや中優先度の `async` I/O タスクが確実にプリエンプトして実行される。
- **統合プリエンプティブ実行ランタイム（`KernelRuntime` / `KernelCell`）**：`SysTick`・Lazy FPU Stacking 対応 `PendSV`（`EXC_RETURN.FType` に応じた `S16..S31` オンデマンド退避・復元）・4 引数 `SVCall` システムコール・ハードウェアフォルト精密分類＆封じ込め（`MemManage` / `BusFault` / `PSPLIM` `UsageFault`）を `sunshow-kernel` の標準ランタイムおよび `define_preemptive_kernel_boot!` マクロに一元化し、アプリケーション層での低レベル例外配線を不要にする。
- **省 RAM な並行 I/O**：モデム通信、タイマ待機、複数センサ監視などの I/O 待ち処理は、1 つのタスク内の `async` Executor に相乗りさせることで、スレッドスタックの乱立を防ぎ RAM を最小化する。
- **統合同期プリミティブと優先度継承（`TaskWakeBinding` / `WaitQueue` 連動）**：
  - 優先度順起床（同優先度は FIFO）・`Future` 途中キャンセル時のバトンパス（Cancellation Safety）・ウェイタ満杯時の最低優先度 Spurious Wake 退去（Lost-Wakeup ゼロ保証）を備えた共通 `WaitQueue` を基盤とする。
  - 双方向バックプレッシャ（`send().await` / `recv().await`）対応の `AsyncChannel`、マルチウェイタ `AsyncSignal`、および OS スケジューラの優先度継承（Priority Inheritance：`base_priority` と実効 `priority` の自動昇格・復元、フォルト停止タスクからの `force_unlock_faulted_task` 救出）と直結した `PriorityMutex` により、優先度逆転（Priority Inversion）を防止しつつ共有バスや状態を型安全に調停する。
- **非同期タイマとハードウェア連動 Tickless Idle 省電力制御**：カーネル時刻と統合された `no-alloc` `TimerTable` により、同一タスク内での複数並行 `delay_ticks` / 定周期 `sleep_until` / 任意の非同期処理へのデッドライン付与 `with_timeout` を提供し、スレッドスリープと非同期タイマ双方から次の最短起床残りティック数（`next_wake_ticks`）を算出する。さらに `TicklessClock` 抽象および Cortex-M 24-bit `SysTickTickless`（サブティック端数補償・`ICSR.PENDSTCLR` 二重加算防止付き）と連動した `KernelCell::step_tickless_idle`（`Arch::wait_for_interrupt_in_critical` によるクリティカル内原子的スリープ＋アンマスク後の `pend_context_switch` 実行）により、不要な周期割り込みを動的抑制して `WFI` 省電力滞在時間を最大化する。
- **ゼロスピン割り込み駆動 HAL と優先度継承付き共有バス調停**：`sunshow-hal`（`embedded-hal` v1.0 / `embedded-hal-async` セマンティクス互換の同期・非同期 UART / SPI / I2C / EXTI エッジ待機 / `AdcOneShot`・`NonBlockingAdc` / `ByteEeprom` / `HardwareWatchdog` / `ResetController`・`ResetReason`）と `sunshow-subsys::io`（TX 空き割り込み自動マスク付き `InterruptUartPipe` / `AsyncUartPort`、エラー時 CS 自動デアサート保証＆優先度継承付きの `SharedSpiDevice` / `SharedI2cBus`）、起動診断 `BootDiagnostics`（`diag` / `probe_mailbox` 統合）、およびデバッグプローブ経由のアーキテクチャ中立な診断メールボックス（`sunshow-subsys::probe_mailbox`）を組み合わせ、ビジーポーリングを排した並行デバイス I/O と MCU 非依存ドライバ（`sunshow-drivers` の I2C 温度センサ / JEDEC SPI NOR Flash / セルラーモデム等）を実現する。
- **`no-alloc` 非同期コンビネータと統一タスクランナ**：`select2` / `join2`（`Either`）と `TaskWakeBinding::step_or_wait` / `block_on` により、特権・非特権（`syscall`）・`PrivilegedKernelCell` の違いを意識せず 1 タスク内で複数イベント（受信・通知・タイムアウト）を多重待機できる。また `MAX_TIMERS = 0` のゼロタイマ構成を公式最適化し、`advance_ticks`・`step_tickless_idle_with` でのタイマ走査を完全スキップする。
- **非 PSPLIM 向け O(1) ソフトウェア・スタックカナリア監視**：`TaskStackInit::new_painted` によりペイント済み実メモリスタックを識別し、Cortex-M0+/M4・AVR・RISC-V 等の非 PSPLIM 環境でも `save_previous` で下端 1 バイトのカナリア破壊（一過性オーバーフロー）を `O(1)` 検知する。

### 3.2 選択的 MPU メモリ隔離（段階的セキュリティ保護）
- **基本領域（ゼロコスト安全）**：安全な Rust（`unsafe` 禁止）で記述される通常の特権タスク・ドライバは、コンパイラの所有権・借用チェックによってメモリ安全性を保証し、`MPU_CTRL.PRIVDEFENA = 1` によりコンテキストスイッチ時の MPU レジスタ書き換えコストゼロで高速に動作させる。
- **隔離領域（タスク単位の動的 PMSAv8 ハードウェア境界保護）**：外部ネットワーク通信・プロトコルパーサ・外部 C ライブラリ連携など、リスクやバグの影響を封じ込めたい複数の非特権タスクに対して、**共通静的リージョン（Region `0..=3`）＋ タスク固有動的リージョン（Region `4..=7`: `PendSV` 時にエイリアスレジスタ `RBAR..RLAR_A3` で一括切替）** を割り当て、非特権タスク同士および特権カーネル間の相互隔離を保証する。
- **システムコール境界のポインタ検証（Confused Deputy 防御）**：非特権タスクが `svc #0` システムコールを発行した際、カーネルは `PSP` 例外フレーム自体および引数として渡されたポインタ・長さが呼び出し元タスク自身の MPU 許可領域内に完全に収まることを `O(1)` で事前検証し、カーネルを踏み台にした特権メモリ改ざんを遮断する。

---

## 4. レイヤ分離・クリーンアーキテクチャ原則とエコシステム活用方針

### 4.1 責務の分離（SoC）とクリーンアーキテクチャの厳守
本プロジェクトのすべてのクレートおよびアプリケーションは、**責務の分離**と**クリーンアーキテクチャ（依存性逆転の原則：DIP）**に従います。

1. **依存の方向（内向き単方向）**：
   - 具象（MCU レジスタ、物理ピン、ボード配線、外部モデム IC、CLI 入出力）が抽象（ポート／トレイト、ドメインモデル、ユースケース）に依存し、逆方向の依存は一切持ちません。
2. **汎用基盤と製品固有アプリの厳格な境界**：
   - **汎用 OS 基盤層**：カーネル（`sunshow-kernel`）、アーキテクチャ抽象（`sunshow-arch`）、HAL 抽象（`sunshow-hal`）、標準サブシステム（`sunshow-subsys`）、設定生成器（`sunshow-config`）、汎用 MCU ドライバ（`sunshow-stm32f4`, `sunshow-stm32u5` 等）、汎用外部デバイスドライバ（`sunshow-drivers` 等）、および汎用評価ボード定義（`boards/nucleo_*` 等）は、特定の個別製品の知識を一切持ちません。
   - **製品固有アプリケーション層**：カスタム基板定義や製品特有の業務ロジックは独立したアプリパッケージ内に閉じ込め、内部も `domain`（業務ルール）→ `usecase`（抽象ポート駆動）→ `adapter`（極性変換・Shell/通信アダプタ）→ `bootstrap`（Composition Root：具象ドライバ結線と OS 起動）に分離します。
3. **暗黙的グローバル状態結合の排除**：
   - レイヤ間のやり取りにグローバル `static` 変数の裏口共有を使わず、コンテキスト注入（DI）または明示的チャネルで接続します。

### 4.2 独自実装領域とゼロ外部依存・標準互換方針
- **コアワークスペース完全ゼロ外部依存（Zero External Crate Dependencies）**：
  - カーネル（`sunshow-kernel`）、アーキテクチャ層（`sunshow-arch`）、HAL 抽象（`sunshow-hal`）、標準サブシステム（`sunshow-subsys`）、MCU ドライバ（`sunshow-stm32f4`, `sunshow-stm32u5`, `sunshow-mps2`）、外部デバイスドライバ（`sunshow-drivers`）、および設定コード生成器（`sunshow-config`）まで、すべて外部サードパーティクレート依存ゼロ（Rust 標準の `core` / ビルド時の `std` のみ）で完結させる。これによりサプライチェーンリスクを排除し、完全オフライン環境での 100% 決定論的ビルドを保証する。
- **標準 HAL セマンティクス互換**：
  - `sunshow-hal` の同期・非同期トレイト（GPIO, UART, `SpiBus` / `SpiDevice` / `AsyncSpiDevice`, `I2cBus` / `AsyncI2cBus`, `NorFlash` / `AsyncNorFlash`）は `embedded-hal` v1.0 / `embedded-hal-async` v1.0 の責務分離モデル（バスと CS 所有デバイスの分離等）に準拠し、アプリケーション層での外部ドライバ連携やアダプタ実装を容易にする。
- **CPU アーキテクチャ分離（`Arch` トレイト）**：
  - コンテキストスイッチ、割り込みマスク、MPU 設定、省電力待機命令、ARMv6-M 互換アトミック操作、スタック水位カナリア走査を `Arch` トレイト背後に完全分離する。
  - **ARM Cortex-M（v6-M / v7E-M / v8-M Mainline）** と **ホスト PC テスト環境（Linux `std`）** を標準サポートし、将来的に **RISC-V（RV32 等）** を追加できる構造を保つ。

---

## 5. ボード構成・OS 設定システム（TOML ＋ Overlay 型安全コード生成）

階層的なハードウェア定義・機能構成・差分 Overlay による高い再利用性と、Rust の型安全性・可読性を単一の仕組みで両立します。

- **統一 TOML スキーマと Overlay 合成**：
  - ベースボード定義（`board.toml`）、機能単位の差分上書き（`*.overlay.toml`）、OS パラメータ設定を TOML 形式で統一記述・マージ可能にする。
  - 外部の C プリプロセッサ、`dtc`、および外部 TOML パーサクレートにさえ依存せず、ゼロ依存の純粋な Rust ビルドパイプライン（`sunshow-config`）で完結させる。
- **ビルド時バリデーションと型安全コード生成**：
  - ビルド時に GPIO（Push-Pull / Open-Drain / Input / EXTI エッジ）・UART（バッファ容量・IRQn 関連定数付き）・SPI（モード `0..=3`・周波数・CS 所有権）・I2C（オープンドレイン AF 型自動強制）・カーネル設定（`max_timers` / `tickless_idle`）・Watchdog 設定（`hw_timeout_ms` 等）・Flash パーティション定義（`[partition.<name>]` のストレージ空間別アドレス重複検査および内蔵 Flash 容量超過検査）の整合性、Alternate Function 範囲、ならびに `status = "disabled"` によるピン／パーティション解放・再割当を検証し、分かりやすい日本語エラーメッセージを出力する。
  - 検証結果から **IDE（`rust-analyzer`）の補完が 100% 効く型安全な Rust 構造体（`BoardResources`、`partitions` 定数モジュール等）** および `.uninit` 分離済みリンカスクリプト（`memory.x` / `sunshow_link.x`）を自動生成する。下層の HAL API 自体もピンごとの所有権ムーブにより二重使用をコンパイル時に防止する。

---

## 6. メモリ管理方針

高信頼組み込みシステムの基本である **「デフォルトはヒープ 0 バイト」** 原則を採用します。

1. **原則完全 `no-alloc`（静的メモリ確保）**：
   - デフォルト構成ではヒープアロケータを一切リンクしない（ヒープサイズ = 0）。
   - タスク、スタック、チャネル（Const Generics 活用）、ドライバ実体はすべてリンク時に静的 RAM へ配置し、ビルド時点で RAM 消費量を確定させる。
2. **固定長メモリプール（Memory Slab / Pool）**：
   - 通信パケットなど動的なバッファ貸し借りが必要な箇所は、`MaybeUninit<T>` ＋ 単方向フリーリスト方式による固定長ブロックプール（`FixedSlab`）を基本とし、`.bss` 配置（非 `Copy` 型・`Drop` 対応）と長期稼働時の断片化ゼロ・ループ探索なしの真の `O(1)` 決定論的確保・解放を保証する。
3. **オプションの制限付きヒープ（`alloc`）**：
   - 大容量マイコン（STM32U5A 等）で TLS や外部クレートを利用する場合に限り、TOML 設定および Cargo feature によって上限サイズ付きヒープ（将来的にサブシステム別アリーナ分離を含む）を有効化可能にする。

---

## 7. 堅牢性・障害封じ込め・ウォッチドッグ方針

### 7.1 コーディング原則
- カーネルおよびドライバ内部では `panic!`（`unwrap()` / `expect()` / 境界外添字アクセス）を原則禁止し、すべてのエラーを `Result<T, Error>` で型安全に扱う。
- `unsafe` コードはアーキテクチャ境界・レジスタ操作・カーネル同期コアの最小限のモジュールに局所化し、安全不変条件（SAFETY コメント）を明記する。

### 7.2 クラッシュ（Fault / スタック溢れ / `panic!`）時の段階的制御
- **MPU 隔離タスク（非特権）での異常**：
  - `MemManage`、`BusFault`、スタック上限例外（ARMv8-M `PSPLIM` `STKOF` および `PendSV` 退避時 `stack_limit` 監視）、`UsageFault`、または不正 `PSP` での `SVCall` をカーネルが `CFSR` / `MMFAR` / `BFAR` から精密分類して捕捉し、他タスクのメモリ破壊を防ぐ。
  - 破棄タスク宛ての保留 Lazy FPU 保存（`SCB->FPCCR.LSPACT`）をキャンセルした上で当該タスクのみを `Faulted`（停止）状態へ遷移させ、**他の制御タスク等は無停止で継続**する（監視タスクからの初期スタック再構築・再起動を可能にする）。
- **特権タスク／カーネル層（または MPU なし小型機）での異常**：
  - 割り込みを遮断し、アプリケーション登録の **緊急フェイルセーフフック（アクチュエータ出力等の安全側 OFF 処理）** を即座に実行する。
  - `core::fmt` を使わず **数バイトのバイナリクラッシュレコード（タスク ID・Fault 種別・PC アドレス等）** を `.uninit` RAM 等へ保存した上でクリーンリセットを行い、再起動後に原因を回収可能にする（極小構成では即時リセット＋最小コード記録に縮退可能）。

整数レジスタ退避で特権タスクだけを動かす場合は、構成時に `PrivilegedKernelCell`（`KernelCell<A, M, T, ()>` の型エイリアス）を選べる。通常の `KernelCell` と同じ公開 API（`TaskWakeBinding`・`PriorityMutex`・`DelayFuture`・`step_tickless_idle`・`collect_diagnostics`）を共用しつつ、障害隔離キュー（`FaultInbox`）を確保しないことで RAM を削減し、非特権登録は `MemoryAccessDenied` で拒否する。下限違反では次タスクを選ばずに `fn(TaskId) -> !` を呼ぶ。割り込み停止・安全出力・最小記録とリセットはフックが担う。退避後の検査は既に起きたメモリ破壊を防げない。隔離、システムコール、詳細記録が必要なら従来のハンドルを使う。

### 7.3 ハング（固まり・デッドロック）に対する 3 段防御
1. **プリエンプション＆タイムスライス**：低・中優先度タスクが無限ループに陥っても、高優先度タスクおよび同優先度の他タスクの実行を阻害しない。
2. **論理タスクウォッチドッグ（Task Watchdog）**：各重要タスクのハートビートをカーネルが監視し、応答停止タスクを特定・記録した上で、隔離タスクの再起動またはフェイルセーフ経由の計画リセットを実行する。
3. **ハードウェア独立ウォッチドッグ（IWDG）階層連携**：`TaskWatchdog::supervise_with_hw` を介して、全監視対象タスクが健全な場合のみ物理 `HardwareWatchdog`（STM32F4 `F4Iwdg` / STM32U5 `U5Iwdg` 等）をフィードし、ハング検知時やカーネル自身の応答不能時に最終防衛線として物理リセットを保証する。

---

## 8. 不揮発ストレージ・電源断保護・OTA ファームウェア更新方針

長期フィールド運用される組み込み機器において必須となる「設定・監査ログの電源断安全な永続化」と「文鎮化（Brick）を起こさない安全なファームウェア更新」を、`#![no_std]`・完全 `no-alloc`・`panic!`-free で提供します。

1. **パーティション境界のハード保護（`NorFlash` / `AsyncNorFlash` & `FlashPartition`）**：
   - 物理 Flash（内蔵 Flash や `JedecFlashVolume` 経由の 256B ページ境界自動分割付き外部 SPI NOR Flash）を `FlashPartition` でスライス化し、境界外アクセスや非セクタ整列消去・非粒度整列書込を実行時にも `Err(HalError::InvalidConfig)` で遮断して隣接パーティション破壊を防止する。
2. **省 ROM ストリーミング整合性検証（`Crc32Hasher` / `crc32_ieee`）**：
   - 1,024 B の 256 エントリ表の代わりに **わずか 64 B ROM の 16 エントリ（4-bit ニブル）テーブル方式** による IEEE 802.3 CRC-32 を採用し、最小フットプリントを犠牲にせず全ストレージレコードと OTA イメージの整合性を検証する。
3. **16B ECC 内蔵 Flash 完全互換・電源断安全な KV ストア（`NvsStore`）と循環リングログ（`FlashRingLog`）**：
   - すべてのセクタヘッダとレコードを **16 バイト（128-bit）境界** に整列させ、**消去なしの同一 16B ブロック二重書きを一切行わない** 構造とすることで、1B 粒度の SPI NOR Flash から STM32U5 等の 128-bit ECC 内蔵 Flash までそのまま動作させる。
   - **ペイロード先行書き込み → CRC-32 付きヘッダ最終コミット**、および予備（Spare）セクタへの全有効キー退避完了後に `retired_gen` 付き新セクタヘッダをコミットしてから旧セクタを消去する **電源断安全ガベージコレクション（コンパクション）** により、書き込み・GC 中の任意時点で電源が遮断されても旧正常値が 100% 保全される。
   - `FlashRingLog`（Zephyr `FCB` 相当）により、クラッシュ履歴やイベント監査ログを通しシーケンス番号＋CRC-32 付きで循環追記し、満杯時は最古セクタのみを自動ローテーションする。
4. **文鎮化ゼロの OTA スロット管理・署名検証フック・ブートローダ遷移（`OtaSlotManager` / `validate_boot_vector_table`）**：
   - アンチロールバック（旧版ダウングレード開始前拒否）、任意チャンク長のストリーミング書き込み＆オンデマンドセクタ消去、**物理 Flash からの 64B チャンク実読み出し（Read-back）CRC-32 全検証**、およびヒープ不要でハードウェア暗号器や非対称署名検証を差し込める **`OtaSignatureVerifier` ストリーミング署名検証フック（`finish_and_mark_pending_signed` / `evaluate_boot_target_with_auth`）** を備える。
   - スロット末尾 64B を 4 つの独立した 16B 単調追記トレーラブロック（`PendingTestBoot` → `TestBootInProgress` → `Confirmed` / `Rejected`）で構成し、テスト起動した新ファームウェアがセルフテスト完了（`confirm_running_image`）前にクラッシュまたは IWDG リセットを起こした場合、次回起動時の `evaluate_boot_target` が自動的に `Rejected` を記録してプライマリ安定版へロールバックする。さらに `sunshow-arch::cortex_m` の `validate_boot_vector_table` / `relocate_vtor_and_jump` と `sunshow-config` の `boot_partition` 再配置により、安全なスロット間 `VTOR` ジャンプを提供する。

---

## 9. 開発体験（DX）・観測基盤・開発環境

- **ロギング・対話シェル・ランタイム可観測性（`ps` 診断）**：
  - 実機運用・対話テストに直結する **軽量構造化 UART ログ（`write_log`）＋ コンテキスト注入（DI）対応の組み込み `InteractiveShell`（`LineEditor` 行編集付き）** を標準提供し、不要構成ではゼロオーバーヘッドで切り離し可能にする。
  - タスクスタック初期化時のカナリアペイント（`0xA5A5_A5A5`）走査と退避最小 `PSP` 追跡を組み合わせた **タスク別スタック・ハイウォーターマーク（最大スタック消費量）計測**、および FPU 不要の **CPU 実稼働率（パーミル）・Tickless 抑制ティック統計（`KernelDiagSummary` / `write_kernel_diagnostics`）** を標準提供し、シリアルシェルの `ps` コマンド等から `core::fmt` 不使用・ゼロアロケーションで即座に観測可能にする。
- **統合ワークフロー（`cargo xtask`）**：
  - 一括検証（`verify`）、**リンク済み ELF の ROM/RAM サイズ自動計測・上限チェック（`size`）**、Cortex-M0+ / M4F / M33 クロスターゲット検査（`check-embedded`）、QEMU Cortex-M33 自動 E2E フォルト復旧検証（`test-qemu` / `run-qemu`）、および実機ビルド・ST-LINK 書き込み（`build-f446re` / `flash-f446re`）を `cargo xtask` サブコマンドに一元化する。
- **開発環境（DevContainer ＋ ホストネイティブ両対応）**：
  - クロスターゲット（`thumbv6m` / `thumbv7em` / `thumbv8m.main` / `riscv32imc`）、QEMU、ARM GNU `binutils`、OpenOCD / ST-LINK ツール一式を同梱した **DevContainer** を標準提供しつつ、ホストネイティブ環境でも同一コマンドで開発・検証ができる構成とする。

---

## 10. バージョン管理・Git 運用ルール

採番・リリース管理・リポジトリ整理を一貫した基準で行います。

### 10.1 バージョン表記と採番規則（`MAJOR.MINOR.PATCH+BUILD`）
バージョンは SemVer 互換の **`MAJOR.MINOR.PATCH+BUILD`** 形式で管理します。OS コア（ワークスペース共通クレート）と、その上で構築される各ターゲット向けファームウェア成果物は独立に採番可能とし、共通コードの変更時は各対象への影響に応じて採番を判断します。

| 項目 | 採番条件 | リセット規則 |
| :--- | :--- | :--- |
| **`MAJOR`** | 主に後方互換性を損なう変更（公開カーネル／ドライバ API、設定スキーマ、保存データ形式等への破壊的変更）で上げます。**更新の最終判断はユーザーが行います。** | `MINOR`・`PATCH`・`BUILD` をすべて `0` に戻す |
| **`MINOR`** | 後方互換性を維持した機能追加を行った場合に上げます。 | `PATCH`・`BUILD` を `0` に戻す |
| **`PATCH`** | 後方互換性を維持した不具合修正、安定性・性能改善を行った場合に上げます。 | `BUILD` を `0` に戻す（新しい版の最初の成果物は `+0`） |
| **`BUILD`** | `MAJOR`・`MINOR`・`PATCH` が同一の版で、**実機書き込み用または配布用の新しいビルド成果物を区別して発行する場合に限り** `1` 増やします（例：`0.9.1+12` → `0.9.1+13`、パッチ更新時は `0.9.2+0`）。 | — |

- **Pre-1.0（`0.y.z`：`MAJOR = 0`）開発途上期間の特則**：SemVer の慣例に従い、`v1.0.0` に到達するまでの初期開発期間（`0.y.z`）では `MAJOR` を `0` に据え置いたまま、公開 API・設定スキーマ・保存形式の破壊的変更を伴う設計改善を行う場合があります（機能追加や破壊的変更を含む節目の更新では `MINOR` を上げ、`v1.0.0` への昇格は API 安定化・信頼性検証を経てユーザーが最終判断します）。

### 10.2 通常ビルドと採番操作の分離（副作用の防止）
- **日常のビルド・テスト・サイズ計測（デフォルトで副作用なし）**：
  - 通常のコンパイル確認（`cargo check` / `cargo build`）、単体テスト（`cargo test`）、サイズ監視（`cargo xtask` の検証系コマンド）では、**バージョン定義の書き換えや `BUILD` 番号の自動インクリメントといった作業ツリーへの副作用を一切発生させません**。
- **明示的な採番とリリースタグ**：
  - バージョンや `BUILD` 番号の更新は、明示的な採番操作（`cargo xtask bump`）でのみ行います。
  - 正式リリース時は、検証が完了したコミットに対して `vMAJOR.MINOR.PATCH` タグを付与します。

### 10.3 Git リポジトリ管理・ディレクトリ配置規約
1. **リポジトリ単体での再現性完結**：
   - 外部のツールチェーンや Git 管理外のコードに対する直接書き換え（野良修正）を禁止し、ボード差分や設定変更はすべて本リポジトリ内の設定（TOML / Overlay 等）およびコードとして Git 管理下に置きます。
2. **ディレクトリ整理ルール**：
   - `docs/`：設計書、仕様書、調査レポート、検証結果の解説などのマークダウン文書はすべて `docs/` 配下に保管します。
   - `logs/`：テスト実行ログ、シリアル通信ログ、計測生データ等は `logs/` 配下に出力し、原則 `.gitignore` でローカル保持とします（共有用に整理済みのログのみ例外として追跡し、プロジェクトルートにログを放置しない）。
   - **秘密情報の厳格な除外**：秘密鍵や `.env` 等の機密情報はコミットせず、必要な場合はテンプレートファイルのみを Git 追跡対象とします。
3. **コミットメッセージ形式**：
   - `feat:`、`fix(<scope>):`、`docs:`、`refactor:`、`test:`、`release:` などのプレフィックスを用いた明確な日本語コミットメッセージで変更意図を記録します。
4. **ブランチ運用・統治原則**：
   - OS 共通クレート（`sunshow-arch` / `sunshow-kernel` / `sunshow-hal` / `sunshow-subsys` / `sunshow-journal` / `sunshow-drivers` / `sunshow-config`）の変更および `VERSION` の採番は `dev` → `main` の統合フローで管理する。
   - ターゲット別作業ブランチ（`port/*`）には原則として当該ターゲット固有の移植・検証変更のみを配置し、汎用機能の長期滞留や逆転を避ける。

---

## 11. 開発ロードマップと到達フェーズ

```mermaid
flowchart LR
    P1["Phase 1: ハイブリッドカーネル・統合同期・最小サイズ監視 (完了)"] --> P2["Phase 2: Cortex-M4/M33 ドライバ・非同期I/O・Tickless省電力 (完了)"]
    P2 --> P3["Phase 3: 動的PMSAv8 MPU隔離・電源断安全NVS/OTA・ps診断 (完了)"]
    P3 --> P4["Phase 4: RISC-V ポート・非対称暗号署名検証・DMA拡張 (今後)"]
```

1. **Phase 1：基盤構築・ハイブリッドカーネル・統合同期プリミティブ（実装完了）**
   - Cargo ワークスペース・DevContainer・`cargo xtask`・Out-of-Tree スターターテンプレートの整備
   - `Arch` トレイト抽象、ホスト PC（`std`）テストポートおよび Cortex-M（v6-M / v7E-M / v8-M）ポート
   - プリエンプティブ・スケジューラ ＋ タスク内 `async` Executor ＋ 優先度順・キャンセル安全 `WaitQueue` / 双方向 `AsyncChannel` / `AsyncSignal` / 優先度継承 `PriorityMutex` / 非同期 `TimerTable` / `O(1)` `FixedSlab`
   - ゼロ依存 TOML ＋ Overlay 設定バリデータ（GPIO / UART / SPI / I2C / Watchdog / Flash パーティション / OTA スロット `memory.x` 再配置 / MSP スタック余白リンカ `ASSERT`）＆型安全コード生成器
   - 最小カーネル構成 ROM `<= 8.0 KB` / RAM `<= 2.0 KB` ARM 実機 ELF 自動サイズ監視の確立（Cortex-M0+ `thumbv6m` 実測 ROM `5.49 KB [5,620 B]` / RAM `0.71 KB [728 B]`）
2. **Phase 2：Cortex-M ドライバ・ゼロスピン非同期 I/O・Tickless 省電力（実装完了）**
   - 起床競合フリー＆サブティック端数補償付き `SysTickTickless` とカーネル `step_tickless_idle` 省電力待機
   - ゼロスピン割り込み駆動 `InterruptUartPipe` / `AsyncUartPort`、`InterruptEdgePin`（EXTI）、優先度継承＆CS 自動復帰保証付き `SharedSpiDevice` / `SharedI2cBus`
   - STM32F4 / STM32U5 レジスタレベル GPIO・EXTI・UART・SPI・I2C・IWDG・内蔵 `NorFlash`（U5 128-bit ECC Quad-Word / F4 セクタ）ドライバ、および汎用外部デバイスドライバ（セルラーモデム電源シーケンサ、LM75 温度センサ、協調イールド＆256B ページ境界分割付き JEDEC SPI NOR Flash）
3. **Phase 3：ハードウェア保護境界・電源断安全ストレージ・OTA 更新・可観測性（実装完了）**
   - 複数タスク間動的 PMSAv8 MPU リージョン切替、`PSPLIM` スタック下限保護、`BASEPRI` ゼロ遅延割り込み階層、非特権システムコール IPC（`TypedIpcChannel` / `TypedIpcSignal` / 非同期タイマ）、Lazy FPU コンテキスト退避、`SVCall` Confused Deputy ポインタ境界検証、および QEMU Cortex-M33 自動 E2E フォルト封じ込め・再起動実証
   - `TaskWatchdog` と物理 `HardwareWatchdog`（IWDG）の階層連動監視、CRC-32 付き `.uninit` `CrashRecord`、およびカナリア走査スタック水位・CPU 稼働率 `ps` 診断
   - 省 ROM 64B ニブルテーブル CRC-32、16B ECC Flash 互換の電源断安全 `NvsStore` ＆ `FlashRingLog`、および `OtaSignatureVerifier` 署名検証フック・テストブート・自動ロールバック・`VTOR` ブート遷移対応 `OtaSlotManager`
4. **Phase 4：マルチアーキテクチャ・ハードウェア暗号ドライバ・DMA 拡張（今後の展望）**
   - RISC-V（`riscv32imc` / PMP メモリ保護）アーキテクチャポートの追加
   - `OtaSignatureVerifier` に対する STM32U5 ハードウェア `PKA` / `HASH`（ECDSA P-256 / SHA-256）具象アダプタ実装
   - DMA リングバッファと `AsyncSerialRead` / `AsyncSpiDevice` のゼロコピー統合
