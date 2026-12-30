# sunshow-rtos

**[English (README.md)](README.md)** | 日本語

[![CI](https://github.com/alazani-red/sunshow-rtos/actions/workflows/ci.yml/badge.svg)](https://github.com/alazani-red/sunshow-rtos/actions/workflows/ci.yml)
[![Status: Pre-1.0 (v0.x Alpha)](https://img.shields.io/badge/status-pre--1.0%20(v0.x%20alpha)-yellow.svg)](#開発ステータス)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#ライセンス)
[![Rust: 1.85+ (2024)](https://img.shields.io/badge/rust-1.85%2B%20(2024)-orange.svg)](Cargo.toml)

**軽量・堅牢・開発が楽しい** Rust 製汎用組み込みリアルタイム OS（RTOS）。

ARM Cortex-M0+ クラスの小容量マイコン（最小構成目標：ROM 6〜8 KB 以下 / RAM 1〜2 KB 以下、**ARM Cortex-M0+ 実機リンク済み ELF 実測 5,620 B [5.49 KB] ROM / 728 B [0.71 KB] RAM・外部クレート依存ゼロ**）から、NUCLEO-F401RE / F446RE（Cortex-M4F）、NUCLEO-U5A5ZJ-Q / STM32U5A5（Cortex-M33F、タスク別動的 MPU 隔離・IoT 通信・リアルタイム制御）まで単一の設計思想でスケールします。

設計方針とアーキテクチャの詳細は [docs/development_policy.md](docs/development_policy.md) を参照してください。

---

## 開発ステータス

> [!WARNING]
> **開発途上（Pre-1.0 / `v0.x` Alpha）— バージョン 1.0 未到達**
>
> `sunshow-rtos` は現在 `v1.0.0` に到達していない**初期開発段階（`v0.x`）**にあります。ご利用・ご検討にあたってはあらかじめ以下の点にご留意ください。
> - **破壊的変更の可能性（API・仕様の未固定）**：`v1.0.0` 到達までは設計の洗練と機能拡充を優先するため、カーネル／ドライバの公開 API、HAL トレイト、`SVCall` 境界、`board.toml` 設定スキーマ、および Flash ストレージ／OTA メタデータ形式に**後方互換性のない破壊的変更**が予告なく入る可能性があります。
> - **量産・高信頼用途に関する注意喚起**：ホスト単体テスト、QEMU Cortex-M33 ハードウェアフォルト注入 E2E テスト、および NUCLEO 実機検証を継続していますが、現時点では**第三者機関によるセキュリティ監査、機能安全認証、および長期フィールド稼働実績は完了していません**。評価・試作・技術検証・コントリビュートは大歓迎ですが、商用量産製品やミッションクリティカル／安全クリティカルな機器へのそのままの本番投入は推奨しておらず、採用する場合は利用者自身の責任において十分な独自検証を行ってください。

---

## 主な特徴

- [ATmega4809 の UPDI 診断シェル](docs/avr_updi_shell.md) — PICkit 4 と 108 B の共有 SRAM で稼働中の機器を診断する。専用 UART は不要。`app.overlay.toml` で有効化。
- **ハイブリッド実行モデル＆優先度継承付き統合同期**：極小の優先度付きプリエンプティブ・カーネル（ARMv7-M / v8-M では `BASEPRI = 0x80` マスクにより `0x00..=0x7F` のゼロ遅延ハードウェア割り込み帯を無遮断維持）を土台に、各タスク内で省 RAM な `async/await` Executor を実行可能。優先度順・キャンセル安全な `WaitQueue`、双方向バックプレッシャ対応 `AsyncChannel`（`send().await` / `recv().await`）、マルチウェイタ `AsyncSignal`、複数ロック保持対応の優先度継承＆フォルトタスク救出連動 `PriorityMutex`、非同期 `TimerTable`（`delay_ticks`, `sleep_until`, `with_timeout`、ゼロタイマ構成 `MAX_TIMERS = 0` 最適化）、`no-alloc` 非同期コンビネータ（`select2` / `join2` / `TaskWakeBinding::step_or_wait` / `block_on`）、および真の `O(1)` `FixedSlab` を統合。
- **段階的セキュリティ保護（複数タスク動的 PMSAv8 MPU・システムコール IPC・Lazy FPU・スタックカナリア）**：信頼済み特権タスクは MPU 切替コストゼロで高速動作させつつ、複数の非特権境界タスクには `PendSV` エイリアスレジスタ切替による独立 `PMSAv8` MPU リージョン（`Region 4..7`）＋ `PSPLIM` スタック下限保護を適用。非 PSPLIM ターゲット（Cortex-M0+/M4・AVR 等）でも `TaskStackInit::new_painted` 連動の O(1) ソフトウェア・スタックカナリア監視で一過性オーバーフローを検知。信頼済みカーネル内 `Waker` を用いた `svc #0` 非特権 `TypedIpcChannel` / `TypedIpcSignal` ＆非同期タイマ、オンデマンド Lazy FPU（`S16..S31`）退避、および `SVCall` / 例外 `PSP` 境界検証（Confused Deputy 防御）を完備。
- **ゼロスピン非同期 HAL・Tickless Idle 省電力・内蔵/外部ドライバ**：起床競合フリー＆サブティック端数補償付き `SysTickTickless`（`WFI` 省電力待機）、割り込み駆動 `AsyncUartPort` ＆ `InterruptEdgePin`（EXTI）、優先度継承＆エラー時 CS 自動復帰保証付きの `SharedSpiDevice` / `SharedI2cBus`、STM32F4 / STM32U5 レジスタレベル GPIO・EXTI・UART・SPI・I2C・IWDG・内蔵 `NorFlash` ドライバ（STM32U5 128-bit ECC Quad-Word / 8 KB デュアルバンク、STM32F4 セクタ消去）、および汎用外部デバイスドライバ（`Lm75TempSensor`、協調イールド＆256B ページ分割付き `JedecSpiFlash` / `JedecFlashVolume`）を提供。
- **電源断安全 Flash ストレージ・署名検証フック付き OTA・ブートローダ遷移**：境界保護 `FlashPartition`、わずか 64B ROM のニブルテーブル方式 IEEE `CRC-32`、16B ECC 内蔵 Flash 完全互換の電源断安全 KV ストア `NvsStore`（自動 GC コンパクション付き）＆循環追記リングログ `FlashRingLog`、`OtaSlotManager`（ダウングレード拒否、ストリーミング書込、Flash リードバック CRC-32 全検証＋`OtaSignatureVerifier` 暗号署名検証フック、1 回限りテストブート、自動ロールバック）、および Cortex-M ブートローダ用 `validate_boot_vector_table` / `relocate_vtor_and_jump` を搭載。
- **宣言的ボード構成（TOML ＋ Overlay）・リンカ保護＆起動／ランタイム診断**：外部ツール・外部クレート依存ゼロで GPIO（`gpio_config` プル抵抗・極性・EXTI 定数生成）・UART・SPI・I2C（オープンドレイン強制）・Watchdog・`status = "disabled"`・Flash `[partition.*]` 重複／容量検査・OTA スロット用 `memory.x` 再配置（`boot_partition`）・例外用 MSP スタック余白リンク時 `ASSERT` を一括生成。さらに共通 `ResetController` / `ResetReason`（ATmega4809・STM32F4・STM32U5）・CRC-32 検証付き `.uninit` `CrashRecord`・`BootDiagnostics`（`boot` コマンド）・`core::fmt` 不使用の `ps` 診断基盤とプローブ非依存 `probe_mailbox` を標準搭載。

---

## 実機なしで 30 秒で体験する（QEMU Cortex-M33 ＋ MPU フォルト復旧デモ）

マイコン実機が手元になくても、DevContainer 内（または `qemu-system-arm` と `thumbv8m.main-none-eabihf` を導入した PC 環境）で **本物の ARMv8-M プリエンプティブ実行・タスク内 `async/await`・ハードウェア MPU / `PSPLIM` / `TaskWatchdog` による単一タスク隔離＆自動再起動** を今すぐ体験できます。

```bash
# 対話シェル付きで QEMU Arm MPS2+ AN505 (Cortex-M33 + PMSAv8 MPU) を起動
cargo xtask run-qemu

# 3種類のハードウェア異常注入と自動復旧を一括検証 (GitHub Actions CI でも自動実行)
cargo xtask test-qemu
```

起動後の `sunshow> ` プロンプトから、高優先度の制御タスク（10 ms 周期）が **デッドラインミス 0 回** で走り続け、特権カーネルの機密データ（`vault=0x5AFEC0DE`）が無傷で守られる様子を対話的に試せます。

- `status` — 制御ループ周期数、デッドライン超過数（`0`）、機密カナリア値、隔離タスクの非同期処理パケット数を表示
- `ps` — CPU 実稼働率、Tickless Idle 抑制ティック数、フォルト統計、およびタスク別スタック・ハイウォーターマークをライブ表示
- `fault mpu` — 非特権タスクから特権カーネル RAM へ不正書き込みを実行 → **PMSAv8 `MemManage` (`DACCVIOL`)** でハードウェア遮断＆自動再起動
- `fault stack` — 非特権タスクのスタックを掘り進めて **`PSPLIM`** 下限を突破 → **`UsageFault` (`STKOF`)** で即時捕捉＆自動再起動
- `fault hang` — 非特権タスクで無限ループ（`loop {}`）を実行 → `SysTick`/`PendSV` でプリエンプト継続しつつ **`TaskWatchdog`** が検知＆自動再起動
- `selftest` — 上記 3 種類のハードウェア障害と自動復旧を連続ライブ実行
- `quit` — ARM Semihosting 経由で QEMU をクリーン終了

```text
[PASS] ALL 3 HARDWARE FAULTS CONTAINED & AUTO-RECOVERED ON CORTEX-M33!
       restarts=3 | ctrl_cycles=39 | ctrl_missed=0 | vault=0x5AFEC0DE
----------------------------------------------------------------------
[DIAG] uptime=386t cpu_busy=63.8% (busy=245t idle=139t) tickless_saved=125t/35x timers=1 faults=3
  #0 prio=1 mode=Priv state=Sleeping sw=40 ticks=1 stack=264/264/1024B(25%)
  #1 prio=2 mode=Unpriv+MPU state=Blocked sw=104 ticks=243 stack=264/296/1728B(17%)
  #2 prio=2 mode=Priv state=Ready sw=70 ticks=1 stack=2024/2516/3072B(81%)
  #3 prio=2 mode=Unpriv+MPU state=Sleeping sw=32 ticks=0 stack=248/248/1248B(19%)
  #4 prio=255 mode=Priv(Idle) state=Ready sw=49 ticks=139 stack=232/256/768B(33%)
```

---

## リポジトリ構成

```text
sunshow-rtos/
├── Cargo.toml                 # Cargo ワークスペース定義（サイズ最適化プロファイル含む）
├── VERSION                    # バージョン定義 (MAJOR.MINOR.PATCH+BUILD)
├── docs/                      # 設計書・仕様書・検証ドキュメント
├── logs/                      # テスト・計測・実行ログ出力先（ローカル保持）
├── boards/                    # OS 標準の汎用評価ボード定義 (製品固有基板は含めない)
│   ├── atmega4809_curiosity_nano/ # ATmega4809 Curiosity Nano (AVR megaAVR 0-series)
│   ├── nucleo_f401re/         # NUCLEO-F401RE (STM32F401RE / Cortex-M4F)
│   ├── nucleo_f446re/         # NUCLEO-F446RE (STM32F446RE / Cortex-M4F)
│   ├── nucleo_u5a5zj_q/       # NUCLEO-U5A5ZJ-Q (STM32U5A5 / Cortex-M33F)
│   └── qemu_mps2_an505/       # QEMU Arm MPS2+ AN505 (Cortex-M33F + PMSAv8 MPU)
├── crates/                    # 汎用 OS コア・汎用ドライバ群 (特定製品知識ゼロ・外部クレート依存ゼロ)
│   ├── sunshow-arch/          # CPU 抽象化 (Arch / AVR / Lazy FPU PendSV / 動的 PMSAv8 MPU / SysTickTickless)
│   ├── sunshow-avr-mega0/     # ATmega4809 汎用 HAL ドライバ (GPIO, USART, SPI, TWI, TCB, RTC, WDT, Reset, ADC, EEPROM)
│   ├── sunshow-kernel/        # スケジューラ・WaitQueue/PriorityMutex/AsyncChannel・select2/join2・TimerTable・Fault/診断
│   ├── sunshow-hal/           # 型状態ピン所有権・同期/非同期 UART, SPI, I2C, NorFlash, ADC, EEPROM, Watchdog, Reset 抽象
│   ├── sunshow-journal/       # EEPROM の循環記録・CRC・検証付きバイト書込み
│   ├── sunshow-config/        # TOML ボード定義＋Overlay 合成・ピン/パーティション検証・Rust/リンカコード生成
│   ├── sunshow-subsys/        # DI Shell・BootDiagnostics/ps 診断・probe_mailbox・AsyncUart/共有バス・NVS/RingLog・OTA
│   ├── sunshow-drivers/       # MCU 非依存の外部デバイスドライバ（BG95 セルラーモデム・LM75 温度センサ・JEDEC SPI Flash）
│   ├── sunshow-mps2/          # Arm MPS2+ (非ブロッキング対応 CMSDK APB UART・QEMU Semihosting) HAL ドライバ
│   ├── sunshow-stm32f4/       # STM32F4 シリーズ汎用 HAL ドライバ (GPIO, EXTI, USART, SPI, I2C, IWDG, Reset, 内蔵 NorFlash)
│   └── sunshow-stm32u5/       # STM32U5 シリーズ汎用 HAL ドライバ (GPIO, EXTI, USART, FIFO SPI, AUTOEND I2C, IWDG, Reset, ECC 内蔵 NorFlash)
├── examples/                  # OS 汎用リファレンスサンプル
│   ├── atmega4809_app/        # ATmega4809 向け最小プリエンプティブ制御＆probe_mailbox/boot 診断サンプル
│   ├── minimal/               # TOML+Overlay 生成・ハイブリッド実行・最小サイズ検証ターゲット
│   ├── nucleo_f401re_app/     # 4層クリーンアーキテクチャ構成の NUCLEO-F401RE / F446RE 汎用サンプル
│   └── qemu_mpu_demo/         # 実機不要の Cortex-M33 MPU/PSPLIM/Watchdog 障害封じ込め＆自動復旧デモ
├── tools/
│   └── updi/                  # プローブ非依存 mailbox.py プロトコル層＋PICkit 4/UPDI 診断クライアント
├── templates/
│   └── app-starter/           # OS 本体を Fork せずに外部リポジトリで開発を始めるスターターテンプレート
└── xtask/                     # 開発ワークフロー CLI（一括検証・サイズ監視・バージョン管理）
```

---

## クイックスタート

DevContainer 内、またはホストの Rust 環境（`rustc` / `cargo`）でそのまま実行できます。日常の検証コマンドは `VERSION` 等を書き換えない副作用なしの動作となります。

```bash
# ワークスペース全体のビルド確認・ボード定義検証・全単体/統合テスト・最小サイズ上限チェック
cargo xtask verify

# 最小カーネル構成および Shell 付き構成の ROM/RAM フットプリント実測
cargo xtask size

# 単体テストのみ直接実行
cargo test --workspace

# 現在のバージョン表示
cargo xtask version
```

---

## 自分のアプリを作る（外部リポジトリ用スターターテンプレート）

OS 本体を Fork せずに、独立した自分の Git リポジトリでファームウェアを開発できます。[`templates/app-starter`](templates/app-starter) を任意の場所へコピーするだけで、`sunshow-*` クレートを Git 依存で参照し、1 行の `build.rs` でボード検証・型安全コード生成を行う 4 層クリーンアーキテクチャ構成プロジェクトがすぐ動き出します。

```bash
cp -r templates/app-starter ~/my-sunshow-app
cd ~/my-sunshow-app

# ホスト PC 上での単体テスト実行
cargo test

# ARM Cortex-M33 ファームウェアのビルド (`build.rs` のボード名を "nucleo_f446re" や独自 "board.toml" に変更可能)
cargo build --release --target thumbv8m.main-none-eabihf --features bare-metal
```

> [!NOTE]
> `sunshow-rtos` は現在 `v1.0` 未満（`0.x`）の開発途上にあるため、`main` ブランチには破壊的変更が入る場合があります。外部アプリ側でビルド再現性を固定したい場合は、`Cargo.toml` の Git 依存先を特定の `rev = "<commit-sha>"` またはリリースタグにピン留めすることを推奨します。

---

## NUCLEO-F446RE 実機ビルド・書き込み・シリアルシェル

DevContainer 内（または `localhost/sunshow-rtos-dev:latest` コンテナ経由）で ARM Cortex-M4F 実機バイナリの生成と ST-LINK 書き込みを実行できます。省電力 `WFI` 実行中のターゲットにも確実に接続するため、`--connect-under-reset` を使用します。

```bash
# DevContainer 内でのビルド＆実機書き込み
cargo xtask build-f446re
cargo xtask flash-f446re

# ST-LINK VCP シリアルコンソール接続 (/dev/ttyACM0, 115200 8N1)
# 利用可能コマンド: help, version, board, status, led on|off|toggle, aux on|off
```

---

## フットプリント実測値 (`opt-level = "z"`, Fat LTO, `--gc-sections`)

| 構成 | ROM (`text + data`) | RAM (`data + bss`) |
| :--- | ---: | ---: |
| 最小カーネル構成 (`Minimal Kernel`, F401RE, Shell OFF) | **4,641 B (4.53 KB)** | **832 B (0.81 KB)** |
| カーネル ＋ 組み込み Interactive Shell (`F401RE`) | **11,403 B (11.14 KB)** | **984 B (0.96 KB)** |
| カーネル ＋ Shell ＋ ARMv8-M MPU (`NUCLEO-U5A5ZJ-Q`) | **11,436 B (11.17 KB)** | **984 B (0.96 KB)** |
| 4 層クリーンアーキテクチャ構成サンプル (`NUCLEO-F401RE`) | **19,087 B (18.64 KB)** | **5,688 B (5.55 KB)** |

*(※ `cargo xtask size` により最小カーネルバジェット `ROM <= 8.0 KB` / `RAM <= 2.0 KB` を CI で常時検証しています。)*

---

## コントリビュートとコミュニティ

バグ報告、新しい評価ボード（`boards/*/board.toml`）や MCU ドライバの移植、機能改善などのコントリビュートを歓迎します。**Issue や Pull Request は英語・日本語のどちらでも大歓迎です。**

- コントリビュート手順・設計規約：[CONTRIBUTING.md](CONTRIBUTING.md)
- セキュリティ脆弱性の報告方針：[SECURITY.md](SECURITY.md)
- コミュニティ行動規範：[CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md)

---

## ライセンス

本プロジェクトは、以下のいずれかのライセンスを選択して利用できるデュアルライセンス（`MIT OR Apache-2.0`）の下で配布されています。

- Apache License, Version 2.0（[LICENSE-APACHE](LICENSE-APACHE) または http://www.apache.org/licenses/LICENSE-2.0）
- MIT License（[LICENSE-MIT](LICENSE-MIT) または http://opensource.org/licenses/MIT）

特段の明示がない限り、本リポジトリへ意図的に提出されたコントリビュートは、Apache-2.0 ライセンスの定義に従い、追加の条件なしに上記デュアルライセンスの下で提供されるものとします。
