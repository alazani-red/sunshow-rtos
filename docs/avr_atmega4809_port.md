# ATmega4809 (megaAVR 0-series) ポート設計・ビルド・移行ガイド

本ドキュメントは、`port/avr-atmega4809` ブランチにおける 8-bit AVR（**Microchip ATmega4809**：48 KB Flash / 6 KB SRAM / 20 MHz / ネイティブ 5V 対応）向け `sunshow-rtos` ポートのアーキテクチャ設計、実機ビルド手順、および既存ベアメタルアプリケーションからの移行指針をまとめます。

---

## 1. ブランチ分離と設計方針

- **`main` / `dev` ブランチ**：Rust `stable`（1.85+）およびゼロ外部依存を維持し、ARM Cortex-M（v6-M / v7E-M / v8-M）と将来の RISC-V 等を包含するアーキテクチャ中立コアを保守します。
- **`port/avr-atmega4809` ブランチ**：Tier 3（実機ビルド時に `nightly` + `-Z build-std=core` + `avr-gcc` 必須）となる AVR 固有コード（`sunshow-arch::avr`、`sunshow-avr-mega0`、`boards/atmega4809_curiosity_nano`、`examples/atmega4809_app`）を隔離して開発します。
- ホスト PC 上の `cargo test` および `cargo xtask verify` は、本ブランチでも **`stable` Rust のまま 100% 実行可能** であり、初期スタックレイアウト・全ペリフェラル MMIO 計算・ボード定義・統合テストを高速に検証できます。

---

## 2. ATmega4809 固有のカーネル実装詳細

### 2.1 コンテキストスイッチと 35 バイト初期スタックフレーム（`sunshow-arch::avr`）
ATmega4809（`AVRxt`）には Cortex-M の `PendSV`・特権分離・MPU・ハードウェア自動レジスタ退避がないため、`define_avr_mega0_switch!` マクロによりソフトウェアで 32 本の汎用レジスタと `SREG` を退避・復元します。

- **初期フレーム構成（35 バイト、上位アドレス `stack_top - 1` → 下位アドレス）**：
  1. `PC_L`, `PC_H`（2B：16-bit ワードアドレス、ビッグエンディアン積載）
  2. `r0`（1B）
  3. `SREG`（1B：初期値 `0x80` = グローバル割り込み許可 `I=1`）
  4. `r1`（1B：`0x00` = GCC/LLVM AVR ABI `__zero_reg__`）
  5. `r2..r31`（30B：第 1 引数 `r24:r25 = arg0`）
- **ポストデクリメント `SP`**：退避完了時の `SP` は `r31` の 1 バイト下（`stack_top - 36`）を指します。
- **`CPUINT` 割り込みレベル整合性**：ATmega4809 の割り込みコントローラ（`CPUINT`）は `RETI` 実行時に `CPUINT.STATUS.LVL0EX` を解除するため、復帰時に保存済み `SREG.I`（Bit 7）を確認し、割り込み許可タスクへは `I` を落として `out SREG` した直後に **`reti`** で復帰（割り込み禁止タスクのみ `ret`）します。
- **ISR 深度管理（`AvrSwitchState`）**：ISR ネスト中に `AvrArch::pend_context_switch()` が呼ばれた場合は遅延フラグのみを立て、最外周 ISR 脱出時にコンテキストスイッチを発火させます。

### 2.2 6 KB SRAM メモリ予算の目安
`sunshow-kernel` の `--no-default-features`（MPU / Syscall / FPU なし）を用いることで、TCB および `KernelCell` から不要なメタデータと 64B アライメント強制を除外できます。

| 用途 | 推奨メモリ目安（ATmega4809 / 6,144 B SRAM） |
| :--- | ---: |
| カーネル静的状態 (`KernelCell<AvrArch, 4, 4>` + 同期チャネル) | 約 400 〜 650 B |
| タスクスタック（制御タスク 256 B + 非同期 I/O タスク 256 B + Idle 128 B） | 640 B |
| UART 送受信リングバッファ（32 B × 2 × 系統数） | 64 〜 256 B |
| アプリケーション状態・センサバッファ・ISR 余白 | **4,500 B 以上を余裕確保** |

> [!TIP]
> AVR ではハードウェア割り込みが現在実行中タスクのスタックをそのまま消費します。スレッド数は **2〜3 本＋Idle** に抑え、UART・タイマ・センサ待機などの並行 I/O は `sunshow-kernel` の **`async/await` Executor（`TaskWakeBinding::poll_pair_if_woken` 等）** に相乗りさせる設計が最も省 RAM かつ安全です。

---

## 3. 実機ビルド＆UPDI 書き込み手順

### 3.1 ホスト上での単体・統合テスト（`stable` Rust で即実行可）
```bash
cargo test -p sunshow-arch --no-default-features --features avr
cargo test -p sunshow-avr-mega0
cargo test -p sunshow-atmega4809-app
cargo xtask verify
```

### 3.2 ATmega4809 実機向け ELF / Intel HEX ビルド（`nightly` + `avr-gcc` 環境）
ATmega4809 実機バイナリを生成するには、`rustup` の `nightly` ツールチェーンと `rust-src` コンポーネント、および AVR リンカ（`avr-gcc` / `avr-libc` / `avr-binutils`）を用意します。

```bash
# 1. ツールチェーン準備（初回のみ）
rustup toolchain install nightly --component rust-src
# 例 (Debian/Ubuntu): sudo apt-get install gcc-avr avr-libc binutils-avr
# 例 (Fedora):        sudo dnf install avr-gcc avr-libc avr-binutils

# 2. ATmega4809 向けリリース ELF ビルド
RUSTFLAGS="-C target-cpu=atmega4809 -C linker=avr-gcc -C link-arg=-mmcu=atmega4809" \
cargo +nightly build \
  -Z build-std=core \
  --release \
  --target avr-none \
  -p sunshow-atmega4809-app \
  --bin atmega4809_fw \
  --features bare-metal

# 3. セクションサイズ確認と Intel HEX 変換
avr-size -C --mcu=atmega4809 target/avr-none/release/atmega4809_fw.elf
avr-objcopy -O ihex -R .eeprom \
  target/avr-none/release/atmega4809_fw.elf \
  target/avr-none/release/atmega4809_fw.hex
```

### 3.3 UPDI 書き込み（Curiosity Nano / SerialUPDI / PICkit / Atmel-ICE）
```bash
# 例 1: Microchip pymcuprog（Curiosity Nano オンボード nEDBG / SerialUPDI）
pymcuprog write -t nedbg -d atmega4809 -f target/avr-none/release/atmega4809_fw.hex --erase --verify

# 例 2: avrdude 7.x+（SerialUPDI 経由）
avrdude -c serialupdi -p m4809 -P /dev/ttyUSB0 -U flash:w:target/avr-none/release/atmega4809_fw.hex:i
```

---

## 4. 既存ベアメタルアプリケーションからの移行チェックリスト

1. **ハードウェア定義の宣言化**：既存基板のピンアサインを独自 `board.toml`（[`boards/atmega4809_curiosity_nano/board.toml`](../boards/atmega4809_curiosity_nano/board.toml) を雛形）へ移し、ピン競合をビルド時に静的検証します。
2. **µs オーダーの厳密なタイミング処理の分離**：AVR の 32 レジスタ退避コンテキストスイッチは 20 MHz 動作で数十 µs を要します。高速 PWM・入力キャプチャ・ソフトビットバンギングは `TCA`/`TCB`/`EVSYS`/`CCL` または直接 ISR に残し、状態機械・通信プロトコル・制御周期を `sunshow-rtos` タスクへ移行します。
3. **共有変数の安全化**：既存ベアメタルの `volatile` グローバル共有変数を `CriticalCell<AvrArch, T>` または `AsyncChannel<AvrArch, T, N>` に置き換えます。
4. **ウォッチドッグ階層化**：`Mega0Wdt`（`WDT`）を `TaskWatchdog::supervise_with_hw` に接続し、全監視タスクが健全なときのみ `wdr` を発行する 2 段防御へ移行します。
