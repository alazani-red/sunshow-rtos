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
- **`CPUINT` 割り込みレベル整合性（AVRxt 厳密対応）**：ATmega4809（`AVRxt`）では `RETI` 命令が `SREG.I` を変更せず、`CPUINT.STATUS.LVL0EX`（実行中割り込みレベル）のみを解除します。また AVR 命令セット上 `andi` は上位レジスタ (`r16..r31`) 限定のため、共通復帰部 `__sunshow_avr_restore_context` では以下を実行します：
  - 割り込み許可タスク（保存済み `SREG.I == 1`）：`clt; bld r0, 7` で下位 7 フラグを保持しつつ `I=0` 化して `out 0x3F, r0` → `pop r0` → **`sei; reti`**（AVR 仕様により `sei` 直後の 1 命令 `reti` 完了まで割り込みは遅延されるため完全にアトミック）
  - 割り込み禁止タスク（保存済み `SREG.I == 0`）：`out 0x3F, r0` → `pop r0` → **`reti`**（`LVL0EX` を解除しつつ `SREG.I=0` を厳密維持）
- **naked プリエンプティブ ISR（`define_avr_mega0_preemptive_isr!`）**：`TCB0_INT`（`__vector_12`）では `extern "avr-interrupt"` による二重レジスタ退避を避け、`__sunshow_avr_yield` と同一の 35B フレームを 1 回だけ積んで `KERNEL.on_tick()` を実行し、切替要時のみ `SP` を差し替えて `__sunshow_avr_restore_context` へ遷移します。
- **ISR 深度管理（`AvrSwitchState`）**：ISR ネスト中に `AvrArch::pend_context_switch()` が呼ばれた場合は遅延フラグのみを立て、最外周 ISR 脱出時にコンテキストスイッチを発火させます。

### 2.2 実機リンク済みフットプリント実測値と 6 KB SRAM 予算
`sunshow-kernel` の `--no-default-features`（MPU / Syscall / FPU なし）を用い、`avr-none`（`-C target-cpu=atmega4809`, `avr-gcc 14.2.0` + `avr-libc 2.2.1`）でリンクした `atmega4809_fw.elf`（`CTRL_STACK = 384 B`, `IDLE_STACK = 256 B`, `TCB0` 1 kHz ティック + `RTC` Tickless Idle + `WDT` + Active-Low LED 制御）の実測値は次の通りです。

| メモリ領域 | セクション内訳 | 実測サイズ | ATmega4809 上限比 | 残余容量 |
| :--- | :--- | ---: | ---: | ---: |
| **Flash (Program)** | `.text` 8,272 B + `.data` 436 B（+ `.rodata` 18 B ※1） | **8,708 B**（総計 8,726 B） | **17.7%** / 48 KB | **約 40.4 KB 空き** |
| **SRAM (Data)** | `.data` 436 B（`KERNEL`）+ `.bss` 645 B（スタック 640 B + 状態 5 B） | **1,081 B** | **17.6%** / 6 KB | **5,063 B 空き** |

> ※1 ATmega4809 は Flash 全体がデータ空間 `0x4000..0xFFFF` にメモリマップされるため、`.rodata`（18 B）は Flash 側（`0x6050`）に配置され SRAM を消費しません。  
> ※2 逆アセンブル検証により、ベクタテーブル `0x000C`（`__vector_3` = `RTC_CNT`）および `0x0030`（`__vector_12` = `TCB0_INT`）への正常結線、`write_ccp_protected` の `out 0x34` 直後 1 命令での `st Z`（4 クロック制約厳守）、および `ctrl_task_entry` / `avr_idle_entry` 関数ポインタのワードアドレス展開を確認済みです。

応用アプリケーション設計時の SRAM 配分目安：

| 用途 | 推奨メモリ目安（ATmega4809 / 6,144 B SRAM） |
| :--- | ---: |
| カーネル静的状態 (`KernelCell<AvrArch, 4, 4>` + 同期チャネル) | 約 436 〜 650 B |
| タスクスタック（制御タスク 384 B + 非同期 I/O タスク 384 B + Idle 256 B） | 1,024 B |
| UART 送受信リングバッファ（32 B × 2 × 系統数） | 64 〜 256 B |
| アプリケーション状態・センサバッファ・ISR 余白 | **4,200 B 以上を余裕確保** |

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

### 3.2 ATmega4809 実機向け ELF / Intel HEX ビルド（専用コンテナ または `nightly` + `avr-gcc` 環境）
ATmega4809（`avrxmega3` / `specs-atmega4809`）は Debian 13 (trixie) 以降の `gcc-avr 14+` / `avr-libc 2.2+` と Rust `nightly` (`rust-src`) を必要とします。再現性のため、専用の [`.devcontainer/Dockerfile.avr`](../.devcontainer/Dockerfile.avr) と `cargo xtask build-avr4809` を用意しています。

```bash
# 方法 A（推奨）: 専用 AVR ビルドコンテナでワンコマンドビルド
podman build -f .devcontainer/Dockerfile.avr -t localhost/sunshow-rtos-avr:latest .
podman run --rm -v "$(pwd):/work" -w /work localhost/sunshow-rtos-avr:latest \
  cargo xtask build-avr4809
```

ローカル環境にツールチェーンを導入して直接ビルドする場合：

```bash
# 方法 B: ローカルツールチェーンで直接ビルド
# 1. ツールチェーン準備（初回のみ）
rustup toolchain install nightly --profile minimal --component rust-src
# 例 (Debian 13+/Ubuntu 24.04+): sudo apt-get install gcc-avr avr-libc binutils-avr avrdude
# 例 (Fedora):                   sudo dnf install avr-gcc avr-libc avr-binutils avrdude

# 2. xtask 経由（ELF ビルド・サイズ表示・Intel HEX 生成まで一括実行）
cargo xtask build-avr4809

# 3. 手動コマンドで個別実行する場合
RUSTFLAGS="-C target-cpu=atmega4809 -C linker=avr-gcc -C link-arg=-mmcu=atmega4809" \
cargo +nightly build \
  -Z build-std=core \
  --release \
  --target avr-none \
  -p sunshow-atmega4809-app \
  --bin atmega4809_fw \
  --features bare-metal

avr-size --format=avr --mcu=atmega4809 target/avr-none/release/atmega4809_fw.elf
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
