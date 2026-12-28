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

### 2.3 リセット要因の取得とソフトウェアリセット

[`Mega0Reset`](../crates/sunshow-avr-mega0/src/reset.rs) は `RSTCTRL` を排他所有します。ブートローダーが要因を消す場合、アプリケーションから読み出せるのは起動時に残っている要因だけです。複数のビットが同時に立つため、最後のリセット要因を一意に特定できるとは限りません。

```rust
use sunshow_avr_mega0::{Mega0Reset, ResetFlags};

// SAFETY: ATmega4809 の初期化時に一度だけ取得し、他のタスク・ISR からは操作しない。
let mut reset = unsafe { Mega0Reset::new() };
let causes = reset.flags();
if causes.contains(ResetFlags::WDRF) {
    reset.clear_flags(ResetFlags::WDRF);
}
```

- `flags()` は `RSTFR`（`0x0040`）の電源投入 `PORF`、電圧低下 `BORF`、外部 `EXTRF`、ウォッチドッグ `WDRF`、ソフトウェア `SWRF`、UPDI `UPDIRF` の各ビットを読み取ります。
- `clear_flags()` は指定マスクだけを 1 回書き込みます。1 を書いたビットが消える W1C 方式です。複数の要因は `ResetFlags::PORF | ResetFlags::BORF` のように指定できます。取得した要因をすべて処理した後は `reset.clear_flags(causes)` でその分だけ消せます。
- `request_software_reset()` は [アーキテクチャ層の保護書き込み](../crates/sunshow-arch/src/avr.rs) を使い、`CPU.CCP = 0xD8` の直後に `SWRR`（`0x0041`）の `SWRE` に 1 を書きます。要因の消去や完了待ちは行いません。必要な保存処理やフラグの整理を先に済ませ、要求後にも実行が続く場合の処理をアプリケーション側で決めてください。

### 2.4 ADC 入力端子と周期タイマの割り込み

`adc` feature では、ボードが所有する `Pin<PORT, NUM, Input>` を `unsafe { adc::configure_input_pin(pin) }` に渡せます。該当ビットの `DIRCLR` で入力に切り替え、`PINnCTRL` の `ISC` を `INPUT_DISABLE`、`PULLUPEN` を 0 にします。対象端子のデジタル入力と割り込み検出は使えなくなります。パッケージ上の AIN 対応確認、ADC チャネル選択、変換開始は呼び出し側で行います。

周期タイマの所有者は `Mega0TcbTick::clear_interrupt_flag()`、所有者を参照できない ISR は [サンプルの TCB0 割り込み](../examples/atmega4809_app/src/lib.rs) と同じく `unsafe { Mega0TcbTick::clear_interrupt_flag_at(regs) }` を使用します。どちらも `INTFLAGS.CAPT` のみを W1C します。クリア操作が競合しないよう、担当する ISR を一つに決めてください。

ホストテストでは模擬レジスタへの書き込み値を検査します。実機のリセット動作や電気的な入力状態の確認には、別途ハードウェア試験が必要です。

---

## 3. 実機ビルド＆UPDI 書き込み手順

稼働中の機器を PICkit 4 で診断するには、ビルド前に [UPDI 診断シェル](avr_updi_shell.md) を有効にする。既定は無効。

### 3.1 ホスト上での単体・統合テスト（`stable` Rust で即実行可）
[ADC0・VREF と内蔵 EEPROM の API・制約・試験](avr_atmega4809_adc_eeprom.md) は独立した feature で選択します。

```bash
cargo test -p sunshow-arch --no-default-features --features avr
cargo test -p sunshow-avr-mega0
cargo test -p sunshow-avr-mega0 --features adc,eeprom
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

### 3.3 PICkit 4 による UPDI 書き込み・ハードウェアデバッグ（Neovim + Bloom + `avr-gdb`）

#### A. PICkit 4 ↔ ATmega4809 UPDI 結線（8-pin SIL コネクタ、DS50002751 準拠）
Pin 1 側の `▲` マークを基準に、標準 UPDI では **Pin 2・3・4 の 3 本** を接続します（ターゲット電源は外部から供給）。

| PICkit 4 ピン | 信号名 | ATmega4809 側 | 備考 |
| :---: | :--- | :--- | :--- |
| **Pin 2** | `TVDD` (`VTG`) | `VDD` | **必須**（ターゲット電圧センス用。未接続だと検出不可） |
| **Pin 3** | `GND` | `GND` | 基準電位 |
| **Pin 4** | `PGD` (`DATA`) | `UPDI` | UPDI 単線データ／デバッグ信号 |

#### B. `avrdude` による単体書き込み（`cargo xtask flash-avr4809`）
```bash
# ビルド〜PICkit 4 (pickit4_updi) UPDI 書き込みを一括実行
cargo xtask flash-avr4809

# PICkit 4 が直前まで PIC モードだった場合は一度だけ AVR (EDBG) モードへ切替
avrdude -c pickit4_updi -P usb -x mode=avr

# その他プログラマを使う場合
cargo xtask flash-avr4809 --programmer serialupdi --port /dev/ttyUSB0
pymcuprog write -t nedbg -d atmega4809 -f target/avr-none/release/atmega4809_fw.hex --erase --verify
```
> ※ コンテナから PICkit 4 に直接書き込む場合は `podman run ... --device=/dev/bus/usb` を付与します。Linux ホスト上で一般ユーザーからアクセスするには Microchip VID `0x04d8` 向け `udev` ルールを設定してください。

#### C. Neovim + Bloom + `avr-gdb` による実機ステップデバッグ
1. **DWARF デバッグシンボル付き ELF をビルド**（`[profile.avr-debug]` により Flash 実サイズは 8.7 KB のまま増やさず、ELF 側のみにソース行・変数シンボルを保持）：
   ```bash
   # 専用コンテナ利用時
   podman run --rm -v "$(pwd):/work" -w /work localhost/sunshow-rtos-avr:latest \
     cargo xtask build-avr4809 --debug-info
   # 生成 ELF: target/avr-none/avr-debug/atmega4809_fw.elf
   ```
2. **ホスト側で `avr-gdb` と [Bloom](https://bloom.oscillate.io/) を起動**（Bloom v2 は PICkit 4 の AVR モード切替も自動実行）：
   ```bash
   # avr-gdb 導入（初回のみ）: Fedora は `sudo dnf install avr-gdb` / Debian は `sudo apt install gdb-avr`
   cd examples/atmega4809_app
   bloom    # 同ディレクトリの bloom.yaml を読み込み :1442 で GDB サーバ起動
   ```
   （設定雛形：[`examples/atmega4809_app/bloom.yaml`](../examples/atmega4809_app/bloom.yaml)。ペリフェラル監視 GUI が欲しい場合のみ `insight.activate_on_startup: true` に変更します。）
3. **Neovim から接続して `load`（書き込み）＆デバッグ**：
   - **方法 1（追加プラグイン不要・組み込み `Termdebug`）**：
     ```vim
     :packadd termdebug
     :let g:termdebugger = "avr-gdb"
     :Termdebug target/avr-none/avr-debug/atmega4809_fw.elf
     ```
     開いた GDB ウィンドウで以下を実行（Bloom 経由で書き込みまで完結します）：
     ```gdb
     target remote :1442
     load
     break ctrl_task_entry
     continue
     ```
   - **方法 2（`nvim-dap` 利用時、`avr-gdb` 14+ のネイティブ DAP アダプタ）**：
     ```lua
     local dap = require("dap")
     dap.adapters.avr_gdb = {
       type = "executable",
       command = "avr-gdb",
       args = { "--interpreter=dap" },
     }
     dap.configurations.rust = dap.configurations.rust or {}
     table.insert(dap.configurations.rust, {
       name = "ATmega4809 (PICkit 4 via Bloom)",
       type = "avr_gdb",
       request = "attach",
       program = "${workspaceFolder}/target/avr-none/avr-debug/atmega4809_fw.elf",
       target = "127.0.0.1:1442",
       cwd = "${workspaceFolder}",
     })
     ```
   - **RTOS デバッグに便利な GDB 確認例**：
     ```gdb
     # 現在の SP / SREG と ATmega4809 CPUINT.STATUS (0x0111: bit0 = LVL0EX) を確認
     info registers sp sreg
     x/1bx 0x800111
     # カーネル静的状態・タスクスタック先頭を確認
     p sunshow_atmega4809_app::bootstrap::KERNEL
     ```

---

## 4. 既存ベアメタルアプリケーションからの移行チェックリスト

1. **ハードウェア定義の宣言化**：既存基板のピンアサインを独自 `board.toml`（[`boards/atmega4809_curiosity_nano/board.toml`](../boards/atmega4809_curiosity_nano/board.toml) を雛形）へ移し、ピン競合をビルド時に静的検証します。
2. **µs オーダーの厳密なタイミング処理の分離**：AVR の 32 レジスタ退避コンテキストスイッチは 20 MHz 動作で数十 µs を要します。高速 PWM・入力キャプチャ・ソフトビットバンギングは `TCA`/`TCB`/`EVSYS`/`CCL` または直接 ISR に残し、状態機械・通信プロトコル・制御周期を `sunshow-rtos` タスクへ移行します。
3. **共有変数の安全化**：既存ベアメタルの `volatile` グローバル共有変数を `CriticalCell<AvrArch, T>` または `AsyncChannel<AvrArch, T, N>` に置き換えます。
4. **ウォッチドッグ階層化**：`Mega0Wdt`（`WDT`）を `TaskWatchdog::supervise_with_hw` に接続し、全監視タスクが健全なときのみ `wdr` を発行する 2 段防御へ移行します。
