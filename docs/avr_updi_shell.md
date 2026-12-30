# ATmega4809 の UPDI 診断シェル

稼働中の ATmega4809 に PICkit 4 から接続し、版、ボード情報、稼働時間と LED の状態を確認する。必要に応じてタスク一覧、スタックの余裕、CPU 負荷、障害件数も表示できる。診断用 UART や追加のタスクは使わない。ホストがコマンド名を操作番号に変換し、制御タスクが共有 SRAM 経由で応答する。

## ビルド時の選択

[サンプルの app.overlay.toml](../examples/atmega4809_app/app.overlay.toml) で既存の `[shell]` を次のように変更する。

```toml
[shell]
enabled = true
transport = "updi"
diagnostics = true
```

`diagnostics` の既定値は `false`。省略すると従来の 5 コマンドだけが使える。
`enabled = false` なら `diagnostics` の値にかかわらずシェル全体が無効になる。
`transport = "probe-mailbox"` も同じ通信形式を使う。

1. [AVR ポート手順書](avr_atmega4809_port.md) の 3.2 節にある環境で `cargo xtask build-avr4809` を実行する。書込みは別操作。
2. シェルを外すには `enabled = false` に戻して再ビルドする。設定のない既存アプリも既定で無効。UPDI の書込み機能や FUSE は変更しない。
3. `sunshow-config` がボードと overlay を合成し、対応するアプリに `cfg(sunshow_updi_shell)` を発行する。アプリの起動部に下記の組込みが必要。独立した Cargo feature の指定は不要。

**サンプルでの計時**　シェルを有効にすると、`kernel.tickless_idle` の値にかかわらず通常の Idle を使う。TCB0 が動いている間に RTC の経過分も加算すると、表示する稼働時間が進みすぎるため。シェルを無効にすると `kernel.tickless_idle` の設定に従う。通常の Idle と Tickless Idle の消費電力の差は未測定。

この設定が対象とするのはサンプルの ATmega4809 の UPDI 診断。既存のシリアル用 `InteractiveShell` とその設定は変わらない。

## PC から使う

Linux、Python 3.11 以降、libusb と AVR モードの PICkit 4 を使用する。USB デバイスの利用権限を確認する。プローブのリセットや高電圧起動、ターゲットへの給電操作は行わない。

- [AVR ポート手順書](avr_atmega4809_port.md) の 3.3 節で UPDI の結線を確認する。UPDI を占有する他のデバッガや書込みツールを終了する。基板上のデバッガと外付けプローブで同じ信号を同時に駆動しない。
- このサンプルのクロック設定は 20 MHz。ツールは VTref が 4,500〜5,000 mV の場合に限って接続する。[ATmega4809 の動作条件](https://onlinedocs.microchip.com/oxy/GUID-4E9DA219-611B-4772-B5D3-9ED908198864-en-US-16/GUID-11471108-F9ED-4741-969A-D72FD932DE11.html) と [PICkit 4 の電圧範囲](https://onlinedocs.microchip.com/oxy/GUID-CE8CBDF8-D51B-4BC5-8EF8-F01B7427113D-en-US-4/GUID-1598D3DD-623E-4392-8CED-DAF8E2B0F905.html) を参照。基板や周辺機器の定格を優先する。

リポジトリのルートから実行する。

```bash
python3 -m venv target/updi-env
target/updi-env/bin/python -m pip install -r tools/updi/requirements.txt
target/updi-env/bin/python tools/updi/shell.py -c ping -c version -c status
target/updi-env/bin/python tools/updi/shell.py -c ps -c stack -c cpu -c fault -c boot
target/updi-env/bin/python tools/updi/shell.py
```

対話時は `help` で一覧表示、Tab で補完、Enter で実行、`exit` または `quit` で終了する。PC 側の補完に実機への要求は発生しない。

| コマンド | 操作番号 | 成功時の応答本文 |
| --- | ---: | --- |
| `ping` | 1 | 空。PC が PONG と表示 |
| `version` | 2 | OS の版を示す ASCII |
| `board` | 3 | Flash と SRAM の容量（各 u32、KB）、ボード名、NUL、MCU 名 |
| `uptime` | 4 | 起動後の tick 数（u64）、tick 周波数（u32、Hz） |
| `status` | 5 | uptime の 12 B と LED 論理点灯指示 1 B（0 消灯、1 点灯） |

### OS 診断を有効にした場合

| コマンド | 内容 |
| --- | --- |
| `status` | 稼働時間、LED、登録タスク数、使用中タイマー数、障害停止中のタスク数、CPU 使用率 |
| `ps` | タスク ID、Idle の識別、状態、実効優先度、ディスパッチ回数、実行 tick 数、障害停止時の原因 |
| `stack` | タスクごとの有効容量、観測した最大使用量、残りの余裕（バイト） |
| `cpu` | 累積の CPU 使用率、非 Idle と Idle の tick 数、Idle の秒数 |
| `fault` | 現在の障害停止タスク数と累積の隔離件数。監督タスク向けの通知は消費しない |
| `boot` | 起動時に採取したリセット要因（`POR`/`BOR`/`PIN`/`WDT`/`SW`/`DBG`/`LPWR`/`OBL` 等）と前回のクラッシュ記録 |

`stack` はガードを除く容量から、退避した最小 SP と塗りつぶし領域の走査で得た使用量の大きい方を引く。
容量不明は `stack=n/a`。診断自体のスタック消費も観測に含まれる。未実行経路や割り込みの重なりまで含む最大値は保証しない。
`cpu` は非 Idle の tick 数を計上済みの全 tick 数で割った値で、未計上時は `n/a`。
短い処理が tick の間に終わると負荷が見えないことがあり、個別タスクの実行カウンタは u32 の上限で飽和する。

従来の PC ツールはこれまでどおり操作 1〜5 を使用できる。新しいツールは `status` で操作 6 を要求し、
CRC が正しい「不正要求」応答を受けた場合だけ操作 5 で基本情報を取得する。他の拡張コマンドは未対応と表示する。
通信異常時に自動再送はしない。

出力制御やリセットのコマンドはない。PC は要求を発行するために SRAM へ書き込む。シェルの無効化は物理デバッグポートのアクセス制限にはならない。

## 別のアプリへの組込み

[サンプルの制御タスク](../examples/atmega4809_app/src/lib.rs) と [共通モジュール](../crates/sunshow-subsys/src/probe_mailbox.rs) を参照する。

- アプリの `build.rs` で `sunshow_config::build_firmware_config` にボードと overlay を渡す。
- `#[cfg(sunshow_probe_mailbox_shell)]`（AVR では従来の `sunshow_updi_shell` も有効） の内側だけで `Mailbox::EMPTY` を静的に 1 個確保し、初期化後に 1 タスクから `Server::attach` で公開する。ISR や別タスクから共有領域を操作しない。
- 周期処理で `Server::poll` に公開可能な `DeviceInfo` と、現在 tick と LED の論理点灯指示（bool）を返すクロージャを渡す。名前は表示可能な ASCII。バージョンは 93 B まで、ボード名と MCU 名は合計 84 B まで。
- `#[cfg(sunshow_shell_diagnostics)]` のときは `Server::poll_with_kernel(&info, &kernel, || led_on)` または起動診断付きの `Server::poll_with_kernel_and_boot(&info, &kernel, &boot, || led_on)` を使う。`boot` は起動時に `BootDiagnostics::capture(&mut reset, prior_crash)` で 1 回だけ採取する。通常版と特権専用版で共用できる。全体の集計時はスタックを走査せず、タスクの診断時は 1 タスクずつ排他して取得する。
- 1 回の呼出しで最大 1 件を処理し、ホストの入力を待たない。サンプルでは LED 更新・WDT フィードと同じ 500 tick ごと（既定 1 kHz で約 0.5 秒）。ホストは生存確認を最大 1.5 秒、要求の応答を最大 2 秒待つ。無効時も LED、WDT、スリープはそのまま動作する。

## 共有 SRAM の形式 1

複数バイトの整数はリトルエンディアン。ホスト 1 台とターゲット 1 タスクが 108 B のメールボックスを交互に使う。

| オフセット | 長さ | 内容 |
| ---: | ---: | --- |
| 0 | 8 | ASCII `SUNSH`、形式 1、要求長 32、最大応答長 96 |
| 8 | 1 | 要求番号。1〜255 を循環、0 は未発行 |
| 9 | 1 | 応答完了時にターゲットが書く番号 |
| 10 | 1 | 応答長。CRC 込み 3〜96 B |
| 11 | 1 | タスクが poll ごとに加算する生存カウンタ |
| 12 | 96 | 先頭 32 B に要求を置き、同じ先頭位置から応答を返す |

1. ホストは SRAM 内の識別子、領域の範囲、生存カウンタの変化、前回要求の完了を確認する。シェルを検出できない場合は有効化したイメージとタスクの動作を確認する。
2. 要求は操作番号、引数長、引数と残りのゼロ埋め領域（合わせて 29 B）、CRC の計 32 B。ホストは本文を書いて照合し、要求番号を最後に発行する。応答まで本文を再利用しない。
3. タスクは新しい番号の要求だけをコピーして検査する。応答は操作番号、結果（0 成功、1 不正要求、2 応答過長）、本文、CRC の順。応答長を書いてから応答番号を公開する。
4. ホストは応答番号、長さ、操作番号、CRC と本文形式を検査する。切断・タイムアウト時に自動再送しない。CRC-8 は多項式 0x07、初期値は要求番号、上位ビットから処理、最終 XOR なし。要求・応答とも末尾の CRC を除いたフレーム全体が対象。

### 拡張操作の形式

操作 1〜6 および 8 の引数長は 0。操作 7 は引数長 1 で開始 ID（u8、初回 0）を指定する。
操作 6・7・8 は診断を有効にした場合のみ受理する（操作 8 は `poll_with_kernel_and_boot` 使用時のみ）。共有領域の長さは変わらない。

- 操作 6（`status` / `cpu` / `fault`）はタスク数とタイマー数の設定が各 255 枠以下の構成で使える。本文は操作 5 の 13 B、タスク数・使用中タイマー数・障害停止数（各 u8）、累積隔離件数（u32）、非 Idle・Idle の累積 tick 数（各 u64）の計 36 B。
- 操作 7（`ps` / `stack`）は次の開始 ID（u8、0 で完了）の後に、開始 ID から 4 枠のうち登録済みのタスクを ID 順に返す。PC は完了までページを読み進める。各行は取得時点の値であり、行間でタスク状態が変わり得る。
- 各行は ID、状態（0 Ready / 1 Running / 2 Blocked / 3 Sleeping / 4 Faulted）、実効優先度、Idle フラグ、障害種別（`FaultKind` の番号、通常 0）が各 u8。続くディスパッチ回数、実行 tick 数、スタック有効容量、観測最大使用量が各 u32。1 行は 21 B で、4 行でも CRC 込み 88 B に収まる。
- 操作 8（`boot`）の応答本文は 21 B 固定：リセット要因ビット（`ResetReason` の u16）、クラッシュ有無（u8: 0 なし / 1 あり）、`task_id`（u8）、`fault_kind`（u8）、`program_counter`・`link_register`・`fault_addr`・`cfsr`（各 u32 LE）。クラッシュなし時は詳細フィールドがすべて 0。

### ホストツールの構成

`tools/updi/` はプローブ・MCU 非依存のプロトコル層 [`tools/updi/mailbox.py`](../tools/updi/mailbox.py)（`MemoryWindow`・`crc8`・`request`・`decode`・`discover`・`Terminal`）と、PICkit 4 / UPDI 固有の転送層 [`tools/updi/pickit4.py`](../tools/updi/pickit4.py)（`ATMEGA4809_WINDOW`・USB ガード・`session`）に分離されている。[`tools/updi/shell.py`](../tools/updi/shell.py) はこれらを組み合わせる薄い CLI エントリポイントであり、将来の SWD / JTAG バックエンドからも `mailbox.py` をそのまま再利用できる。

## 実機なしの検証

```bash
cargo test -p sunshow-config
cargo test -p sunshow-subsys probe_mailbox
cargo test -p sunshow-atmega4809-app
python3 -B -m unittest discover -s tools/updi
```

プローブ用ライブラリを導入した環境で実行すると、模擬 USB 転送の試験も走る。実際の USB デバイスは使用しない。

有効・無効の両方で AVR release をビルドし、`avr-size -A target/avr-none/release/atmega4809_fw.elf` で Flash（.text + .rodata + .data）と静的 SRAM（.data + .bss + .noinit）を比較する。割り込みを含む最大スタック使用量は別途実測が必要。
