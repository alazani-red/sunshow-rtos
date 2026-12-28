# ATmega4809 の ADC0・VREF と内蔵 EEPROM

開発版 0.4.0+0、2026-12-21。対象は [sunshow-avr-mega0](../crates/sunshow-avr-mega0)。既定では両方とも無効。`adc` と `eeprom` を個別に選べる。追加依存、ヒープ、静的な共有状態、専用タスク、ISR は不要。

| モジュール | 担当 | 呼び出し側が決める事項 |
| --- | --- | --- |
| [adc](../crates/sunshow-avr-mega0/src/adc/mod.rs) | 内部基準、分周、外部入力の 10 bit 単発変換 | 配線、PORT、電源条件、取得周期、信号源に応じた整定時間、換算・校正 |
| [eeprom](../crates/sunshow-avr-mega0/src/eeprom/mod.rs) | バイト更新、範囲検査、完了判定、検証 | 書き込み許可範囲、記録形式、電源断時の復旧、書き換え寿命の管理 |
| [deadline](../crates/sunshow-avr-mega0/src/deadline.rs) | 循環する時刻での期限判定 | 単調時計とポーリングのスケジューリング |

`sunshow-hal` の `HalError` と `sunshow-arch` の短い排他区間を再利用した。ページ消去を前提にする NOR Flash と EEPROM では更新の単位と完了条件が異なる。共通 HAL の既存契約は変更していない。各デバイスの所有者は起動時に一度だけ生成する。実機 MMIO とホスト試験用の模擬レジスタは別実装で、手順と状態管理を共有する。

## 時刻とポーリング

`now_ms` は単調時刻の下位 16 bit。期限長は 1～32,767 ms。進行中は 32,767 ms 以内の間隔で呼ぶ。各回で完了を先に調べ、未完了で期限に達したときだけタイムアウトにする。完了の実時刻は取得しない。時計の量子化とタスクの起動間隔を考慮して期限を決める。待ちループや自動再試行は行わない。

## ADC0 と VREF

`unsafe Mega0Adc::init(Config)` は無効状態の ADC0 を取得し、無効のまま設定する。割り込みや別タスクを含め ADC0 を排他所有する。設定中の VREF.CTRLA への書き込みも直列化する。上位側は利用可能な AIN 端子を入力にし、デジタル入力バッファとプルアップを無効にする。

| `Config.reference` | ADC0REFSEL | 最低 VDD | CLK_ADC | SAMPCAP |
| --- | ---: | ---: | ---: | ---: |
| `V0_55` | 0 | 1.8 V | 100～260 kHz | 0 |
| `V1_1` | 1 | 1.8 V | 200～1,500 kHz | 1 |
| `V1_5` | 4 | 2.0 V | 200～1,500 kHz | 1 |
| `V2_5` | 2 | 3.0 V | 200～1,500 kHz | 1 |
| `V4_3` | 3 | 4.8 V | 200～1,500 kHz | 1 |

- `vdd_mv` は想定最低電圧。上限 5.5 V、内部基準は VDD − 0.5 V 以下。一般品の電源別上限 5/10/20 MHz も検査する。高温品などの個別の速度等級は呼び出し側で確認する。
- `clk_per_hz` と `Prescaler`（2～256 の 2 のべき乗）から分周後の周波数を検査する。端数を切り捨てず、範囲外ならレジスタに書き込まない。10 bit の条件内では Div256 に適合する周辺クロックはない。
- 無効のまま 10 bit、積算なし、連続動作・イベント・割り込み・窓比較なし、25% duty に設定する。VREF.CTRLA は ADC0REFSEL だけを変更する。CTRLB の強制起動ビットには触れない。
- `enable()` で内部基準を自動要求する。初回の安定待ちには CTRLD.INITDLY の 128 周期を使用する。最短約 85 µs。VREF 起動 25 µs、ADC 起動 22 µs は代表値であり、安定を検出するフラグはない。
- `start(channel, now_ms, timeout_ms)` は AIN0～15 の MUXPOS を選択し、RESRDY だけを W1C でクリアして STCONV をセットする。切り替え後のサンプリング時間は `2 + sample_len` 周期（追加 0～31）。高インピーダンスの信号では実測して選ぶ。初回の所要時間は概算で `(128 + 13 + sample_len) / CLK_ADC` 秒。最遅で約 1.72 ms。
- `poll(now_ms)` は未完了なら `Ok(None)`。RESRDY が立てば RESL → RESH の順で一度だけ読み、`Ok(Some(0..=1023))` の範囲で返す。結果の読み出しでフラグが消える。完了まで Idle 以外のスリープを避ける。Power-Down による中断後の結果は無効。
- `disable()` で変換と未回収の結果を破棄する。基準・分周・時間の変更は無効時に `configure(config)`、続けて `enable()`。有効状態は `is_enabled()` で取得する。
- 不正設定・無効時の開始・要求のない poll は `InvalidConfig`、使用中の再設定・二重開始は `BusBusy`。期限切れは `Timeout`、予期しない無効化や 10 bit を超える結果は `HardwareFault`。後二者は無効化するので、原因を確認して再度有効化する。

[Microchip DS40002173C §6.5.6](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=32)、[§18](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=181)、[§29](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=402)、[§32.15～16](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=476) を参照。[DS80000867、Rev. B の ADC に関する 4 件](https://onlinedocs.microchip.com/oxy/GUID-E77985B2-9632-4D97-ACFF-FC982BE3F283-en-US-14/GUID-669659AD-ECE7-4778-9C4D-F12B5560C152.html) を考慮し、連続変換やイベント起動の停止に依存しない。1.5 MHz 超は使用しない。別の制御元が稼働させた ADC を強制的に取り上げない。

## EEPROM と NVMCTRL

`unsafe Mega0Eeprom::new()` は状態を生成するだけで、実機では AVR 向けに限り公開する。EEPROM はデータ空間 0x1400～0x14FF、64 B × 4 ページ。相対アドレスは 0～255。Flash、USERROW とページバッファを共有する。別タスク、ISR、外部プログラマからの同時操作を防ぎ、EEREADY 割り込みは使用しない。自己プログラミング可能なコード領域から発行する。

| 操作 | 挙動 |
| --- | --- |
| `read_byte(offset)` / `read(offset, dest)` | 全範囲を先に検査する。長さ 0 の場合に限り offset 256 も可。Busy 中と未検証時は読み出さない |
| `Mega0Eeprom::is_busy()` | STATUS の EEBUSY または FBUSY。false でも未検証の書き込みがあり得る |
| `ByteEeprom::is_busy()` / `EepromJournalStore::is_busy()` | ハードウェアの Busy と未検証の書き込みを含む。`poll_write` による読戻し検証が必要 |
| `start_write_byte(offset, value, now_ms, timeout_ms)` | 同値なら `Ready(())`、物理更新を開始したら `Pending` |
| `poll_write(now_ms)` | Busy 中は `Pending`。解除後に WRERROR と読み戻しを検査し、成功時だけ `Ready(())` |
| `write(offset, data, timeout_ms)` | 全体を検査し、借用スライスと所有者を保持する `Write` を返す。期限はバイトごと |
| `Write::poll(now_ms)` / `position()` | 1 回で最大 1 バイトを開始、検証またはスキップ。未完了の先頭位置を参照できる。エラー時はその位置で停止し、再度呼んでも同じエラーを返す |

[`EepromJournalStore`](../crates/sunshow-journal/src/lib.rs) では `Update::advance` が `Writing` を返した後と `Update::commit` の成功後に、ストアの `is_busy()` を確認する。true なら **false になるのを待たずに** `poll_write(now_ms)` を周期的に呼ぶ。未検証のバイトはポーリングするまで残る。`Ready(())` を受け取るか、同値で最初から false なら、次の `advance` へ進む。確定印の検証後、`advance` が `Verified` を返せば保存完了。

Busy 中のメモリ読み出しは CPU を待たせる。起動直後から両 Busy を確認し、書き込み時は共用バッファの PBC、対象 1 バイトのストア、ERWP の発行のみを短い排他区間に収める。PBC は揮発性バッファだけを消去する（7 クロック）。前の内容との AND や他のバイトの巻き込みを防ぐ。EEPROM で ERWP の消去・書き込み対象になるのはロードしたバイトだけ。各コマンドで CPU.CCP に SPM キー 0x9D を出力し、直後の命令で NVMCTRL.CTRLA に書く。IOREG 用の 0xD8 は使用しない。ERWP の代表値 4 ms は最大時間ではない。発行後は割り込み状態を復元し、他の処理に戻る。

`OutOfRange`、`InvalidTimeout`、`Busy`、`NoWrite`、`Write`（WRERROR）、`Verify`（不一致）、`Timeout` を区別する。タイムアウト後も物理操作は終わっていない可能性がある。Busy が消えるまでは再投入や読み出しを拒否する。解除後は記録を再読し、上位で整合性を確認する。複数バイトの更新には原子性も巻き戻しもない。途中で `Write` を破棄したら開始済みのバイトだけを所有者の `poll_write` で回収する。リセットによる中断で対象バイトの値は保証されない。

[DS40002173C §7.5](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=40)、[§9.3～9.5](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=75)、[§32.20](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=483) を参照。上記 Rev. B の一覧に NVMCTRL 固有の項目はない。

## 試験

```sh
cargo test --locked --offline -p sunshow-avr-mega0 --features adc
cargo test --locked --offline -p sunshow-avr-mega0 --features eeprom
cargo test --locked --offline -p sunshow-avr-mega0 --all-features
```

- [ADC 9 件](../crates/sunshow-avr-mega0/src/adc/tests.rs) は基準・電源・分周境界、比較器設定の保持、変換開始順、古いフラグ、未回収結果、複数入力、読み出し順、時刻の周回、再開と異常値を模擬した。
- [EEPROM 11 件](../crates/sunshow-avr-mega0/src/eeprom/tests.rs) は全 256 B とページ境界、範囲外、同値、両 Busy、バッファ異常、書き込み失敗、検証不一致、タイムアウト、途中破棄とリセットを模擬した。循環記録は準備印・本文・確定印の各バイト境界で再起動し、保存済みの内容だけで最新の確定値を読み出し、次の世代を保存できることを確認した。
- 既存 5 件を含め全 25 件がホストで成功。AVR 向けには両機能の個別・同時リンク、逆アセンブルで RESL → RESH と各 CCP → CTRLA の命令順を確認した。実機での入力精度、整定時間、割り込み遅延、保存、電源断、スタック最大使用量は未確認。
