# Quectel BG95-M3 ドライバ仕様

対象は BG95-M3 の内蔵 GNSS と LTE 通信。共通ドライバに測位 API を統合し、モデムごとに一つの制御経路で無線の切り替えを管理する。以下の実装範囲と、将来の複数接続・電源管理を含む設計目標を区別する。

## ビルド時の機能選択

`sunshow-drivers` の既定は従来の診断・通信機能一式。初期設定、遠隔診断、端末情報、事業者選択、温度と各認証は明示的に選択する。使用する機能を絞る場合は依存側で `default-features = false` を指定し、必要な機能を追加する。AT、SIM、網登録・アタッチ、APN、PDP、無線の停止・再開とモデムの終了は基本構成で使える。複数の依存元から有効化された機能は統合されるので、最終的な機能を `cargo tree -e features -i sunshow-drivers` で確認する。

| Cargo feature | 追加する機能 |
| --- | --- |
| `bg95-operator` | 事業者の照会、数値表示、手動失敗時に自動へ移行する選択と自動選択 |
| `bg95-identity` | IMEI、モデム詳細版、ICCID、IMSI、MSISDN の個別照会 |
| `bg95-rssi` | `Request::Rssi` による CSQ 単独照会。通常の網照会には不要 |
| `bg95-temperature` | QTEMP によるモデム内温度の照会 |
| `bg95-apn-auth` | APN のユーザー名・パスワード・認証方式、または `CGDCONT` による APN 単独設定 |
| `bg95-mqtt-auth` | MQTT にログイン情報の設定と再接続での再利用を追加 |
| `bg95-gnss` | 測位と中止、優先モードの照会・切替、網優先への復帰 |
| `bg95-xtra` | GNSS と XTRA の状態・設定、モデム内蔵のダウンローダによる補助データ更新 |
| `bg95-xtra-init` | GNSS と初期設定用の `Driver::init_xtra_auto()`。単独で選ぶと手動取得・有効期限管理・ファイル操作は含まない |
| `bg95-ufs` | UFS 容量照会。XTRA も有効な場合に限り UFS の補助データファイルを確認・手動注入 |
| `bg95-mqtt` | 内蔵 MQTT の設定、接続、購読、受信、QoS 0/1 送信、切断 |
| `bg95-mqtt-extra` | `bg95-mqtt` に追加購読・解除と別宛先への QoS 0 送信を追加。バッファは通常サイズ |
| `bg95-remote` | `bg95-mqtt-extra` に単一行の診断 AT と応答取得を追加し、送受信バッファを拡張 |
| `bg95-mqtt-check` | MQTT と、明示的な既存接続確認、任意の試験送信、測位後の自動再開への切替 |
| `bg95-ping` | IP PING |
| `bg95-dns` | 明示的な DNS 照会 |

既存のステージ番号は機能選択によらず維持する。`bg95-operator` を選ぶと `Stage` の末尾に `OperatorRead`、`OperatorSelect`、`OperatorFormat` が加わる。未対応の要求は通常の待機中に `Error::Argument` となり、AT は発行しない。対応する AT 生成と応答解析、不要なバッファをビルド時に除外する。PDP 失効通知は常に処理する。

- 測位 API は GNSS、`configure` と `read_message` は MQTT、`set_mqtt_auto_resume` は MQTT 確認機能を有効にした場合に利用できる。確認機能なしの `configure` では `probe` に空スライスを指定する。
- `Status::ufs` と `Status::xtra` はそれぞれの機能を選択したときだけ公開する。`Xtra::file_bytes` は両方が有効なときだけ存在する。
- 内蔵 MQTT の Keep Alive と通常の PUBACK、SUBACK、切断通知は `bg95-mqtt` に含む。IP PING や MQTT 確認機能を外してもこれらの監視は可能。

基本構成と GNSS・XTRA・MQTT を組み合わせる例を示す。

```sh
cargo test --locked -p sunshow-drivers --no-default-features
cargo test --locked -p sunshow-drivers --no-default-features --features bg95-xtra,bg95-mqtt,bg95-ping,bg95-dns
```

### 事業者の選択と照会

[選択 API](../crates/sunshow-drivers/src/bg95/operator.rs) は `bg95-operator` 単独で利用できる。処理中も既存の UART と `poll` を進める。選択の時期、SIM ごとの優先先、登録状態の判定、長時間の未登録時の対応は利用側で決める。

| 要求 | AT | 動作 |
| --- | --- | --- |
| `request_operator()` | `AT+COPS?` | `operator()` でモード 0・1・2・4、任意の表示形式、数値形式で返った場合の PLMN を取り出す。事業者未選択のモードのみの応答も受け付ける |
| `numeric_operator_format()` | `AT+COPS=3,2` | 表示形式だけを数値にする。登録・解除を要求しない。英数の事業者名から PLMN を推定せず、必要なときに設定してから再照会する |
| `select_operator(Some(plmn))` | `AT+COPS=4,2,"<PLMN>"` | 指定先への手動選択に失敗した場合にモデムが自動選択へ移る。アクセス技術を指定しない |
| `select_operator(None)` | `AT+COPS=0` | 自動選択を要求する |

- `Plmn::new` は ASCII 数字 5～6 桁のみ許可し、`as_bytes()` は先頭ゼロも返す。不正入力の `None` と意図した自動選択を呼出し側で区別する。
- `operator()` は要求に対応する 1 件の正常応答と終端 OK を得てから次の要求まで有効。数値 PLMN は引用符付きで、AcT が付く場合は 0・8・9 を受け付ける。欠落・不正・重複は `Malformed`。UART 欠落・リセットでも結果を破棄する。登録変化通知は `take_registration_urc()` で別に扱う。
- `select_operator` は MQTT の接続要求中・接続中なら `Busy`。選択要求時は以前の登録・アタッチ・電波強度・PDP の観測を無効化する。終端 OK の後も `Request::Net`、`Request::Pdp` などで確認する。
- [Quectel AT Commands Manual V2.0 §6.2](https://quectel.com/content/uploads/2021/03/Quectel_BG95BG77BG600L_Series_AT_Commands_Manual_V2.0-2.pdf#page=59) は即時反映・自動保存、最大応答 180 秒と記載。各要求の応答期限を 180 秒にした。タイムアウト後は `Request::At` で再同期し、選択状態と登録を確認する。終端が届かない場合の設定成否、モード 4 の登録成功後に圏外へ入った際の動作、再起動後の実際の保持内容と探索時間は対象機での確認が必要。全事業者検索・履歴消去・設定の自動再発行はしない。

[仮想 UART 試験](../crates/sunshow-drivers/src/bg95/tests/operator.rs) は `cargo test --locked -p sunshow-drivers --no-default-features --features bg95-operator` で実行する。MQTT との併用試験には `--all-features` を使う。

### 端末・SIM 情報と温度の個別照会

[照会 API](../crates/sunshow-drivers/src/bg95/info.rs) は接続前・接続中ともに 1 項目ずつ要求できる。診断 AT 転送や MQTT への依存はない。要求受理後は通常どおり `poll` と UART の送受信を進める。`busy() == false` かつ `status().error == None` を確認し、次の要求を開始する前に結果を読む。

| 要求 | AT | 成功時の読み出しと検査 |
| --- | --- | --- |
| `request_identity(Identity::Imei)` | `AT+GSN` | `identity(Identity::Imei)` で 15 桁。先頭ゼロを保つ。検査は桁数と数字のみ |
| `request_identity(Identity::Revision)` | `AT+QGMR` | `identity(Identity::Revision)` で BG95 から始まる 5〜64 B の英数字・ピリオド・下線・ハイフン |
| `request_identity(Identity::Iccid)` | `AT+QCCID` | `identity(Identity::Iccid)` で 18〜20 桁。19 桁直後の充填文字 F は除去 |
| `request_identity(Identity::Imsi)` | `AT+CIMI` | `identity(Identity::Imsi)` で 6〜15 桁 |
| `request_identity(Identity::Msisdn)` | `AT+CNUM` | `identity(Identity::Msisdn)` で最初の番号欄から先頭の + を除いた 1〜15 桁。応答行なしで OK は未登録として None |
| `request_temperature()` | `AT+QTEMP` | `temperature()` で `Temperature { pmic, xo, pa, extra }`。符号付き 0.01 ℃ 単位。整数または小数 2 桁まで。第 4 値がなければ extra は None |

- 各 ID は借用した ASCII 列。送信済み AT の領域を再利用し、Status に識別子を含めない。未完了・別項目・失敗・次要求の開始・UART 欠落・電源断では取得できない。保管、再照会の時期、未登録時の扱いと業務電文は利用側で定める。
- 照会と APN 設定は送受信中に `Busy`、無線復帰中断後に `Restore`、AT 再同期が必要な状態で `Unverified`。後者は通常の `start(Request::At)` で同期を取り直せる。各操作は 5 秒で打ち切る。終端 OK があっても要求した値の欠落や書式異常は `Malformed`。CNUM 未登録は上表の例外。
- 既知の非同期通知は通常経路で処理する。応答名は機能選択に応じた表で完全一致を確認し、下り MQTT の名前を最初に調べる。照会中に MQTT が切断されても、正常に取得した端末情報は有効。遠隔診断を併用している場合は照会の終端が不明なままタイムアウトすると接続・購読を失効させる。

[Quectel AT Commands Manual V2.0 §11.6](https://quectel.com/content/uploads/2021/03/Quectel_BG95BG77BG600L_Series_AT_Commands_Manual_V2.0-2.pdf#page=163) の 3 値に加え、[BG95-M3 の 4 値の報告](https://forums.quectel.com/t/bg95-m3-at-qtemp-changes-after-firmware-r02a04-01-200-01-200/40063) を考慮した。第 4 値のセンサーと対象モデム版での QGMR・CNUM・QTEMP の実応答は実機確認が必要。

### APN と MQTT の認証

[認証 API](../crates/sunshow-drivers/src/bg95/auth.rs) は引用符・バックスラッシュを除く印字可能な ASCII を受け付ける。制御文字・長さ超過は `Error::Argument`。長さは固定バッファに収めるためのドライバ上限。送信途中で切り詰めない。

- `set_pdp_context(apn)` は `AT+CGDCONT=1,"IP","<apn>"` の 1 行だけを送る。APN は 1〜72 B。MQTT 接続要求中・接続中は受け付けない。戻り値の `Ok(())` は要求受理を表す。`Stage::Apn` で終端応答を待ち、成功後に呼出し側が PDP を有効化する。以前の認証設定が消去されたかは確認しない。
- `set_apn(apn, username, password, auth)` は CID 1 の IPv4 を `QICSGP` で設定する。APN 1〜72 B、ユーザー名・パスワード各 0〜128 B、3 項目の合計は 167 B 以内。`ApnAuth` は `None`（0）、`Pap`（1）、`Chap`（2）、`PapOrChap`（3）。両欄が空でも方式を明示する。MQTT 接続要求中・接続中は設定を変更しない。従来の `Request::Apn` は空欄・方式 0 のまま。モデム側の設定保存に注意し、PDP の有効化は別途要求する。参照は Quectel TCP/IP Application Note V1.2 §2.3.1。
- `configure_authenticated(host, port, id, topic, probe, MqttLogin { username, password })` は接続先と認証値をまとめて検査して保持する。ユーザー名は必須、パスワードと合わせて 120 B 以内。パスワードは `None` で省略、`Some(b"")` で空文字を送る。従来の ID 上限は 48 B。[QMTCONN](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf#page=15) は `Connect`、`ConnectActive`、再接続で同じ設定を使う。AT の OK と最終結果を区別し、拒否コードは従来どおり `Stage::Login` の `Error::Mqtt` に返す。
- `reset_transport()` 後も MQTT 認証値を保持する。無認証の `configure` が成功すると旧値を消す。設定失敗時は従前のプロファイルを維持する。MQTT 認証を外すと 126 B の追加保存領域は不要。
- 認証値の供給、接続先と SIM の選択、永続化、通信路の保護、診断操作の認可は利用側の責務。生の AT 送受信やエコーには認証値が含まれる。ログや診断転送に含めず、APN の設定読み出しなどを遠隔利用者へ開放しない。保持用 RAM やモデム内も含めた完全消去は保証しない。

[照会試験](../crates/sunshow-drivers/src/bg95/tests/info.rs) と [認証試験](../crates/sunshow-drivers/src/bg95/tests/auth.rs) は模擬 UART と仮想時刻で個別に実行できる。

```sh
for feature in bg95-identity bg95-temperature bg95-apn-auth bg95-mqtt-auth; do
    cargo test --locked -p sunshow-drivers --no-default-features --features "$feature"
done
cargo test --locked -p sunshow-drivers --all-features
```

### 追加購読と診断 AT

[追加操作 API](../crates/sunshow-drivers/src/bg95/remote.rs) はクライアント 0 の主購読成立後に利用する。追加購読だけが必要な場合は `bg95-mqtt-extra` を選ぶ。通常の MQTT と同じ固定領域を使い、診断 AT の送受信処理は含まない。

| 機能 | 送信用 AT 行 | `publish_extra` 宛先＋本文 | 受信行 | 下り本文 |
| --- | ---: | ---: | ---: | ---: |
| `bg95-mqtt-extra` のみ | 192 B | 166 B | 240 B | 96 B |
| `bg95-remote` 有効 | 255 B | 229 B | 255 B | 200 B |

- `subscribe_extra` と `unsubscribe_extra` は別の固定トピックを 1 件ずつ購読・解除する。購読 QoS は 0。`publish_extra` は QoS 0、retain なしで送信する。いずれもトピックは 1〜64 B、主購読と同一の名前・ワイルドカードは不可。送信本文は 1 B 以上で、宛先との合計上限を超えると AT 発行前に `Error::Argument` を返す。
- 各操作の期限は 20 秒。OK 受理後にクライアントと要求番号に対応する最終結果を待つ。QoS 0 送信の番号は 0。成功や追加購読の拒否では主購読の状態や最終確認時刻を更新しない。切断・受信異常・タイムアウト時は接続と購読を失効させる。再接続前に必要な AT 再同期を行う。
- 追加購読の成否と再接続時の再購読はアプリケーションで管理する。受信は主購読と共通の `read_message()` で次の行までに回収する。本文長が上限内でもトピックやメッセージ番号などを含む通知全体が行上限を超えると受信異常になる。

以下の診断 API は `bg95-remote` の指定時だけ使える。

- `diagnostic_at` はアプリケーションで許可した単一行を受け取る。ドライバは操作の権限を判定しない。接続や UART の設定変更、入力待ち・バイナリ転送など、他の処理を妨げる操作をアプリケーション側で除外する。終端応答の期限は 5 秒。受信異常やタイムアウトでは接続を失効させ、通常要求で再同期する。
- 結果は `diagnostic_response()` で次の操作を始める前に読む。応答行の間を `**`、二重引用符・バックスラッシュ・非表示文字を `*` にし、終端の OK / ERROR / CME を含め先頭 196 B まで。入力と同名の応答と一般の本文行を収集し、認識した非同期通知を除く。追加の本文領域を確保せず `publish_diagnostic_response` で 33 B までの宛先に送信できる。

- `diagnostic_probe` は `bg95-ping` または `bg95-dns` を併用するとき、対応する `Request::Ping` または `Request::Dns` だけを受け取る。アプリケーションは `valid_ping_ip` と `valid_dns_host` を使って引数を検査できる。既存の単発操作と同じ CID 1、期限（PING 10 秒、DNS 65 秒）、未確定応答の再使用防止を使う。
- 受付 OK を受信しても完了しない。PING は送信先に一致する応答と集計、DNS は件数と最後の IPv4 までを待ち、対応する結果行または明示エラーを `diagnostic_response` に残す。受付 OK と無関係な通知は含めない。196 B 上限を超えても完了まで待つ。中断や期限切れの途中結果は破棄する。通常の `start(Request::Ping(...))` と `start(Request::Dns(...))` は遠隔返信を生成しない。

追加操作と診断をそれぞれ仮想 UART で試験する。実機での通知順序、追加購読中の通信途絶、最大長の送受信は別途確認する。

```sh
cargo test --locked -p sunshow-drivers --no-default-features --features bg95-mqtt-extra
cargo test --locked -p sunshow-drivers --no-default-features --features bg95-remote
cargo test --locked -p sunshow-drivers --no-default-features --features bg95-remote,bg95-ping,bg95-dns
```

### XTRA の自動取得を初期設定する場合

`bg95-xtra-init` は `bg95-xtra` と独立している。前者だけの場合は `Status::xtra` を保持しない。モデムの起動確認後、GNSS を動かす前かつ通信開始前に `Driver::init_xtra_auto()` を明示的に呼ぶ。通信中や既知の測位中は拒否する。完了まで他の要求と同じく UART と `poll` を進め、`busy()` が解除されたときに `status().error` を確認する。

1. `AT+QGPSXTRA?` と `AT+QGPSCFG="xtra_autodownload"` を照会する。両方が 1 なら書き込みも再起動も行わない。
2. 0 の項目だけを 1 に設定し、変更時のみ `AT+CFUN=1,1` でモデムを一度再起動する。OK 後、APP RDY を含めて再起動段階の期限は 45 秒。再同期して両方を再照会する。
3. 読み戻し不一致は `Error::Unverified`。エラー時に書き直しや再起動を繰り返さない。部分的な設定変更や再起動が未反映の可能性があるので、再確認は次のモデム起動後に行う。設定値の一致はファイルの取得成功を意味しない。

[Quectel GNSS Application Note V1.3 §1.4.4.2](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=26) に従い、取得と適用は測位開始時にモデムが判断する。APN、衛星構成、有効期間、テストモードには触れない。モデム側を出荷時に設定済みなら、初期設定と手動取得を両方除外できる。

```sh
cargo test --locked -p sunshow-drivers --no-default-features --features bg95-xtra-init,bg95-mqtt,bg95-ping,bg95-dns
```

## 全機能を有効にした場合の動作

**無線の復帰は MQTT の利用を前提にしない。** `Driver::new()` のまま `Restore`、`Net`、`Pdp`、`Deactivate`、`Activate` を使える。アプリは各操作の最終結果と `registration`、`attached`、`pdp` を個別に確認する。登録や再接続のポリシー、上位プロトコル、再試行間隔はアプリが決める。

- 測位後の後処理と `Restore` の標準動作は GNSS 停止と WWAN 優先・ロード完了の確認まで。`restored` だけで PDP やアプリの到達性を判断しない。MQTT 設定済みでも暗黙の PDP 確立、接続確認、送信、再接続、再購読は行わない。
- MQTT を使う場合も測位開始時に購読解除しない。通信を休止した後に既存セッションが残れば `Resume::Unverified` で返し、接続と最終応答時刻を未確認にする。アプリが必要に応じて網と PDP を確認し、`PublishQos1` か `Subscribe` で再確認できる。PUBACK は購読成功の代用にならない。切断を検出した場合は既存接続を無効にする。
- 従来の診断用の自動確認・再接続を必要とする利用側は、明示的に `set_mqtt_auto_resume(true)` を指定する。既定は `false`。明示的な `Check` はこの設定にかかわらず実行できる。測位中の接続維持と下りメッセージの到達は実機で検証する。

## 使い方

[公開 API](../crates/sunshow-drivers/src/bg95/mod.rs)・[AT 生成](../crates/sunshow-drivers/src/bg95/command.rs)・[行解析](../crates/sunshow-drivers/src/bg95/parse.rs)・[状態遷移](../crates/sunshow-drivers/src/bg95/state.rs)・[仮想 UART 試験](../crates/sunshow-drivers/src/bg95/tests.rs)

- `Driver::new()` をモデムごとに一度生成する。電源投入と起動時 AT 試験は利用側に任せる。単一の処理経路から、要求の直前を含めて `poll(now_ms)` を呼び、RX を順に `rx_byte` に渡す。欠落時は `rx_fault()` を先に呼ぶ。送信は `tx_byte()` で取り出し、UART に受理されたバイトだけ `tx_sent()` で進める。電源喪失は `power_lost()` で通知する。
- 同時実行は 1 件。時刻は折り返す u32 の単調ミリ秒値。絶対期限は現在から 2³¹ ms 未満とする。要求の受理と完了を分け、`busy()` が false になったら `status()` の `error` と `failed_at` を次の要求前に取得する。失敗後の再同期は 500 ms の待機後に CFUN の値と終端を照合する。
- `Driver::pdp_conflict()` は CID 1 の失効通知の記録と、同じ CID に有効な IPv4 があるという観測の両方が残るときだけ真。照会の完了と `status().error` は別途確認する。単なる照会や読み出しでは失効記録を消さない。解放・確立・無線切替の成功またはモデムのリセット等で解除する。再構築の判断・待機はアプリが担当する。 製品 AVR の照会省略構成ではこの API も省く。
- V04 の製品セッションでは `start_session(Request::Deactivate)`、`start_session(Request::Activate)` で CID 1 を張り直す。再試行と給電は呼び出し側が管理する。CID 1 の失効通知は接続・購読を直ちに無効化する。
- `start(Request::Net)` は SIM、RF、登録、アタッチ、電波強度を照会する。登録の変化通知と照会結果は別に保持する。圏外判定はしない。`Pdp`、`Apn`、`Activate` はコンテキスト 1 の IPv4 用。APN は認証なし。IP アドレスの値は返さない。
- `request_fix(Priority::Gnss | Priority::Wwan, fix_deadline, restore_deadline)` と `cancel_fix(id)` を使用する。初版は下記の通知を個別イベントとしてキューに積まず、`status()` の `fix_id`、`fix`、`fix_error`、`restored`、`resume` で公開する。未測位応答回数は `no_fix_count`。位置は度の 10 万倍、時刻は UTC の hhmmss、日付は ddmmyy。復帰できない場合は `Request::Restore` で再確認する。
- `configure(host, port, id, topic, probe)` の後、`Connect` でクライアント 0 を接続し単一の topic を QoS 0 で購読する。試験用の平文・認証なし構成。プロファイル各文字列の上限は順に 64、48、64、48 バイト。`Publish` は同じトピックへ QoS 0、retain なし、最大 72 バイト。`PublishQos1` は個別のトピックを指定する。AT 引数は表示可能 ASCII で二重引用符とバックスラッシュを除く。
- `Check` または明示的に有効化した測位後の自動確認時、probe が空でなければそのトピックに `ping` を QoS 1・retain なしで送る。空なら未確認とし、明示的な `Subscribe` で購読再確認もできる。測位後の登録待ちは最大約 30 秒、MQTT 復帰の全体期限は 300 秒。1 回の確認につき再接続は 1 回まで。常時監視の実行周期、失敗後の再要求は利用側で決める。切断は `Disconnect` を使う。
- 下りはインラインの `+QMTRECV` を受信する。`bg95-mqtt` では本文に限り ESC をデータとして渡す。解釈はアプリ側に任せ、並行する AT 応答の成功・失敗と混同しない。受信行 240 バイト、トピック 64 バイト、本文 96 バイトまで。`read_message()` で未読の 1 件をその場で回収する。上書きやサイズ超過は `dropped`、UART 欠落や行長超過は `rx_errors` に記録する。即時回収が必要な場合、受信行ごとに呼び出す。
- 複数クライアント・複数購読の自動管理、TLS、任意バイナリ、電源終了要求の調停、永続的な接続管理は今後の拡張範囲。モデムに識別番号がない操作は遅延した同種の最終結果を完全には識別できない。実機でのブローカー試験は §7 に従う。

```sh
cargo test --locked -p sunshow-drivers bg95
```

### 受信異常と網照会

- 待機中も `rx_fault()` で `failed_at = Idle`、`error = Some(Error::Rx)` を次の要求まで通知する。既に検出した `Reset` は保持する。次要求は再同期を経る。アプリ側は通知欠落時に以前の網観測を破棄する。
- `bg95-rssi` の `Request::Rssi` は `AT+CSQ` を単独で発行し、直前の CSQ だけを破棄する。SIM・登録・アタッチの照会は行わない。完了後に `error` がなく `csq` がある場合にだけ今回の値として使う。閾値、測定周期、99 の扱いは利用側が決める。
- `Request::Net` の最後の CSQ が値なしの終端 OK だけでも、同じ要求で取得した SIM・無線・登録・アタッチは有効。`csq = None` を数値の 99 と区別する。書式異常、タイムアウト、受信欠落は引き続きエラー。

## PDP の再構築と電源通知

製品 AVR の `bg95-session-only` は手動 PDP 照会、IP の応答解析、`Status.pdp`、暗黙の再活性化を除外する。`bg95-mqtt-check` を併用すると汎用機能を優先する。通常・手動診断とホストの汎用試験では従来の照会を利用可能。セッション用 API の AT 列はホストでも同じ。

- `start_session(Request::Deactivate)` は `AT+QIDEACT=1` の OK・ERROR・CME ERROR を受け取れば完了。45 秒の無応答や UART 異常は失敗。後続の IP 照会はない。手動の `start` は明示エラーを従来どおり返す。
- `start_session(Request::Activate)` は `AT+QIACT=1` の終端 OK だけで次へ進む。明示エラー、150 秒の無応答、処理中の CID 1 失効は失敗。アドレスを照会・推定しない。
- `start_session` は接続管理向けの入口。旧式の手動 APN・QoS 0 送信・Mode・Connect は通常の `start` でのみ扱う。`Request::RadioOff` を送信前に拒否し、起動時に必要な `RadioOn` は許可する。従来の `start` は無線停止にも対応する。
- `Status.power_event` は新しい要求開始時に `PowerEvent::Unknown` へ戻る。終了要求の終端を UART が受理した時刻を `ShutdownSent(ms)` として記録する。受信欠落は `RxLost`、POWERED DOWN は `PoweredDown`、起動通知は `Ready` となる。受信欠落後に送信を完了しても欠落記録を消さない。終了要求の送出時刻だけでは正常終了を確認できない。

## 通信復旧用の単発操作

呼び出し側が復旧の順序・再試行間隔・停止の優先度を決める。以下の要求を `Driver::start` に渡す。時間は各 AT の送信開始予定から測り、UART の送信待ちを含む。操作の成功は `busy() == false` かつ `status().error == None` で確認する。

| 要求 | 期限 | 成功条件と制約 |
| --- | --- | --- |
| `Ping(ip)` | 10 秒 | CID 1 で数値 IPv4 へ 1 回、応答待ち 5 秒。AT 受理後、指定 IP の応答と送信 1・受信 1・損失 0 の集計を両方確認する |
| `Dns(host)` | 65 秒 | CID 1 で名前解決。成功通知の件数分を読み、少なくとも 1 件の有効な IPv4 を確認する。接続先を変更しない |
| `Deactivate` | 45 秒 | CID 1 の解放のみ。自動再確立しない |
| `RadioOff` / `RadioOn` | 各 20 秒 | CFUN=4 / 1 の正常応答。無線を戻した後は `Net` で改めて登録・アタッチを調べる |
| `Shutdown` | 65 秒 | QPOWD=1 の受理後に POWERED DOWN を待つ。給電制御と電源状態の確認は基板側で行う |
| `MqttSetup` | 各 AT 5 秒 | 接続前の client 0 に MQTT 3.1.1、CID 1、Clean Session 1、Keep Alive は呼び出し側指定の `keepalive_secs`（0〜3600 秒）、送信期限 5 秒・再送 3・タイムアウト通知ありを設定。項目ごとに照会し、値の不一致や返答の欠落で失敗する |
| `PublishQos1 { topic, payload }` | 20 秒 | 宛先 1〜64 B、本文 1 B 以上、合計 162 B 以下。送信先に `+` と `#` は使えない。client 0、retain なし。AT 受理後、`+QMTPUB` または `+QMTPUBEX` の client・非ゼロの送信 ID・最終結果 0 を照合。再送中は待機。期限切れ・失敗時は接続を失効し、再送や再接続の判断を利用側に返す |
| `ConnectActive` | 接続全体 300 秒 | `start_session` は登録とアタッチの確認後に OPEN。通常の `start` は従来どおり PDP を照会し、無効なら Offline。明示的な `Connect` は手動構成でのみ再確立可能 |

- `valid_ping_ip` は未割当値を除く数値 IPv4、`valid_host` はこれに加え ASCII ホスト名（最大 64 バイト、各ラベル最大 63 バイト）を受け付ける。`Dns` はホスト名専用。ICMP や DNS の成否だけで MQTT の状態を確定しない。
- `Ping`、`Dns` の非同期通知には要求番号がない。期限超過・受信欠落・中止で結果が不明になった同種の再要求は `Error::Unverified` で保留する。別の要求は AT 再同期後に進む。PDP 解放、無線停止、モデム再起動の確認で保留を解く。
- `abort()` は進行中の要求を中止する。UART に渡し始めた行だけは CR まで進め、後続の AT は止める。`busy()` が解除されるまで送受信と時刻更新を続ける。次の要求時に AT を再同期する。測位を中止して網優先に復帰する用途では `cancel_fix` を使う。
- client 0 の MQTT 接続中に `+QMTSTAT: 0,1`（[相手による切断・リセット](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf#page=25)）を受信すると、現在の接続・購読・ACK を失効する。実行中の要求が終了した後、最初の `start(Request::Disconnect)` は `QMTCLOSE` を送らずに完了する（`Ok(())`、`busy() == false`、`error == None`）。送信途中の行は CR まで送り、未確認の AT 応答が残る場合は次の送信前に再同期する。`Status.lost` は履歴として残り、再接続後の切断判定には使わない。この通知に接続世代の番号は含まれない。
- MQTT の送信開始後、終端 `OK` より先に client 0 の切断や CID 1 の失効通知で要求が中断した場合、次の AT コマンドの前に `AT+CFUN?` で再同期する。MQTT 接続・切断や PDP 操作で終端前に応答形式の異常を検出した場合も同様。遅れて届く単独の `OK` は無視し、`+CFUN` の応答と終端を確認してから次へ進む。
- `Disconnect` の結果が不明な間は同じ client を再利用しない。再給電や無線停止などで旧接続の消滅と UART の境界を確認した後に `reset_transport()` を呼ぶ。設定プロファイル、時刻、通番を保持したまま、未完了要求・未読受信・接続維持要求・再同期待ちを破棄する。この API は実機の切断や再起動を行わない。
- MQTT の接続と購読で送信結果 1 は再送中、2 は `Error::Offline`。接続拒否や許可 QoS の不一致は `Error::Mqtt` で区別する。対象 client の `+QMTSTAT` 理由 2 は MQTT PING の失敗。これだけで PDP の状態を変更せず、実行中の DNS・IP PING も打ち切らない。`+QIURC: "pdpdeact",1` は CID 1 の消失として扱う。

書式は Quectel [MQTT Application Note §3.2.1](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf#page=9)、TCP/IP Application Note V1.2 §2.3.11・2.3.14、AT Commands Manual V2.0 §11.1 に基づく。新しい処理は仮想 UART で検証した。実機の応答順序、通信経路、電源制御は別途確認する。

## 0.3.0+0 の XTRA 対応

[補助測位の状態遷移](../crates/sunshow-drivers/src/bg95/xtra.rs) は測位と同じ単一の AT 経路を使う。測位前に LTE が使える間に `XtraRefresh` を実行しておくと、測位の期限に取得待ちを含めずに済む。要求は `Driver::start(Request::…)` で開始し、`busy()` が解除された後に `status().error` と `status().xtra` を確認する。失敗後も通常の測位を要求できる。測位自体は補助データの有効性を保証しない。

| 要求 | 処理 |
| --- | --- |
| `XtraStatus` | 有効設定、時刻の有無、残存時間、自動取得設定を照会。有効なファイルがあれば注入結果を照合する。読み取りのみ |
| `XtraEnable` | 無効なときに限り有効化の設定を保存する |
| `XtraAuto(bool)` | 測位開始時のモデムによる自動取得の可否を変更する。現在値と違う場合のみ保存 |
| `XtraReboot` | 設定変更後に限り明示的に CFUN で再起動する。MQTT 接続中や維持要求中は拒否。OK の後 APP RDY を待ち、再同期する。網再登録と設定の確認は改めて行う |
| `XtraRefresh` | 残り時間が正なら適用結果の照会のみ。失効時は GNSS 停止と網登録・アタッチを確認し、BG95 内蔵機能で取得・注入。OK、XTRA_DL 通知、注入結果と有効期限を区別する |
| `Ufs` | 内部 UFS の空き・総容量を `status().ufs` にバイト単位で返す |
| `XtraInject` | 外部で準備済みの `UFS:xtra.bin` を使用する場合の手動経路。既存データの失効、GNSS 停止、時刻、ファイルの存在とサイズを照合し、注入後に有効性を確認する。削除・上書きはしない |

自動取得や有効化の変更後は `xtra.restart` が true となる。値はリセット以前の照会値で、再起動後の再照会で確認する。再起動をアプリの通信中に暗黙実行しない。内蔵ダウンローダはモデムがファイルを管理する。UFS 上のユーザーファイルとしての名前やパスは規定されていない。任意の URL を要求したり、アプリケーション側にファイル本体を転送・保存したりしない。

`remaining` は xtra_info の照会時点の残存時間（時）、`duration` は QGPSXTRADATA? の総有効期間（分）。`time` は取得処理前の XTRA 時刻の有無であり、時刻精度の保証はない。時刻が空でもモデム内蔵取得では自動時刻同期を試せる。NTP とデータ取得でそれぞれ約 35 秒を見込み、ダウンロード段階の上限は 80 秒。失敗しても連続再試行・コールドスタート・テストモードへの移行はしない。再試行周期は利用側が決める。

`status().ttff_ms` は QGPS=1 の OK から最初に有効な QGPSLOC 応答の終端を受け取るまでの測定値。約 1 秒の照会間隔を含む。取得やモード変更、終了・復帰処理を含まない。未測位や中止のときは None となる。

参照は [Quectel GNSS Application Note §1.4](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=21)・[§2.3.1.13](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=40)・[§3.5](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=65)。

## 1. 設計上の前提

BG95-M3 は GNSS と WWAN（携帯網）の無線処理を同時に実行できない。WWAN 優先では無線接続の解放と十分な休止時間を待つため、測位が間に合わないことがある。GNSS 優先では無線接続が解放され、網からの呼び出しを逃す場合がある。どちらのモードでも通信と測位の両方に同時の完了保証は設けない。[Quectel GNSS Application Note §1.3](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=13)・[§4.2–4.4](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=68)

- 配置は [sunshow-drivers](../crates/sunshow-drivers/src/lib.rs) の `bg95` モジュール。AT 処理、無線の切り替え、GNSS、データ通信、内蔵 MQTT を内部で分割する。単一のドライバが UART とモデム状態を管理する。
- [開発方針](development_policy.md) に従い、`no_std`、固定長バッファ、外部クレート依存なしとする。入出力は [sunshow-hal](../crates/sunshow-hal/src/lib.rs) と [ModemPowerPort](../crates/sunshow-drivers/src/cellular_modem.rs) を利用する。専用スレッドを要求しない。
- 呼び出し側は測位の時期、優先モード、期限、維持したい MQTT 接続と購読一覧、許可する疎通確認方法を指定する。ドライバが無線切り替えを進める。上位プロトコルの復旧は必要な場合に利用側が要求する。基板配線、通信先、業務電文、監視の閾値はドライバに固定しない。アプリケーションから直接 AT を送って優先モードを変更しない。

## 2. 測位 API

初期案では 1 台につき 1 件の測位要求を受け付ける。アプリケーションは測位の開始から網優先への復帰までを 1 件の要求として扱う。開始の受理、測位結果、無線の復帰を区別する。

| 操作・通知の案 | 意味 |
| --- | --- |
| `request_fix(mode, fix_deadline, restore_deadline)` | 希望する優先モード、測位を打ち切る時刻、後処理の期限を渡す。受理時に要求 ID を返す。競合時は `Busy`、期限が不適切なら引数エラー。裏で要求を蓄積しない |
| `gnss_status()` | 現在の要求 ID、処理段階、直近に確認した優先設定と無線状態を返す。未確認や失効を明示する |
| `cancel_fix(id)` | 指定した要求を中止し、停止と復帰に進む。繰り返し呼んでも停止要求を重複送信しない。古い ID で後続要求を止めない |
| `FixFinished(id, outcome)` | 測位成功、期限まで未測位、中止、モデム異常を区別する。成功時は UTC 日時、符号付き緯度・経度、測位種別、衛星数などを返す。欠測をゼロ座標で代用しない |
| `RadioRestored(id, result)` | GNSS 停止と網優先への復帰の成否を通知する。成功しても網登録、IP 通信、MQTT 接続や購読の成立は保証しない |
| `MqttResumeFinished(id, client, result)` | 通信休止前に利用中だった各 MQTT クライアントについて、復帰後の疎通結果、接続を再利用したか、購読ごとの継続・再購読・未確認・失敗を通知する |

時刻は呼び出し側から渡す単調増加時刻で統一する。測位結果を待つ処理がタイムアウトした後も、ドライバは停止・復帰の処理を続ける。受理した要求には測位結果と無線復帰の通知をそれぞれ一度だけ返す。MQTT の確認には無線復帰とは別の期限を設定し、対象ごとに一度だけ完了を通知する。無線復帰失敗や終了要求で確認を行えなかった場合も理由を返す。モデムの再起動や電源断では未完了分を異常終了として通知し、古い応答を次の要求に流用しない。

## 3. 無線の切り替え

| 段階 | ドライバの動作 |
| --- | --- |
| 受理前 | 進行中の送信、応答待ち、回線復旧、停止要求を確認する。中断できない処理と競合する場合は開始しない |
| 優先設定 | `AT+QGPSCFG="priority"` で状態を確認し、必要な場合だけ切り替える。測位ごとの一時変更は保存しない。設定の受理と実際の無線切り替え完了を区別する |
| 測位開始 | `AT+QGPS=1` を 1 回要求する。開始結果が不明なら状態を確認し、開始を重複させない。網優先で無線の空きを待つ時間も測位期限に含める |
| 位置取得 | `AT+QGPSLOC=2` で今回の測位結果を照会する。位置照会時の `+CME ERROR: 516` は未測位として期限内で再照会できる。無応答・書式異常とは区別し、再照会で絶対期限を延長しない |
| 停止 | 成功、期限到達、中止、異常のいずれでも後処理に進む。必要に応じて `AT+QGPSEND` を発行し、`AT+QGPS?` で停止を確認する |
| 網優先に復帰 | 網優先に戻し、優先設定と WWAN のロード完了を確認する。切り替え中は通常送信を再開しない。復帰期限内に確認できなければ状態を不明とし、再同期または復旧処理に引き渡す |

対応コマンドは [Quectel §2.3.1.11](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=38)・[§2.3.2–2.3.4](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=46)・[測位例](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_GNSS_Application_Note_V1.3-2.pdf#page=61) に従う。優先設定の値は `0` が GNSS、`1` が WWAN。照会時の状態値 `3` は WWAN ロード済みを表す。対象モデムのファームウェアで応答形式と遷移を確認する。

## 4. 通信・復旧との競合

- **AT の実行は同時に 1 件。** GNSS と LTE の切り替え中も UART 受信を継続し、要求への応答と非同期通知を振り分ける。測位要求の存続中ずっと AT の応答待ちを占有しない。
- **通信休止を明示する。** GNSS 優先へ移る前に通信休止の開始を通知する。復帰確認まで新規の通常送信や回線診断を保留し、送信の呼び出し元には利用できない理由を返す。網優先の測位では通信を優先し、測位要求があるだけで通信休止と扱わない。
- **障害の根拠を分ける。** 計画した休止や未測位だけでは回線断と判定しない。切断通知、UART 欠落、電源断は休止中も記録する。復帰時に網登録・データ接続・MQTT の状態を改めて確認できるようにする。
- **中止後も送信済みコマンドを管理する。** 終端応答を待つか再同期し、古い位置応答や遅れて届いた完了通知を次の要求と混同しない。停止と復帰が未確認なら新たな測位を受け付けない。
- **終了要求を優先する。** モデム終了要求があれば、残り時間内に測位を中止して終了処理へ移る。終了中は自動再接続や電源再投入を開始しない。通常の網復帰を省略した場合は復帰成功を通知しない。

## 5. 測位前後の MQTT 接続と購読

以下は MQTT を利用するアプリが選べる復旧方針と将来の拡張案。網復帰の必須手順には含めない。

### 測位前と測位中

1. 測位を理由に `AT+QMTUNS`、`AT+QMTDISC`、`AT+QMTCLOSE`、`AT+QIDEACT` を発行しない。通信休止に入る前にクライアント番号、接続世代、購読が許可されたトピックと QoS、最後の往復確認時刻を保持する。
2. 通信休止中も `+QMTRECV`、`+QMTSTAT`、PDP 切断通知、受信欠落を受信順に処理する。届いたメッセージを一括破棄しない。休止前の応答や受信バッファに残ったメッセージを復帰後の疎通成功に使わない。
3. 測位成功、未測位、中止のいずれでも、通信を休止した場合は同じ復帰手順を通る。測位前に未接続だったクライアントを測位だけを理由に接続しない。終了要求と明示的な接続・購読の取り消しを優先する。

### LTE 復帰後の確認順序

以下は汎用の自動確認を使う構成。V04 製品は自動確認を使わず、WWAN 復帰後に Net と主購読の SUBACK で再開を確認する。

1. **無線とデータ接続を確認する。** 網優先への復帰後、新しい網登録・アタッチ状態と `AT+QIACT?` による対象 PDP コンテキストの有効状態・IP 割当を確認する。網未登録の間は MQTT 再接続を繰り返さない。対象の `+QIURC: "pdpdeact"` を受けた場合は旧接続を無効にし、対象コンテキストの解放・再確立後に MQTT を復旧する。ほかのコンテキストの接続は巻き込まない。
2. **既存接続を調べる。** 休止中の切断通知を反映した上で `AT+QMTCONN?` を照会する。明示的な切断・接続消失があれば再接続へ進む。接続中の表示だけでは通常通信に戻さない。照会失敗や UART 欠落時はまず AT を再同期する。
3. **ブローカーとの往復を確認する。** LTE 復帰後に同じ接続で発行した要求に対応する応答を期限内に確認する。例えば呼び出し側が許可した QoS 1 送信で、PUBACK 受信を示す `+QMTPUB` の成功結果を用いる。AT の `OK`、QoS 0 の送信完了、IP 層の PING 成功、切断通知が来ないことだけでは往復成功にしない。
4. **購読を照合する。** 接続の継続性、最後に許可された購読、呼び出し側が現在必要とする購読を照合する。上り送信への ACK は個別の購読が残っている証拠にはならない。次の表に従い、必要な処理だけを実行する。

| 観測結果 | 処理 |
| --- | --- |
| 同じ接続で往復成功、購読成功の記録も有効 | 接続と購読を継続する。`QMTOPEN`、`QMTCONN` の接続要求、`QMTSUB` を再発行しない。継続扱いと、復帰後の新しい下り受信実績を区別する |
| 接続は有効だが一部の購読が消失、未確認、または再確認期限に到達 | 接続は維持し、必要なトピックだけに `AT+QMTSUB` を発行する。先に購読解除しない。購読拒否や許可 QoS の不一致は個別のエラーとして返す |
| 切断・接続消失、または送信済みの確認要求への応答が期限内に届かない | 旧接続を無効にし、必要なクローズと再同期を経て OPEN、CONNECT の順に復旧する。接続受理を確認してから必要な購読を復元する |
| 利用できる往復確認手段がない | 呼び出し側の許可があれば、既存購読の更新と応答確認を兼ねる。許可がなければ「疎通未確認」を返す。確認手段がないだけで接続を破棄しない |

**再接続時の購読復元。** Clean Session が有効なら必要なトピックを再購読する。無効でも設定だけでは以前の購読が残っていると判断しない。セッション継続を確認できない場合は必要な購読を復元する。確認用の購読更新が成功した場合は同じ要求を重ねない。

ドライバが独自の監視トピックを作成したり、通常送信の QoS や retain を変更したりしない。再購読は保持メッセージの再配送を伴う場合があるため、適用条件は呼び出し側が指定する。復帰確認と再試行には期限と上限を設ける。未確認・失敗時は対象クライアントの通常送信の再開を保留し、理由を通知する。

各操作で AT の受理と最終結果を分け、接続世代、クライアント番号、操作種別、該当する場合はメッセージ番号を照合する。再購読では `+QMTSUB` の結果と各トピックの許可 QoS を確認する。切断後に届く古い成功結果を受け入れない。遅延応答を識別できない間は番号の再利用を避ける。

参照資料は Quectel『BG95 & BG77 & BG600L Series TCP/IP Application Note』V1.2 §2.3.2–2.3.3、§2.4.5、[MQTT Application Note §3.2.4–3.2.8](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf#page=15)・[§4.1–4.2](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf#page=25)、[MQTT 3.1.1 §3.1.2、§3.8.4](https://docs.oasis-open.org/mqtt/mqtt/v3.1.1/os/mqtt-v3.1.1-os.html)。

## 6. 受け入れ試験案

| 条件 | 確認する結果 |
| --- | --- |
| 未測位が複数回続いた後に成功 | 開始は 1 回。今回の座標を 1 回返し、停止・復帰まで完了する |
| 網優先で通信が続き測位期限に到達 | 未測位を報告し、通信を故障扱いしない。許可なく GNSS 優先に切り替えない |
| GNSS 優先中に送信要求と MQTT 切断通知が到着 | 通常送信は開始せず、切断通知を保持する。復帰後も以前の接続を無条件に有効と扱わない |
| 測位の中止と接続終了要求が競合 | 終了要求を優先する。取り消した接続や購読を休止前の一覧から復元しない |
| 古い接続の成功通知、重複した購読応答、別クライアントの切断通知が混在 | 対象の接続と操作に限り状態を更新する。完了通知を重複させない |
| QoS 0 のみで、購読の更新も確認用の送信も許可されない | 疎通未確認を通知する。接続成功や切断を推定せず、無断の送信、再購読、再接続を行わない |
| 開始応答待ちの中止、重複中止、遅延した位置応答 | 中止対象と後続要求を分離する。発行済み AT の応答が混線しない |
| 測位成功後に停止応答が欠落、または網復帰に失敗 | 測位成功と復帰失敗を独立して報告できる。復旧前に次の測位や通常送信を始めない |
| 測位中に電源終了要求、モデム再起動、UART 欠落 | 終了期限を守り、再初期化時に古い測位結果や優先状態を再利用しない |

上記の処理順序は模擬 UART と仮想時刻で検証する。実際の接続維持と下り配送は次の実機試験で確認する。

## 7. 実機試験計画

対象モデムのファームウェア版、通信方式、網の条件、優先モード、Keep Alive、Clean Session、QoS、retain を記録する。試験用ブローカーと独立した送信端末を使い、モデムの AT 応答・非同期通知とブローカー側の接続、切断、購読、配送の時刻を照合する。認証情報や端末識別子の全文は記録しない。

**接続維持と自動復旧を別々に試験する。** 維持の観測では再接続・再購読を実行する前に、ブローカー側の接続履歴と、復帰後に新たに送った下り電文の受信を確認する。復旧試験では自動復旧を有効にし、再接続・再購読の回数と再開までの時間を測る。同じクライアント ID で再接続できても元の接続の維持には数えない。

| 試験条件 | 観測項目と合格条件 |
| --- | --- |
| 測位なし、網優先、GNSS 優先を比較。測位時間を 5・10・30・60・120 秒に変える | 実際の通信休止時間、接続維持率、購読維持率を条件別に測る。測位を理由とする購読解除・切断はゼロ。往復と購読の継続を確認できた場合は再接続・再購読ともゼロ |
| 測位直前、測位中、復帰直後に連番付きの下り電文を送る | 連番ごとに到着、遅延、欠落、重複と順序を記録する。測位中に送信した分と復帰後の新規分を区別する。QoS 0 の欠落を購読消失と即断しない |
| Keep Alive の送信予定直前・直後に測位を開始し、休止中に期限をまたぐ。ブローカー側の無通信切断も再現 | 最後の制御パケットからの時間、PINGREQ・PINGRESP、切断元、`+QMTSTAT` の有無を照合する。切断時だけ必要な接続を再構築し、下り受信まで確認する |
| 上り・下りを片方向ずつ遮断し、`AT+QMTCONN?` が接続中のまま、切断通知もない状態を作る | 接続表示で成功にせず、往復確認の期限内に異常を検知する。経路を戻した後に再接続・購読の結果と、新しい下り電文の受信を確認する |
| 接続を維持したまま試験用ブローカーで一部の購読を消し、対象購読の再確認期限を迎える。再購読拒否と保持電文の再配送も試す | 上り ACK だけで購読を確認済みにしない。対象の購読だけを再確認し、不要な再接続を行わない。拒否や保持電文を新しい下り試験の成功に数えない |
| QoS 0 のみの構成で、許可された既存購読の更新を往復確認に使う | 購読解除なしで対応する `+QMTSUB` の成功と許可 QoS を確認する。重複更新や通常電文の QoS 変更がないことをブローカーの記録と照合する |
| 測位中に PDP を失う、またはブローカー側で接続を切る。セッション保持あり・なしの両条件で試す | データ接続の復旧が必要な場合を区別する。網が使えない間は MQTT 再試行を繰り返さない。復帰後に必要な購読が残るか、再購読で回復することを確認する |

各条件で試行数と成功数を併記する。接続維持率は同一接続が継続した回数、購読維持率は再購読せず対象購読の継続を確認できた回数を、それぞれ測位前に接続・購読を確認した試行数で割る。確認不能の件数は別記する。網優先復帰、データ接続、MQTT 往復、下り受信の各時刻を分けて記録し、実測前に維持可能な秒数を保証値としない。
