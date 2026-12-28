//! AT 応答の 1 行を解析する。MQTT のトピックと本文は入力のまま借用する。

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fix {
    pub latitude_e5: i32,
    pub longitude_e5: i32,
    pub satellites: u8,
    pub kind: u8,
    /// UTC の時分秒 (hhmmss)。小数秒は保持しない。
    pub utc: u32,
    /// UTC の日月年 (ddmmyy)。
    pub date: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line<'a> {
    Ok,
    Error,
    Cme(u16),
    Ready,
    AppReady,
    PoweredDown,
    PingReply(&'a [u8]),
    PingResult(bool),
    DnsCount(u8),
    DnsAddress(bool),
    MqttSetting(&'a [u8], &'a [u8]),
    Sim(bool),
    Rf(u8),
    Registration(u8),
    RegistrationUrc(u8),
    Attached(bool),
    Csq(u8),
    Priority(u8, u8),
    Gnss(bool),
    Location(Fix),
    Xtra(bool),
    XtraAuto(bool),
    /// 時刻注入済み。時計の精度までは示さない。
    XtraTime(bool),
    /// 内蔵 XTRA ファイルの残り有効時間。公称単位は時間。
    XtraInfo(u16),
    /// GNSS に注入されたファイルの総有効期間。公称単位は分。
    XtraData(u16),
    /// ダウンロード完了通知。成功コードは 0。
    XtraDownload(bool),
    /// UFS の空き容量と総容量、単位はバイト。
    Ufs(u32, u32),
    /// UFS の xtra.bin の大きさ、単位はバイト。
    UfsFile(u32),
    #[cfg(feature = "bg95-pdp-query")]
    /// コンテキスト番号と、PDP が有効かつ IPv4 の割当を確認できたか。
    Pdp(u8, bool),
    PdpLost(u8),
    Open(u8, i16),
    Connect(u8, u8, u8),
    Connection(u8, u8),
    Sub(u8, u16, u8, u8),
    #[cfg(feature = "bg95-mqtt-extra")]
    Unsub(u8, u16, u8),
    Pub(u8, u16, u8),
    Closed(u8, u8),
    Disconnected(u8, u8),
    Lost(u8, u8),
    Message(&'a [u8], &'a [u8]),
    Malformed,
    Other,
}

// 区切りなしと、末尾の区切りに続く空欄を区別する。
fn split(data: &[u8], delimiter: u8) -> (&[u8], Option<&[u8]>) {
    let at = data.iter().position(|&c| c == delimiter);
    match at.and_then(|n| data.split_at_checked(n)) {
        Some((head, [_, tail @ ..])) => (head, Some(tail)),
        _ => (data, None),
    }
}

pub(super) fn number(data: &[u8]) -> Option<u32> {
    if data.is_empty() {
        return None;
    }
    let mut n = 0u32;
    for &c in data {
        let digit = c.wrapping_sub(b'0');
        if digit > 9 || n > u32::MAX / 10 || (n == u32::MAX / 10 && digit > (u32::MAX % 10) as u8) {
            return None;
        }
        n = n * 10 + u32::from(digit);
    }
    Some(n)
}

fn quoted(data: &[u8]) -> Option<&[u8]> {
    match data {
        [b'"', text @ .., b'"'] => Some(text),
        _ => None,
    }
}

// 未選択時はモードのみ。英数表示の事業者名に含まれるカンマは区切らない。
#[cfg(feature = "bg95-operator")]
pub(super) fn operator(fields: &[u8]) -> Option<super::Operator> {
    let mut f = Fields(Some(fields));
    let mode = f.byte()?;
    if !matches!(mode, 0..=2 | 4) {
        return None;
    }
    let mut result = super::Operator {
        mode,
        format: None,
        plmn: None,
    };
    if f.0.is_some() {
        let format = f.byte()?;
        if format > 2 {
            return None;
        }
        result.format = Some(format);
        if let Some(rest) = f.0 {
            let text = rest.trim_ascii_start().strip_prefix(b"\"")?;
            let (name, tail) = split(text, b'"');
            if format == 2 {
                result.plmn = Some(super::Plmn::new(name)?);
            }
            match tail?.trim_ascii() {
                [] => {}
                [b',', act @ ..] if matches!(act.trim_ascii(), b"0" | b"8" | b"9") => {}
                _ => return None,
            }
        }
    }
    Some(result)
}

// CNUM の第 1 欄は空または引用符付きラベル。数字やカンマを含む場合もある。
#[cfg(feature = "bg95-identity")]
pub(super) fn msisdn(fields: &[u8]) -> Option<&[u8]> {
    let tail = match fields {
        [b'"', label @ ..] => split(label, b'"').1?,
        _ => fields,
    };
    let mut f = Fields(Some(tail));
    if !f.take()?.is_empty() {
        return None;
    }
    let number = quoted(f.take()?)?;
    f.byte()?;
    Some(number.strip_prefix(b"+").unwrap_or(number))
}

pub(super) struct Fields<'a>(pub(super) Option<&'a [u8]>);

impl<'a> Fields<'a> {
    pub(super) fn take(&mut self) -> Option<&'a [u8]> {
        let (value, rest) = split(self.0?, b',');
        self.0 = rest;
        Some(value.trim_ascii())
    }

    fn byte(&mut self) -> Option<u8> {
        u8::try_from(self.word()?).ok()
    }

    fn word(&mut self) -> Option<u16> {
        u16::try_from(number(self.take()?)?).ok()
    }

    fn flag(&mut self) -> Option<bool> {
        match self.byte()? {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        }
    }

    #[cfg(feature = "bg95-xtra")]
    fn xtra_validity(&mut self) -> Option<u16> {
        let value = self.word()?;
        // 失効・未取得時に日時が空欄または省略される場合がある。
        let date = self.0.take().unwrap_or_default();
        if !xtra_time(date)? && value != 0 {
            return None;
        }
        Some(value)
    }
}

// 日時の途中にカンマがあるため末尾全体を渡す。注入時刻と有効開始日時の共通書式。
#[cfg(feature = "bg95-xtra")]
fn xtra_time(raw: &[u8]) -> Option<bool> {
    let value = match raw.trim_ascii() {
        [b'"', text @ .., b'"'] => text.trim_ascii(),
        other => other,
    };
    if value.is_empty() || value == b"0000/00/00,00:00:00" {
        return Some(false);
    }
    let (date, clock) = split(value, b',');
    let [y0, y1, y2, y3, b'/', m0, m1, b'/', d0, d1] = *date else {
        return None;
    };
    let [h0, h1, b':', n0, n1, b':', s0, s1] = *clock?.trim_ascii() else {
        return None;
    };
    if number(&[y0, y1, y2, y3])? == 0
        || !(1..=12).contains(&pair(m0, m1)?)
        || !(1..=31).contains(&pair(d0, d1)?)
        || pair(h0, h1)? > 23
        || pair(n0, n1)? > 59
        || pair(s0, s1)? > 59
    {
        return None;
    }
    Some(true)
}

#[cfg(feature = "bg95-xtra")]
fn pair(tens: u8, units: u8) -> Option<u8> {
    if tens.is_ascii_digit() && units.is_ascii_digit() {
        Some((tens - b'0') * 10 + (units - b'0'))
    } else {
        None
    }
}

// 符号と小数点を分ける。浮動小数点演算や文字列バッファを使わない。
#[cfg(any(feature = "bg95-gnss", feature = "bg95-mqtt"))]
fn unsigned(data: &[u8]) -> &[u8] {
    match data {
        [b'-', rest @ ..] => rest,
        _ => data,
    }
}

#[cfg(any(feature = "bg95-gnss", feature = "bg95-temperature"))]
pub(super) fn decimal(data: &[u8]) -> Option<(u32, &[u8])> {
    let (whole, frac) = split(data, b'.');
    let whole = number(whole)?;
    match frac {
        Some(digits) if digits.len() <= 9 => {
            number(digits)?;
            Some((whole, digits))
        }
        Some(_) => None,
        None => Some((whole, b"")),
    }
}

#[cfg(feature = "bg95-gnss")]
fn coordinate(data: &[u8], limit: u32) -> Option<i32> {
    let (whole, fraction) = decimal(unsigned(data))?;
    // 丸める前の値で範囲を確認する。90.000001 などを 90 度として通さない。
    if whole > limit || (whole == limit && fraction.iter().any(|&c| c != b'0')) {
        return None;
    }
    // 小数 5 桁に満たない場合はゼロで補い、6 桁目で四捨五入する。
    let mut digits = fraction.iter();
    let mut value = whole as i32;
    for _ in 0..5 {
        value *= 10;
        if let Some(&c) = digits.next() {
            value += i32::from(c - b'0');
        }
    }
    if matches!(digits.next(), Some(b'5'..=b'9')) {
        value += 1;
    }
    Some(if data.starts_with(b"-") {
        -value
    } else {
        value
    })
}

#[cfg(feature = "bg95-gnss")]
fn location(f: &mut Fields<'_>) -> Option<Fix> {
    // 時分秒は桁ごとに範囲を確認し、32 ビットの除算を避ける。
    let (time, fraction) = split(f.take()?, b'.');
    if let Some(digits) = fraction {
        if digits.len() > 3 {
            return None;
        }
        number(digits)?;
    }
    let utc = number(time)?;
    if utc > 235959 || !matches!(time, [_, _, b'0'..=b'5', _, b'0'..=b'5', _]) {
        return None;
    }
    let latitude_e5 = coordinate(f.take()?, 90)?;
    let longitude_e5 = coordinate(f.take()?, 180)?;
    decimal(f.take()?)?; // HDOP
    decimal(unsigned(f.take()?))?; // 高度
    let kind = f.byte()?;
    if !matches!(kind, 2 | 3) {
        return None;
    }
    let course = f.take()?;
    if !course.is_empty() {
        decimal(course)?; // 静止時は方位が空欄になることがある。
    }
    decimal(f.take()?)?; // 速度 (km/h)
    decimal(f.take()?)?; // 速度 (knot)
    let raw = f.take()?;
    let date = number(raw)?;
    let [_, _, m, n, _, _] = *raw else {
        return None;
    };
    if !(10000..320000).contains(&date)
        || !matches!((m, n), (b'0', b'1'..=b'9') | (b'1', b'0'..=b'2'))
    {
        return None;
    }
    let satellites = f.byte()?;
    if satellites > 99 {
        return None;
    }
    Some(Fix {
        latitude_e5,
        longitude_e5,
        satellites,
        kind,
        utc,
        date,
    })
}

// QICSGP で指定する IPv4 の割当を確認する。アドレス自体は保持しない。
pub(super) fn ipv4_assigned(ip: &[u8]) -> Option<bool> {
    if ip.is_empty() || ip == b"0" {
        return Some(false);
    }
    let mut dots = 0u8;
    let mut width = 0u8;
    let mut octet = 0u16;
    let mut assigned = false;
    for &c in ip {
        if c == b'.' {
            if width == 0 || dots == 3 {
                return None;
            }
            dots += 1;
            octet = 0;
            width = 0;
        } else {
            if !c.is_ascii_digit() || width == 3 {
                return None;
            }
            octet = octet * 10 + u16::from(c - b'0');
            if octet > 255 {
                return None;
            }
            assigned |= octet != 0;
            width += 1;
        }
    }
    if dots == 3 && width != 0 {
        Some(assigned)
    } else {
        None
    }
}

fn registration(mut f: Fields<'_>) -> Option<Line<'_>> {
    let first = f.byte()?;
    // 照会は <n>,<stat>。通知には <n> がなく、<stat> の次は引用符付きの TAC か空欄。
    let urc = match f.0 {
        None => true,
        Some(rest) => matches!(rest.trim_ascii().first(), Some(b'"' | b',')),
    };
    let stat = if urc { first } else { f.byte()? };
    if stat > 10 || (!urc && first > 5) {
        return None;
    }
    if f.0.is_some() {
        for _ in 0..2 {
            let field = f.take()?;
            if !field.is_empty() {
                quoted(field)?;
            }
        }
        // 拡張通知の AcT より後の任意項目は網登録判定に使わない。
        if f.0
            .is_some_and(|rest| !rest.trim_ascii_start().starts_with(b","))
        {
            f.byte()?;
        }
    }
    Some(if urc {
        Line::RegistrationUrc(stat)
    } else {
        Line::Registration(stat)
    })
}

#[cfg(feature = "bg95-mqtt")]
fn message(mut f: Fields<'_>) -> Option<Line<'_>> {
    if f.byte()? != 0 {
        return Some(Line::Other);
    }
    f.word()?; // メッセージ番号
    // トピックと本文の中のカンマは区切りとして扱わない。
    let [b'"', tail @ ..] = f.0?.trim_ascii_start() else {
        return None;
    };
    let (topic, rest) = split(tail, b'"');
    if topic.is_empty() {
        return None;
    }
    let [b',', body @ ..] = rest?.trim_ascii_start() else {
        return None;
    };
    f.0 = Some(body.trim_ascii_start());
    let length = if f.0?.starts_with(b"\"") {
        None
    } else {
        Some(f.word()?)
    };
    let payload = quoted(f.0?.trim_ascii())?;
    if !topic.iter().all(|&c| matches!(c, 32..=126 | b'\t')) {
        return None;
    }
    if length.is_some_and(|n| usize::from(n) != payload.len()) {
        return None;
    }
    Some(Line::Message(topic, payload))
}

// 応答名を 1 か所で定義する。AVR で名前ごとに比較処理を展開せず、
// 高頻度の下り通知を先頭で判定する。無効な機能の名前は表にも残さない。
macro_rules! response_names {
    ($( $(#[$attr:meta])* $tag:ident => $name:literal, )+) => {
        #[derive(Clone, Copy)]
        enum Tag {
            $( $(#[$attr])* $tag, )+
            Other,
        }

        // AVR では大きな受信解析関数から表検索を分離し、相対呼び出しの範囲超過を避ける。
        #[cfg_attr(target_arch = "avr", inline(never))]
        fn tag(name: &[u8]) -> Tag {
            const NAMES: &[(&[u8], Tag)] = &[
                $( $(#[$attr])* ($name, Tag::$tag), )+
            ];
            for &(key, value) in NAMES {
                if name == key {
                    return value;
                }
            }
            Tag::Other
        }
    };
}

response_names! {
    #[cfg(feature = "bg95-mqtt")]
    Qmtrecv => b"+QMTRECV",
    CmeError => b"+CME ERROR",
    Cpin => b"+CPIN",
    Cfun => b"+CFUN",
    Cereg => b"+CEREG",
    Cgatt => b"+CGATT",
    Csq => b"+CSQ",
    #[cfg(feature = "bg95-gnss")]
    Qgpscfg => b"+QGPSCFG",
    #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
    Qgpsxtra => b"+QGPSXTRA",
    #[cfg(feature = "bg95-xtra")]
    Qgpsxtratime => b"+QGPSXTRATIME",
    #[cfg(feature = "bg95-xtra")]
    Qgpsxtradata => b"+QGPSXTRADATA",
    #[cfg(feature = "bg95-xtra")]
    Qgpsurc => b"+QGPSURC",
    #[cfg(feature = "bg95-ufs")]
    Qflds => b"+QFLDS",
    #[cfg(all(feature = "bg95-ufs", feature = "bg95-xtra"))]
    Qflst => b"+QFLST",
    #[cfg(feature = "bg95-gnss")]
    Qgps => b"+QGPS",
    #[cfg(feature = "bg95-gnss")]
    Qgpsloc => b"+QGPSLOC",
    #[cfg(feature = "bg95-pdp-query")]
    Qiact => b"+QIACT",
    #[cfg(feature = "bg95-ping")]
    Qping => b"+QPING",
    Qiurc => b"+QIURC",
    #[cfg(feature = "bg95-mqtt")]
    Qmtcfg => b"+QMTCFG",
    #[cfg(feature = "bg95-mqtt")]
    Qmtopen => b"+QMTOPEN",
    #[cfg(feature = "bg95-mqtt")]
    Qmtconn => b"+QMTCONN",
    #[cfg(feature = "bg95-mqtt")]
    Qmtsub => b"+QMTSUB",
    #[cfg(feature = "bg95-mqtt")]
    Qmtpub => b"+QMTPUB",
    #[cfg(feature = "bg95-mqtt")]
    Qmtpubex => b"+QMTPUBEX",
    #[cfg(feature = "bg95-mqtt-extra")]
    Qmtuns => b"+QMTUNS",
    #[cfg(feature = "bg95-mqtt")]
    Qmtclose => b"+QMTCLOSE",
    #[cfg(feature = "bg95-mqtt")]
    Qmtdisc => b"+QMTDISC",
    #[cfg(feature = "bg95-mqtt")]
    Qmtstat => b"+QMTSTAT",
}

fn response<'a>(name: Tag, mut f: Fields<'a>) -> Option<Line<'a>> {
    let line = match name {
        Tag::CmeError => Line::Cme(f.word()?),
        Tag::Cpin => {
            const UNAVAILABLE: &[&[u8]] = &[
                b"SIM PIN",
                b"SIM PUK",
                b"SIM PIN2",
                b"SIM PUK2",
                b"PH-SIM PIN",
                b"PH-NET PIN",
                b"PH-NET PUK",
                b"NOT READY",
                b"NOT INSERTED",
            ];
            let value = f.take()?;
            if value == b"READY" {
                Line::Sim(true)
            } else if UNAVAILABLE.contains(&value) {
                Line::Sim(false)
            } else {
                return None;
            }
        }
        Tag::Cfun => Line::Rf(f.byte()?),
        Tag::Cereg => return registration(f),
        Tag::Cgatt => Line::Attached(f.flag()?),
        Tag::Csq => {
            let rssi = f.byte()?;
            if !matches!(rssi, 0..=31 | 99) || !matches!(f.byte()?, 0..=7 | 99) {
                return None;
            }
            Line::Csq(rssi)
        }
        #[cfg(feature = "bg95-gnss")]
        Tag::Qgpscfg => match f.take()? {
            b"\"priority\"" => Line::Priority(u8::from(f.flag()?), f.byte()?),
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            b"\"xtra_autodownload\"" => Line::XtraAuto(f.flag()?),
            #[cfg(feature = "bg95-xtra")]
            b"\"xtra_info\"" => Line::XtraInfo(f.xtra_validity()?),
            _ => return Some(Line::Other),
        },
        #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
        Tag::Qgpsxtra => Line::Xtra(f.flag()?),
        #[cfg(feature = "bg95-xtra")]
        Tag::Qgpsxtratime => Line::XtraTime(xtra_time(f.0.take()?)?),
        #[cfg(feature = "bg95-xtra")]
        Tag::Qgpsxtradata => Line::XtraData(f.xtra_validity()?),
        #[cfg(feature = "bg95-xtra")]
        Tag::Qgpsurc => {
            if f.take()? != b"\"XTRA_DL\"" {
                return Some(Line::Other);
            }
            let result = f.take()?;
            Line::XtraDownload(number(unsigned(result))? == 0 && !result.starts_with(b"-"))
        }
        #[cfg(feature = "bg95-ufs")]
        Tag::Qflds => {
            let free = number(f.take()?)?;
            let total = number(f.take()?)?;
            if free > total {
                return None;
            }
            Line::Ufs(free, total)
        }
        #[cfg(all(feature = "bg95-ufs", feature = "bg95-xtra"))]
        Tag::Qflst => {
            if !matches!(f.take()?, b"\"UFS:xtra.bin\"" | b"\"xtra.bin\"") {
                return Some(Line::Other);
            }
            Line::UfsFile(number(f.take()?)?)
        }
        #[cfg(feature = "bg95-gnss")]
        Tag::Qgps => Line::Gnss(f.flag()?),
        #[cfg(feature = "bg95-gnss")]
        Tag::Qgpsloc => Line::Location(location(&mut f)?),
        #[cfg(feature = "bg95-pdp-query")]
        Tag::Qiact => {
            let id = f.byte()?;
            let active = f.flag()?;
            let kind = f.byte()?;
            // 有効状態の応答だけでは IP の割当を確認できない。
            let mut assigned = false;
            if f.0.is_some() {
                let field = f.take()?;
                if kind == 1 {
                    let ip = match field {
                        [b'"', ..] => quoted(field)?.trim_ascii(),
                        _ => field,
                    };
                    assigned = ipv4_assigned(ip)?;
                }
            }
            Line::Pdp(id, active && assigned)
        }
        #[cfg(feature = "bg95-ping")]
        Tag::Qping => {
            if f.word()? != 0 {
                Line::PingResult(false)
            } else {
                let second = f.take()?;
                if let Some(ip) = quoted(second) {
                    if !ipv4_assigned(ip)? {
                        return None;
                    }
                    f.word()?; // bytes
                    number(f.take()?)?; // time
                    f.byte()?; // TTL
                    Line::PingReply(ip)
                } else {
                    let sent = number(second)?;
                    let received = f.byte()?;
                    let lost = f.byte()?;
                    for _ in 0..3 {
                        number(f.take()?)?; // min, max, avg
                    }
                    Line::PingResult((sent, received, lost) == (1, 1, 0))
                }
            }
        }
        Tag::Qiurc => match f.take()? {
            b"\"pdpdeact\"" => Line::PdpLost(f.byte()?),
            #[cfg(feature = "bg95-dns")]
            b"\"dnsgip\"" => {
                let value = f.take()?;
                if let Some(ip) = quoted(value) {
                    Line::DnsAddress(ipv4_assigned(ip)?)
                } else if number(value)? != 0 {
                    return Some(Line::DnsCount(0));
                } else {
                    let count = f.byte()?;
                    number(f.take()?)?; // DNS TTL
                    Line::DnsCount(count)
                }
            }
            _ => return Some(Line::Other),
        },
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtcfg => return Some(Line::MqttSetting(quoted(f.take()?)?, f.0?.trim_ascii())),
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtopen => {
            let idx = f.byte()?;
            let value = f.take()?;
            let mut result = i32::try_from(number(unsigned(value))?).ok()?;
            if value.starts_with(b"-") {
                result = -result;
            }
            Line::Open(idx, i16::try_from(result).ok()?)
        }
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtconn => {
            // 2 項目の通知はログイン失敗 (+QMTCONN: 0,2) でも届く。照会機能とは独立。
            let idx = f.byte()?;
            let value = f.byte()?;
            if f.0.is_some() {
                Line::Connect(idx, value, f.byte()?)
            } else {
                Line::Connection(idx, value)
            }
        }
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtsub => {
            let idx = f.byte()?;
            let id = f.word()?;
            let result = f.byte()?;
            // 単一トピック。失敗時だけ付加値が省略されることがある。
            let value = if result != 0 && f.0.is_none() {
                255
            } else {
                f.byte()?
            };
            Line::Sub(idx, id, result, value)
        }
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtpub | Tag::Qmtpubex => {
            let line = Line::Pub(f.byte()?, f.word()?, f.byte()?);
            if f.0.is_some() {
                f.byte()?; // 再送回数
            }
            line
        }
        #[cfg(feature = "bg95-mqtt-extra")]
        Tag::Qmtuns => {
            let line = Line::Unsub(f.byte()?, f.word()?, f.byte()?);
            if f.0.is_some() {
                f.byte()?; // 再送回数
            }
            line
        }
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtclose => Line::Closed(f.byte()?, f.byte()?),
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtdisc => Line::Disconnected(f.byte()?, f.byte()?),
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtstat => Line::Lost(f.byte()?, f.byte()?),
        #[cfg(feature = "bg95-mqtt")]
        Tag::Qmtrecv => return message(f),
        Tag::Other => return Some(Line::Other),
    };
    if f.0.is_some() { None } else { Some(line) }
}

/// 未対応の行と、対応しているが書式の壊れた行を分ける。
/// 未選択の機能の通知は Other とし、進行中の別の要求を失敗させない。
pub fn parse(line: &[u8]) -> Line<'_> {
    let line = line.trim_ascii();
    match line {
        b"OK" => Line::Ok,
        b"ERROR" => Line::Error,
        b"RDY" => Line::Ready,
        b"APP RDY" => Line::AppReady,
        b"POWERED DOWN" => Line::PoweredDown,
        [b'+', ..] => {
            let (name, rest) = split(line, b':');
            // MQTT 下り本文の ESC はデータとして渡す。意味の判定はアプリ側。
            let name = tag(name);
            #[cfg(feature = "bg95-mqtt")]
            let message = matches!(name, Tag::Qmtrecv);
            #[cfg(not(feature = "bg95-mqtt"))]
            let message = false;
            if !line
                .iter()
                .all(|c| matches!(c, 32..=126 | b'\t') || (message && *c == 0x1b))
            {
                return Line::Malformed;
            }
            match response(name, Fields(rest)) {
                Some(line) => line,
                None => Line::Malformed,
            }
        }
        _ => Line::Other,
    }
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "bg95-gnss")]
    use super::Fix;
    use super::{Line::*, parse};

    #[test]
    fn sim_states_require_a_complete_known_name() {
        assert_eq!(parse(b"+CPIN: READY"), Sim(true));
        for lock in [
            "SIM PIN",
            "SIM PUK",
            "SIM PIN2",
            "SIM PUK2",
            "PH-SIM PIN",
            "PH-NET PIN",
            "PH-NET PUK",
            "NOT READY",
            "NOT INSERTED",
        ] {
            assert_eq!(parse(std::format!("+CPIN: {lock}").as_bytes()), Sim(false));
        }
        for bad in ["SIM P", "SIM PIN3", "NOT", "READY?", ""] {
            assert_eq!(parse(std::format!("+CPIN: {bad}").as_bytes()), Malformed);
        }
    }

    #[test]
    fn decimal_boundaries_do_not_wrap() {
        assert_eq!(super::number(b"004294967295"), Some(u32::MAX));
        for bad in ["", "4294967296", "4294967300", "0/", "9:"] {
            assert_eq!(super::number(bad.as_bytes()), None, "{bad}");
        }
    }

    #[test]
    fn ipv4_requires_four_complete_octets() {
        for zero in ["", "0", "0.0.0.0", "000.000.000.000"] {
            assert_eq!(super::ipv4_assigned(zero.as_bytes()), Some(false));
        }
        assert_eq!(super::ipv4_assigned(b"001.000.000.255"), Some(true));
        for bad in ["1..2.3", "1.2.3.", "1.2.3.0000", "1.2.3.256", "1.2.3.4.5"] {
            assert_eq!(super::ipv4_assigned(bad.as_bytes()), None, "{bad}");
        }
    }

    #[test]
    fn modem_and_network() {
        assert_eq!(parse(b"\r\nOK\r\n"), Ok);
        assert_eq!(parse(b"ERROR"), Error);
        assert_eq!(parse(b"+CME ERROR: 516"), Cme(516));
        assert_eq!(parse(b"RDY"), Ready);
        assert_eq!(parse(b"AT+CFUN?"), Other);
        assert_eq!(parse(b"+CPIN: READY"), Sim(true));
        assert_eq!(parse(b"+CPIN: SIM PIN"), Sim(false));
        assert_eq!(parse(b"+CFUN: 4"), Rf(4));
        assert_eq!(parse(b"+CGATT: 1"), Attached(true));
        assert_eq!(parse(b"+CGATT: 0"), Attached(false));
        assert_eq!(parse(b"+CSQ: 0,0"), Csq(0));
        assert_eq!(parse(b"+CSQ:31, 7"), Csq(31));
        assert_eq!(parse(b"+CSQ: 99,99"), Csq(99));
        #[cfg(feature = "bg95-pdp-query")]
        assert_eq!(parse(b"+QIACT: 2,0,1"), Pdp(2, false));
        assert_eq!(parse(b"+QIURC: \"pdpdeact\",1"), PdpLost(1));
        assert_eq!(parse(b"+QIURC: \"recv\",1"), Other);
    }

    #[test]
    fn only_selected_notifications_are_recognized() {
        let cases = [
            (cfg!(feature = "bg95-gnss"), "+QGPS: 1", Gnss(true)),
            (
                cfg!(feature = "bg95-xtra"),
                "+QGPSCFG: \"xtra_info\",0,",
                XtraInfo(0),
            ),
            (
                cfg!(feature = "bg95-xtra"),
                "+QGPSURC: \"XTRA_DL\",0",
                XtraDownload(true),
            ),
            (cfg!(feature = "bg95-ufs"), "+QFLDS: 1,2", Ufs(1, 2)),
            (
                cfg!(all(feature = "bg95-ufs", feature = "bg95-xtra")),
                "+QFLST: \"xtra.bin\",1",
                UfsFile(1),
            ),
            (cfg!(feature = "bg95-mqtt"), "+QMTSTAT: 0,2", Lost(0, 2)),
            (
                cfg!(feature = "bg95-mqtt"),
                "+QMTRECV: 0,0,\"t\",\"x\"",
                Message(b"t", b"x"),
            ),
            (cfg!(feature = "bg95-ping"), "+QPING: 1", PingResult(false)),
            (
                cfg!(feature = "bg95-dns"),
                "+QIURC: \"dnsgip\",0,1,60",
                DnsCount(1),
            ),
        ];
        for (enabled, text, expected) in cases {
            assert_eq!(
                parse(text.as_bytes()),
                if enabled { expected } else { Other },
                "{text}"
            );
        }
    }

    #[cfg(feature = "bg95-pdp-query")]
    #[test]
    fn pdp_needs_active_context_and_assigned_address() {
        for text in [
            "+QIACT: 1,1,1",
            "+QIACT: 1,1,1,",
            "+QIACT: 1,1,1,\"\"",
            "+QIACT: 1,1,1,\" \"",
            "+QIACT: 1,1,1,\"0\"",
            "+QIACT: 1,1,1,0.0.0.0",
            "+QIACT: 1,1,1,\"0.0.0.0\"",
            "+QIACT: 1,1,1,\"000.000.000.000\"",
            "+QIACT: 1,0,1,\"192.0.2.1\"",
            "+QIACT: 1,1,2,\"::\"",
        ] {
            assert_eq!(parse(text.as_bytes()), Pdp(1, false), "{text}");
        }
        assert_eq!(parse(b"+QIACT: 1,1,1,\"192.0.2.1\""), Pdp(1, true));
        assert_eq!(parse(b"+QIACT: 1,1,1,192.0.2.1"), Pdp(1, true));
        assert_eq!(parse(b"+QIACT: 2,1,1,\"192.0.2.2\""), Pdp(2, true));
    }

    #[test]
    fn registration_query_and_notification() {
        assert_eq!(parse(b"+CEREG: 2,5"), Registration(5));
        assert_eq!(
            parse(b"+CEREG: 2,1,\"0001\",\"00000001\",8"),
            Registration(1)
        );
        assert_eq!(parse(b"+CEREG: 2"), RegistrationUrc(2));
        assert_eq!(
            parse(b"+CEREG: 5, \"0001\",\"00000001\",8"),
            RegistrationUrc(5)
        );
        assert_eq!(parse(b"+CEREG: 3,,,8,0,13"), RegistrationUrc(3));
        assert_eq!(parse(b"+CEREG: 3,,,,0,13"), RegistrationUrc(3));
    }

    #[cfg(feature = "bg95-xtra")]
    #[test]
    fn xtra_time_validity_and_download_notification() {
        assert_eq!(parse(b"+QGPSXTRA: 1"), Xtra(true));
        assert_eq!(parse(b"+QGPSXTRA:0"), Xtra(false));
        assert_eq!(parse(b"+QGPSXTRATIME: \"\""), XtraTime(false));
        assert_eq!(
            parse(b"+QGPSXTRATIME: \"2020/07/20,02:34:47\""),
            XtraTime(true)
        );
        assert_eq!(
            parse(b"+QGPSCFG: \"xtra_info\",0, \"2020/07/16,06:00:00\""),
            XtraInfo(0)
        );
        assert_eq!(
            parse(b"+QGPSCFG: \"xtra_info\", 168, \"2020/07/20, 06:00:00\""),
            XtraInfo(168)
        );
        assert_eq!(
            parse(b"+QGPSXTRADATA: 4320,\"2020/07/20,06:00:00\""),
            XtraData(4320)
        );
        assert_eq!(
            parse(b"+QGPSXTRADATA: 65535,2020/07/20,06:00:00"),
            XtraData(65535)
        );
        assert_eq!(parse(b"+QGPSCFG:\"xtra_info\",0,"), XtraInfo(0));
        assert_eq!(parse(b"+QGPSCFG:\"xtra_info\",0,\"\""), XtraInfo(0));
        assert_eq!(parse(b"+QGPSXTRADATA: 0"), XtraData(0));
        assert_eq!(
            parse(b"+QGPSXTRADATA: 0,\"0000/00/00,00:00:00\""),
            XtraData(0)
        );
        assert_eq!(parse(b"+QGPSURC: \"XTRA_DL\",0"), XtraDownload(true));
        assert_eq!(parse(b"+QGPSURC: \"XTRA_DL\", -1"), XtraDownload(false));
        assert_eq!(parse(b"+QGPSURC: \"XTRA_DL\",1"), XtraDownload(false));
        assert_eq!(parse(b"+QGPSURC: \"OTHER\",0"), Other);
        assert_eq!(parse(b"+QGPSCFG: \"xtra_download\",1"), Other);
    }

    #[cfg(feature = "bg95-ufs")]
    #[test]
    fn ufs_space() {
        assert_eq!(parse(b"+QFLDS: 1000000,1562624"), Ufs(1_000_000, 1_562_624));
        assert_eq!(parse(b"+QFLDS: 0, 4294967295"), Ufs(0, u32::MAX));
        for text in ["+QFLDS: 512", "+QFLDS: 512,256", "+QFLDS: 0,4294967296"] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }

    #[cfg(all(feature = "bg95-ufs", feature = "bg95-xtra"))]
    #[test]
    fn ufs_xtra_file() {
        assert_eq!(parse(b"+QFLST: \"UFS:xtra.bin\",24376"), UfsFile(24376));
        assert_eq!(parse(b"+QFLST: \"xtra.bin\", 0"), UfsFile(0));
        assert_eq!(parse(b"+QFLST: \"xtra.bin\", 70000"), UfsFile(70000));
        assert_eq!(parse(b"+QFLST: \"RAM:xtra.bin\",24376"), Other);
        assert_eq!(parse(b"+QFLST: \"UFS:xtra.bin.old\",24376"), Other);
        assert_eq!(parse(b"+QFLST: \"UFS:xtra.bin\",-1"), Malformed);
        assert_eq!(parse(b"+QFLST: \"xtra.bin\",0,1"), Malformed);
    }

    #[cfg(feature = "bg95-xtra")]
    #[test]
    fn reject_invalid_xtra() {
        for text in [
            "+QGPSXTRA: 2",
            "+QGPSXTRA: 1,0",
            "+QGPSXTRATIME",
            "+QGPSXTRATIME: \"bad\"",
            "+QGPSXTRATIME: \"2020/07/20,02:34:47",
            "+QGPSXTRATIME: \"2020/07/20,24:00:00\"",
            "+QGPSXTRATIME: \"2020/07/20,02:60:47\"",
            "+QGPSXTRATIME: \"2020/07/20,02:34:47\",0",
            "+QGPSCFG: \"xtra_info\",65536,\"2020/07/20,02:34:47\"",
            "+QGPSCFG: \"xtra_info\",168,\"\"",
            "+QGPSXTRADATA: 4320",
            "+QGPSXTRADATA: 4320,\"2020/07/20,06:00\"",
            "+QGPSXTRADATA: 0,\"2020/07/20,06:00:00\",0",
            "+QGPSURC: \"XTRA_DL\"",
            "+QGPSURC: \"XTRA_DL\",-",
            "+QGPSURC: \"XTRA_DL\",0,1",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }

    #[cfg(feature = "bg95-gnss")]
    #[test]
    fn gnss_mode_and_fixed_point() {
        assert_eq!(parse(b"+QGPSCFG: \"priority\",1,3"), Priority(1, 3));
        assert_eq!(parse(b"+QGPSCFG: \"priority\",0,1"), Priority(0, 1));
        assert_eq!(parse(b"+QGPS: 0"), Gnss(false));
        assert_eq!(parse(b"+QGPS: 1"), Gnss(true));
        assert_eq!(
            parse(b"+QGPSLOC: 123456.0,35.12345,139.12345,1.2,42.0,3,000.00,0.0,0.0,201226,08"),
            Location(Fix {
                latitude_e5: 3_512_345,
                longitude_e5: 13_912_345,
                satellites: 8,
                kind: 3,
                utc: 123456,
                date: 201226,
            })
        );
        assert_eq!(
            parse(b"+QGPSLOC: 000001.03,-0.00001,-180.0,1,-5.5,2,0,1,0,010126,04"),
            Location(Fix {
                latitude_e5: -1,
                longitude_e5: -18_000_000,
                satellites: 4,
                kind: 2,
                utc: 1,
                date: 10126,
            })
        );
    }

    #[cfg(feature = "bg95-gnss")]
    #[test]
    fn stationary_fix_and_coordinate_precision() {
        assert_eq!(
            parse(b"+QGPSLOC: 235959.000,-35.123455,139.1,1,2.5,3,,0.0,0.0,311226,10"),
            Location(Fix {
                latitude_e5: -3_512_346,
                longitude_e5: 13_910_000,
                satellites: 10,
                kind: 3,
                utc: 235959,
                date: 311226,
            })
        );
        assert_eq!(
            parse(b"+QGPSLOC: 123456,89.9999999,-179.000004999,1,0,2,,0,0,201226,08"),
            Location(Fix {
                latitude_e5: 9_000_000,
                longitude_e5: -17_900_000,
                satellites: 8,
                kind: 2,
                utc: 123456,
                date: 201226,
            })
        );
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn mqtt_results() {
        assert_eq!(parse(b"+QMTOPEN: 0,-1"), Open(0, -1));
        assert_eq!(parse(b"+QMTCONN: 0,3"), Connection(0, 3));
        assert_eq!(parse(b"+QMTCONN: 0,2"), Connection(0, 2));
        assert_eq!(parse(b"+QMTCONN: 0,0,5"), Connect(0, 0, 5));
        assert_eq!(parse(b"+QMTSUB: 0,65535,0,0"), Sub(0, 65535, 0, 0));
        assert_eq!(parse(b"+QMTSUB: 0,1,0,128"), Sub(0, 1, 0, 128));
        assert_eq!(parse(b"+QMTSUB: 0,1,2"), Sub(0, 1, 2, 255));
        assert_eq!(parse(b"+QMTPUB: 0,42,0"), Pub(0, 42, 0));
        assert_eq!(parse(b"+QMTPUBEX: 1,4,1,2"), Pub(1, 4, 1));
        assert_eq!(parse(b"+QMTCLOSE: 0,0"), Closed(0, 0));
        assert_eq!(parse(b"+QMTDISC: 0,2"), Disconnected(0, 2));
        assert_eq!(parse(b"+QMTSTAT: 1,1"), Lost(1, 1));
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn inline_message() {
        assert_eq!(
            parse(b"+QMTRECV: 0,0,\"a,b\",\" x,y \""),
            Message(b"a,b", b" x,y ")
        );
        assert_eq!(
            parse(b"+QMTRECV: 0,2,\"a\",3,\"b,c\""),
            Message(b"a", b"b,c")
        );
        assert_eq!(parse(b"+QMTRECV: 0,2,\"a\",\"\""), Message(b"a", b""));
        assert_eq!(parse(b"+QMTRECV: 1,0,\"a\",\"b\""), Other);
        assert_eq!(
            parse(b"+QMTRECV: 0,0,\"a\",3,\"x\x1by\""),
            Message(b"a", b"x\x1by")
        );
        assert_eq!(parse(b"+QMTRECV: 0,0,\"a\x1b\",\"b\""), Malformed);
        assert_eq!(parse(b"+QMTRECV: 0,0,\"a\",\"\x1a\""), Malformed);
        assert_eq!(parse(b"+QMTPUB: 0,1,\x1b"), Malformed);
    }

    #[test]
    fn reject_truncated_or_invalid_fields() {
        for text in [
            "+CME ERROR: 65536",
            "+CPIN:",
            "+CPIN: REA",
            "+CFUN: 256",
            "+CGATT: 2",
            "+CEREG: 2,",
            "+CEREG: 2,256",
            "+CSQ",
            "+CSQ: 10",
            "+CSQ: 10,",
            "+CSQ: 10,99,",
            "+CSQ: 32,0",
            "+CSQ: 98,99",
            "+CSQ: 1,8",
            "+CSQ: 4294967296,0",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
        #[cfg(feature = "bg95-pdp-query")]
        for text in [
            "+QIACT: 1,1",
            "+QIACT: 1,1,1,\"192.0.2\"",
            "+QIACT: 1,1,1,\"192.0.2.256\"",
            "+QIACT: 1,1,1,\"192.0.2.1.1\"",
            "+QIACT: 1,1,1,\"192.0.2.1\",\"\"",
            "+QIACT: 1,1,1,\"invalid\"",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }

    #[cfg(feature = "bg95-gnss")]
    #[test]
    fn reject_invalid_gnss() {
        for text in [
            "+QGPSCFG: \"priority\",1",
            "+QGPSLOC: 123456.0,35.12345",
            "+QGPSLOC: 123456.0,90.00001,0,1,0,3,0,0,0,201226,08",
            "+QGPSLOC: 123456.0,0,-180.00001,1,0,3,0,0,0,201226,08",
            "+QGPSLOC: 123456.0,90.000001,0,1,0,3,0,0,0,201226,08",
            "+QGPSLOC: 123456.0,0,0,1,0,3,x,0,0,201226,08",
            "+QGPSLOC: 123456.0,0,0,1,0,3,,0,201226,08",
            "+QGPSLOC: 126000.0,0,0,1,0,3,0,0,0,201226,08",
            "+QGPSLOC: 123456.0,0,0,1,0,3,0,0,0,201326,08",
            "+QGPSLOC: 123456.0,0,0,1,0,1,0,0,0,201226,08",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn reject_invalid_mqtt() {
        for text in [
            "+QMTOPEN: 0,-32769",
            "+QMTOPEN: 0,32768",
            "+QMTCONN: 0,0,",
            "+QMTSUB: 0,7,0",
            "+QMTSUB: 0,7,0,0,1",
            "+QMTPUB: 0,65536,0",
            "+QMTSTAT: 0",
            "+QMTRECV: 0,0,\"a\"",
            "+QMTRECV: 0,0,\"a\",\"b",
            "+QMTRECV: 0,0,\"a\",2,\"b\"",
            "+QMTRECV: 0,0,\"a\",\"b\nc\"",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }
}
