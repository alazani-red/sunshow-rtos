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
    /// コンテキスト番号と、PDP が有効かつ IPv4 の割当を確認できたか。
    Pdp(u8, bool),
    PdpLost(u8),
    Open(u8, i16),
    Connect(u8, u8, u8),
    Connection(u8, u8),
    Sub(u8, u16, u8, u8),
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

fn number(data: &[u8]) -> Option<u32> {
    if data.is_empty() {
        return None;
    }
    let mut n = 0u32;
    for &c in data {
        if !c.is_ascii_digit() {
            return None;
        }
        n = n.checked_mul(10)?.checked_add(u32::from(c - b'0'))?;
    }
    Some(n)
}

fn quoted(data: &[u8]) -> Option<&[u8]> {
    match data {
        [b'"', text @ .., b'"'] => Some(text),
        _ => None,
    }
}

struct Fields<'a>(Option<&'a [u8]>);

impl<'a> Fields<'a> {
    fn take(&mut self) -> Option<&'a [u8]> {
        let (value, rest) = split(self.0?, b',');
        self.0 = rest;
        Some(value.trim_ascii())
    }

    fn byte(&mut self) -> Option<u8> {
        u8::try_from(number(self.take()?)?).ok()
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

fn pair(tens: u8, units: u8) -> Option<u8> {
    if tens.is_ascii_digit() && units.is_ascii_digit() {
        Some((tens - b'0') * 10 + (units - b'0'))
    } else {
        None
    }
}

// 符号と小数点を分ける。浮動小数点演算や文字列バッファを使わない。
fn unsigned(data: &[u8]) -> &[u8] {
    match data {
        [b'-', rest @ ..] => rest,
        _ => data,
    }
}

fn decimal(data: &[u8]) -> Option<(u32, &[u8])> {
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
fn ipv4_assigned(ip: &[u8]) -> Option<bool> {
    if ip.is_empty() || ip == b"0" {
        return Some(false);
    }
    let mut rest = Some(ip);
    let mut assigned = false;
    for _ in 0..4 {
        let (octet, tail) = split(rest?, b'.');
        if octet.len() > 3 {
            return None;
        }
        assigned |= u8::try_from(number(octet)?).ok()? != 0;
        rest = tail;
    }
    if rest.is_some() { None } else { Some(assigned) }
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
    if length.is_some_and(|n| usize::from(n) != payload.len()) {
        return None;
    }
    Some(Line::Message(topic, payload))
}

fn response<'a>(name: &[u8], mut f: Fields<'a>) -> Option<Line<'a>> {
    let line = match name {
        b"+CME ERROR" => Line::Cme(f.word()?),
        b"+CPIN" => match f.take()? {
            b"READY" => Line::Sim(true),
            b"SIM PIN" | b"SIM PUK" | b"SIM PIN2" | b"SIM PUK2" | b"PH-SIM PIN" | b"PH-NET PIN"
            | b"PH-NET PUK" | b"NOT READY" | b"NOT INSERTED" => Line::Sim(false),
            _ => return None,
        },
        b"+CFUN" => Line::Rf(f.byte()?),
        b"+CEREG" => return registration(f),
        b"+CGATT" => Line::Attached(f.flag()?),
        b"+CSQ" => {
            let rssi = f.byte()?;
            if !matches!(rssi, 0..=31 | 99) || !matches!(f.byte()?, 0..=7 | 99) {
                return None;
            }
            Line::Csq(rssi)
        }
        b"+QGPSCFG" => match f.take()? {
            b"\"priority\"" => Line::Priority(u8::from(f.flag()?), f.byte()?),
            b"\"xtra_autodownload\"" => Line::XtraAuto(f.flag()?),
            b"\"xtra_info\"" => Line::XtraInfo(f.xtra_validity()?),
            _ => return Some(Line::Other),
        },
        b"+QGPSXTRA" => Line::Xtra(f.flag()?),
        b"+QGPSXTRATIME" => Line::XtraTime(xtra_time(f.0.take()?)?),
        b"+QGPSXTRADATA" => Line::XtraData(f.xtra_validity()?),
        b"+QGPSURC" => {
            if f.take()? != b"\"XTRA_DL\"" {
                return Some(Line::Other);
            }
            let result = f.take()?;
            Line::XtraDownload(number(unsigned(result))? == 0 && !result.starts_with(b"-"))
        }
        b"+QFLDS" => {
            let free = number(f.take()?)?;
            let total = number(f.take()?)?;
            if free > total {
                return None;
            }
            Line::Ufs(free, total)
        }
        b"+QFLST" => {
            if !matches!(f.take()?, b"\"UFS:xtra.bin\"" | b"\"xtra.bin\"") {
                return Some(Line::Other);
            }
            Line::UfsFile(number(f.take()?)?)
        }
        b"+QGPS" => Line::Gnss(f.flag()?),
        b"+QGPSLOC" => Line::Location(location(&mut f)?),
        b"+QIACT" => {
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
        b"+QIURC" => {
            if f.take()? != b"\"pdpdeact\"" {
                return Some(Line::Other);
            }
            Line::PdpLost(f.byte()?)
        }
        b"+QMTOPEN" => {
            let idx = f.byte()?;
            let value = f.take()?;
            let mut result = i32::try_from(number(unsigned(value))?).ok()?;
            if value.starts_with(b"-") {
                result = -result;
            }
            Line::Open(idx, i16::try_from(result).ok()?)
        }
        b"+QMTCONN" => {
            let idx = f.byte()?;
            let value = f.byte()?;
            if f.0.is_some() {
                Line::Connect(idx, value, f.byte()?)
            } else {
                Line::Connection(idx, value)
            }
        }
        b"+QMTSUB" => {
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
        b"+QMTPUB" | b"+QMTPUBEX" => {
            let line = Line::Pub(f.byte()?, f.word()?, f.byte()?);
            if f.0.is_some() {
                f.byte()?; // 再送回数
            }
            line
        }
        b"+QMTCLOSE" => Line::Closed(f.byte()?, f.byte()?),
        b"+QMTDISC" => Line::Disconnected(f.byte()?, f.byte()?),
        b"+QMTSTAT" => Line::Lost(f.byte()?, f.byte()?),
        b"+QMTRECV" => return message(f),
        _ => return Some(Line::Other),
    };
    if f.0.is_some() { None } else { Some(line) }
}

/// 未対応の行と、対応しているが書式の壊れた行を分ける。
pub fn parse(line: &[u8]) -> Line<'_> {
    let line = line.trim_ascii();
    match line {
        b"OK" => Line::Ok,
        b"ERROR" => Line::Error,
        b"RDY" => Line::Ready,
        b"APP RDY" => Line::AppReady,
        [b'+', ..] => {
            if !line.iter().all(|c| matches!(c, 32..=126 | b'\t')) {
                return Line::Malformed;
            }
            let (name, rest) = split(line, b':');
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
    use super::{Fix, Line::*, parse};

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
        assert_eq!(parse(b"+QIACT: 2,0,1"), Pdp(2, false));
        assert_eq!(parse(b"+QIURC: \"pdpdeact\",1"), PdpLost(1));
        assert_eq!(parse(b"+QIURC: \"recv\",1"), Other);
    }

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

    #[test]
    fn ufs_space_and_xtra_file() {
        assert_eq!(parse(b"+QFLDS: 1000000,1562624"), Ufs(1_000_000, 1_562_624));
        assert_eq!(parse(b"+QFLDS: 0, 4294967295"), Ufs(0, u32::MAX));
        assert_eq!(parse(b"+QFLST: \"UFS:xtra.bin\",24376"), UfsFile(24376));
        assert_eq!(parse(b"+QFLST: \"xtra.bin\", 0"), UfsFile(0));
        assert_eq!(parse(b"+QFLST: \"xtra.bin\", 70000"), UfsFile(70000));
        assert_eq!(parse(b"+QFLST: \"RAM:xtra.bin\",24376"), Other);
        assert_eq!(parse(b"+QFLST: \"UFS:xtra.bin.old\",24376"), Other);
    }

    #[test]
    fn reject_invalid_xtra_and_ufs() {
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
            "+QFLDS: 512",
            "+QFLDS: 512,256",
            "+QFLDS: 0,4294967296",
            "+QFLST: \"UFS:xtra.bin\",-1",
            "+QFLST: \"xtra.bin\",0,1",
        ] {
            assert_eq!(parse(text.as_bytes()), Malformed, "{text}");
        }
    }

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

    #[test]
    fn mqtt_results() {
        assert_eq!(parse(b"+QMTOPEN: 0,-1"), Open(0, -1));
        assert_eq!(parse(b"+QMTCONN: 0,3"), Connection(0, 3));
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
            "+QIACT: 1,1",
            "+QIACT: 1,1,1,\"192.0.2\"",
            "+QIACT: 1,1,1,\"192.0.2.256\"",
            "+QIACT: 1,1,1,\"192.0.2.1.1\"",
            "+QIACT: 1,1,1,\"192.0.2.1\",\"\"",
            "+QIACT: 1,1,1,\"invalid\"",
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
