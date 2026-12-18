//! `sunshow_subsys::at`: ハードウェア・特定チップに一切依存しない純粋な AT テキストプロトコル行パーサ。
//!
//! - 完全 `no-alloc`・`panic!` 不使用
//! - 過長行（バッファ上限超過）入力時もメモリ破壊やハングを起こさず安全に破棄・復帰する

use crate::str_eq;

/// AT 応答ストリームから抽出された 1 行分のイベント。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AtEvent<'a> {
    /// コマンド正常完了 (`"OK"`)
    Ok,
    /// モジュール起動完了通知 (`"RDY"` / `"APP RDY"`)
    Ready,
    /// エラー応答 (`"ERROR"` / `"+CME ERROR..."` / `"+CMS ERROR..."`)
    Error,
    /// 非同期通知 URC (`"+"` で始まる行)
    Urc(&'a str),
    /// 通常の応答データ行
    Info(&'a str),
    /// `MAX_LINE` を超える異常長データが受信されたため安全に切り捨てて破棄した通知
    LineOverflow,
}

/// 固定長バッファを用いたバウンデッド AT レスポンス／URC 行パーサ。
pub struct AtLineParser<const MAX_LINE: usize> {
    buf: [u8; MAX_LINE],
    len: usize,
    overflowed: bool,
}

impl<const MAX_LINE: usize> Default for AtLineParser<MAX_LINE> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_LINE: usize> AtLineParser<MAX_LINE> {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_LINE],
            len: 0,
            overflowed: false,
        }
    }

    /// 受信した 1 バイトを入力し、行が確定した場合に [`AtEvent`] を返す。
    pub fn push_byte(&mut self, byte: u8) -> Option<AtEvent<'_>> {
        match byte {
            b'\r' | b'\n' => {
                if self.overflowed {
                    self.len = 0;
                    self.overflowed = false;
                    return Some(AtEvent::LineOverflow);
                }
                if self.len == 0 {
                    return None;
                }
                let line_len = self.len;
                self.len = 0;
                let raw = self.buf.get(..line_len)?;
                let Ok(text) = core::str::from_utf8(raw) else {
                    return Some(AtEvent::Error);
                };
                let trimmed = text.trim();
                if trimmed.is_empty() {
                    return None;
                }
                Some(classify_at_line(trimmed))
            }
            _ => {
                if !self.overflowed {
                    if let Some(slot) = self.buf.get_mut(self.len) {
                        *slot = byte;
                        self.len += 1;
                    } else {
                        self.overflowed = true;
                    }
                }
                None
            }
        }
    }
}

fn classify_at_line(line: &str) -> AtEvent<'_> {
    if str_eq(line, "OK") {
        AtEvent::Ok
    } else if str_eq(line, "RDY") || str_eq(line, "APP RDY") {
        AtEvent::Ready
    } else if str_eq(line, "ERROR")
        || starts_with_bytes(line.as_bytes(), b"+CME ERROR")
        || starts_with_bytes(line.as_bytes(), b"+CMS ERROR")
    {
        AtEvent::Error
    } else if starts_with_bytes(line.as_bytes(), b"+") {
        AtEvent::Urc(line)
    } else {
        AtEvent::Info(line)
    }
}

fn starts_with_bytes(haystack: &[u8], prefix: &[u8]) -> bool {
    if haystack.len() < prefix.len() {
        return false;
    }
    let mut i = 0;
    while i < prefix.len() {
        if haystack[i] != prefix[i] {
            return false;
        }
        i += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed_line<'a, const N: usize>(
        parser: &'a mut AtLineParser<N>,
        bytes: &[u8],
    ) -> Option<AtEvent<'a>> {
        let mut idx = 0;
        while idx < bytes.len() {
            let b = bytes[idx];
            idx += 1;
            if (b == b'\r' || b == b'\n') && (parser.len > 0 || parser.overflowed) {
                return parser.push_byte(b);
            }
            let _ = parser.push_byte(b);
        }
        None
    }

    #[test]
    fn at_parser_classifies_responses_and_survives_overflow() {
        let mut parser: AtLineParser<16> = AtLineParser::new();

        assert_eq!(feed_line(&mut parser, b"\r\nRDY\r\n"), Some(AtEvent::Ready));
        assert_eq!(
            feed_line(&mut parser, b"012345678901234\r\n"),
            Some(AtEvent::Info("012345678901234"))
        );
        assert_eq!(
            feed_line(&mut parser, b"+CGREG: 0,1\r\n"),
            Some(AtEvent::Urc("+CGREG: 0,1"))
        );
        assert_eq!(feed_line(&mut parser, b"OK\r\n"), Some(AtEvent::Ok));
        assert_eq!(
            feed_line(&mut parser, b"+CME ERROR: 10\r\n"),
            Some(AtEvent::Error)
        );
        assert_eq!(
            feed_line(&mut parser, b"0123456789ABCDEF_OVERFLOW_PAYLOAD\r\n"),
            Some(AtEvent::LineOverflow)
        );
        assert_eq!(feed_line(&mut parser, b"OK\r\n"), Some(AtEvent::Ok));
    }
}
