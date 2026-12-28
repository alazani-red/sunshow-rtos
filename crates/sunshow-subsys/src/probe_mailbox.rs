//! デバッグプローブ（SWD / JTAG / UPDI 等）が SRAM を読み書きできる機器向けのアーキテクチャ中立な診断メールボックス。
//!
//! コマンド入力、表示、単位換算はホスト側で行う。タスクは起動時に一度だけ
//! [`Server::attach`] し、既存の周期処理から [`Server::poll`] を呼ぶ。
//! 要求・応答は同じ領域を交互に使う。通信仕様は `docs/avr_updi_shell.md` を参照。

mod diagnostics;

use crate::crc::crc8_smbus as crc8;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{Ordering, compiler_fence};

const REQUEST: usize = 32;
const RESPONSE: usize = 96;
const MAGIC: [u8; 8] = *b"SUNSH\x01\x20\x60";
const PING: u8 = 1;
const VERSION: u8 = 2;
const BOARD: u8 = 3;
const UPTIME: u8 = 4;
const STATUS: u8 = 5;

const OK: u8 = 0;
const INVALID: u8 = 1;
const TOO_LONG: u8 = 2;

/// 1 個の SRAM 領域をアプリケーションの起動部で静的に確保する。
#[repr(C)]
pub struct Mailbox {
    magic: [u8; 8],
    request: u8,
    ack: u8,
    length: u8,
    heartbeat: u8,
    data: [u8; RESPONSE],
}

const _: () = assert!(core::mem::size_of::<Mailbox>() == 108);

impl Mailbox {
    /// 識別子は初期化後に公開する。未起動時は全領域をゼロにする。
    pub const EMPTY: Self = Self {
        magic: [0; 8],
        request: 0,
        ack: 0,
        length: 0,
        heartbeat: 0,
        data: [0; RESPONSE],
    };
}

/// 診断に公開する情報。名前は NUL を含まない表示可能な ASCII を使用する。
pub struct DeviceInfo<'a> {
    pub version: &'a str,
    pub board: &'a str,
    pub mcu: &'a str,
    pub flash_kb: u32,
    pub ram_kb: u32,
    pub tick_hz: u32,
}

/// メールボックスの処理は単一のタスクに限定する。
pub struct Server {
    mailbox: *mut Mailbox,
}

impl Server {
    /// 初期化済みのメールボックスを公開する。
    ///
    /// # Safety
    /// `mailbox` は [`Mailbox::EMPTY`] で初期化した有効な SRAM 領域を指し、
    /// サーバーの使用中は同じアドレスを維持すること。ターゲット上の他の処理から
    /// アクセスせず、外部の書込みは規定のホスト 1 台による要求発行に限ること。
    pub unsafe fn attach(mailbox: *mut Mailbox) -> Self {
        compiler_fence(Ordering::Release);
        // 大きな volatile 書込みでスタック上に識別子のコピーを残すのを避ける。
        for (i, &byte) in MAGIC.iter().enumerate() {
            // SAFETY: 呼出側が初期化済みの専用領域を保証する。添字は magic の範囲内。
            unsafe { write_volatile((&raw mut (*mailbox).magic).cast::<u8>().add(i), byte) };
        }
        Self { mailbox }
    }

    /// 待機せずに最大 1 要求を処理する。時刻と LED の論理点灯指示は
    /// uptime / status の有効な要求が来た場合だけ取得する。
    pub fn poll(&mut self, info: &DeviceInfo<'_>, sample: impl FnOnce() -> (u64, bool)) {
        self.poll_inner(|reply, seq, req| reply.answer(seq, req, info, sample));
    }

    fn poll_inner(&mut self, answer: impl FnOnce(&mut Reply, u8, &[u8; REQUEST])) {
        let m = self.mailbox;
        // SAFETY: attach の契約により m は有効で、ターゲット側はこのタスクだけが操作する。
        // ホストは本文を書いてから request を発行し、ack が一致するまで本文を再利用しない。
        unsafe {
            let beat = &raw mut (*m).heartbeat;
            write_volatile(beat, read_volatile(beat).wrapping_add(1));
            let seq = read_volatile(&raw const (*m).request);
            let ack = &raw mut (*m).ack;
            if seq == 0 || seq == read_volatile(ack) {
                return;
            }
            compiler_fence(Ordering::Acquire);
            let data = (&raw mut (*m).data).cast::<u8>();
            let req = read_volatile(data.cast::<[u8; REQUEST]>());
            let mut reply = Reply { data, len: 0, crc: seq };
            answer(&mut reply, seq, &req);
            write_volatile(&raw mut (*m).length, reply.len);
            compiler_fence(Ordering::Release);
            write_volatile(ack, seq);
        }
    }
}

// 応答のコピーをスタックに積まず、共有領域に先頭から書き込む。
struct Reply {
    data: *mut u8,
    len: u8,
    crc: u8,
}

impl Reply {
    fn append(&mut self, bytes: &[u8]) -> bool {
        if bytes.len() > RESPONSE - usize::from(self.len) {
            return false;
        }
        for &byte in bytes {
            // SAFETY: data は poll 中だけ有効な RESPONSE バイト。上で残容量を検査した。
            unsafe { write_volatile(self.data.add(usize::from(self.len)), byte) };
            self.len += 1;
        }
        self.crc = crc8(self.crc, bytes);
        true
    }

    fn answer(
        &mut self,
        seq: u8,
        req: &[u8; REQUEST],
        info: &DeviceInfo<'_>,
        sample: impl FnOnce() -> (u64, bool),
    ) {
        let op = req[0];
        // 形式 1 は引数なし。長さと予約領域はすべて 0。
        let valid = matches!(op, PING | VERSION | BOARD | UPTIME | STATUS)
            && req[1..REQUEST - 1].iter().all(|&byte| byte == 0)
            && crc8(seq, &req[..REQUEST - 1]) == req[REQUEST - 1];
        self.append(&[op, if valid { OK } else { INVALID }]);
        let fits = match op {
            _ if !valid => true,
            VERSION => self.append(info.version.as_bytes()),
            BOARD => {
                self.append(&info.flash_kb.to_le_bytes())
                    && self.append(&info.ram_kb.to_le_bytes())
                    && self.append(info.board.as_bytes())
                    && self.append(&[0])
                    && self.append(info.mcu.as_bytes())
            }
            UPTIME | STATUS => {
                let (ticks, led_on) = sample();
                self.append(&ticks.to_le_bytes())
                    && self.append(&info.tick_hz.to_le_bytes())
                    && (op == UPTIME || self.append(&[u8::from(led_on)]))
            }
            _ => true, // ping
        };
        self.finish(seq, op, fits);
    }

    #[inline(always)]
    fn finish(&mut self, seq: u8, op: u8, fits: bool) {
        if !fits || usize::from(self.len) == RESPONSE {
            self.len = 0;
            self.crc = seq;
            self.append(&[op, TOO_LONG]);
        }
        self.append(&[self.crc]);
    }
}

#[cfg(test)]
mod tests;
