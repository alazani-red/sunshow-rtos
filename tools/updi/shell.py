"""ATmega4809 の稼働中に PICkit 4 / UPDI で診断情報を取得する。"""

import argparse
from contextlib import ExitStack
import struct
import sys
import time

from pickit4 import MAGIC, MAILBOX_SIZE, MAX_READ, SRAM_END, SRAM_START, session

OPS = {"ping": 1, "version": 2, "board": 3, "uptime": 4, "status": 5}
COMMANDS = (*OPS, "help", "exit", "quit")
HELP = "  ".join(COMMANDS)


def crc8(seq, data):
    crc = seq
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 0x80 else 0)) & 0xff
    return crc


def request(seq, op):
    body = bytes([op]) + bytes(30)
    return body + bytes([crc8(seq, body)])


def text(data):
    if not data or not all(32 <= byte <= 126 for byte in data):
        raise ValueError("表示可能な ASCII 以外の応答です")
    return data.decode("ascii")


def decode(seq, op, frame):
    if not 3 <= len(frame) <= 96 or frame[0] != op or crc8(seq, frame[:-1]) != frame[-1]:
        raise ValueError("応答の長さ、操作番号または CRC が不正です")
    result, data = frame[1], frame[2:-1]
    if result and not data and result in (1, 2):
        raise RuntimeError({1: "不正な要求です", 2: "応答が長すぎます"}[result])
    if result:
        raise ValueError("不正な応答結果です")
    if op == 1 and not data:
        return "PONG"
    if op == 2:
        return text(data)
    if op == 3 and len(data) >= 11:
        flash, ram = struct.unpack_from("<II", data)
        board, _, mcu = data[8:].partition(b"\0")
        return f"board={text(board)} mcu={text(mcu)} flash={flash}KB ram={ram}KB"
    if (op == 4 and len(data) == 12) or (op == 5 and len(data) == 13 and data[-1] in (0, 1)):
        ticks, hz = struct.unpack_from("<QI", data)
        if hz:
            uptime = f"ticks={ticks} tick_hz={hz} uptime={ticks / hz:.3f}s"
            return uptime if op == 4 else uptime + (" led=on" if data[-1] else " led=off")
    raise ValueError("応答本文が不正です")


def discover(link):
    # 読出し境界をまたぐ識別子も検出し、SRAM 末尾に収まる領域だけを使う。
    last = SRAM_END - MAILBOX_SIZE
    for addr in range(SRAM_START, last + 1, MAX_READ - len(MAGIC) + 1):
        block = link.read(addr, MAX_READ)
        pos = block.find(MAGIC)
        while pos >= 0 and addr + pos <= last:
            base = addr + pos
            start = link.read(base, 12)
            deadline = time.monotonic() + 1.5
            while start[:8] == MAGIC and time.monotonic() < deadline:
                time.sleep(0.05)
                header = link.read(base, 12)
                if header[:8] != MAGIC:
                    break
                req, ack, size, beat = header[8:]
                if beat != start[11] and req == ack and (size == 0 if req == 0 else 3 <= size <= 96):
                    link.bind(base)
                    return base, header[8:11]
            pos = block.find(MAGIC, pos + 1)
    raise RuntimeError("応答可能な UPDI シェルを検出できません")


class Terminal:
    def __init__(self, link):
        self.link = link
        self.base, self.previous = discover(link)

    def header(self):
        header = self.link.read(self.base, 12)
        if header[:8] != MAGIC or header[10] > 96:
            raise RuntimeError("シェルの識別子または応答長が不正です")
        return header[8:11]

    def command(self, name):
        op = OPS[name]
        if self.header() != self.previous:
            raise RuntimeError("前回の応答からヘッダが変わりました")
        seq = self.previous[1] % 255 + 1
        data = self.base + 12
        payload = request(seq, op)
        self.link.write(data, payload)
        if self.link.read(data, 32) != payload or self.header() != self.previous:
            raise RuntimeError("要求の照合に失敗したため通知を中止しました")
        self.link.write(self.base + 8, bytes([seq]))
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            header = self.header()
            req, ack, size = header
            if req != seq or ack not in (self.previous[1], seq):
                raise RuntimeError("実行中に要求または応答番号が変わりました")
            if ack == seq:
                frame = b"".join(self.link.read(data + i, min(MAX_READ, size - i))
                                 for i in range(0, size, MAX_READ))
                if self.header() != header:
                    raise RuntimeError("読み取り中に応答が変わりました")
                reply = decode(seq, op, frame)
                self.previous = header
                return reply
            time.sleep(0.02)
        raise TimeoutError("応答待ちがタイムアウトしました。再送は行いません")


def enable_completion():
    try:
        import readline
    except ImportError:
        return

    def complete(prefix, state):
        matches = [cmd for cmd in COMMANDS if cmd.startswith(prefix)]
        return matches[state] if state < len(matches) else None

    readline.set_completer_delims("")
    readline.set_completer(complete)
    readline.parse_and_bind("bind ^I rl_complete" if "libedit" in (readline.__doc__ or "")
                            else "tab: complete")


def lines():
    if sys.stdin.isatty():
        enable_completion()
        print(HELP)
        while True:
            try:
                yield input("updi> ")
            except EOFError:
                return
    else:
        yield from sys.stdin


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=HELP)
    parser.add_argument("-c", "--command", action="append", choices=COMMANDS, metavar="CMD",
                        help="指定順に実行して終了（複数回指定可）")
    args = parser.parse_args()
    with ExitStack() as stack:
        terminal = None
        for raw in args.command or lines():
            line = raw.strip()
            if not line:
                continue
            if line in ("exit", "quit"):
                break
            if line == "help":
                print(HELP)
            elif line not in OPS:
                print(f"使用可能なコマンド  {HELP}", file=sys.stderr)
                if not sys.stdin.isatty():
                    return 2
            else:
                if terminal is None:
                    terminal = Terminal(stack.enter_context(session()))
                print(terminal.command(line), flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f"UPDI シェルを終了しました。{exc}")
