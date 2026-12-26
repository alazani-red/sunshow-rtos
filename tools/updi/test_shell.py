"""模擬 SRAM を使ったコマンド試験。プローブ用ライブラリと USB 接続は不要。"""

from contextlib import nullcontext
from io import StringIO
import struct
import unittest
from unittest.mock import Mock, patch

import pickit4
import shell


def frame(seq, body):
    return body + bytes([shell.crc8(seq, body)])


class Memory:
    # 最初の読出し境界をまたぐ位置に領域を置く。
    base = shell.SRAM_START + shell.MAX_READ - 2
    AVR8_MEMTYPE_SRAM = 0x20

    def __init__(self):
        self.mem = bytearray(shell.SRAM_END)
        self.mem[self.base:self.base + 12] = shell.MAGIC + bytes([41, 41, 3, 255])
        self.alive = True
        self.writes = []
        self.reply = b"\x01\x00\x39"
        self.link = pickit4._Mailbox(self, Mock())

    def memory_read(self, region, addr, size):
        if self.alive and addr == self.base and size == 12:
            self.mem[self.base + 11] = (self.mem[self.base + 11] + 1) % 256
        return self.mem[addr:addr + size]

    def memory_write(self, region, addr, data):
        self.writes.append((addr - self.base, data))
        self.mem[addr:addr + len(data)] = data
        if addr == self.base + 8 and self.reply:
            self.mem[addr + 1:addr + 3] = data + bytes([len(self.reply)])
            self.mem[addr + 4:addr + 4 + len(self.reply)] = self.reply


class ShellTests(unittest.TestCase):
    def setUp(self):
        self.m = Memory()
        self.enterContext(patch.object(shell, "time", Mock(monotonic=Mock(side_effect=range(500)))))

    def test_ping_matches_rust(self):
        term = shell.Terminal(self.m.link)
        self.assertEqual(term.command("ping"), "PONG")
        self.assertEqual(self.m.writes, [(12, b"\x01" + bytes(30) + b"\x55"), (8, b"\x2a")])

    def test_wrap_and_full_response(self):
        self.m.mem[self.m.base + 8:self.m.base + 10] = b"\xff\xff"
        self.m.reply = frame(1, b"\x02\0" + b"x" * 93)
        self.assertEqual(shell.Terminal(self.m.link).command("version"), "x" * 93)
        self.assertEqual(self.m.writes[-1], (8, b"\1"))

    def test_board_and_time(self):
        board = b"\3\0" + struct.pack("<II", 48, 6) + b"sample\0ATmega4809"
        self.assertEqual(shell.decode(254, 3, frame(254, board)),
                         "board=sample mcu=ATmega4809 flash=48KB ram=6KB")
        uptime = b"\4\0" + struct.pack("<QI", 0x100000002, 1000)
        self.assertIn("ticks=4294967298 ", shell.decode(255, 4, frame(255, uptime)))
        for flag, name in enumerate(("off", "on")):
            status = b"\5\0" + struct.pack("<QIB", 7, 1000, flag)
            self.assertIn(f"uptime=0.007s led={name}", shell.decode(1, 5, frame(1, status)))

    def test_invalid_replies(self):
        for body in (b"\1\0x", b"\2\0\x1b", b"\3\0" + bytes(8) + b"bad",
                     b"\4\0" + bytes(12), b"\5\0" + struct.pack("<QIB", 7, 1000, 2),
                     b"\1\1", b"\1\2", b"\1\3"):
            with self.subTest(body=body), self.assertRaises((RuntimeError, ValueError)):
                shell.decode(42, body[0], frame(42, body))
        for invalid in (b"", b"\1\0\x38", frame(42, b"\2\0"), frame(41, b"\1\0")):
            with self.assertRaises(ValueError):
                shell.decode(42, 1, invalid)

    def test_stale_or_busy(self):
        for self.m.alive, req in ((False, 41), (True, 42)):
            self.m.mem[self.m.base + 8] = req
            with self.assertRaises(RuntimeError):
                shell.Terminal(self.m.link)
            self.assertEqual(self.m.writes, [])

    def test_mismatch_before_notification(self):
        term = shell.Terminal(self.m.link)
        read = self.m.link.read
        self.m.link.read = lambda addr, n: bytes(n) if n == 32 else read(addr, n)
        with self.assertRaises(RuntimeError):
            term.command("ping")
        self.assertEqual([addr for addr, data in self.m.writes], [12])

    def test_no_retry(self):
        self.m.reply = None
        with self.assertRaises(TimeoutError):
            shell.Terminal(self.m.link).command("ping")
        self.assertEqual(len(self.m.writes), 2)

    def test_address_and_length_limits(self):
        link = self.m.link
        for pair in [(shell.SRAM_START - 1, 1), (shell.SRAM_END - 1, 2), (self.m.base, 41)]:
            with self.assertRaises(ValueError):
                link.read(*pair)
        with self.assertRaises(ValueError):
            link.write(self.m.base + 8, b"\1")
        with self.assertRaises(ValueError):
            link.bind(shell.SRAM_END - shell.MAILBOX_SIZE + 1)
        link.bind(self.m.base)
        for offset, size in ((0, 1), (8, 2), (9, 1), (12, 31), (12, 33), (44, 1)):
            with self.assertRaises(ValueError):
                link.write(self.m.base + offset, bytes(size))
        self.assertEqual(self.m.writes, [])

    def test_commands(self):
        argv = ["shell.py", "-c", "ping", "-c", "help", "-c", "exit", "-c", "version"]
        output = self.enterContext(patch("sys.stdout", new_callable=StringIO))
        self.enterContext(patch("sys.argv", argv))
        self.enterContext(patch.object(shell, "session", return_value=nullcontext(self.m.link)))
        self.assertEqual(shell.main(), 0)
        self.assertEqual(output.getvalue().splitlines(), ["PONG", shell.HELP])

    def test_interactive_completion_is_local(self):
        readline = Mock(__doc__="")
        self.enterContext(patch.dict("sys.modules", {"readline": readline}))
        self.enterContext(patch("sys.argv", ["shell.py"]))
        self.enterContext(patch("sys.stdin", Mock(isatty=lambda: True)))
        self.enterContext(patch("sys.stdout", new_callable=StringIO))
        self.enterContext(patch("builtins.input", side_effect=["help", "quit"]))
        session = self.enterContext(patch.object(shell, "session"))
        self.assertEqual(shell.main(), 0)
        complete = readline.set_completer.call_args.args[0]
        self.assertEqual(complete("sta", 0), "status")
        self.assertIsNone(complete("sta", 1))
        session.assert_not_called()

    def test_changed_header_stops_before_write(self):
        term = shell.Terminal(self.m.link)
        self.m.mem[self.m.base + 8] += 1
        with self.assertRaises(RuntimeError):
            term.command("ping")
        self.assertEqual(self.m.writes, [])

    def test_usb_guard(self):
        dev = Mock()
        dap = pickit4._Dap(dev)
        # リセット、アタッチ、プログラミング、消去、停止、高電圧起動、任意書込みを拒否する。
        for cmd in ("100001", "130000", "1500", "200000", "300001", "310001", "010003060101",
                    "230020003200000100000000ff"):
            body = b"\x0e\0\0\0\x12" + bytes.fromhex(cmd)
            with self.assertRaises(ValueError):
                dap.hid_transfer(b"\x80\x11\0" + bytes([len(body)]) + body)
        dev.write.assert_not_called()
