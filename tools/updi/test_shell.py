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
        self.replies = []
        self.link = pickit4._Mailbox(self, Mock())

    def memory_read(self, region, addr, size):
        if self.alive and addr == self.base and size == 12:
            self.mem[self.base + 11] = (self.mem[self.base + 11] + 1) % 256
        return self.mem[addr:addr + size]

    def memory_write(self, region, addr, data):
        self.writes.append((addr - self.base, data))
        self.mem[addr:addr + len(data)] = data
        if addr == self.base + 8 and self.replies:
            self.reply = self.replies.pop(0)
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
        self.assertEqual(complete("sta", 1), "stack")
        self.assertIsNone(complete("sta", 2))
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

    def test_diagnostic_summary_and_no_accounted_ticks(self):
        term = shell.Terminal(self.m.link)
        body = b"\x06\0" + struct.pack("<QIBBBBIQQ", 100, 1000, 1, 3, 1, 1, 6, 25, 75)
        self.m.reply = frame(42, body)
        self.assertEqual(term.command("cpu"),
                         "cpu=25.0% busy_ticks=25 idle_ticks=75 idle=0.075s")
        self.m.reply = frame(43, body)
        self.assertEqual(term.command("fault"),
                         "faulted=1 contained_total=6")
        self.m.reply = frame(44, body[:-16] + bytes(16))
        self.assertIn("led=on tasks=3 timers=1 faulted=1 cpu=n/a",
                      term.command("status"))

    def test_status_fallback_only_after_verified_rejection(self):
        term = shell.Terminal(self.m.link)
        old = b"\5\0" + struct.pack("<QIB", 7, 1000, 1)
        self.m.replies = [frame(42, b"\6\1"), frame(43, old)]
        self.assertIn("led=on", term.command("status"))
        self.assertEqual([data[0] for addr, data in self.m.writes if addr == 12], [6, 5])
        self.m.reply = frame(43, b"\6\1")
        with self.assertRaises(ValueError):
            term.command("status")
        self.assertEqual(len(self.m.writes), 6)

    def test_task_pages_and_stack_display(self):
        term = shell.Terminal(self.m.link)
        task = struct.pack("<BBBBBIIII", 2, 4, 3, 0, 3, 42, 1234, 128, 95)
        idle = struct.pack("<BBBBBIIII", 4, 1, 255, 1, 0, 1, 0, 0, 0)
        self.m.replies = [frame(42, b"\7\0\4" + task), frame(43, b"\7\0\0" + idle)]
        self.assertEqual(term.command("ps").splitlines(), [
            "id=2 state=faulted priority=3 dispatch=42 ticks=1234 fault=panic",
            "id=4 (idle) state=running priority=255 dispatch=1 ticks=0",
        ])
        self.assertEqual(self.m.writes[0][1][:3], b"\7\1\0")
        self.assertEqual(self.m.writes[2][1][:3], b"\7\1\4")
        self.m.reply = frame(44, b"\7\0\0" + task)
        self.assertEqual(term.command("stack"), "id=2 capacity=128B peak=95B free=33B")
        self.m.reply = frame(45, b"\7\0\0" + task[:-4] + struct.pack("<I", 140))
        self.assertIn("free=0B", term.command("stack"))

    def test_invalid_diagnostic_responses(self):
        row = struct.pack("<BBBBBIIII", 2, 1, 3, 0, 0, 42, 1234, 128, 95)
        for page in (b"", b"\1", b"\0" + row[:-1], b"\0" + row * 2,
                     b"\0\4" + row[1:], b"\0\0\5" + row[2:], b"\0\0\4" + row[2:]):
            with self.subTest(page=page), self.assertRaises(ValueError):
                m = Memory()
                m.reply = frame(42, b"\7\0" + page)
                shell.Terminal(m.link).command("ps")
        for data in (bytes(36), bytes(35), struct.pack("<QIBBBBIQQ", 0, 1, 0, 0, 0, 1, 0, 0, 0)):
            with self.assertRaises(ValueError):
                shell.decode(42, 6, frame(42, b"\6\0" + data))
        with self.assertRaises(shell.UnsupportedDiagnostics):
            shell.decode(42, 6, frame(42, b"\6\1"))


class GenericMailboxTests(unittest.TestCase):
    def test_cortex_m_sram_window_without_pickit4(self):
        import mailbox

        window = mailbox.MemoryWindow(0x2000_0000, 0x2000_0400, 64)
        base = window.end - mailbox.MAILBOX_SIZE

        class GenericLink:
            def __init__(self):
                self.mem = bytearray(window.end - window.start)
                rel = base - window.start
                self.mem[rel:rel + 12] = mailbox.MAGIC + bytes([0, 0, 0, 1])
                self.bound = None
                self.reply = frame(1, b"\x01\x00")

            def read(self, addr, size):
                self.assert_range(addr, size)
                rel = addr - window.start
                if addr == base and size == 12:
                    self.mem[rel + 11] = (self.mem[rel + 11] + 1) % 256
                return bytes(self.mem[rel:rel + size])

            def bind(self, addr):
                self.bound = addr

            def write(self, addr, data):
                rel = addr - window.start
                self.mem[rel:rel + len(data)] = data
                if addr == base + 8 and self.reply:
                    self.mem[rel + 1:rel + 3] = data + bytes([len(self.reply)])
                    self.mem[rel + 4:rel + 4 + len(self.reply)] = self.reply

            def assert_range(self, addr, size):
                if not (1 <= size <= window.max_read and window.start <= addr <= window.end - size):
                    raise ValueError(f"out of range read: {addr:#x} size={size}")

        link = GenericLink()
        clock = Mock(monotonic=Mock(side_effect=range(500)))
        term = mailbox.Terminal(link, window, clock=clock)
        self.assertEqual(link.bound, base)
        self.assertEqual(term.command("ping"), "PONG")

        summary = b"\x06\0" + struct.pack("<QIBBBBIQQ", 50, 1000, 0, 2, 0, 0, 0, 10, 40)
        link.reply = frame(2, summary)
        self.assertEqual(
            term.command("status"),
            "ticks=50 tick_hz=1000 uptime=0.050s led=off tasks=2 timers=0 faulted=0 cpu=20.0%",
        )

        row = struct.pack("<BBBBBIIII", 0, 1, 2, 0, 0, 5, 10, 256, 64)
        link.reply = frame(3, b"\7\0\0" + row)
        self.assertEqual(
            term.command("ps"),
            "id=0 state=running priority=2 dispatch=5 ticks=10",
        )
        link.reply = frame(4, b"\7\0\0" + row)
        self.assertEqual(
            term.command("stack"),
            "id=0 capacity=256B peak=64B free=192B",
        )

    def test_boot_command_formatting_and_validation(self):
        m = Memory()
        clock = Mock(monotonic=Mock(side_effect=range(500)))
        with patch.object(shell, "time", clock):
            term = shell.Terminal(m.link)
            clean = b"\x08\0" + struct.pack("<HBBBIIII", 0x05, 0, 0, 0, 0, 0, 0, 0)
            m.reply = frame(42, clean)
            self.assertEqual(term.command("boot"), "reset=POR|PIN crash=none")

            dirty = b"\x08\0" + struct.pack(
                "<HBBBIIII", 0x08, 1, 2, 6, 0x08001234, 0x08005678, 0x2000abcd, 0x00008200
            )
            m.reply = frame(43, dirty)
            self.assertEqual(
                term.command("boot"),
                "reset=WDT crash=id=2(bus) pc=0x08001234 lr=0x08005678 addr=0x2000abcd cfsr=0x00008200",
            )

        none_reason = b"\x08\0" + struct.pack("<HBBBIIII", 0, 0, 0, 0, 0, 0, 0, 0)
        self.assertEqual(shell.decode(1, 8, frame(1, none_reason)), "reset=NONE crash=none")

        with self.assertRaises(shell.UnsupportedDiagnostics):
            shell.decode(42, 8, frame(42, b"\x08\1"))
        for bad in (
            b"\x08\0" + bytes(20),
            b"\x08\0" + struct.pack("<HBBBIIII", 0, 2, 0, 0, 0, 0, 0, 0),
            b"\x08\0" + struct.pack("<HBBBIIII", 0, 0, 1, 0, 0, 0, 0, 0),
            b"\x08\0" + struct.pack("<HBBBIIII", 0, 1, 1, 0, 0, 0, 0, 0),
            b"\x08\0" + struct.pack("<HBBBIIII", 0, 1, 1, 8, 0, 0, 0, 0),
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                shell.decode(42, 8, frame(42, bad))
