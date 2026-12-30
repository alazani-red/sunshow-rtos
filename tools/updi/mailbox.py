"""プローブ・MCU 非依存の probe_mailbox プロトコルクライアント。"""

from dataclasses import dataclass
import struct
import time

MAGIC = b"SUNSH\x01\x20\x60"
MAILBOX_SIZE = 108

OPS = {"ping": 1, "version": 2, "board": 3, "uptime": 4, "status": 5}
SUMMARY = 6
TASKS = 7
BOOT = 8
SUMMARY_ROW = struct.Struct("<QIBBBBIQQ")
TASK_ROW = struct.Struct("<BBBBBIIII")
BOOT_ROW = struct.Struct("<HBBBIIII")
RESET_BITS = (
    (1 << 0, "POR"),
    (1 << 1, "BOR"),
    (1 << 2, "PIN"),
    (1 << 3, "WDT"),
    (1 << 4, "SW"),
    (1 << 5, "DBG"),
    (1 << 6, "LPWR"),
    (1 << 7, "OBL"),
)
STATES = ("ready", "running", "blocked", "sleeping", "faulted")
FAULTS = ("none", "mpu", "stack-overflow", "panic", "watchdog", "hard", "bus", "usage")
PAGE_SLOTS = 4
COMMANDS = (*OPS, "ps", "stack", "cpu", "fault", "boot", "help", "exit", "quit")
HELP = "  ".join(COMMANDS)


@dataclass(frozen=True)
class MemoryWindow:
    """プローブ越しにメールボックスを走査・読み出しできる SRAM ウィンドウと最大読出し長。"""

    start: int
    end: int  # exclusive
    max_read: int

    def __post_init__(self):
        if self.start < 0 or self.end <= self.start:
            raise ValueError("SRAM ウィンドウの範囲が不正です")
        if self.max_read < len(MAGIC):
            raise ValueError("max_read は識別子長以上である必要があります")
        if self.end - self.start < MAILBOX_SIZE:
            raise ValueError("SRAM ウィンドウがメールボックス長より短すぎます")


def crc8(seq, data):
    crc = seq
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 0x80 else 0)) & 0xff
    return crc


def request(seq, op, start=0):
    body = (bytes([op, 1, start]) + bytes(28) if op == TASKS
            else bytes([op]) + bytes(30))
    return body + bytes([crc8(seq, body)])


def text(data):
    if not data or not all(32 <= byte <= 126 for byte in data):
        raise ValueError("表示可能な ASCII 以外の応答です")
    return data.decode("ascii")


class UnsupportedDiagnostics(RuntimeError):
    """旧版または診断無効のサーバーが拡張要求を明示的に拒否した。"""


def decode(seq, op, frame):
    if not 3 <= len(frame) <= 96 or frame[0] != op or crc8(seq, frame[:-1]) != frame[-1]:
        raise ValueError("応答の長さ、操作番号または CRC が不正です")
    result, data = frame[1], frame[2:-1]
    if result == 1 and not data and op in (SUMMARY, TASKS, BOOT):
        raise UnsupportedDiagnostics("診断が未対応です。[shell] の diagnostics = true を確認してください")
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
    if op == SUMMARY and len(data) == SUMMARY_ROW.size:
        ticks, hz, led, count, timers, faulted, contained, busy, idle = SUMMARY_ROW.unpack(data)
        if hz and led in (0, 1) and faulted <= count:
            total = busy + idle
            cpu = f"{100 * busy / total:.1f}%" if total else "n/a"
            return {
                "status": (f"ticks={ticks} tick_hz={hz} uptime={ticks / hz:.3f}s "
                           f"led={'on' if led else 'off'} tasks={count} timers={timers} "
                           f"faulted={faulted} cpu={cpu}"),
                "cpu": (f"cpu={cpu} busy_ticks={busy} idle_ticks={idle} "
                        f"idle={idle / hz:.3f}s"),
                "fault": f"faulted={faulted} contained_total={contained}",
            }
    if op == TASKS and data and len(data) <= 1 + PAGE_SLOTS * TASK_ROW.size:
        if (len(data) - 1) % TASK_ROW.size == 0:
            return data[0], list(TASK_ROW.iter_unpack(data[1:]))
    if op == BOOT and len(data) == BOOT_ROW.size:
        reason_bits, has_crash, task_id, fault_kind, pc, lr, addr, cfsr = BOOT_ROW.unpack(data)
        if has_crash in (0, 1) and fault_kind < len(FAULTS):
            if has_crash == 0 and any((task_id, fault_kind, pc, lr, addr, cfsr)):
                raise ValueError("クラッシュなし応答に非ゼロの詳細が含まれています")
            if has_crash == 1 and fault_kind == 0:
                raise ValueError("クラッシュあり応答の fault_kind が不正です")
            names = [label for mask, label in RESET_BITS if reason_bits & mask]
            reason_str = "|".join(names) if names else "NONE"
            if has_crash == 0:
                return f"reset={reason_str} crash=none"
            return (f"reset={reason_str} crash=id={task_id}({FAULTS[fault_kind]}) "
                    f"pc=0x{pc:08x} lr=0x{lr:08x} addr=0x{addr:08x} cfsr=0x{cfsr:08x}")
    raise ValueError("応答本文が不正です")


def _resolve_window(link, window):
    resolved = window if window is not None else getattr(link, "window", None)
    if resolved is None:
        raise ValueError("MemoryWindow を指定するか link.window を提供してください")
    return resolved


def discover(link, window=None, *, clock=None):
    # 読出し境界をまたぐ識別子も検出し、SRAM 末尾に収まる領域だけを使う。
    window = _resolve_window(link, window)
    clock = time if clock is None else clock
    last = window.end - MAILBOX_SIZE
    stride = window.max_read - len(MAGIC) + 1
    for addr in range(window.start, last + 1, stride):
        block = link.read(addr, min(window.max_read, window.end - addr))
        pos = block.find(MAGIC)
        while pos >= 0 and addr + pos <= last:
            base = addr + pos
            start = link.read(base, 12)
            deadline = clock.monotonic() + 1.5
            while start[:8] == MAGIC and clock.monotonic() < deadline:
                clock.sleep(0.05)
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
    def __init__(self, link, window=None, *, clock=None):
        self.link = link
        self.window = _resolve_window(link, window)
        self._clock = time if clock is None else clock
        self.base, self.previous = discover(link, self.window, clock=self._clock)

    def header(self):
        header = self.link.read(self.base, 12)
        if header[:8] != MAGIC or header[10] > 96:
            raise RuntimeError("シェルの識別子または応答長が不正です")
        return header[8:11]

    def command(self, name):
        if name in ("ps", "stack"):
            return self.tasks(name)
        if name == "boot":
            return self.exchange(BOOT)
        if name in ("cpu", "fault", "status"):
            try:
                return self.exchange(SUMMARY)[name]
            except UnsupportedDiagnostics:
                # 形式 1 の明示的な拒否だけ旧 status に切り替える。通信異常時は再送しない。
                if name != "status":
                    raise
        return self.exchange(OPS[name])

    def tasks(self, name):
        start = 0
        lines = []
        while True:
            next_id, rows = self.exchange(TASKS, start)
            if next_id and next_id != start + PAGE_SLOTS:
                raise ValueError("不正な次ページのタスク ID です")
            previous = start - 1
            for task, state, priority, idle, fault, dispatch, ticks, capacity, peak in rows:
                if not (previous < task < start + PAGE_SLOTS and state < len(STATES)
                        and idle in (0, 1) and fault < len(FAULTS) and (state == 4) == bool(fault)):
                    raise ValueError("不正なタスク情報です")
                previous = task
                prefix = f"id={task}" + (" (idle)" if idle else "")
                if name == "ps":
                    detail = f" fault={FAULTS[fault]}" if fault else ""
                    lines.append(f"{prefix} state={STATES[state]} priority={priority} "
                                 f"dispatch={dispatch} ticks={ticks}{detail}")
                elif capacity:
                    lines.append(f"{prefix} capacity={capacity}B peak={peak}B "
                                 f"free={max(0, capacity - peak)}B")
                else:
                    lines.append(f"{prefix} stack=n/a")
            if not next_id:
                return "\n".join(lines) or "tasks=0"
            start = next_id

    def exchange(self, op, start=0):
        if self.header() != self.previous:
            raise RuntimeError("前回の応答からヘッダが変わりました")
        seq = self.previous[1] % 255 + 1
        data = self.base + 12
        payload = request(seq, op, start)
        self.link.write(data, payload)
        if self.link.read(data, 32) != payload or self.header() != self.previous:
            raise RuntimeError("要求の照合に失敗したため通知を中止しました")
        self.link.write(self.base + 8, bytes([seq]))
        deadline = self._clock.monotonic() + 2
        while self._clock.monotonic() < deadline:
            header = self.header()
            req, ack, size = header
            if req != seq or ack not in (self.previous[1], seq):
                raise RuntimeError("実行中に要求または応答番号が変わりました")
            if ack == seq:
                step = self.window.max_read
                frame = b"".join(self.link.read(data + i, min(step, size - i))
                                 for i in range(0, size, step))
                if self.header() != header:
                    raise RuntimeError("読み取り中に応答が変わりました")
                try:
                    reply = decode(seq, op, frame)
                except UnsupportedDiagnostics:
                    self.previous = header
                    raise
                self.previous = header
                return reply
            self._clock.sleep(0.02)
        raise TimeoutError("応答待ちがタイムアウトしました。再送は行いません")
