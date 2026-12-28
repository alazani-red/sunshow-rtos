"""Linux 向け PICkit 4 転送。AVR モードでリセット、デバッグアタッチ、プログラミングを行わない。"""

import struct
from contextlib import ExitStack, contextmanager
from types import SimpleNamespace

from mailbox import MAGIC, MAILBOX_SIZE, MemoryWindow

SRAM_START = 0x2800
SRAM_END = 0x4000  # exclusive
MAX_READ = 40
ATMEGA4809_WINDOW = MemoryWindow(SRAM_START, SRAM_END, MAX_READ)

# CMSIS-DAP の JTAGICE3 ハンドラ番号・命令・引数。接続と切断に必要なものだけを許可。
_CONTROL = {
    bytes.fromhex("01 10 00"),  # セッション開始
    bytes.fromhex("01 11 00 00"),  # 終了、ツールのリセットなし
    bytes.fromhex("01 02 00 01 00 02"),  # VTref
    bytes.fromhex("12 01 00 00 00 01 05"),  # tinyX
    bytes.fromhex("12 01 00 00 01 01 02"),  # デバッグ用の設定
    bytes.fromhex("12 01 00 01 00 01 08"),  # UPDI
    bytes.fromhex("12 01 00 01 31 02 90 01"),  # 400 kHz
    bytes.fromhex("12 01 00 03 06 01 00"),  # 高電圧起動無効
    bytes.fromhex("12 10 00 00"),  # 物理接続、ターゲットのリセットなし
    bytes.fromhex("12 11 00"),  # 物理切断
}


def _readable(address, size):
    return 1 <= size <= MAX_READ and SRAM_START <= address <= SRAM_END - size


class _Dap:
    """pyedbglib の HID 転送。USB 送信直前に単一フレームの内容を検査する。"""

    def __init__(self, dev):
        self.usb = dev
        self.device = SimpleNamespace(product_string=dev.product)
        self.expected_write = None

    def get_report_size(self):
        return 64

    def _allowed(self, packet):
        if packet == b"\x81":  # 応答待ち
            return True
        end = 4 + int.from_bytes(packet[2:4], "big")
        if (packet[:2] != b"\x80\x11" or packet[4:6] != b"\x0e\x00"
                or not 11 <= end <= len(packet) <= 64 or any(packet[end:])):
            return False
        cmd = packet[8:end]
        if cmd in _CONTROL:
            return True
        if cmd.startswith(b"\x12\x01\x00\x02\x00\x30") and len(cmd) == 54:
            return True  # プローブ側のデバイス定義 (48 B)
        if cmd.startswith(b"\x12\x21\x00") and len(cmd) == 12:
            region, address, size = struct.unpack("<BII", cmd[3:])
            return (region == 0x20 and _readable(address, size)) or (
                region, address, size
            ) in {(0xD3, 0, 32), (0xD0, 11, 1), (0x20, 0x1100, 3)}  # SIB、状態、署名
        if cmd == self.expected_write:
            self.expected_write = None  # 同一パケットの再送も許可しない
            return True
        return False

    def hid_transfer(self, packet):
        packet = bytes(packet)
        if not self._allowed(packet):
            raise ValueError("許可していない PICkit 4 コマンドです")
        if self.usb is None:
            raise RuntimeError("UPDI セッションは終了しています")
        if self.usb.write(0x02, packet.ljust(64, b"\0"), timeout=1300) != 64:
            raise OSError("PICkit 4 への USB 送信が不完全です")
        return bytearray(self.usb.read(0x81, 64, timeout=1300))


class _Mailbox:
    window = ATMEGA4809_WINDOW

    def __init__(self, protocol, dap):
        self._avr = protocol
        self._dap = dap
        self._base = None

    def read(self, address: int, size: int) -> bytes:
        if not _readable(address, size):
            raise ValueError("SRAM の読み出し範囲または長さが不正です")
        data = bytes(self._avr.memory_read(self._avr.AVR8_MEMTYPE_SRAM, address, size))
        if len(data) != size:
            raise OSError("SRAM の読み出しサイズが一致しません")
        return data

    def bind(self, base):
        if self._base is not None or not SRAM_START <= base <= SRAM_END - MAILBOX_SIZE:
            raise ValueError("メールボックスのアドレスが不正です")
        if self.read(base, len(MAGIC)) != MAGIC:
            raise RuntimeError("メールボックスの識別子が変わりました")
        self._base = base

    def write(self, address, data):
        data = bytes(data)
        if self._base is None or (address - self._base, len(data)) not in {(12, 32), (8, 1)}:
            raise ValueError("要求本文と要求番号だけを書き込めます")
        if self.read(self._base, len(MAGIC)) != MAGIC:
            raise RuntimeError("メールボックスの識別子が変わりました")
        # 本文まで一致する AVR8 MEMORY_WRITE フレームを 1 回だけ許可する。
        self._dap.expected_write = struct.pack("<BBBBIIx", 0x12, 0x23, 0, 0x20, address, len(data)) + data
        try:
            self._avr.memory_write(self._avr.AVR8_MEMTYPE_SRAM, address, data)
        finally:
            self._dap.expected_write = None


@contextmanager
def session():
    """プローブ用ライブラリは実際の接続時だけ読み込む。"""
    try:
        import usb.core
        import usb.util
        from pyedbglib.protocols.avrcmsisdap import AvrCommandError
        from pyedbglib.protocols.housekeepingprotocol import Jtagice3HousekeepingProtocol
        from pyedbglib.protocols.jtagice3protocol import Jtagice3ResponseError
        from pyedbglib.pyedbglib_errors import PyedbglibError
        from pymcuprog.avr8target import TinyXAvrTarget
        from pymcuprog.deviceinfo.deviceinfo import getdeviceinfo
    except ImportError as exc:
        raise RuntimeError("tools/updi/requirements.txt の依存モジュールを導入してください") from exc

    try:
        with ExitStack() as cleanup:
            devices = list(usb.core.find(find_all=True, idVendor=0x03EB, idProduct=0x2177))
            if len(devices) != 1:
                raise RuntimeError("AVR モードの PICkit 4 を 1 台接続してください")
            dev = devices[0]
            cleanup.callback(usb.util.dispose_resources, dev)
            if "PICkit 4" not in (dev.product or "") or dev.get_active_configuration().bConfigurationValue != 1:
                raise RuntimeError("対象外の USB デバイスです")
            if dev.is_kernel_driver_active(0):
                dev.detach_kernel_driver(0)
                cleanup.callback(dev.attach_kernel_driver, 0)
            usb.util.claim_interface(dev, 0)
            cleanup.callback(usb.util.release_interface, dev, 0)
            dap = _Dap(dev)
            cleanup.callback(setattr, dap, "usb", None)

            hk = Jtagice3HousekeepingProtocol(dap)
            hk.start_session()
            cleanup.callback(hk.end_session, reset_tool=False)
            mv = hk.get_le16(hk.HOUSEKEEPING_CONTEXT_ANALOG, hk.HOUSEKEEPING_ANALOG_VTREF)
            if not 4500 <= mv <= 5000:
                raise RuntimeError(f"許容範囲は 4500〜5000 mV です (VTref {mv} mV)")

            target = TinyXAvrTarget(dap)
            target.setup_config(getdeviceinfo("atmega4809"))
            target.setup_debug_session(khz=400)
            avr = target.protocol
            avr.set_byte(avr.AVR8_CTXT_OPTIONS, avr.AVR8_OPT_HV_UPDI_ENABLE, 0)
            avr.activate_physical(use_reset=False)
            cleanup.callback(avr.deactivate_physical)
            # プログラミングモードにも OCD アタッチにも進まない。
            if not bytes(target.sib_read()).startswith(b"megaAVR"):
                raise RuntimeError("megaAVR の UPDI 応答を確認できません")
            status = bytes(avr.memory_read(avr.AVR8_MEMTYPE_CS, 11, 1))
            if len(status) != 1 or status[0] & 0x2D:
                raise RuntimeError("UPDI の状態が不正です。リセットやロックの状態を確認してください")
            if bytes(avr.memory_read(avr.AVR8_MEMTYPE_SRAM, 0x1100, 3)) != b"\x1e\x96\x51":
                raise RuntimeError("ATmega4809 の署名が一致しません")
            yield _Mailbox(avr, dap)
    except (AvrCommandError, Jtagice3ResponseError, PyedbglibError, usb.core.NoBackendError) as exc:
        raise RuntimeError(f"PICkit 4 の通信エラー ({exc})") from exc
