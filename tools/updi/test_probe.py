"""指定バージョンのライブラリと模擬プローブによる USB フレーム試験。"""

import struct
import unittest
from unittest.mock import Mock, patch

import pickit4 as updi
import shell

try:
    import usb.core
    import usb.util
    import pyedbglib
    import pymcuprog
except ImportError:
    usb = None


@unittest.skipIf(usb is None, "Install tools/updi/requirements.txt for USB frame tests")
class TransportTest(unittest.TestCase):
    BASE = updi.SRAM_END - updi.MAILBOX_SIZE

    def setUp(self):
        self.dev = Mock(product="MPLAB PICkit 4 CMSIS-DAP")
        self.dev.get_active_configuration.return_value.bConfigurationValue = 1
        self.dev.is_kernel_driver_active.return_value = True
        self.dev.write.side_effect = self.handle_packet
        self.enterContext(patch.object(usb.core, "find", return_value=[self.dev]))
        self.util = self.enterContext(patch.object(usb, "util"))
        self.memory = bytearray(updi.SRAM_END)
        self.memory[0x1100:0x1103] = b"\x1e\x96\x51"
        self.memory[self.BASE:self.BASE+8] = updi.MAGIC
        self.commands = []
        self.mv = 4500

    def handle_packet(self, endpoint, packet, timeout):
        self.assertEqual((endpoint, len(packet)), (2, 64))
        if packet[0] == 0x81:
            self.dev.read.return_value = b"\x81\x11\x00" + bytes([len(self.reply)]) + self.reply
            return 64
        cmd = packet[8:4 + int.from_bytes(packet[2:4], "big")]
        self.commands.append(cmd)
        data = None
        if cmd[:2] == b"\x01\x02":
            data = self.mv.to_bytes(2, "little")
        elif cmd[:2] in (b"\x12\x21", b"\x12\x23"):
            region, address, size = struct.unpack("<BII", cmd[3:12])
            if cmd[1] == 0x23:
                self.assertEqual(region, 0x20)
                self.memory[address:address+size] = cmd[13:]
            elif region == 0xD3:
                data = b"megaAVR P:0D:1-3".ljust(32, b"\0")
            elif region == 0xD0:
                data = b"\x92"
            else:
                data = self.memory[address:address+size]
        result = b"\x80\x00" if data is None else b"\x84\x00" + data + b"\x00"
        self.reply = b"\x0e" + packet[6:9] + result
        self.dev.read.return_value = b"\x80\x01"
        return 64

    def test_mailbox(self):
        for self.mv in (4500, 5000):
            with updi.session() as port:
                port.bind(self.BASE)
                payload = shell.request(1, 1)
                port.write(self.BASE + 12, payload)
                port.write(self.BASE + 8, b"\x01")
                self.assertEqual(port.read(self.BASE + 8, 36), b"\x01\0\0\0" + payload)
                self.memory[self.BASE] = 0
                with self.assertRaises(RuntimeError):
                    port.write(self.BASE + 8, b"\x02")
                self.memory[self.BASE] = updi.MAGIC[0]
            self.assertEqual(self.commands[-2:], [b"\x12\x11\x00", b"\x01\x11\x00\x00"])
        self.assertEqual(sum(c[:2] == b"\x12\x23" for c in self.commands), 4)

    def test_bad_voltage(self):
        for self.mv in (4499, 5001):
            with self.assertRaisesRegex(RuntimeError, "VTref"), updi.session():
                self.fail()
        self.assertTrue(all(c[0] == 1 for c in self.commands))

    def test_cleanup_on_mismatch(self):
        self.memory[0x1100] = 0
        with self.assertRaisesRegex(RuntimeError, "署名"), updi.session():
            self.fail()
        self.assertEqual(self.commands[-2:], [b"\x12\x11\x00", b"\x01\x11\x00\x00"])
        self.util.release_interface.assert_called_once_with(self.dev, 0)
        self.dev.attach_kernel_driver.assert_called_once_with(0)
        self.util.dispose_resources.assert_called_once_with(self.dev)
