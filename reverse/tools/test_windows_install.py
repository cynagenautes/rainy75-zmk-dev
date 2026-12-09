"""Unit tests for the non-Linux paths of the install tools (no hardware):
ota_flasher.py on hidapi, restore_original.py on pyserial, install_zmk.py
device selection. Fake hid / serial modules stand in for the packages."""
import hashlib
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import ota_flasher
import restore_original as smp

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import install_zmk  # noqa: E402


# ── hidapi ───────────────────────────────────────────────────

class FakeHidDevice:
    def __init__(self, replies):
        self.written, self.replies, self.closed = [], list(replies), False

    def open_path(self, path):
        self.path = path

    def write(self, data):
        self.written.append(bytes(data))
        return len(data)

    def read(self, n, timeout_ms):
        return list(self.replies.pop(0)) if self.replies else []

    def error(self):
        return "fake"

    def close(self):
        self.closed = True


def fake_hid(entries=(), device=None):
    mod = types.ModuleType("hid")
    mod.enumerate = lambda vid=0, pid=0: [
        e for e in entries if (not vid or e["vendor_id"] == vid)
        and (not pid or e["product_id"] == pid)]
    mod.device = lambda: device
    return mod


def ack(code=0):
    """OTA answer: report 5, cmd 2, len 3, .., 0xFF, code."""
    return bytes([0x05, 0x02, 0x03, 0, 0, 0xFF, code]) + bytes(57)


class OtaHidapi(unittest.TestCase):
    def test_vendor_collection_wins_over_interface(self):
        entries = [
            {"path": b"kbd", "usage_page": 0x01, "interface_number": 2},
            {"path": b"ota", "usage_page": 0xFFEF, "interface_number": 2},
        ]
        self.assertEqual(ota_flasher.pick_hidapi_path(entries), b"ota")

    def test_interface_fallback_without_vendor_page(self):
        entries = [
            {"path": b"if0", "usage_page": 0x01, "interface_number": 0},
            {"path": b"if2", "usage_page": 0x0C, "interface_number": 2},
        ]
        self.assertEqual(ota_flasher.pick_hidapi_path(entries), b"if2")
        self.assertIsNone(ota_flasher.pick_hidapi_path(entries[:1]))

    def test_flash_sends_the_hidraw_bytes(self):
        """Every report is 64 bytes, report ID 5, 0xFF padding: the bytes
        the Linux hidraw path writes."""
        fw = bytes(range(256)) * 3 + b"\x01\x02\x03"   # 771 B: 49 segments
        dev = FakeHidDevice([ack()] * 100)
        with mock.patch.dict(sys.modules, {"hid": fake_hid(device=dev)}):
            hd = ota_flasher.HidapiDevice(b"ota")
            with mock.patch("builtins.print"):
                self.assertTrue(ota_flasher.flash_firmware(hd, fw))
        hd.close()
        self.assertTrue(dev.closed)

        recorded = []

        class Rec:
            def write(self, p):
                recorded.append(p)

            def read(self, t):
                return ack()
        with mock.patch("builtins.print"):
            ota_flasher.flash_firmware(Rec(), fw)
        self.assertEqual(dev.written, recorded)
        self.assertTrue(all(len(p) == 64 and p[0] == 5 for p in dev.written))
        self.assertEqual(dev.written[0][:6], bytes([5, 2, 2, 0, 1, 0xFF]))
        self.assertEqual(len(dev.written), 1 + 17 + 1)   # start, 49/3 data, end

    def test_read_timeout_is_none(self):
        dev = FakeHidDevice([])
        with mock.patch.dict(sys.modules, {"hid": fake_hid(device=dev)}):
            hd = ota_flasher.HidapiDevice(b"ota")
        self.assertIsNone(ota_flasher.read_response(hd, 10))

    def test_backend_choice(self):
        with mock.patch.object(sys, "platform", "win32"):
            self.assertTrue(ota_flasher.use_hidapi())
        with mock.patch.object(sys, "platform", "linux"), \
                mock.patch.dict(os.environ, {"RAINY75_HIDAPI": ""}):
            self.assertFalse(ota_flasher.use_hidapi())


# ── pyserial ─────────────────────────────────────────────────

def smp_reply(req_frames, cbor):
    """The device's answer to a request: same group/seq/id, op + 1."""
    raw = smp.smp_serial_decode(b"".join(req_frames).splitlines(keepends=True))
    op, flags, _, group, seq, cmd = smp.struct.unpack_from(">BBHHBB", raw, 0)
    hdr = smp.smp_build_header(op + 1, flags, len(cbor), group, seq, cmd)
    return b"".join(smp.smp_serial_encode(hdr + cbor))


class FakeSerial:
    instances = []

    def __init__(self, port, baud, timeout=None, write_timeout=None):
        self.port, self.rx, self.tx, self.flushes = port, bytearray(), [], 0
        self.reply = None
        FakeSerial.instances.append(self)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, data):
        self.tx.append(bytes(data))
        if data.endswith(b"\n") and self.reply:
            try:
                answer = smp_reply(self.tx, self.reply)
            except Exception:
                return          # first frame of several
            self.rx += b"log line\n" + answer
            self.tx = []

    def reset_input_buffer(self):
        self.flushes += 1
        self.rx.clear()

    def close(self):
        pass


def fake_serial_module():
    mod = types.ModuleType("serial")
    mod.Serial = FakeSerial
    mod.SerialException = OSError
    return mod


class SmpPyserial(unittest.TestCase):
    def test_flash_read_over_pyserial(self):
        with mock.patch.object(smp, "termios", None), \
                mock.patch.dict(sys.modules, {"serial": fake_serial_module()}):
            c = smp.SMPClient("COM5")
            c.open()
            ser = FakeSerial.instances[-1]
            self.assertEqual(ser.port, "COM5")
            ser.reply = smp.cbor_encode_map([
                ("rc", smp.cbor_encode_uint(0)),
                ("data", smp.cbor_encode_bstr(b"\x6f\x00\x00\x00"))])
            rc, data = c.flash_read(0, 4)
            c.close()
        self.assertEqual((rc, data), (0, b"\x6f\x00\x00\x00"))
        self.assertIsNone(c.fd)
        self.assertGreaterEqual(ser.flushes, 2)   # open + before the request

    def test_long_request_spans_frames(self):
        with mock.patch.object(smp, "termios", None), \
                mock.patch.dict(sys.modules, {"serial": fake_serial_module()}):
            c = smp.SMPClient("COM7")
            c.open()
            ser = FakeSerial.instances[-1]
            ser.reply = smp.cbor_encode_map([("rc", smp.cbor_encode_uint(0))])
            self.assertEqual(c.flash_write(0x80000, bytes(256)), 0)

    def test_busy_port_message(self):
        mod = fake_serial_module()

        def busy(*a, **k):
            raise OSError("access denied")
        mod.Serial = busy
        with mock.patch.object(smp, "termios", None), \
                mock.patch.dict(sys.modules, {"serial": mod}):
            with self.assertRaises(SystemExit) as e:
                smp.SMPClient("COM5").open()
        self.assertIn("one user at a time", str(e.exception.code))


# ── install_zmk.py ───────────────────────────────────────────

def port(device, location, product=None, serial=None, vid=0x1D50, pid=0x615E):
    return types.SimpleNamespace(device=device, location=location, product=product,
                                 serial_number=serial, vid=vid, pid=pid)


def with_ports(ports):
    lp = types.ModuleType("serial.tools.list_ports")
    lp.comports = lambda: ports
    tools = types.ModuleType("serial.tools")
    tools.list_ports = lp
    ser = types.ModuleType("serial")
    ser.tools = tools
    return mock.patch.dict(sys.modules, {"serial": ser, "serial.tools": tools,
                                         "serial.tools.list_ports": lp})


class InstallSelection(unittest.TestCase):
    def test_interface_from_location(self):
        self.assertEqual(install_zmk.port_interface(port("COM5", "1-2:x.0")), 0)
        self.assertEqual(install_zmk.port_interface(port("COM6", "1-2:x.3")), 3)
        self.assertEqual(install_zmk.port_interface(port("/dev/ttyACM1", "1-4.1:1.3")), 3)
        self.assertIsNone(install_zmk.port_interface(port("/dev/cu.x", "20-1")))
        self.assertIsNone(install_zmk.port_interface(port("COM9", None)))

    def test_windows_zmk_console_not_studio(self):
        ports = [port("COM6", "1-2:x.3", serial="AB"), port("COM5", "1-2:x.0", serial="AB"),
                 port("COM3", "1-1:x.0", vid=0x0403, pid=0x6001)]
        with with_ports(ports), \
                mock.patch.object(install_zmk, "hid_products", lambda: {"Rainy 75 Pro"}):
            self.assertEqual(install_zmk.zmk_state(), ("COM5", "zmk"))

    def test_bridge_by_name(self):
        ports = [port("/dev/ttyACM0", "1-4:1.0", product="Rainy 75 Bridge")]
        with with_ports(ports):
            self.assertEqual(install_zmk.zmk_state(), ("/dev/ttyACM0", "bridge"))

    def test_other_zmk_keyboard_ignored_by_name(self):
        ports = [port("/dev/ttyACM0", "1-3:1.0", product="Corne"),
                 port("/dev/ttyACM1", "1-4:1.0", product="Rainy 75 Pro")]
        with with_ports(ports):
            self.assertEqual(install_zmk.zmk_state(), ("/dev/ttyACM1", "zmk"))

    def test_two_unnamed_keyboards_need_port(self):
        ports = [port("COM5", "1-2:x.0", serial="A"), port("COM8", "1-3:x.0", serial="B")]
        with with_ports(ports), mock.patch("sys.stderr"), \
                self.assertRaises(SystemExit):
            install_zmk.zmk_state()

    def test_unknown_kind_without_names(self):
        ports = [port("COM5", "1-2:x.0")]
        with with_ports(ports), mock.patch.object(install_zmk, "hid_products", set):
            self.assertEqual(install_zmk.zmk_state(), ("COM5", None))

    def test_sha256sums(self):
        with tempfile.TemporaryDirectory() as d:
            img = Path(d, "rainy75-iso-combined.bin")
            img.write_bytes(b"image")
            good = hashlib.sha256(b"image").hexdigest()
            Path(d, "SHA256SUMS").write_text(f"{good}  {img.name}\n")
            with mock.patch("builtins.print"):
                install_zmk.check_sums(img, b"image")
                with self.assertRaises(SystemExit):
                    install_zmk.check_sums(img, b"other")


if __name__ == "__main__":
    unittest.main()


class InstallFlow(unittest.TestCase):
    """install() and restore() with the USB state scripted."""

    def run_install(self, states, stock, argv):
        calls = []
        states = list(states)

        def zmk_state():
            return states.pop(0) if len(states) > 1 else states[0]

        class Dev:
            def close(self):
                calls.append("hid-close")

        def flash_mgmt_write(port, image, verify):
            calls.append(("stage2", port, len(image)))

        with tempfile.TemporaryDirectory() as d:
            bridge, zmk = Path(d, "b.bin"), Path(d, "z.bin")
            bridge.write_bytes(bytes(0x20) + b"KNLT" + bytes(1000))
            zmk.write_bytes(bytes(0x20) + b"KNLT" + bytes(5000))
            args = install_zmk.argparse.Namespace(
                bridge=str(bridge), zmk=str(zmk), restore=None, port=None,
                stage2=False, no_verify=False, yes=True)
            for k, v in argv.items():
                setattr(args, k, v)
            with mock.patch.object(install_zmk, "zmk_state", zmk_state), \
                    mock.patch.object(install_zmk, "stock_present", lambda: stock), \
                    mock.patch.object(install_zmk.ota_flasher, "open_device", Dev), \
                    mock.patch.object(install_zmk.ota_flasher, "get_fw_version",
                                      lambda d: (1, 2)), \
                    mock.patch.object(install_zmk.ota_flasher, "flash_firmware",
                                      lambda d, fw: calls.append(("ota", len(fw))) or True), \
                    mock.patch.object(install_zmk, "flash_mgmt_write", flash_mgmt_write), \
                    mock.patch.object(install_zmk.time, "sleep", lambda s: None), \
                    mock.patch("builtins.print"):
                install_zmk.install(args)
        return calls

    def test_stock_to_zmk(self):
        # before; after OTA: stock leaving, bridge; after commit: bridge, ZMK
        states = [(None, None), (None, None), ("COM5", "bridge"),
                  ("COM5", "bridge"), ("COM6", "zmk")]
        calls = self.run_install(states, True, {})
        self.assertEqual(calls, [("ota", 1036), "hid-close", ("stage2", "COM5", 5036)])

    def test_bridge_resumes_stage2(self):
        calls = self.run_install([("COM5", "bridge"), ("COM5", "zmk")], False, {})
        self.assertEqual(calls, [("stage2", "COM5", 5036)])

    def test_zmk_does_nothing(self):
        self.assertEqual(self.run_install([("COM5", "zmk")], False, {}), [])

    def test_unknown_needs_stage2_flag(self):
        self.assertEqual(self.run_install([("COM5", None)], False, {}), [])
        calls = self.run_install([("COM5", None)], False, {"stage2": True})
        self.assertEqual(calls, [("stage2", "COM5", 5036)])

    def test_combined_as_bridge_refused(self):
        with tempfile.TemporaryDirectory() as d:
            big = Path(d, "big.bin")
            big.write_bytes(bytes(0x20) + b"KNLT" + bytes(0x40000))
            with mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                self.run_install([(None, None)], True, {"bridge": str(big)})
