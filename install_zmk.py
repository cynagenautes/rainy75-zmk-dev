#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9"
# dependencies = [
#     "pyserial>=3.5",
#     "hidapi>=0.14; sys_platform != 'linux'",
# ]
# ///
"""Install ZMK on a Rainy 75 Pro running stock firmware, or restore stock.

The Python version of install_zmk.sh / restore_stock.sh, for Windows (no
WSL, no driver change) and any other host with uv:

    uv run install_zmk.py --bridge rainy75-iso-bridge_ota.bin --zmk rainy75-iso-combined.bin
    uv run install_zmk.py --restore firmware_ota.bin

Install, two stages over USB (no EVK/SWS):
  1. stock OTA (HID, 320f:5055) writes the monolithic bridge, which the boot
     ROM then runs from bank 1
  2. the bridge's flash_mgmt (mcumgr group 64, CDC ACM, 1d50:615e) stages
     combined.bin (MCUboot + ZMK) at 0x80000 and its RAM trampoline copies it
     to 0x0 and resets
Restore: flash_mgmt on ZMK (or the bridge) writes the stock image the same way.

If an install stops after stage 1, the bridge keeps running: run the same
command again and it continues with stage 2 (on hosts that cannot tell the
bridge from ZMK by name, add --stage2).

Images: from a GitHub release or the Actions artifact (rainy75-<layout>-*),
or a local ./build.sh -a build (the defaults). A SHA256SUMS file next to an
image is checked when it lists the image.
"""
import argparse
import glob
import hashlib
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "reverse" / "tools"))

import ota_flasher  # noqa: E402
import restore_original as smp  # noqa: E402

ZMK_VID, ZMK_PID = 0x1D50, 0x615E
BRIDGE_MAX = 0x40000   # bank 1 at 0x40000: the bridge must fit below it
STOCK_FIRMWARE = ROOT / "reverse" / "firmware" / "firmware_ota.bin"


def info(msg):
    print(f"[INFO] {msg}", flush=True)


def ok(msg):
    print(f"[ OK ] {msg}", flush=True)


def die(msg):
    print(f"[ERR ] {msg}", file=sys.stderr, flush=True)
    sys.exit(1)


def header(msg):
    print(f"\n=== {msg} ===", flush=True)


# ── USB state ────────────────────────────────────────────────

def stock_present():
    """The stock firmware's OTA HID interface is on USB."""
    try:
        return ota_flasher.find_device() is not None
    except ImportError:
        die("the hidapi package is missing: run this script with `uv run`.")


def port_interface(port):
    """USB interface number of a pyserial port, or None.

    pyserial puts it after the last ':' of `location`: "1-4:1.0" on Linux,
    "1-2:x.0" on Windows. macOS gives no interface.
    """
    loc = port.location or ""
    if ":" not in loc:
        return None
    try:
        return int(loc.rsplit(":", 1)[1].rsplit(".", 1)[1])
    except (IndexError, ValueError):
        return None


def port_device_key(port):
    """What tells two USB devices apart: the location before the interface."""
    loc = port.location or ""
    return port.serial_number or loc.rsplit(":", 1)[0] or port.device


def is_rainy(product):
    return product is None or "rainy 75" in product.lower()


def console_ports():
    """[(port, product)]: the mcumgr console (interface 0) of each ZMK-VID/PID
    device whose name, when the host gives one, is a Rainy 75.

    1d50:615e is ZMK's shared ID, so another ZMK keyboard has it too; Linux
    and macOS give the USB product name, Windows does not (see usb_kind).
    """
    from serial.tools import list_ports
    devices = {}
    for p in list_ports.comports():
        if p.vid != ZMK_VID or p.pid != ZMK_PID or not is_rainy(p.product):
            continue
        devices.setdefault(port_device_key(p), []).append(p)
    found = []
    for ports in devices.values():
        console = (next((p for p in ports if port_interface(p) == 0), None)
                   or next((p for p in ports if port_interface(p) is None), None))
        if console is not None:
            found.append((console, console.product))
    return found


def hid_products():
    """USB product names of 1d50:615e devices from HID (Windows, macOS)."""
    if not ota_flasher.use_hidapi():
        return set()
    try:
        import hid
        return {e.get("product_string") or "" for e in hid.enumerate(ZMK_VID, ZMK_PID)}
    except ImportError:
        return set()


def usb_kind(product):
    """'bridge', 'zmk' or None (cannot tell) for the keyboard on USB."""
    names = {product} if product else {n for n in hid_products() if is_rainy(n)}
    if len(names) != 1:
        return None
    name = names.pop().lower()
    return "bridge" if "bridge" in name else "zmk"


def zmk_state():
    """(port device, kind) of the one Rainy 75 running ZMK or the bridge, or
    (None, None). Dies if several could be meant (pass --port)."""
    found = console_ports()
    if not found:
        return None, None
    if len(found) > 1:
        die("several ZMK keyboards on USB: unplug the others or pass --port ("
            + ", ".join(p.device for p, _ in found) + ")")
    port, product = found[0]
    return port.device, usb_kind(product)


def wait_for(cond, timeout, desc):
    info(f"Waiting for {desc}...")
    start = time.monotonic()
    while True:
        result = cond()
        if result:
            ok(f"{desc} ({time.monotonic() - start:.0f}s)")
            return result
        if time.monotonic() - start > timeout:
            die(f"timeout waiting for {desc} after {timeout}s")
        time.sleep(0.5)


def wait_for_console(timeout, want_not=None):
    """Port device once the console is there (and is not `want_not` kind).

    Windows binds usbser.sys the first time it sees a new device, which can
    take tens of seconds, hence the long timeouts.
    """
    def ready():
        port, kind = zmk_state()
        if port and (want_not is None or kind != want_not):
            return port
        return None
    port = wait_for(ready, timeout, "the keyboard's serial port")
    time.sleep(2)   # CDC ACM: the device's mcumgr starts after enumeration
    return port


# ── Images ───────────────────────────────────────────────────

def load_image(path, what):
    p = Path(path)
    if not p.is_file():
        die(f"{what} not found: {p}")
    data = p.read_bytes()
    check_sums(p, data)
    info(f"  {what}: {p} ({len(data)} bytes)")
    return data


def check_sums(path, data):
    """Check `path` against a SHA256SUMS* file next to it, if one lists it."""
    for sums in sorted(glob.glob(str(path.parent / "SHA256SUMS*"))):
        with open(sums) as f:
            for line in f:
                parts = line.split()
                if len(parts) == 2 and parts[1].lstrip("*") == path.name:
                    if hashlib.sha256(data).hexdigest() != parts[0].lower():
                        die(f"{path.name} does not match {Path(sums).name}: "
                            "download it again")
                    ok(f"{path.name} matches {Path(sums).name}")
                    return


def confirm(args, lines):
    if args.yes:
        return
    print()
    for line in lines:
        info(line)
    if input("Proceed? [y/N] ").strip().lower() not in ("y", "yes"):
        info("Aborted.")
        sys.exit(0)


# ── Stages ───────────────────────────────────────────────────

def ota_bridge(bridge):
    global WRITING
    header("Stage 1/2: OTA flash bridge firmware")
    WRITING = True
    dev = ota_flasher.open_device()
    try:
        ver, _ = ota_flasher.get_fw_version(dev)
        if ver is not None:
            info(f"  Stock firmware version 0x{ver:08X}")
        success = ota_flasher.flash_firmware(dev, bridge)
    finally:
        dev.close()
    if not success:
        die("OTA failed. The stock firmware is still in place: unplug the "
            "keyboard, wait 5 s and run this again.")
    info("Bridge flashed. Keyboard will reboot...")


def flash_mgmt_write(port, image, verify):
    """Stage + verify + commit `image` through flash_mgmt on `port`."""
    global WRITING
    WRITING = True
    info(f"  Port: {port}")
    client = smp.SMPClient(port)
    client.open()
    try:
        rc, data = client.flash_read(0, 4)
        if rc != 0:
            die(f"flash_mgmt read test failed (rc={rc})")
        info(f"  Connected. Flash[0:4] = {data.hex()}")
        if not smp.restore_firmware(client, image, verify=verify):
            die("flash write failed. The running firmware is not affected: "
                "run this again.")
    finally:
        client.close()


def write_zmk(port, zmk, verify):
    header("Stage 2/2: Write ZMK firmware via flash_mgmt")
    info("Staging at 0x80000, then committing to 0x0 via RAM trampoline...")
    flash_mgmt_write(port, zmk, verify)
    # The trampoline resets ~0.5 s after the commit answer; wait for the
    # bridge to leave so that its port is not taken for ZMK's.
    time.sleep(2)
    wait_for_console(60, want_not="bridge")


# ── Commands ─────────────────────────────────────────────────

def install(args):
    header("Rainy 75 Pro: Install ZMK")
    port, kind = zmk_state()
    if args.port:
        port = args.port

    if stock_present():
        info("Stock firmware detected.")
        bridge = load_image(args.bridge, "Bridge")
        zmk = load_image(args.zmk, "ZMK")
        if len(bridge) > BRIDGE_MAX:
            die(f"{args.bridge} is {len(bridge)} bytes, too big for the bridge "
                f"(at most 0x{BRIDGE_MAX:X}): --bridge takes bridge_ota.bin, "
                "--zmk combined.bin")
        if not smp.validate_firmware(zmk, args.zmk):
            sys.exit(1)
        confirm(args, ["This will replace the stock firmware with ZMK.",
                       "You can restore it later with: uv run install_zmk.py --restore FILE"])
        ota_bridge(bridge)
        port = args.port or wait_for_console(60)
        write_zmk(port, zmk, not args.no_verify)
    elif port and (kind == "bridge" or args.stage2):
        what = "Bridge" if kind == "bridge" else "ZMK or bridge"
        info(f"{what} firmware detected: continuing with stage 2.")
        zmk = load_image(args.zmk, "ZMK")
        if not smp.validate_firmware(zmk, args.zmk):
            sys.exit(1)
        confirm(args, ["This will write ZMK (MCUboot + app) to flash 0x0."])
        write_zmk(port, zmk, not args.no_verify)
    elif port:
        if kind == "zmk":
            info("Keyboard is already running ZMK.")
            info("To update it: python3 reverse/tools/rainy75_dfu.py upload "
                 "zmk.signed.bin --test --reset (Linux, macOS)")
        else:
            info("Keyboard is running ZMK or the bridge (this host does not "
                 "say which).")
            info("If an earlier install stopped after stage 1, run again "
                 "with --stage2.")
        info("To reinstall from scratch, restore stock first: --restore FILE")
        return
    else:
        die(f"Keyboard not found: expected stock firmware "
            f"({ota_flasher.VID:04x}:{ota_flasher.PID:04x}) on USB.")

    ok(f"Installation complete ({time.monotonic() - START:.0f}s)")
    info("Keyboard is running ZMK firmware.")


def restore(args):
    header("Rainy 75 Pro: Restore Stock Firmware")
    if stock_present():
        ok("Keyboard is already running stock firmware.")
        return
    port, _ = zmk_state()
    port = args.port or port
    if not port:
        die(f"Keyboard not found: expected ZMK firmware ({ZMK_VID:04x}:{ZMK_PID:04x}) on USB.")
    info("ZMK firmware detected.")
    image = load_image(args.restore, "Stock firmware")
    if not smp.validate_firmware(image, args.restore):
        sys.exit(1)
    confirm(args, ["This will erase ZMK and write the stock firmware.",
                   "If interrupted, the keyboard may require EVK to recover."])
    flash_mgmt_write(port, image, not args.no_verify)
    wait_for(stock_present, 60, "stock firmware")
    ok(f"Restore complete ({time.monotonic() - START:.0f}s)")


def recovery_hint(args):
    if not WRITING:
        return
    print()
    print("[WARN] Did not complete.", file=sys.stderr)
    try:
        port, kind = zmk_state()
        if args.restore is None and port and kind != "zmk":
            info("The bridge (or ZMK) is running: run the same command again "
                 "to retry stage 2 (add --stage2 if it says it cannot tell).")
        elif not port and not stock_present():
            info("Unplug the keyboard, wait 5 s, plug it in and run this again.")
    except (SystemExit, Exception):
        pass


def main():
    ap = argparse.ArgumentParser(
        description="Install ZMK on a Rainy 75 Pro (stock -> ZMK), or restore stock.")
    ap.add_argument("--bridge", default=str(ROOT / "build-bridge" / "bridge_ota.bin"),
                    help="stage 1 image, bridge_ota.bin (default: local build)")
    ap.add_argument("--zmk", default=str(ROOT / "build" / "combined.bin"),
                    help="stage 2 image, combined.bin (default: local build)")
    ap.add_argument("--restore", nargs="?", const=str(STOCK_FIRMWARE), metavar="FILE",
                    help="restore stock firmware instead (default FILE: "
                         "reverse/firmware/firmware_ota.bin)")
    ap.add_argument("--port", help="serial port of the keyboard (COM5, /dev/ttyACM0); "
                                   "found by USB ID when not given")
    ap.add_argument("--stage2", action="store_true",
                    help="keyboard runs the bridge: write ZMK (stage 2) only")
    ap.add_argument("--no-verify", action="store_true", help="skip read-back verify")
    ap.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")
    args = ap.parse_args()

    try:
        if args.restore is not None:
            restore(args)
        else:
            install(args)
    except KeyboardInterrupt:
        recovery_hint(args)
        sys.exit(130)
    except SystemExit as e:
        if e.code not in (0, None):
            recovery_hint(args)
        raise


START = time.monotonic()
WRITING = False   # a write started: on failure, say how to go on

if __name__ == "__main__":
    main()
