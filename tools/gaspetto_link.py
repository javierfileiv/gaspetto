#!/usr/bin/env python3
"""
Talk to the relay board (NrfLink or GBox) or to the box itself on its serial
port.

Three modes:
  - no option: a console, like tio. On the box CDC, Ctrl-T then b/h builds
    and flashes the GBox or the hw-test bench, then returns to the console.
  - --ota: build the car firmware and stream it over the radio through the
    relay on the port.
  - --box (or --dfu): build the box firmware, ask its serial shell to enter
    the ROM bootloader, then flash it with dfu-util.
  - --hw-test: same for the arduino_box_hw_test bench firmware. One `D`
    command enters DFU on both shells.
  - --gcar (or --car): rebuild the car firmware and flash it through its
    direct USB DFU, writing the application and its validation record.
  - --car-swd: rebuild the car firmware and flash it over SWD with a Black
    Magic Probe, writing the application and validation record; --boot also
    flashes GCar_boot first.
  - --nrflink: rebuild the NrfLink firmware and upload it over its USB
    serial port (the Uno's Arduino bootloader), using the by-id port by
    default.

The car has no USB command channel, so the image travels over the nRF24 link:
The relay turns a binary stream from its serial port into OTA packets. The stream
is a 0x01 start byte, the image length and its CRC32 as two little-endian
words, then the image itself, 28 bytes at a time. Nothing comes back per
packet: the nRF24 acknowledges each one in hardware, and the serial port's own
flow control paces the dump. The car only answers when it is ready to take the
image, and once more when the CRC verdict is in.

The image is the raw firmware payload: the DFU suffix PlatformIO appends is not
part of it, and the CRC covers only what the receiver will count.
"""

import fcntl
import glob
import os
import re
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import termios
import time
import tty
import zlib

OTA_START = 0x01
# Control codes, not letters: the relay prints hex addresses and log lines
# on the same port, and a plain "F" in "5F" would look like a refusal
OTA_ACK = b"\x06"
OTA_NAK = b"\x15"
OTA_CHUNK = 28
# The relay hands out one credit per group of four packets. The board consumes
# the stream more slowly than the serial link delivers it, so without this the
# port fills up and the UART drops the surplus in silence: the window is what
# keeps the PC from ever getting ahead of what the board has taken
OTA_CREDIT = b"\x11"
OTA_CREDIT_BYTES = 4 * OTA_CHUNK
OTA_WINDOW = OTA_CREDIT_BYTES
# The car erases its staging sector before it can take a byte, and writes the
# record through another erase once the whole image has been checked. The relay
# tries the start three times, so the wait must outlast all of them or we give
# up on a transfer that is still going on
OTA_READY_TIMEOUT = 30.0
OTA_VERDICT_TIMEOUT = 20.0
OTA_LOG_SECONDS = 10.0
# A port that takes nothing for this long is wedged, not merely slow
OTA_STALL_SECONDS = 10.0
LINK_BAUD = termios.B115200
LINK_BOOT_WAIT = 2.0
LINK_PORT_ENV = "GASPETTO_LINK_PORT"
# Kept so existing shells and the DFU upload keep working
LEGACY_PORT_ENV = "GCAR_NRF_PORT"
LINK_PORT_GLOB = ("/dev/serial/by-id/"
                  "usb-STMicroelectronics_BLACKPILL_F411CE_CDC_in_FS_Mode*-if00")
GCAR_ENV = "gcar"
GCAR_BOOT_ENV = "gcar_boot"
GBOX_ENV = "blackpill_f411ce"
HWTEST_ENV = "arduino_box_hw_test"
NRFLINK_ENV = "nrflink"
NRFLINK_PORT_DEFAULT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
PROBE_BY_ID_GLOB = "/dev/serial/by-id/usb-Black_Magic_Debug*-if00"
# The box jumps to the STM32 ROM bootloader and re-enumerates as this device;
# the application lives at the start of the flash, under the ROM's own layout
DFU_VID = "0483"
DFU_PID = "df11"
DFU_TIMEOUT = 10.0
# The box reboots after dfu-util leaves: the CDC port needs a moment to come
# back before the console can attach to the new firmware
CONSOLE_PORT_TIMEOUT = 20.0
GBOX_APP_ADDRESS = "0x08000000"
# dfu-util has no delay setting; reducing the USB transfer size slows the
# download and gives flaky cables or hubs smaller bursts to carry
DFU_SLOW_TRANSFER_SIZE = 512
# The car's application starts after its bootloader and record; direct USB
# flashing writes the app and rewrites the validation record the bootloader
# checks before jumping
GCAR_APP_ADDRESS = "0x08008000"
GCAR_META_ADDRESS = "0x08004000"
GCAR_APP_BASE = 0x08008000
GCAR_RECORD_BASE = 0x08004000
GCAR_APP_LIMIT = 0x08020000
NRFLINK_BOOT_WAIT = 2.0
# All three shells answer '?' with their identity line: the same probe works
# whether the relay is a GBox, an NrfLink on an Uno or an NrfLink on a CDC
RELAY_WELCOME_RE = re.compile(
    r"(GBox|NrfLink|hw-test) firmware build (\d+) \(([^)]*)\), wire protocol v(\d+)"
)


def _root():
    # __file__ only exists when python runs this file, never under SCons
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _gcar_project():
    return os.path.join(_root(), "soft", "pio", "GCar_pio")


def _gcar_boot_project():
    return os.path.join(_root(), "soft", "pio", "GCar_boot")


def _gbox_project():
    return os.path.join(_root(), "soft", "pio", "GBox_pio")


def _hwtest_project():
    return os.path.join(_root(), "soft", "pio", "arduino_box_hw_test")


def _nrflink_project():
    return os.path.join(_root(), "soft", "pio", "NrfLink_pio")


def _default_firmware():
    return os.path.join(_gcar_project(), ".pio", "build", GCAR_ENV, "firmware.bin")


def _default_car_elf():
    return os.path.join(_gcar_project(), ".pio", "build", GCAR_ENV, "firmware.elf")


def _default_boot_elf():
    return os.path.join(_gcar_boot_project(), ".pio", "build", GCAR_BOOT_ENV,
                        "firmware.elf")


def _default_gbox_firmware():
    return os.path.join(_gbox_project(), ".pio", "build", GBOX_ENV, "firmware.bin")


def _default_hwtest_firmware():
    return os.path.join(_hwtest_project(), ".pio", "build", HWTEST_ENV, "firmware.bin")


def _default_nrflink_firmware():
    return os.path.join(_nrflink_project(), ".pio", "build", NRFLINK_ENV, "firmware.hex")


def _find_pio():
    for candidate in ("pio", "platformio"):
        for directory in os.environ.get("PATH", "").split(os.pathsep):
            path = os.path.join(directory, candidate)
            if os.path.isfile(path) and os.access(path, os.X_OK):
                return path
    return None


def _build_project(project, environment, label, firmware):
    pio = _find_pio()
    if pio is None:
        print("[link] PlatformIO not found: cannot rebuild")
        return 1

    print(f"[link] Rebuilding the {label} firmware ({environment}) ...", flush=True)
    result = subprocess.call([pio, "run", "-d", project, "-e", environment])
    if result != 0:
        print(f"[link] Build failed (exit {result})")
        return result

    if os.path.exists(firmware):
        print(f"[link] Built {os.path.getsize(firmware)} bytes", flush=True)
    return 0


def _build():
    return _build_project(_gcar_project(), GCAR_ENV, "car", _default_firmware())


def _build_gbox():
    return _build_project(_gbox_project(), GBOX_ENV, "box", _default_gbox_firmware())


def _build_hwtest():
    return _build_project(_hwtest_project(), HWTEST_ENV, "hw-test", _default_hwtest_firmware())


def _arm_tool(name):
    path = shutil.which(name)
    if path:
        return path
    pattern = os.path.expanduser(
        f"~/.platformio/packages/toolchain-gccarmnoneeabi*/bin/{name}")
    candidates = sorted(glob.glob(pattern))
    if candidates:
        return candidates[0]
    print(f"[gcar-swd] {name} not found")
    return None


def _resolve_probe_port(port):
    if port:
        if not os.path.exists(port):
            print(f"[gcar-swd] Probe port missing: {port}")
            return None
        return port

    candidates = sorted(glob.glob(PROBE_BY_ID_GLOB))
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        print("[gcar-swd] No Black Magic Probe GDB port found")
        for candidate in sorted(glob.glob("/dev/serial/by-id/*")):
            print(f"[gcar-swd]   {candidate}")
        print("[gcar-swd] Connect the probe or pass --port <port>")
        return None

    print("[gcar-swd] Several Black Magic Probes found; pass --port <port>:")
    for candidate in candidates:
        print(f"[gcar-swd]   {candidate}")
    return None


def _run_probe_gdb(gdb, probe, commands, verbose, executable=None):
    cmd = [
        gdb,
        "-nx",
        "--batch",
        "-ex", "set pagination off",
        "-ex", "set confirm off",
    ]
    if executable is not None:
        cmd.extend(["-ex", f"file {executable}"])
    cmd.extend([
        "-ex", f"target extended-remote {probe}",
        "-ex", "monitor swdp_scan",
        "-ex", "attach 1",
    ])
    for command in commands:
        cmd.extend(["-ex", command])

    if verbose:
        return subprocess.call(cmd)

    result = subprocess.run(cmd, text=True, capture_output=True)
    if result.returncode != 0:
        sys.stdout.write(result.stdout)
        sys.stdout.flush()
        sys.stderr.write(result.stderr)
        sys.stderr.flush()
    return result.returncode


def _car_app_end(elf):
    """End address of the application image in flash, from its ELF segments"""
    with open(elf, "rb") as handle:
        data = handle.read()

    if len(data) < 52 or data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        print(f"[gcar-swd] Not an ELF32 little-endian file: {elf}")
        return None

    phoff = struct.unpack_from("<I", data, 28)[0]
    phentsize = struct.unpack_from("<H", data, 42)[0]
    phnum = struct.unpack_from("<H", data, 44)[0]
    if phentsize < 32:
        print(f"[gcar-swd] Invalid program header size in {elf}")
        return None

    end = None
    for index in range(phnum):
        offset = phoff + index * phentsize
        if offset + 32 > len(data):
            print(f"[gcar-swd] Truncated program headers in {elf}")
            return None
        p_type, _, _, p_paddr, p_filesz = struct.unpack_from("<IIIII", data, offset)
        if p_type != 1 or p_filesz == 0:
            continue
        if not (GCAR_APP_BASE <= p_paddr < GCAR_APP_LIMIT):
            continue
        candidate = p_paddr + p_filesz
        if end is None or candidate > end:
            end = candidate

    if end is None or end <= GCAR_APP_BASE or end > GCAR_APP_LIMIT:
        print(f"[gcar-swd] No application flash segments in {elf}")
        return None
    return end


def _write_record_elf(directory, record):
    as_tool = _arm_tool("arm-none-eabi-as")
    ld_tool = _arm_tool("arm-none-eabi-ld")
    if as_tool is None or ld_tool is None:
        return None

    source_path = os.path.join(directory, "record.s")
    object_path = os.path.join(directory, "record.o")
    script_path = os.path.join(directory, "record.ld")
    elf_path = os.path.join(directory, "record.elf")

    lines = ['.section .record,"a",%progbits']
    for offset in range(0, len(record), 8):
        chunk = record[offset:offset + 8]
        lines.append(".byte " + ", ".join(f"0x{value:02x}" for value in chunk))
    with open(source_path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")
    with open(script_path, "w", encoding="utf-8") as handle:
        handle.write(
            "SECTIONS\n{\n"
            f"    . = 0x{GCAR_RECORD_BASE:08x};\n"
            "    .record : { *(.record) }\n"
            "}\n"
        )

    for cmd, label in (([as_tool, source_path, "-o", object_path], "assembler"),
                       ([ld_tool, "-T", script_path, object_path, "-o", elf_path],
                        "linker")):
        result = subprocess.run(cmd, text=True, capture_output=True)
        if result.returncode != 0:
            print(f"[gcar-swd] ARM {label} failed")
            if result.stdout:
                sys.stdout.write(result.stdout)
            if result.stderr:
                sys.stderr.write(result.stderr)
            return None
    return elf_path


def _flash_gcar_swd(port, build, with_boot):
    gdb = _arm_tool("arm-none-eabi-gdb")
    if gdb is None:
        return 1
    probe = _resolve_probe_port(port)
    if probe is None:
        return 1

    boot_elf = _default_boot_elf()
    app_elf = _default_car_elf()

    if build:
        if with_boot:
            code = _build_project(_gcar_boot_project(), GCAR_BOOT_ENV,
                                  "car bootloader", boot_elf)
            if code != 0:
                return code
        code = _build_project(_gcar_project(), GCAR_ENV, "car", app_elf)
        if code != 0:
            return code

    if with_boot and not os.path.exists(boot_elf):
        print(f"[gcar-swd] No bootloader ELF at {boot_elf}")
        return 1
    if not os.path.exists(app_elf):
        print(f"[gcar-swd] No application ELF at {app_elf}")
        return 1

    app_end = _car_app_end(app_elf)
    if app_end is None:
        return 1

    print(f"[gcar-swd] Probe: {probe}", flush=True)
    targets = []
    if with_boot:
        targets.append(("bootloader", boot_elf))
    targets.append(("application", app_elf))

    for label, elf in targets:
        print(f"[gcar-swd] Flashing the {label} ...", flush=True)
        code = _run_probe_gdb(
            gdb, probe,
            ["load", "compare-sections", "kill"], True, executable=elf)
        if code != 0:
            print(f"[gcar-swd] GDB failed while flashing the {label} (exit {code})")
            return code

    temp_dir = tempfile.mkdtemp(prefix="gcar_swd_")
    try:
        dump_path = os.path.join(temp_dir, "application.bin")
        start = f"0x{GCAR_APP_BASE:08x}"
        end = f"0x{app_end:08x}"
        print("[gcar-swd] Reading back the application ...", flush=True)
        code = _run_probe_gdb(
            gdb, probe,
            [f"dump binary memory {dump_path} {start} {end}", "kill"], False)
        if code != 0:
            print(f"[gcar-swd] GDB failed while reading back the application (exit {code})")
            return code
        if not os.path.exists(dump_path):
            print("[gcar-swd] GDB did not produce the application readback")
            return 1
        with open(dump_path, "rb") as handle:
            payload = handle.read()
        if len(payload) != app_end - GCAR_APP_BASE:
            print(f"[gcar-swd] Unexpected readback size {len(payload)}")
            return 1

        crc = zlib.crc32(payload) & 0xFFFFFFFF
        record = struct.pack("<4sHHII", b"GCAR", 1, 0, len(payload), crc)
        record_elf = _write_record_elf(temp_dir, record)
        if record_elf is None:
            return 1

        print(f"[gcar-swd] Application: {len(payload)} bytes, CRC32 0x{crc:08X}",
              flush=True)
        print("[gcar-swd] Writing the validation record ...", flush=True)
        code = _run_probe_gdb(
            gdb, probe,
            ["load", "compare-sections", "kill"], True, executable=record_elf)
        if code != 0:
            print(f"[gcar-swd] GDB failed while writing the record (exit {code})")
            return code
    finally:
        shutil.rmtree(temp_dir, ignore_errors=True)

    print("[gcar-swd] Flash complete.", flush=True)
    return 0


def _flash_nrflink(port, build):
    """Build and upload the Uno over its Arduino bootloader through
    PlatformIO: --no-build uses the existing hex with the nobuild target."""
    pio = _find_pio()
    if pio is None:
        print("[nrflink] PlatformIO not found: cannot flash")
        return 1

    if not os.path.exists(port):
        print(f"[nrflink] NrfLink port missing: {port}")
        print("[nrflink] Give --port <port> to point at the Uno's USB serial adapter")
        return 1

    firmware = _default_nrflink_firmware()
    if not build and not os.path.exists(firmware):
        print(f"[nrflink] No firmware at {firmware}")
        print("[nrflink] Build it first: pio run -d soft/pio/NrfLink_pio")
        return 1

    cmd = [pio, "run", "-d", _nrflink_project(), "-e", NRFLINK_ENV]
    if build:
        print(f"[nrflink] Building and flashing {firmware} ...", flush=True)
    else:
        cmd.extend(["-t", "nobuild"])
        print(f"[nrflink] Flashing existing {firmware} ...", flush=True)
    cmd.extend(["-t", "upload", "--upload-port", port])
    print(f"[nrflink] Port: {port}", flush=True)

    result = subprocess.call(cmd)
    if result == 0:
        print("[nrflink] Flash complete.", flush=True)
    return result


def _attach_after_flash(port, label, no_stay, echo, show_logs, log_seconds, allow_flash,
                        build, slow):
    """After a flash, keep the console attached by default unless --no-stay.
    --logs N swaps the interactive console for a timed read window."""
    if no_stay:
        return 0

    if show_logs or not (sys.stdin.isatty() and sys.stdout.isatty()):
        if not show_logs:
            return 0
        if not _wait_for_port(port):
            print(f"[{label}] The port did not come back; leaving.")
            return 1
        try:
            fd = _open_port(port, reset=False)
        except OSError as error:
            print(f"[{label}] Could not open {port}: {error}")
            return 1
        print(f"[{label}] {port} open, reading for {log_seconds:g} s", flush=True)
        try:
            _show_logs(fd, log_seconds)
        except KeyboardInterrupt:
            print()
        finally:
            os.close(fd)
        return 0

    if not _wait_for_port(port):
        print(f"[{label}] The port did not come back; leaving.")
        return 1
    echo_mode = _remote_echoes(port) if echo is None else echo
    return _console_session(port, echo_mode, allow_flash, build, slow)


# The jig prints its campaign between two fixed markers; the console keeps a
# copy on disk so an erased flash sector never costs the measurements
CAMPAIGN_BEGIN = "BEGIN JIG CAMPAIGN"
CAMPAIGN_END = "END JIG CAMPAIGN"

_archive_buffer = ""
_archive_lines = []
_archive_active = False


def _campaigns_dir():
    return os.path.join(_hwtest_project(), "campaigns")


def _write_campaign_archive():
    global _archive_lines

    if not _archive_lines:
        return

    try:
        os.makedirs(_campaigns_dir(), exist_ok=True)
        path = os.path.join(_campaigns_dir(), time.strftime("%Y-%m-%d_%H%M%S") + ".h")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("/* JIG campaign archived by gaspetto_link.\n")
            handle.write(" * Restore with: gaspetto_link.py --import <this file>\n")
            handle.write(" */\n")
            for line in _archive_lines:
                handle.write(line + "\n")
        print(f"\n[link] Campaign archived to {path}", flush=True)
    except OSError as error:
        print(f"\n[link] Could not archive the campaign: {error}", flush=True)

    _archive_lines = []


def _archive_feed(text):
    """Keep the campaign block seen on the console, even when it arrives in
    pieces: the markers are line based, so the accumulator splits on newline"""
    global _archive_buffer, _archive_active, _archive_lines

    _archive_buffer += text
    while "\n" in _archive_buffer:
        line, _archive_buffer = _archive_buffer.split("\n", 1)
        line = line.rstrip("\r")

        if CAMPAIGN_BEGIN in line:
            _archive_active = True
            _archive_lines = [line]
            continue

        if not _archive_active:
            continue

        _archive_lines.append(line)
        if CAMPAIGN_END in line:
            _archive_active = False
            _write_campaign_archive()


def _campaign_block(path):
    """Lines to send back: only the block between the markers, so a file that
    also carries the rows or notes does not feed the parser garbage"""
    lines = []
    active = False

    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.rstrip("\r\n")
            if CAMPAIGN_BEGIN in line:
                active = True
            if active:
                lines.append(line)
            if CAMPAIGN_END in line:
                break

    return lines


def _import_campaign(port, path):
    if not os.path.exists(path):
        print(f"[link] No campaign file at {path}")
        return 1

    try:
        lines = _campaign_block(path)
    except OSError as error:
        print(f"[link] Could not read {path}: {error}")
        return 1

    if not lines:
        print(f"[link] No campaign block in {path}")
        return 1

    try:
        fd = _open_port(port, reset=False)
    except OSError as error:
        print(f"[link] Could not open {port}: {error}")
        return 1

    print(f"[link] Restoring {len(lines)} lines from {path} ...", flush=True)

    try:
        # Stop a running campaign first: its keys would swallow the block
        _write_all(fd, b"q\n")
        time.sleep(0.3)
        _write_all(fd, b"I\n")
        time.sleep(0.3)

        payload = ("\n".join(lines) + "\n").encode("utf-8")
        _write_all(fd, payload)

        deadline = time.time() + 20.0
        seen = ""
        while time.time() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            try:
                data = os.read(fd, 256)
            except BlockingIOError:
                continue
            if not data:
                break
            chunk = data.decode(errors="ignore")
            seen += chunk
            sys.stdout.write(chunk)
            sys.stdout.flush()
            if "import done" in seen:
                return 0
            if "import failed" in seen:
                return 1
    finally:
        os.close(fd)

    print("\n[link] The board did not report the end of the import.")
    return 1


def _dfu_device_present():
    try:
        out = subprocess.check_output(["dfu-util", "-l"], stderr=subprocess.STDOUT, text=True)
        return f"{DFU_VID}:{DFU_PID}" in out
    except (subprocess.CalledProcessError, FileNotFoundError):
        return False


def _confirm_dfu(label, timeout=2.0):
    """Poll the DFU list after asking the board to jump. A warning is enough
    for the console path, which still retries from _flash_box_mode; the
    command-line path uses the answer to decide whether to send D again."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        if _dfu_device_present():
            print(f"[box] DFU confirmed ({label}).", flush=True)
            return True
        time.sleep(0.2)

    print(f"[box] WARNING: no DFU device after {label}.", flush=True)
    return False


def _request_box_dfu(port):
    """One trigger covers both firmwares: the production GBox shell compares
    its `d` command case-insensitively, and the hw-test bench reads the same
    `D` as a single key. The newline is harmless on the bench and terminates
    the line on the production shell.

    The port is reopened here for the command-line path: give the CDC a
    moment, drain the prompt, stop a running jig (its keys would swallow the
    D) and retry a few times, because the key is easy to lose on a board that
    just enumerated"""
    for attempt in range(3):
        try:
            fd = _open_port(port, reset=False)
        except (OSError, termios.error) as error:
            print(f"[box] Could not open {port}: {error}")
            return False

        try:
            print(f"[box] Asking {port} to enter DFU ...", flush=True)
            time.sleep(0.3)
            while select.select([fd], [], [], 0)[0]:
                try:
                    if not os.read(fd, 256):
                        break
                except BlockingIOError:
                    break

            _write_all(fd, b"q\n")
            time.sleep(0.1)
            _write_all(fd, b"D\n")
            time.sleep(0.3)

            # Show the box's echo, then let it jump: the port disappears on the
            # ROM side and dfu-util takes over
            while select.select([fd], [], [], 0)[0]:
                try:
                    data = os.read(fd, 256)
                except BlockingIOError:
                    break
                if not data:
                    break
                sys.stdout.write(data.decode(errors="ignore"))
                sys.stdout.flush()
        finally:
            os.close(fd)

        if _confirm_dfu(f"attempt {attempt + 1}", 1.5):
            return True

        print(f"[box] No DFU yet (attempt {attempt + 1}/3), retrying ...", flush=True)
        time.sleep(0.5)

    return False


def _wait_for_dfu(timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if _dfu_device_present():
            return True
        time.sleep(0.5)
    return False


def _flash_box(firmware, slow=False):
    dfu = shutil.which("dfu-util")
    if dfu is None:
        print("[box] dfu-util not found")
        return 1

    cmd = [
        dfu,
        "-d", f"{DFU_VID}:{DFU_PID}",
        "-a", "0",
    ]
    if slow:
        cmd.extend(["-t", str(DFU_SLOW_TRANSFER_SIZE)])
        print(f"[box] slow DFU transfer: {DFU_SLOW_TRANSFER_SIZE}-byte USB transfers",
              flush=True)
    cmd.extend([
        "-s", f"{GBOX_APP_ADDRESS}:leave",
        "-D", firmware,
    ])
    print(" ".join(cmd), flush=True)
    return subprocess.call(cmd)


def _request_car_dfu(port):
    """Ask the NrfLink for the car's DFU request: pulse DTR so the Uno boots
    cleanly, wait for its banner, then send the 'f' key that transmits the
    tagged DFU_REQUEST event to the car."""
    if not os.path.exists(port):
        print(f"[gcar] NrfLink port missing: {port}")
        print("[gcar] Give --port <port>, or put the car in DFU with BOOT0/RESET")
        return False

    try:
        fd = _open_port(port, reset=False)
    except (OSError, termios.error) as error:
        print(f"[gcar] Could not open {port}: {error}")
        return False

    try:
        try:
            fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR))
            time.sleep(0.05)
            fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        except OSError:
            pass
        time.sleep(NRFLINK_BOOT_WAIT)
        print(f"[gcar] Asking NrfLink on {port} to send the DFU request ...", flush=True)
        _write_all(fd, b"f")
        time.sleep(0.2)
    finally:
        os.close(fd)
    return True


def _dfu_write(address, firmware, leave, slow=False):
    dfu = shutil.which("dfu-util")
    if dfu is None:
        print("[gcar] dfu-util not found")
        return 1

    cmd = [
        dfu,
        "-d", f"{DFU_VID}:{DFU_PID}",
        "-a", "0",
    ]
    if slow:
        cmd.extend(["-t", str(DFU_SLOW_TRANSFER_SIZE)])
    cmd.extend([
        "-s", f"{address}:leave" if leave else address,
        "-D", firmware,
    ])
    print(" ".join(cmd), flush=True)
    return subprocess.call(cmd)


def _write_car_record(payload, crc):
    """Write the validation record the car bootloader checks before jumping"""
    record = struct.pack("<4sHHII", b"GCAR", 1, 0, len(payload), crc)
    handle, path = tempfile.mkstemp(prefix="gcar_meta_", suffix=".bin")

    try:
        with os.fdopen(handle, "wb") as stream:
            stream.write(record)
    except OSError:
        if os.path.exists(path):
            os.unlink(path)
        raise

    return path


def _flash_gcar_mode(port, firmware, build, slow=False):
    if build:
        code = _build()
        if code != 0:
            return code

    if not os.path.exists(firmware):
        print(f"[gcar] No firmware at {firmware}")
        return 1

    print(f"[gcar] Firmware: {firmware}", flush=True)

    if not _dfu_device_present():
        if port is None:
            port = os.environ.get("GCAR_NRF_PORT") or NRFLINK_PORT_DEFAULT
        if not _request_car_dfu(port):
            return 1
        print(f"[gcar] Waiting up to {DFU_TIMEOUT:g}s for the car's DFU device ...",
              flush=True)
        if not _wait_for_dfu(DFU_TIMEOUT):
            print("[gcar] ERROR: no DFU device appeared. Check that the car is powered "
                  "and in range, or hold BOOT0 and press RESET.")
            return 1
    else:
        print("[gcar] DFU device already present, skipping the NrfLink request")

    with open(firmware, "rb") as handle:
        payload = _image_payload(handle.read())
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    print(f"[gcar] {len(payload)} bytes, CRC32 0x{crc:08X}", flush=True)

    print("[gcar] Uploading the application ...", flush=True)
    code = _dfu_write(GCAR_APP_ADDRESS, firmware, leave=False, slow=slow)
    if code != 0:
        print(f"[gcar] dfu-util failed on the application (exit {code})")
        return code

    meta_path = _write_car_record(payload, crc)
    try:
        print("[gcar] Uploading the validation record ...", flush=True)
        code = _dfu_write(GCAR_META_ADDRESS, meta_path, leave=True, slow=slow)
    finally:
        os.unlink(meta_path)

    if code != 0:
        print(f"[gcar] dfu-util failed on the validation record (exit {code})")
        return code
    print("[gcar] Flash complete.", flush=True)
    return 0


def _flash_box_mode(port, firmware, build, build_function, slow=False):
    if build:
        code = build_function()
        if code != 0:
            return code

    if not os.path.exists(firmware):
        print(f"[box] No firmware at {firmware}")
        return 1

    print(f"[box] Firmware: {firmware}", flush=True)
    print(f"[box] Port: {port}", flush=True)

    if shutil.which("dfu-util") is None:
        print("[box] dfu-util not found")
        return 1

    if _dfu_device_present():
        print("[box] DFU device already present, skipping the serial command")
    else:
        if not _request_box_dfu(port):
            return 1
        print(f"[box] Waiting up to {DFU_TIMEOUT:g}s for the DFU device ...", flush=True)
        if not _wait_for_dfu(DFU_TIMEOUT):
            print("[box] ERROR: no DFU device appeared. Check the USB cable, or hold BOOT0 "
                  "and press RESET.")
            return 1

    code = _flash_box(firmware, slow)
    if code == 0:
        print("[box] Flash complete.", flush=True)
    return code


def _resolve_port():
    override = os.environ.get(LINK_PORT_ENV) or os.environ.get(LEGACY_PORT_ENV)
    if override:
        return override

    candidates = sorted(glob.glob(LINK_PORT_GLOB))
    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        print("[link] Several BlackPill CDC ports found; pass --port <port>:")
        for candidate in candidates:
            print(f"[link]   {candidate}")
        return None

    print("[link] BlackPill CDC port missing")
    for candidate in sorted(glob.glob("/dev/serial/by-id/*")):
        print(f"[link]   {candidate}")
    print(f"[link] Set {LINK_PORT_ENV}=<port> (or {LEGACY_PORT_ENV}) or pass --port <port>")
    return None


def _identify_relay(fd, timeout=1.5):
    """Ask the shell for its help with the single '?' key all three firmwares
    share, and parse the identity line that names the board and its build.
    Drain the rest of the reply so the OTA stream starts on a clean port."""
    _write_all(fd, b"?\n")
    deadline = time.time() + timeout
    seen = ""
    match = None

    while time.time() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.05)
        if not ready:
            continue
        try:
            data = os.read(fd, 256)
        except BlockingIOError:
            continue
        if not data:
            break
        seen += data.decode(errors="ignore")
        if match is None:
            match = RELAY_WELCOME_RE.search(seen)
            if match is not None:
                # Let the tail of the help text finish before streaming
                deadline = min(deadline, time.time() + 0.25)

    if match is not None:
        return match.groups()
    if "NrfLink - Gaspetto radio link tool" in seen:
        # Older NrfLink images print the banner but not the build line yet;
        # still identify them so a CDC NrfLink is not mistaken for a GBox
        return ("NrfLink", "unknown", "unknown", "?")
    return None


def _open_port(port, reset=True):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)

    attrs = termios.tcgetattr(fd)
    attrs[0] = termios.IGNPAR
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = LINK_BAUD
    attrs[5] = LINK_BAUD
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

    if reset:
        # Pulse DTR so the relay board restarts cleanly, then let its banner
        # come and go before the binary stream starts: a start byte eaten by
        # the bootloader would desynchronise the whole transfer
        try:
            fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR))
            time.sleep(0.05)
            fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        except OSError:
            pass  # not every serial device exposes DTR
        time.sleep(LINK_BOOT_WAIT)

        # Drop whatever the banner printed
        while select.select([fd], [], [], 0)[0]:
            try:
                if not os.read(fd, 256):
                    break
            except BlockingIOError:
                break

    return fd


def _remote_echoes(port):
    """The tool console does not echo, the box shell does. Typing into the box
    with a local echo as well would double every key."""
    return "ttyACM" not in os.path.realpath(port)


def _write_all(fd, data):
    view = memoryview(data)
    while view:
        try:
            written = os.write(fd, view)
        except BlockingIOError:
            select.select([], [fd], [], 0.1)
            continue
        view = view[written:]


def _wait_ack(fd, timeout):
    deadline = time.time() + timeout

    while time.time() < deadline:
        ready, _, _ = select.select([fd], [], [], max(0.0, deadline - time.time()))
        if not ready:
            break

        # select on a non-blocking tty can report readable with nothing to
        # read, so EAGAIN is not an error here
        try:
            data = os.read(fd, 1)
        except BlockingIOError:
            continue

        if not data:
            break
        if data == OTA_ACK:
            return True
        if data == OTA_NAK:
            return False
        if data == OTA_CREDIT:
            continue  # flow control left over from the dump

        # Anything else is text from the relay: show it as it arrives
        sys.stdout.write(data.decode(errors="ignore"))
        sys.stdout.flush()

    return None


def _show_logs(fd, seconds):
    """Stay on the port after the transfer.

    The car resets, the bootloader copies the image, then the application
    starts and logs its boot lines. Closing here would lose exactly the lines
    that say the update worked, so the port stays open a few more seconds.
    """
    print(f"[link] Listening for the car's logs for {seconds:g} s ...", flush=True)

    deadline = time.time() + seconds
    while time.time() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.2)
        if not ready:
            continue

        try:
            data = os.read(fd, 256)
        except BlockingIOError:
            continue
        if not data:
            break

        text = data.decode(errors="ignore")
        _archive_feed(text)
        sys.stdout.write(text)
        sys.stdout.flush()


def _stay_attached(fd, echo=True, allow_flash=False):
    """Hand the console over to the relay once the image is sent.

    The port stays open, so the board is not reset again and every key reaches
    it at once. Opening a second terminal would take the port away from this
    process, and a serial port is not shared: the two readers would split the
    bytes between them.

    The terminal is put in cbreak mode so one key is enough, as on the tool's
    own console. Ctrl-] leaves. On a box port, Ctrl-T opens a small flash menu:
    b asks for GBox, h asks for the hw-test bench. The caller closes the port,
    flashes, waits for it to come back and attaches again.
    """
    stdin_fd = sys.stdin.fileno()
    saved = termios.tcgetattr(stdin_fd)
    tty.setcbreak(stdin_fd)
    hint = ", Ctrl-T then b/h to flash" if allow_flash else ""
    print(f"[link] Console attached: type, Ctrl-] to leave{hint}.", flush=True)
    menu = False

    try:
        while True:
            ready, _, _ = select.select([fd, stdin_fd], [], [], 0.2)

            if fd in ready:
                try:
                    data = os.read(fd, 256)
                except BlockingIOError:
                    data = None
                if data is not None:
                    if not data:
                        print("\n[link] The port closed.", flush=True)
                        return "exit"
                    text = data.decode(errors="ignore")
                    _archive_feed(text)
                    sys.stdout.write(text)
                    sys.stdout.flush()

            if stdin_fd in ready:
                try:
                    typed = os.read(stdin_fd, 256)
                except BlockingIOError:
                    continue
                if not typed:
                    return "exit"

                leaving = b"\x1d" in typed
                if leaving:
                    typed = typed.split(b"\x1d", 1)[0]

                outgoing = bytearray()
                action = None
                for value in typed:
                    if menu:
                        menu = False
                        if value in (ord("b"), ord("B")):
                            action = "flash:box"
                            break
                        if value in (ord("h"), ord("H")):
                            action = "flash:hwtest"
                            break
                        print("[link] Flash cancelled.", flush=True)
                        continue
                    if allow_flash and value == 0x14:  # Ctrl-T
                        menu = True
                        print("\n[link] Flash: b = GBox, h = hw_test, any other key cancels",
                              flush=True)
                        continue
                    outgoing.append(value)

                if outgoing:
                    # The tool does not echo, and the terminal no longer does:
                    # show the keys so a silent command is still visible. The
                    # box shell echoes on its own, so its echo is left off
                    if echo:
                        text = bytes(outgoing).decode(errors="ignore")
                        sys.stdout.write("".join(ch for ch in text if ch.isprintable()))
                        sys.stdout.flush()
                    _write_all(fd, bytes(outgoing))

                if action is not None:
                    # Ask the board to enter DFU while its console port is
                    # still open: reopening it after the build races with the
                    # CDC and the D key is lost, which is why the menu flash
                    # used to need a manual --hw-test
                    _write_all(fd, b"q\n")
                    time.sleep(0.1)
                    _write_all(fd, b"D\n")
                    _confirm_dfu("the console request", 2.0)
                    time.sleep(0.1)
                    return action
                if leaving:
                    return "exit"
    finally:
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, saved)


def _is_box_port(port):
    """The DFU trigger only makes sense on the box CDC, not on the NrfLink's
    USB-serial bridge"""
    return "ttyACM" in os.path.realpath(port)


def _wait_for_port(port, timeout=CONSOLE_PORT_TIMEOUT):
    deadline = time.time() + timeout

    while time.time() < deadline:
        if os.path.exists(port):
            try:
                fd = _open_port(port, reset=False)
                os.close(fd)
                return True
            except (OSError, termios.error):
                pass
        time.sleep(0.5)

    return False


def _console_session(port, echo, allow_flash, build, slow=False):
    """Keep the tio-like console alive across a flash: close the port, build
    and flash the chosen target, wait for the CDC device to come back, then
    attach again to whichever firmware is now running"""
    while True:
        try:
            fd = _open_port(port, reset=False)
        except OSError as error:
            print(f"[link] Could not open {port}: {error}")
            return 1

        hint = ", Ctrl-T then b/h to flash" if allow_flash else ""
        print(f"[link] {port} open, Ctrl-] to leave{hint}", flush=True)

        try:
            action = _stay_attached(fd, echo, allow_flash)
        except KeyboardInterrupt:
            print()
            action = "exit"
        finally:
            os.close(fd)

        if action == "exit":
            return 0

        if action == "flash:box":
            label = "GBox"
            firmware = _default_gbox_firmware()
            build_function = _build_gbox
        else:
            label = "hw_test"
            firmware = _default_hwtest_firmware()
            build_function = _build_hwtest

        print(f"\n[link] Flashing {label} ...", flush=True)
        code = _flash_box_mode(port, firmware, build, build_function, slow)
        if code != 0:
            print("[link] Flash failed; waiting for the port to come back ...", flush=True)

        if not _wait_for_port(port):
            print("[link] The port did not come back; leaving.")
            return 1

        print("[link] Port back, console resumes.", flush=True)


def _image_payload(image):
    if len(image) > 16 and image[-8:-5] == b"UFD" and image[-5] == 16:
        return image[:-16]
    return image


def _write_image(fd, payload):
    """Dump the image, never more than a window ahead of the relay.

    The relay board reads at its own pace, slower than the line delivers, and
    its serial buffer is small. The relay therefore sends one credit per group of
    packets it has taken, and the count of credits is what allows the PC to
    keep writing: the stream stays full without ever overrunning the board.
    """
    total = len(payload)
    sent = 0
    granted = 0
    mark = 10
    started = time.time()
    last_change = started
    previous = 0

    while sent < total:
        ready, _, _ = select.select([fd], [], [], 0)
        if ready:
            try:
                data = os.read(fd, 256)
            except BlockingIOError:
                data = b""
            granted += data.count(OTA_CREDIT) * OTA_CREDIT_BYTES

            # Anything else is text from the relay: show it as it arrives. This
            # runs before the refusal check, because the relay writes its
            # reason just before the refusal byte and both come in one read
            text = data.replace(OTA_CREDIT, b"").replace(OTA_ACK, b"").replace(OTA_NAK, b"")
            if text:
                sys.stdout.write(text.decode(errors="ignore"))
                sys.stdout.flush()

            if OTA_NAK in data:
                return False

        budget = granted + OTA_WINDOW - sent
        if budget <= 0:
            select.select([fd], [], [], 0.002)
            if time.time() - last_change > OTA_STALL_SECONDS:
                print("[link] The relay stopped taking bytes")
                return False
            continue

        _, writable, _ = select.select([], [fd], [], 0.05)
        if not writable:
            continue

        try:
            written = os.write(fd, payload[sent:sent + min(budget, 1024)])
        except BlockingIOError:
            continue

        sent += written
        if sent != previous:
            previous = sent
            last_change = time.time()

        percent = 100 * sent // total
        if percent >= mark:
            elapsed = max(1e-3, time.time() - started)
            print(f"[link] {percent}% ({sent / elapsed / 1024.0:.1f} kB/s)", flush=True)
            mark = percent - percent % 10 + 10

    elapsed = time.time() - started
    print(f"[link] image dumped in {elapsed:.1f} s ({total / elapsed / 1024.0:.1f} kB/s)",
          flush=True)
    return True


def _stream(fd, payload):
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    chunks = (len(payload) + OTA_CHUNK - 1) // OTA_CHUNK

    print(f"[link] {len(payload)} bytes, CRC32 0x{crc:08X}, {chunks} packets", flush=True)

    _write_all(fd, bytes([OTA_START]) + struct.pack("<II", len(payload), crc))

    # The car erases its staging sector first, which takes a couple of seconds,
    # and only then is it able to receive anything
    ready = _wait_ack(fd, OTA_READY_TIMEOUT)
    if ready is None:
        print("[link] The relay never started: check the radio")
        return 1
    if not ready:
        print("[link] The car refused the transfer")
        return 1

    started = time.time()
    if not _write_image(fd, payload):
        print("[link] The car stopped the transfer")
        return 1

    # Only now does the car check the image against the CRC and write the
    # record, so the verdict arrives well after the last byte
    final = _wait_ack(fd, OTA_VERDICT_TIMEOUT)
    if final is None:
        print("[link] The car did not confirm the image")
        return 1
    if not final:
        print("[link] The car refused the image")
        return 1

    elapsed = time.time() - started
    print(f"[link] {chunks} packets in {elapsed:.1f} s", flush=True)
    return 0


def _usage():
    print("usage: gaspetto_link.py [--ota | --box | --hw-test | --gcar | --car-swd | --nrflink | --import FILE]")
    print("                        [--no-build] [--port <port>] [--logs N] [--no-stay]")
    print("                        [--slow] [--boot] [--echo|--no-echo] [firmware.bin]")
    print("       no option: attach to the port like tio, Ctrl-] to leave;")
    print("                  Ctrl-T then b/h flashes GBox or hw_test")
    print("       --ota: rebuild the car firmware, send it, then listen for boot logs")
    print("              (NrfLink: --logs N, default 10 s; GBox: stays on its console)")
    print("       --box (--dfu): rebuild the box firmware, ask its shell for DFU,")
    print("                      flash it with dfu-util, then attach the console")
    print("       --hw-test: same for the arduino_box_hw_test bench firmware")
    print("       --gcar (--car): rebuild and flash the GCar through its direct USB DFU,")
    print("                       writing the application and the validation record")
    print("       --car-swd: rebuild and flash the GCar over SWD with a Black Magic Probe,")
    print("                  writing the application and validation record; --boot also")
    print("                  flashes the bootloader; --port selects the probe GDB port")
    print("       --nrflink: rebuild and flash the NrfLink Uno over its USB serial port,")
    print("                  then attach its console (Ctrl-] to leave)")
    print("       --import FILE: restore a jig campaign block into the bench flash")
    print("       the DFU request is 'D' on both shells")
    print("       --no-build: with --ota, --box, --hw-test, --gcar, --car-swd, --nrflink")
    print("                   or the console menu, use the binary already built")
    print(f"       --slow: with --box/--hw-test/--gcar or the console flash menu, pass")
    print(f"               dfu-util -t {DFU_SLOW_TRANSFER_SIZE} (smaller USB transfers)")
    print("       --logs N: read the port for N seconds and leave, no hand-off")
    print("       --stay: with --ota, keep the interactive console after the image")
    print("       --no-stay: with --box/--hw-test/--nrflink leave after the flash; with")
    print("                  --ota on GBox use the timed log window")
    print("       --echo / --no-echo: force or suppress the local echo;")
    print("                 a ttyACM target (the box) defaults to no local echo")
    print(f"       default car firmware: {_default_firmware()}")
    print(f"       default box firmware: {_default_gbox_firmware()}")
    print(f"       default hw-test firmware: {_default_hwtest_firmware()}")
    print(f"       default NrfLink firmware: {_default_nrflink_firmware()}")
    print(f"       default port: auto-detected {LINK_PORT_GLOB}")
    print(f"       default NrfLink port: {NRFLINK_PORT_DEFAULT}")


def _main(argv):
    if "-h" in argv or "--help" in argv:
        _usage()
        return 0

    ota = "--ota" in argv
    nrflink = "--nrflink" in argv
    car_swd = "--car-swd" in argv
    with_boot = "--boot" in argv
    gcar = "--gcar" in argv or "--car" in argv
    hw_test = "--hw-test" in argv
    box = "--box" in argv or "--dfu" in argv or hw_test
    slow = "--slow" in argv
    if with_boot and not car_swd:
        print("[link] --boot needs --car-swd: it flashes the GCar bootloader over SWD")
        return 1
    if car_swd and (ota or box or nrflink or gcar):
        print("[link] --car-swd flashes the GCar over SWD; pick one mode: --ota, --box, "
              "--hw-test, --gcar or --nrflink")
        return 1
    if ota and (box or nrflink or gcar):
        print("[link] --ota flashes the car over radio; pick one mode: --box, --hw-test, "
              "--gcar or --nrflink")
        return 1
    if nrflink and box:
        print("[link] --nrflink flashes the NrfLink, --box/--hw-test flashes the STM32: pick one")
        return 1
    if gcar and (box or nrflink):
        print("[link] --gcar flashes the GCar, --box/--hw-test/--nrflink flashes a board: "
              "pick one")
        return 1

    port = None
    if "--port" in argv:
        index = argv.index("--port")
        if index + 1 < len(argv):
            port = argv[index + 1]

    no_stay = "--no-stay" in argv
    log_value = None
    log_seconds = OTA_LOG_SECONDS
    if "--logs" in argv:
        index = argv.index("--logs")
        if index + 1 < len(argv):
            log_value = argv[index + 1]
            log_seconds = float(log_value)

    import_file = None
    if "--import" in argv:
        index = argv.index("--import")
        if index + 1 < len(argv):
            import_file = argv[index + 1]

    skip = {port, log_value, import_file}
    explicit = [arg for arg in argv if not arg.startswith("-") and arg not in skip]

    echo = None
    if "--echo" in argv:
        echo = True
    if "--no-echo" in argv:
        echo = False

    if import_file:
        if ota or box or nrflink or gcar or car_swd:
            print("[link] --import works alone: it only writes the bench flash")
            return 1
        port = port or _resolve_port()
        if port is None:
            return 1
        return _import_campaign(port, import_file)

    if car_swd:
        if explicit:
            print("[link] --car-swd flashes the PlatformIO ELFs; no firmware path is taken")
            return 1
        return _flash_gcar_swd(port, "--no-build" not in argv, with_boot)

    if gcar:
        firmware = _default_firmware()
        build = "--no-build" not in argv
        if explicit:
            firmware = explicit[0]
            build = False
        return _flash_gcar_mode(port, firmware, build, slow)

    if nrflink:
        if explicit:
            print("[link] --nrflink uploads the PlatformIO build; no firmware path is taken")
            return 1
        port = port or NRFLINK_PORT_DEFAULT
        code = _flash_nrflink(port, "--no-build" not in argv)
        if code != 0:
            return code
        return _attach_after_flash(port, "nrflink", no_stay, echo, "--logs" in argv,
                                   log_seconds, False, "--no-build" not in argv, slow)

    if box:
        if hw_test:
            firmware = _default_hwtest_firmware()
            build_function = _build_hwtest
        else:
            firmware = _default_gbox_firmware()
            build_function = _build_gbox

        build = "--no-build" not in argv

        if explicit:
            firmware = explicit[0]
            build = False

        # A box already in DFU has no CDC port left: skip the search so the
        # tool can still complete the flash
        if not _dfu_device_present():
            port = port or _resolve_port()
            if port is None:
                return 1
        else:
            port = port or "(already in DFU)"

        code = _flash_box_mode(port, firmware, build, build_function, slow)
        if code != 0:
            return code
        if not no_stay and port.startswith("("):
            port = _resolve_port()
            if port is None:
                return 1
        label = "hw-test" if hw_test else "box"
        return _attach_after_flash(port, label, no_stay, echo, "--logs" in argv, log_seconds,
                                   _is_box_port(port), build, slow)

    port = port or _resolve_port()
    if port is None:
        return 1

    if echo is None:
        echo = _remote_echoes(port)

    if not ota:
        # A timed log window stays one-shot: no keys, no flash menu
        if "--logs" in argv or not (sys.stdin.isatty() and sys.stdout.isatty()):
            try:
                fd = _open_port(port, reset=False)
            except OSError as error:
                print(f"[link] Could not open {port}: {error}")
                return 1

            print(f"[link] {port} open, reading for {log_seconds:g} s", flush=True)
            try:
                _show_logs(fd, log_seconds)
            except KeyboardInterrupt:
                print()
            finally:
                os.close(fd)
            return 0

        # Interactive console: on the box CDC, Ctrl-T then b/h flashes the
        # GBox or the hw-test bench and comes back to this same console
        allow_flash = _is_box_port(port)
        if not allow_flash:
            print("[link] The console port is not the box CDC; flash keys are disabled.",
                  flush=True)
        return _console_session(port, echo, allow_flash, "--no-build" not in argv, slow)

    firmware = _default_firmware()

    if explicit:
        firmware = explicit[0]
    elif "--no-build" not in argv:
        code = _build()
        if code != 0:
            return code

    if not os.path.exists(firmware):
        print(f"[link] No firmware at {firmware}")
        return 1

    with open(firmware, "rb") as handle:
        payload = _image_payload(handle.read())

    print(f"[link] Firmware: {firmware}", flush=True)
    print(f"[link] Port: {port}", flush=True)

    try:
        fd = _open_port(port, reset=True)
    except OSError as error:
        print(f"[link] Could not open {port}: {error}")
        return 1

    try:
        # Leave GBox keyboard mode if it is active: 'q' is the exit key there
        # and is ignored by the other relay firmwares. Without this, the '?'
        # probe and the 0x01 OTA start are swallowed as keyboard presses.
        _write_all(fd, b"q\n")
        time.sleep(0.05)
        welcome = _identify_relay(fd)
    except OSError as error:
        os.close(fd)
        print(f"[link] Could not identify the relay on {port}: {error}")
        return 1

    if welcome is not None:
        name, build, revision, wire = welcome
        print(f"[link] Relay: {name} firmware build {build} ({revision}), "
              f"wire protocol v{wire}", flush=True)
        relay_is_box = name == "GBox"
    else:
        relay_is_box = _is_box_port(port)
        print("[link] Relay did not answer the identity probe; using port type fallback",
              flush=True)

    # GBox keeps its shell on the console after the OTA; NrfLink listens for
    # the car's boot lines for a timed window instead. --stay and --no-stay
    # override the default choice.
    stay = ("--logs" not in argv and
            ("--stay" in argv or (relay_is_box and not no_stay)) and
            sys.stdin.isatty() and sys.stdout.isatty())

    try:
        code = _stream(fd, payload)
        if code == 0 and stay:
            _stay_attached(fd, echo)
        elif log_seconds > 0:
            _show_logs(fd, log_seconds)
    except KeyboardInterrupt:
        print()
        code = 0
    finally:
        os.close(fd)

    if code == 0:
        print("[link] Image sent.")
    return code


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
