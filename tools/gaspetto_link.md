# gaspetto_link

`tools/gaspetto_link.py` is the PC side of the Gaspetto serial link. It talks to
the NrfLink, to the box, or to both depending on the mode, and it covers a
plain console plus flashing the NrfLink over its USB serial port, the car over
the radio or through its ROM DFU, and the box or bench over USB DFU.

```bash
./tools/gaspetto_link.py                      # console on the default port
./tools/gaspetto_link.py --port /dev/ttyUSB0  # NrfLink console
./tools/gaspetto_link.py --ota                # car firmware over the radio
./tools/gaspetto_link.py --gcar               # car firmware through ROM DFU
./tools/gaspetto_link.py --car-swd --boot     # car bootloader + app over SWD
./tools/gaspetto_link.py --box                # box firmware over USB DFU
./tools/gaspetto_link.py --hw-test            # bench firmware over USB DFU
./tools/gaspetto_link.py --nrflink            # NrfLink firmware over USB serial
```

## The port

The default port is auto-detected from the box's CDC device:

```
/dev/serial/by-id/usb-STMicroelectronics_BLACKPILL_F411CE_CDC_in_FS_Mode*-if00
```

When exactly one BlackPill CDC device is present it is used directly; if
several are connected, pass `--port <port>`. `--port <port>` also overrides the
auto-detection for any other device, and `GASPETTO_LINK_PORT` does the same from
the environment (the older `GCAR_NRF_PORT` is still accepted as a fallback). The
NrfLink is usually `/dev/ttyUSB0`, the box `/dev/ttyACM0`, but the `by-id` path
is what survives a replug. `--nrflink` uses the NrfLink's by-id port by
default:

```
/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
```

Pass `--port <port>` to `--nrflink` when the Uno enumerates under another path.

## Console

With no mode option the tool is a plain console, like `tio`. It opens the port
without resetting the board, sends nothing, and prints everything that arrives.
`Ctrl-]` leaves. On a box CDC port, `Ctrl-T` then `b` or `h` flashes the GBox
or the hw-test bench without leaving the console. The local echo is on for the
NrfLink and off for the box, because the box shell already echoes what it
receives; `--echo` and `--no-echo` force the choice.

`--logs N` reads the port for N seconds and leaves instead of handing the
console over. Without a terminal on stdin and stdout, the tool uses the log
window automatically.

```bash
./tools/gaspetto_link.py --port /dev/ttyACM0 --logs 5
```

### Flashing from the console

When the console is on the box CDC, `Ctrl-T` opens a small menu: `b` builds and
flashes `GBox_pio`, `h` builds and flashes `arduino_box_hw_test`, and any other
key cancels. The tool closes the port, runs the build unless `--no-build` is
set, sends the `D` DFU trigger, waits for `0483:df11`, runs `dfu-util`, then
waits for the CDC device to come back and attaches the console to the firmware
that is now running. The process never exits, so the same terminal goes from
the bench shell to the production box shell, or back, without reopening the
tool.

The menu is disabled when the console port is the NrfLink (`ttyUSB`): the DFU
trigger belongs to the box CDC, not to the radio bridge. Start the console on
the box port to use it.

```bash
./tools/gaspetto_link.py --port /dev/ttyACM0
# Ctrl-T b  -> flash GBox, then console on GBox
# Ctrl-T h  -> flash hw_test, then console on the bench
```

## Car firmware over the radio (`--ota`)

The car has no USB command channel, so its image travels over the nRF24 link.
The relay on the port, the NrfLink or the GBox, turns a binary stream from its
serial port into OTA packets. `--ota` rebuilds `GCar_pio` first, streams the
image, then listens for the car's boot logs over the radio.

Before streaming, the tool sends `q\n` to leave GBox keyboard mode if it is
active, then the `?` key all three firmwares accept and parses the identity
line (`GBox firmware build ...`, `NrfLink firmware build ...` or `hw-test
firmware build ...`), so it knows which relay it is talking to even when both
are CDC ports. A GBox keeps its interactive console
after the OTA until `Ctrl-]`; an NrfLink uses a timed log window of `--logs N`
seconds (`10` s by default) and exits automatically. `--stay` forces the
interactive console, `--no-stay` forces the timed window on GBox, and `--logs N`
sets the window length.

After an accepted image the NrfLink stays in its OTA/box mode (mode 2), which
only listens on `_box_` for the car's telemetry and logs and emits nothing until
a key asks for another mode. Keys `1`, `2` and `3` remain available in an
attached console to return to car emulation, box/sender or quiet mode.

```bash
./tools/gaspetto_link.py --ota
./tools/gaspetto_link.py --ota --no-build
./tools/gaspetto_link.py --ota --port /dev/ttyUSB0 --logs 10
./tools/gaspetto_link.py --ota --stay
./tools/gaspetto_link.py --ota --no-stay
./tools/gaspetto_link.py --ota path/to/firmware.bin
```

`--no-build` sends the binary already in
`GCar_pio/.pio/build/gcar/firmware.bin`. An explicit firmware path is taken
as-is, without rebuilding.

The stream starts with a `0x01` byte, then the image length and its CRC32 as two
little-endian words, then the image itself in 28-byte chunks. Before sending
`Begin`, the relay repeats a `VersionRequest` up to 5 s until the car answers,
so a periodically sleeping GCar can wake and stay listening for the transfer.
The relay sends one credit per group of four packets, which paces the PC so the
board's serial buffer never overruns. The car answers once when it is ready to
take the image, and once more with the CRC verdict.

The image is the raw firmware payload: the DFU suffix PlatformIO appends is
stripped, and the CRC covers only what the receiver counts.

This mode needs the relay firmware that understands the stream. The NrfLink
does; the GBox relay is part of the same OTA work and must be flashed with it.

## Car firmware over direct USB (`--gcar`)

`--gcar` (alias `--car`) rebuilds `GCar_pio` and flashes the car through the
STM32 ROM bootloader once the car is already in DFU. If no DFU device is
enumerated, it asks the NrfLink on its by-id port to send the radio DFU
request: it pulses DTR so the Uno boots cleanly, waits for its banner, then
sends the `f` key. The NrfLink is not needed when the car is already in DFU
(hold BOOT0 and press RESET, or a previous request left it there).

The application lives at `0x08008000`, after the bootloader and its validation
record, so the flash is two uploads: the application first, then the record at
`0x08004000` holding the image length and CRC32 that the bootloader checks
before jumping. The record upload ends with `:leave`, which lets the bootloader
boot the new firmware.

```bash
./tools/gaspetto_link.py --gcar
./tools/gaspetto_link.py --gcar --no-build
./tools/gaspetto_link.py --gcar --port /dev/ttyUSB0
./tools/gaspetto_link.py --gcar --slow
./tools/gaspetto_link.py --car path/to/firmware.bin
```

`--no-build` flashes the binary already in
`GCar_pio/.pio/build/gcar/firmware.bin`. An explicit firmware path is taken
as-is without rebuilding. `--slow` passes `dfu-util -t 512` to both uploads.
`GCAR_NRF_PORT` overrides the NrfLink port when no `--port` is given.

## Car firmware over SWD (`--car-swd`)

`--car-swd` rebuilds `GCar_pio` and flashes the ELF directly through a Black
Magic Probe, without depending on PlatformIO's `upload_protocol` or
`debug_port` settings. It writes the application at `0x08008000`, reads the
application flash back to compute its exact length and CRC32, then writes the
16-byte validation record at `0x08004000` through the same SWD flash path.
With `--boot`, it also rebuilds and flashes `GCar_boot` at `0x08000000` before
the application, for a first flash or recovery on a board whose BOOT0 button
is unavailable.

```bash
./tools/gaspetto_link.py --car-swd --boot
./tools/gaspetto_link.py --car-swd
./tools/gaspetto_link.py --car-swd --no-build
./tools/gaspetto_link.py --car-swd --port /dev/ttyACM1
```

The probe's GDB port is found automatically from the single
`/dev/serial/by-id/usb-Black_Magic_Debug*-if00` entry; `--port` overrides it
when several probes are connected. With `--car-swd`, `--port` designates the
probe GDB port, not a relay or box serial port. `--no-build` uses the existing
`GCar_pio` ELF, and with `--boot` the existing `GCar_boot` ELF too. An explicit
firmware path is not accepted in this mode.

This mode requires `arm-none-eabi-gdb`, `arm-none-eabi-as` and
`arm-none-eabi-ld` from the ARM GNU toolchain. After the record is written it
resets the target; the bootloader should stop blinking PC13 and start the
application.

## Box firmware over USB (`--box`)

The box is its own relay, but it also has a USB CDC shell. `--box` (alias
`--dfu`) rebuilds `GBox_pio`, writes `D` on the box's serial port, waits for
the STM32 ROM bootloader to enumerate as `0483:df11`, then runs `dfu-util` on
`0x08000000:leave`. After the flash the port is reopened and the GBox console
stays attached by default until `Ctrl-]`. The production shell compares its
`d` command case-insensitively, so the same `D` works there.

```bash
./tools/gaspetto_link.py --box
./tools/gaspetto_link.py --box --no-build
./tools/gaspetto_link.py --box --port /dev/ttyACM0
./tools/gaspetto_link.py --box --slow
./tools/gaspetto_link.py --box --no-stay
./tools/gaspetto_link.py --box --logs 5
./tools/gaspetto_link.py --dfu path/to/firmware.bin
```

`--no-build` sends the binary already in
`GBox_pio/.pio/build/blackpill_f411ce/firmware.bin`. An explicit firmware path
is taken as-is. If the board is already in DFU mode, the script skips the serial
step and flashes directly. `--no-stay` exits immediately after the flash, while
`--logs N` reads the returned console for N seconds instead of keeping it open.

`--slow` passes `dfu-util -t 512` to use 512-byte USB transfers instead of the
2048-byte default. dfu-util has no delay option, so smaller transfers are the
slow path when a cable or hub gives `LIBUSB_ERROR_PIPE` during download. The
option works with `--box`, `--hw-test`, and the console flash menu.

The trigger is `D`: the bench reads it as a single key, and the production
shell accepts it as its `d` command because the comparison ignores case. The
firmware jumps to the ROM bootloader and releases the USB bus, so the CDC port
disappears and the DFU device appears. `tools/dfu_upload.py` does the same job
for `pio run -t upload` when PlatformIO drives the box project.

If no DFU device appears, check the USB cable and try BOOT0 plus RESET as the
last resort. If `dfu-util` is missing, install it before running the mode; the
script checks for it before asking the box to jump.

## Bench firmware over USB (`--hw-test`)

The hardware-test bench, `soft/pio/arduino_box_hw_test`, is also an STM32
application flashed at `0x08000000`. Its shell is single-key, and `D` is its
DFU entry; the production shell accepts the same `D` as its `d` command. That
is why one trigger covers both. `--hw-test` builds that project, writes `D` on
the box port, waits for `0483:df11` and runs the same `dfu-util` step. It is
the same operation as `--box`, only the project differs.

```bash
./tools/gaspetto_link.py --hw-test
./tools/gaspetto_link.py --hw-test --no-build
./tools/gaspetto_link.py --hw-test --port /dev/ttyACM0
```

`--no-build` sends the binary already in
`arduino_box_hw_test/.pio/build/arduino_box_hw_test/firmware.bin`. An explicit
firmware path is taken as-is. If the bench is already in DFU, the serial step
is skipped. After the flash the bench console stays attached by default until
`Ctrl-]`; `--no-stay` exits immediately and `--logs N` reads the port for N
seconds.

## NrfLink firmware over USB (`--nrflink`)

The NrfLink is an Arduino Uno with the Arduino bootloader, so it is flashed
through its USB serial adapter rather than DFU. `--nrflink` builds
`soft/pio/NrfLink_pio` and runs the PlatformIO `upload` target with the Uno's
by-id port, `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`, passed as
`--upload-port`. After the reset the NrfLink boot banner prints its firmware
build and revision.

```bash
./tools/gaspetto_link.py --nrflink
./tools/gaspetto_link.py --nrflink --no-build
./tools/gaspetto_link.py --nrflink --port /dev/ttyUSB1
./tools/gaspetto_link.py --nrflink --no-stay
./tools/gaspetto_link.py --nrflink --logs 5
```

After a successful upload, `--nrflink` waits for the Uno's serial port to
return and attaches the interactive console, like the normal console mode, so
`Ctrl-]` leaves and the BOOT banner and keys are visible. `--no-stay` returns
to the shell immediately after the flash, and `--logs N` reads the port for N
seconds instead of attaching the interactive console. `--no-build` uploads the
existing `NrfLink_pio/.pio/build/nrflink/firmware.hex` using PlatformIO's
`nobuild` target. The mode takes no firmware path: PlatformIO's Arduino uploader
drives the binary produced by the project.

## Requirements

- PlatformIO (`pio` or `platformio`) for `--nrflink`, and for the default build
  step in `--ota`, `--box`, `--hw-test` and `--gcar`; `--no-build` and an
  explicit firmware path do not need a rebuild in the DFU/OTA modes.
- `dfu-util` for `--box`, `--hw-test` and `--gcar`.
- A Black Magic Probe and the ARM GNU toolchain (`arm-none-eabi-gdb`,
  `arm-none-eabi-as`, `arm-none-eabi-ld`) for `--car-swd`.
- The relay firmware on the port for `--ota`, and a car that is powered and in
  radio range.
- The box and the car must run the same wire protocol version; the link
  version is reported in the boot logs and in the version answers.

## Related tools

- `tools/dfu_upload.py` is the PlatformIO extra script for `GBox_pio`; it sends
  the same `dfu` command and flashes the box.
- `tools/gcar_dfu_upload.py` flashes the car through the NrfLink and its
  bootloader record, not through the OTA stream.
