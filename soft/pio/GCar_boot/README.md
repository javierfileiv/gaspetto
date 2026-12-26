# GCar bootloader

`GCar_boot` is the reset entry point of the robot car. It owns sector 0
(`0x08000000` to `0x08004000`, 16 kB) and validates the application before
jumping to it. It has no radio, no USB command channel and no game logic:
the smaller this image stays, the less there is to break in the one image
that cannot be updated over the air.

## Flash layout

| Address      | Size   | Content                                      |
|--------------|--------|----------------------------------------------|
| `0x08000000` | 16 kB  | bootloader (`soft/pio/GCar_boot`)            |
| `0x08004000` | 16 kB  | validation record, alone in its sector       |
| `0x08008000` | 96 kB  | application (`soft/pio/GCar_pio`)            |
| `0x08020000` | 128 kB | staging area for a radio update              |

The validation record is a packed 16-byte `AppRecord`: magic `GCAR`, format
`1`, flags, application length and CRC32. Bit 0 of the flags is the
copy-pending flag written by the application after a radio OTA transfer.

## Boot sequence

1. A short pulse on PC13 proves the bootloader ran.
2. It reads the validation record in sector 1. A missing or invalid record is
   refusal code 2.
3. If the copy-pending flag is set, it erases the application sectors, copies
   the image from the staging area, writes the record back with the flag
   cleared and verifies the copy. A failed copy is refusal code 4.
4. It checks the application's initial stack pointer and reset vector in
   sector 2, then checks the application CRC32 against the record. Missing or
   invalid vectors are refusal code 1; a CRC mismatch is refusal code 3.
5. It resets the clock and interrupt state, sets `VTOR` to `0x08008000` and
   jumps to the application.

After a successful staging copy it blinks PC13 three times, then the pattern
stops as the application starts.

## PC13 blink codes

The BlackPill LED sits between 3V3 and PC13, so it is lit when PC13 is driven
low. Refusal codes repeat forever, with about 0.9 s between groups.

| Blinks | Meaning                                                        |
|--------|----------------------------------------------------------------|
| 1      | no valid application: slot erased or vectors nonsense          |
| 2      | validation record missing or unreadable                        |
| 3      | record present but its CRC does not match the application      |
| 4      | copy from the staging area failed; the next boot retries       |

A successful staging copy also blinks three times, but only once: the blinks
stop when the application starts.

## Flashing and recovery

Normal application updates travel over the radio: `GCar_pio` receives the OTA
image into staging, checks its CRC32, writes the copy-pending record and
resets. `GCar_boot` then copies and validates it on the next boot.

When the application or bootloader itself has to be written directly, use the
STM32 ROM DFU (`BOOT0` plus `RESET`) with `tools/gcar_dfu_upload.py` or
`tools/gaspetto_link.py --gcar`, which writes both the application at
`0x08008000` and the validation record at `0x08004000`. On a board whose BOOT0
button is unavailable, SWD can program the bootloader, application and record
directly; the bootloader itself lives at `0x08000000`.

The ROM DFU is untouched by this bootloader, so `BOOT0` plus `RESET` remains
the hardware recovery path. See the root [README](../../../README.md) for the
memory layout and OTA upload details.
