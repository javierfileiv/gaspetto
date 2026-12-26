# Gaspetto Emu-PC

PC emulation environment for Gaspetto. Build and run the same car and box firmware logic on a desktop machine for fast iteration, interactive testing, and GoogleTest-based unit tests.

## Overview

Gaspetto consists of:

- **Gaspetto Car** — motors, IMU, NRF24 receiver
- **Gaspetto Box** — ADC slot sensors, APA106 status LEDs, NRF24 transmitter

Both car and box use the Active Object pattern with a small state machine (`IdleState` ↔ `ProcessingState`).

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                      Active Object                          │
│  ┌─────────────┐    ┌─────────────┐                        │
│  │  IdleState  │◄──►│ProcessState │                        │
│  └─────────────┘    └─────────────┘                        │
│         │                  │                                │
│         └──────────────────┼────────────────────────────────│
│                            ▼                                │
│  ┌─────────────┐    ┌─────────────┐    ┌─────────────┐     │
│  │ EventQueue  │    │  Movement   │    │   Radio     │     │
│  │             │    │ Controller  │    │ Controller  │     │
│  └─────────────┘    └─────────────┘    └─────────────┘     │
└─────────────────────────────────────────────────────────────┘
```

## Project structure

```
emu-pc/
├── arduino_framework/     # Arduino API emulation for PC
├── state_machine_framework/
├── radio_controller/      # NRF24 abstraction
├── targets/
│   ├── gcar/      # Car firmware
│   │   ├── movement_controller/  # Motor + IMU control with PID
│   │   └── src/           # State implementations
│   └── gbox/      # Box firmware (GBox + states + pin defs)
└── tests/                 # Google Test unit tests
    ├── gcar/      # Car-specific tests
    ├── gbox/      # Box-specific tests (program builder)
    └── mocks/             # GMock implementations + Arduino stubs
```

## Prerequisites

- CMake 3.10+
- C++17 compiler (GCC 9+ or Clang 10+)
- Google Test (fetched automatically by CMake)
- Optional: `gcovr` for coverage, `ccache` for faster rebuilds

All `cmake --preset` commands below are run from this directory (`soft/emu-pc/`). Presets are defined in `CMakePresets.json`.

## Building

### Unit tests

```bash
cmake --preset tests
cmake --build build-tests --target utest_car
cmake --build build-tests --target utest_box
```

### PC emulators

```bash
# Gaspetto Car
cmake --preset car-release && cmake --build build-car --target gcar

# Box
cmake --preset box-release && cmake --build build-box --target gbox
```

Debug presets (`car-debug`, `box-debug`) follow the same pattern.

### VS Code tasks

Pre-configured tasks include **CMake Build Gaspetto Car/Box**, **CMake Build UTest**, **Run UTest**, and **Run Pre Push test**.

## PC vs firmware build flags

CMake and PlatformIO do not enable the same defines today. This matters when behavior differs between emulator and hardware.

| Definition | emu-pc (CMake) | Car PIO | Box PIO |
|------------|----------------|---------|---------|
| `USE_RADIO_CONTROLLER` | **on** | **on** | not used (Box drives `RadioController` directly) |
| `LOW_POWER_MODE` | **on** | off (sleep handled by `CarSleep`) | **on** |
| `GASPETTO_LOG` | **on** | on | on |
| `GASPETTO_LOG_OVER_NRF24` | off | **on** | off |
| `PC_KEYBOARD_RADIO_SIM` | **on** | n/a | n/a |
| USB CDC / upload script | n/a | no CDC; `gcar_dfu_upload.py` over radio-requested DFU | **on** / `dfu_upload.py` |

**Implication:** the PC car emulator and the car PIO build both use the radio controller; the timer-based demo path is no longer selected in `GCar_pio`.

Low-power STOP mode is emulated on PC (`SwitchToLowPowerMode`). On STM32 PIO builds, the GBox runs a real STOP in `GBox::enterLowPowerMode()`, and the GCar runs its periodic STOP with RTC wake in `CarSleep`; the `GCar::enterLowPowerMode()` callback itself remains only the generic hook.

## Compile definitions (emu-pc defaults)

| Definition | Purpose |
|------------|---------|
| `USE_RADIO_CONTROLLER` | NRF24 radio communication |
| `LOW_POWER_MODE` | Low-power mode callbacks |
| `GASPETTO_LOG` | Debug logging to Serial |
| `NRF_LOG` | NRF24 debug logging |
| `PC_KEYBOARD_RADIO_SIM` | Keyboard input injects radio packets |

Box ADC knobs (`GASPETTO_I2C_CLOCK_HZ`, `GASPETTO_ADC_SAMPLES_PER_CHANNEL`, `GASPETTO_ADC_MIN_VALID_SAMPLES`, `GASPETTO_ADC_READ_RECOVERY_RETRIES`, `GASPETTO_ADC_CONVERSION_TIMEOUT_MS`) default in `GBox.cpp` and can be overridden with build flags; the per-slot decode table is in `targets/gbox/include/piece_thresholds.h` and `piece_decode.h`.

## Running tests

```bash
# from soft/emu-pc/
./build-tests/tests/utest_car --gtest_color=yes
./build-tests/tests/utest_box --gtest_color=yes

# filter a suite
./build-tests/tests/utest_car --gtest_filter="MovementControllerTest.*"
./build-tests/tests/utest_box --gtest_filter="GBoxProgramBuilderTest.*"

# list all tests
./build-tests/tests/utest_car --gtest_list_tests
```

### Quick test runner

`soft/run_tests.sh` wraps configure, build, and run:

```bash
# from repository root
soft/run_tests.sh

# from soft/emu-pc/
../run_tests.sh

# options
../run_tests.sh --rebuild
../run_tests.sh --clean
../run_tests.sh --coverage
```

Coverage output: `build-tests-coverage/coverage/coverage.txt` and `coverage.html`.

## Radio protocol

Every radio payload is 32 bytes except the 3-byte event packet. The first byte selects the packet kind through `PacketTag`, while a command packet keeps its command count there (`<= 31`):

| Packet | Size | Used by |
|--------|------|---------|
| `EventPacket` | 3 bytes (`tag`, `eventId`, `payload`) | tagged `Event` |
| `CommandPacket` | 32 bytes | short command list (`count` + up to 31 commands) |
| `ProgramPacket` | 32 bytes | full program: main markers + loop zone |
| `TelemetryPacket` | 32 bytes | periodic car telemetry |
| `VersionPacket` | 32 bytes | `VersionRequest` / `Version` identity and busy flag |
| `OtaPacket` | 32 bytes | radio firmware transfer |
| `CarStatusPacket` | 32 bytes | `StatusRequest` / `Status` for the box `state` command |
| Log fragments / `ProgramDone` | 32 bytes | logging and end-of-program notice |

`PacketTag` values are `Event`, `Telemetry`, `Log`, `Ota`, `VersionRequest`, `Version`, `ProgramDone`, `Program`, `StatusRequest` and `Status`. The old heuristic decoding was removed: byte 0 now tells the receiver the packet type.

## Gaspetto Car PC emulator

```bash
cmake --preset car-release && cmake --build build-car --target gcar
./build-car/targets/gcar/gcar
```

With `USE_RADIO_CONTROLLER` (default on PC), keyboard commands simulate radio input:

| Key | Action |
|-----|--------|
| `W` | Forward |
| `S` | Backward |
| `A` | Turn left |
| `D` | Turn right |
| `X` | Stop |

## IMU CSV Playback In PC Emulation

The emulated `Adafruit_MPU6050` can replay raw IMU samples from a CSV file.
This is useful for deterministic debugging and regression tests.

Enable it with environment variables before launching `gcar`:

```bash
IMU_CSV=/absolute/path/to/imu_samples.csv IMU_LOOP=1 ./build-car/targets/gcar/gcar
```

- `IMU_CSV` — path to CSV; falls back to built-in stub values if missing
- `IMU_LOOP` — `1` (default) loops at EOF; `0` holds last sample

Supported row formats:

```text
ax,ay,az,gx,gy,gz
ax,ay,az,gx,gy,gz,tempC
t,ax,ay,az,gx,gy,gz
t,ax,ay,az,gx,gy,gz,tempC
```

Lines starting with `#` and a single header row are allowed. Units match the Adafruit API: acceleration in m/s², gyro in rad/s.

## Gaspetto Box PC emulator

```bash
cmake --preset box-release && cmake --build build-box --target gbox
./build-box/targets/gbox/gbox
```

### State machine

```
                  ┌──────────────────────────────────────┐
                  │          GBox (Active Object)  │
  ┌───────────────▼──────────┐       ┌────────────────────▼──────┐
  │         IdleState         │       │      ProcessingState       │
  │  enter() → low power      │       │  scan → build → send       │
  │  BUTTON_PRESSED →         │──────►│  → LED feedback → IDLE     │
  └───────────────────────────┘◄──────└────────────────────────────┘
```

**ProcessingState** runs synchronously inside `ProcessingState::enter()`:

1. Power the sensor rail on
2. Scan 20 ADC slots (5× ADS1115), keeping the running yellow blink if a program is already running
3. Build the `ProgramPacket` via `buildProgramFromPieces()`
4. Power the sensor rail off
5. Show the empty/build error animation, or send the program and show success/RF-error feedback
6. Return to IDLE; `serviceSleep()` enters STOP after the inactivity timeout

### Keyboard commands

| Key | Action |
|-----|--------|
| `P` | Simulate the wake button press (PB9) |
| `F` | Simulate a failed RF24 transmission |

### Board layout

```
Slots  0–11  →  Main program area  (12 slots)
Slots 12–19  →  Loop sub-program   ( 8 slots)
```

| Piece (`BoxPieceId`) | Motor command |
|----------------------|---------------|
| `EMPTY` | (skip) |
| `FORWARD` | `MOTOR_FORWARD` |
| `BACKWARD` | `MOTOR_BACKWARD` |
| `TURN_RIGHT` | `MOTOR_TURN_RIGHT` |
| `TURN_LEFT` | `MOTOR_TURN_LEFT` |
| `LOOP_CALL` | Marker replayed using the loop zone (slots 12–19) |
| `INVALID` | Decode failure |

### LED signaling

The Gaspetto Box uses a vertical 3-pixel APA106 strip (data on PB8). The pixel order is top to bottom:

| Pixel | Position | Role |
|-------|----------|------|
| 0 (`kLedLink`) | Top | Radio link |
| 1 (`kLedCar`) | Middle | Car and program run |
| 2 (`kLedBuild`) | Bottom | Board health and build status |

The main feedback patterns are:

- boot health check: bottom pixel green (`OK`) or red (`FAIL`) for ~1.5 s
- scan: cyan dot bounces across the three pixels, then blackout
- program accepted: green flash on the top pixel for 150 ms
- program running: middle pixel blinks yellow every 500 ms
- program done: two green pulses on all three, then all three hold green for 1.5 s; the middle pixel stays green in idle until the next scan or program
- build error: bottom pixel blinks red three times, then holds red for 3 s
- empty board: bottom pixel blinks amber twice, then holds amber for 3 s
- RF send error: top pixel blinks red three times, then holds red with the bottom pixel green for 3 s
- link: top pixel blinks green while alive, steady amber while unknown and steady red while lost; while a program runs it is steady green when alive, red otherwise
- sleep: all three pixels blink blue twice before STOP and once on wake

The box enters STOP after 10 minutes without activity (`GBOX_SLEEP_AFTER_MS`) while USB is not connected, and the wake button is PB9.

### Program build algorithm

`buildProgramFromPieces()` (free function in `shared_types/src/PieceProgram.cpp`):

1. Validate the loop zone (slots 12–19); `LOOP_CALL` inside it is ignored.
2. Iterate main slots 0–11, stopping at the first `EMPTY`; keep `LOOP_CALL` markers.
3. Copy non-empty loop slots into `ProgramPacket.loop` when a main marker needs them.
4. Unknown/invalid piece → error; all main slots empty → empty board (not transmitted).

`BOX_MAX_PAYLOAD_COMMANDS` is 31 for a single `CommandPacket`; a `ProgramPacket` carries the two zones and the car can execute up to `BOX_MAX_EXECUTED_COMMANDS = 96` commands.

## Event system

| `EventId` | Description |
|-----------|-------------|
| `NONE` | No event |
| `ACTION` | Motor command |
| `TIMER_ELAPSED` | Timer expiration |
| `BUTTON_PRESSED` | Physical button |
| `RADIO_TX` | Radio transmission |
| `DFU_REQUEST` | Enter the STM32 DFU bootloader |
| `IRQ_TEST` | Report what the radio IRQ pin saw |

| `CommandId` | Description |
|-------------|-------------|
| `NONE` | No command |
| `MOTOR_FORWARD` | Drive forward |
| `MOTOR_BACKWARD` | Drive backward |
| `MOTOR_TURN_RIGHT` | Turn right |
| `MOTOR_TURN_LEFT` | Turn left |
| `MOTOR_STOP` | Stop motors |
| `QUEUE_CLEAR` | Clear queued commands and stop |
| `LOOP_CALL` | Replay the loop zone marker |
| `MAX_COMMAND_ID` | Sentinel |

## I2C3 Bit-Bang Implementation

The Gaspetto Box reads its ADS1115 modules on two I2C buses:

- **I2C1** (PB6/PB7) - hardware peripheral, works reliably
- **I2C3** (PB4/PA8) - bit-banged in software

The hardware I2C3 peripheral on PB4/PA8 is not dependable: initialization and device
detection succeed, but real conversions misbehave during reads. `i2c3_bitbang.cpp` drives
the two lines directly instead, at about 33kHz (10us per transition, 30us per bit). Only
the low side is driven: releasing a line lets the 4k7 pull-ups of the ADS1115 module bring
it back up, which is what bounds the rate. Speed is not the constraint here, determinism is.

`Adafruit_ADS1X15` only accepts a `TwoWire*`, so `BitBangWire` derives from `TwoWire` to
feed it. That works only because Arduino Core STM32 3.0.0 declares the bus methods virtual:
`TwoWire` derives from `arduino::HardwareI2C`, so a call through a `TwoWire*` lands on the
bit-bang. On core 2.x those methods are non-virtual, the call binds statically to the
hardware peripheral while `write()` and `read()` keep touching our buffers, and the
transaction splits across two drivers. This is why `GBox_pio`, `arduino_box_hw_test` and
`arduino_i2c3_bb_test` are pinned to ststm32 20.0.0 while the other targets stay on 19.6.0.

See `soft/pio/arduino_i2c3_bb_test` for the hardware test that proves the dispatch, and
`soft/emu-pc/targets/gbox/include/i2c3_bitbang.h` for the driver interface.

## Hardware test firmware

These PIO projects live alongside production firmware under `soft/pio/`:

| Project | Purpose |
|---------|---------|
| `arduino_box_hw_test` | ADS1115, APA106, NRF bring-up |
| `arduino_car_hw_test` | Motors, IMU bring-up |
| `arduino_straight_drive` | PWM threshold + PID straight-drive tuning |
| `mpu_plot` | IMU plotting utility |
| `arduino_i2c3_bb_test` | I2C3 bit-bang driver and BitBangWire dispatch proof |

See the root [README.md](../../README.md) for build and flash commands.

## License

Proprietary — Gaspetto Project. See root README.
