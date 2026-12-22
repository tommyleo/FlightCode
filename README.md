# FlightCode - STM32 and AT32 flight controllers

*Born to race.*

Current release: **1.6.6**.

## FlightCode in action! 🚀

**[Watch the flight video on YouTube](https://youtu.be/JjHND97abkM)**

FlightCode is an experimental Quad X rate-mode firmware for STM32 and AT32 flight
controllers. It provides an 8 or 16 kHz main loop, configurable PID and rates,
DSHOT motor output, receiver support, Blackbox logging, diagnostics and a shared
USB Configurator.

## Supported flight controllers

- **[DIAT Mamba F411](docs/boards/mambaf411.md)**<br>
  `MAMBAF411` · STM32F411 · MPU6000 · SBUS/CRSF · Analog/Digital OSD

- **[CL Racing F4](docs/boards/clracingf4.md)**<br>
  `CLRACINGF4` · STM32F405 · MPU6000 · SBUS/CRSF · Analog/Digital OSD · microSD Blackbox

- **[Flywoo GOKU GN405 Nano HD V3](docs/boards/flywoof405nano.md)**<br>
  `FLYWOOF405NANO` · STM32F405 · ICM-42688-P · SBUS/CRSF · Digital OSD · flash Blackbox

- **[Flywoo GOKU GN405 Nano Analog](docs/boards/flywoof405nano-analog.md)**<br>
  `FLYWOOF405NANO_ANALOG` · STM32F405 · automatic IMU detection · Analog/Digital OSD · flash Blackbox

- **[HDZero Halo](docs/boards/hdzero-halo.md)**<br>
  `HDZERO_HALO` · STM32H743 · automatic IMU detection · integrated Gemini ELRS · Digital OSD · flash Blackbox

- **[SEQURE H743 V2](docs/boards/sequreh7v2.md)**<br>
  `SEQUREH7V2` · STM32H743 · ICM-42688-P · Analog/Digital OSD (AT7456E + MSP DisplayPort) · ADC voltage/current · flash Blackbox

- **[Foxeer F722 V4](docs/boards/foxeerf722v4.md)**<br>
  `FOXEERF722V4` · STM32F722 · automatic MPU6000 / ICM-42688-P detection · SBUS/CRSF · Analog/Digital OSD · ADC voltage/current · flash Blackbox

- **[Foxeer H743](docs/boards/foxeerh743.md)**<br>
  `FOXEERH743` · STM32H743 · automatic MPU6000 / ICM-42688-P detection · SBUS/CRSF · Analog/Digital OSD · ADC voltage/current · flash Blackbox

- **[Foxeer H7 Mini MPU6000](docs/boards/foxeerh7-mini-mpu6000.md)**<br>
  `FOXEERH743` · shared H743 firmware · STM32H743 · MPU6000 at 8 kHz · 20 × 20 mm mounting · Analog/Digital OSD · flash Blackbox

Each board page contains its pin mapping, supported hardware, receiver and OSD
details, build command and firmware output path.

The SEQURE and Foxeer targets compile but still need validation on physical boards
before flight. Receiver and VTX UARTs are selectable in the Configurator;
SBUS RX inversion is enabled on the selected UART and disabled for ELRS/CRSF.
ELRS telemetry transmission is not yet implemented.

Want to use a different controller? Read the
**[new board support request guide](docs/board-request.md)** before opening an
issue. It lists the hardware documentation and bench testing needed to produce
a safe, maintainable port.

## AT32 development target

- **[NewBeeDrone Hummingbird 200 RaceSpec](docs/boards/hummingbird200rs.md)**:
  `HUMMINGBIRD_200RS` · AT32F435G at 288 MHz · ICM-42688-P · integrated
  ELRS on UART1 · analog OSD and MSP DisplayPort · NOR flash Blackbox.
  The native AT32 backend builds HEX/BIN firmware and supports Configurator
  connection and AT32 DFU flashing. Physical board validation is still pending.

## Core features

- Quad X rate mode with configurable PID, rates, expo, feedforward and TPA;
- selectable 8 or 16 kHz main loop;
- gyro and D-term low-pass filters plus three-axis board alignment;
- DSHOT300, DSHOT600 and DSHOT1200;
- SBUS and CRSF receiver support where provided by the board;
- configurable motor idle and normal/reversed yaw direction;
- battery telemetry and persistent voltage calibration on supported targets;
- protected motor test, guided IMU diagnostics and PID/mixer simulation;
- RAM flight logging and persistent Blackbox on equipped boards;
- USB CDC configuration and restart into STM32 / AT32 DFU;
- MSP/4-way ESC passthrough for BLHeli_S/Bluejay and AM32;
- persistent settings stored in a reserved internal flash sector.

The selected main-loop rate controls the main scheduler, motor output and timed
system tasks. PID updates remain synchronized to fresh gyroscope samples. The
ICM-42688-P follows the selected 8 or 16 kHz scheduler rate, so its PID update
rate follows it as well. MPU6000 targets retain their hardware-limited 8 kHz
gyroscope and PID rate when the main scheduler runs at 16 kHz; the latest motor
command is held for the intermediate motor-output frame.

Version 6 Blackbox metadata and version 2.0 Configurator JSON logs record both
the measured main-scheduler period and the interval between fresh gyroscope/PID
updates. Each sample exposes the periods in microseconds and their derived
frequencies, alongside the separated P/I/D/FF terms.

## VTX control: TBS SmartAudio and IRC Tramp

FlightCode supports TBS SmartAudio and IRC Tramp for analog VTX control.
Select the protocol supported by your VTX and a free UART TX pad in the
Configurator, set band/channel and power, then save and reboot with the VTX
powered. Configuration transactions run only while disarmed.

### TBS SmartAudio

SmartAudio V1, V2 and V2.1 use the selected UART TX pad as a single-wire
4800-baud, 8N2 connection. Select SmartAudio, a free UART, band/channel and
power in the Configurator, save and reboot with the VTX powered. The firmware
reads the VTX settings, applies its native A/B/E/F/R channel index and verifies
the channel, frequency and power before reporting `APPLIED`. Configuration
transactions run only while disarmed and transmit without blocking the flight
loop. The OSD tuning menu can also reapply channel/power changes.

V1/V2 TBS Unify power selections are 25, 200, 500 and 800 mW. V2.1 power is
encoded in dBm and checked against the levels reported by the VTX. Unsupported
power reports `UNSUPPORTED_POWER` after the channel has been confirmed; an
unconfirmed channel reports `NOT_CONFIRMED`. The regional channel availability
matches the Configurator. Physical VTX confirmation still requires bench testing.

Host regression: `gcc -std=c11 -Wall -Wextra -Werror -I tests/smartaudio_stubs tests/smartaudio_test.c -lm -o build/smartaudio_test`

### IRC Tramp

IRC Tramp uses the selected UART TX pad as a single-wire, half-duplex
9600-baud, 8N1 connection. FlightCode queries the VTX limits and current
settings, applies the frequency corresponding to the selected band/channel
and the requested power in mW, then reads the settings back before reporting
`APPLIED`. A VTX race lock reports `RACE_LOCKED`; missing responses report
`NO_RESPONSE`, and UART failures report `UART_ERROR`. The regional channel
availability matches the Configurator.

For digital OSD, MSP DisplayPort / HDZero configuration is described below.

## Analog / Digital OSD

FlightCode uses a shared OSD layout for analog and digital video systems. The
Configurator provides the same drag-and-drop editor for battery voltage,
per-cell voltage, flight timer, FlightCode label, pilot name, and the compact
VTX band/channel/power value (for example `F:3:200`). The firmware selects the correct rendering backend for each
supported board.

### Analog OSD

Boards fitted with a MAX7456/AT7456E provide a 30-column PAL/NTSC OSD layout,
an in-goggle tuning menu and the original FlightCode Sans font, including
dedicated battery and clock glyphs.

To open the in-goggle tuning menu, disarm the quad, keep the ARM switch off,
center roll and hold the following stick combination for 0.8 seconds:

- **Throttle:** middle;
- **Yaw:** left;
- **Pitch:** up.

After the menu opens, return all sticks to center before navigating. Pitch
selects an item, roll changes its value, yaw right saves and exits, and yaw left
exits without saving.

### Digital OSD

All listed STM32 targets can use MSP + DisplayPort on a free UART at
115200 baud. FlightCode sends a non-blocking HDZero-compatible 30 × 16
canvas centered in the HD display, so the same Configurator layout editor and
saved element positions work on analog and digital video.

On the Flywoo HD and HDZero Halo targets, MSP DisplayPort is enabled by
default. On boards that also have an analog OSD chip, select **HDZero V3 ·
MSP + DisplayPort** and a free UART in the VTX tab, save, then reboot.
Do not assign that UART to the receiver or another peripheral. The analog
chip remains available for analog video when digital OSD is not selected.

HDZero band/channel and 25/200 mW power control now shares the OSD UART.
Connect both UART wires (FC TX to VTX RX, FC RX to VTX TX) and ground.
See the [HDZero MSP guide](docs/hdzero-msp.md) for wiring, link status and
bench validation. Host regression: `tools/test-hdzero.ps1`.

## Building on Windows

See the [Windows build guide](docs/building-on-windows.md) for requirements,
toolchain setup, build commands and troubleshooting.

## Project structure

```text
src/
├── app/                 Firmware entry point and main flight loop
├── control/             Rate controller, PID logic and motor mixer
├── drivers/             IMU, motors, receiver, OSD and USB drivers
├── platform/            STM32 / AT32 board mapping and interrupts
├── protocol/            FlightCode Configurator protocol
└── storage/             Settings, flight log and Blackbox storage
docs/boards/              Board-specific guides
linker/                   Board-specific linker scripts
cmake/                    ARM toolchain configuration
tools/                    Build helpers
```

## Configurator

Use the shared **[FlightCode Configurator](https://github.com/tommyleo/FlightCodeConfigurator)**
to flash supported firmware, configure PID and rates, select filters and motor
protocol, calibrate the board, run protected diagnostics, and download flight
logs or persistent Blackbox recordings.

After flashing, restart the board normally, launch the Configurator in Chrome
or Edge, press **Connect**, and select the FlightCode USB serial device.
Configuration changes and diagnostic motor output are rejected while armed.

### AM32 and BLHeli_S ESC configurator

FlightCode exposes an MSP/4-way passthrough to
[ESC Configurator](https://esc-configurator.com/) for BLHeli_S and Bluejay,
and to [AM32 Configurator](https://am32.ca/configurator) for AM32. Remove the
propellers, connect USB, open the appropriate configurator in Chrome or Edge,
select the FlightCode serial port, and only then power the ESCs. The
passthrough is rejected while the flight controller is armed. It supports
SiLabs BLHeli bootloaders and AM32 ARM bootloaders over each motor signal
wire. Legacy Atmel bootloaders and direct SiLabs C2 programming are not
supported.

Bootloader discovery automatically tries the original 17-byte BLHeli probe
used by SiLabs BLHeli_S ESCs and the current 21-byte AM32 probe. The latter
uses twelve leading `0x00` bytes followed by
`0D 42 4C 48 65 6C 69 F4 7D`.
The complete discovery and configuration-read path has been verified on a
CLRacingF4 with a SEQURE 4-in-1 F421 ESC running AM32 2.17 (bootloader v13),
with all four ESC channels detected through their motor signal wires.

## Safety

Always perform the first test without propellers. Verify motor order, motor
direction, gyroscope orientation, receiver failsafe and the arming command
before installing propellers.

### Receiver failsafe

The link is lost after 100 ms without valid frames or when the receiver
reports failsafe. While armed, the firmware first enters stage 1 for 0.9 s
(about 1 s after the last good frame): roll, pitch and yaw are centred and the
last valid throttle is held, so a short radio glitch does not drop the craft.
If the link returns with the arm switch still high, flight continues. If it is
still lost when stage 1 expires, stage 2 disarms the motors. After a stage 2
disarm the craft never re-arms by itself: lower and raise the arm switch to
arm again. `tools/test-arm-failsafe.ps1` runs the PC regression for this logic.

## Direct throttle and storage formats

Throttle is applied directly to the controller and mixer on each update.
Log metadata uses version 6 with integer PID/feedforward values; exports contain a single throttle channel.
Settings saved by the preceding firmware version are not migrated; configure
and save the aircraft settings again after updating. Existing onboard logs
from the preceding format are not loaded.

### Startup ARM interlock

The first valid receiver signal is checked at startup. If ARM is active,
arming is blocked until restart. The analog/digital OSD displays an English
warning, even when the normal OSD layout is disabled: power off and on again
with ARM off. Without a valid receiver signal, the check remains pending.
The onboard status LED stays on steadily during the lockout, including
without OSD. Fresh configurations and factory resets default to AETR;
existing saved channel mappings are preserved.


## Complete settings backup protocol

All targets advertise `SETTINGS_BACKUP`. `GET_SETTINGS_INFO` captures a consistent full settings snapshot and returns family, board, persistent layout version, byte size, CRC32 and saved flag. `GET_SETTINGS_CHUNK offset count` reads at most 48 bytes as hex. `RESTORE_SETTINGS_BEGIN family board schema size checksum`, contiguous `RESTORE_SETTINGS_CHUNK offset hex` packets and `RESTORE_SETTINGS_COMMIT` form a staged transaction. Commit validates the full payload with the existing settings validator before saving, and replies with REBOOT_REQUIRED. No settings layout/version or flash address is changed.

The operation requires disarming, the ARM switch inactive and motor/PID tests stopped. Partial, corrupt, expired or incompatible transfers never reach settings application. A new HELLO/BYE cancels staged state. Backups include all persistent FC configuration, not flight logs or ESC configuration; restore requires the same firmware family, target and settings layout. Use the shared Configurator Save backup / Load backup controls and restart after restoring.

Protocol reply framing correction (2026-10-18): the complete H7 capability list exceeded the former 384-byte reply buffer, dropping its newline and merging the next response. Replies now allow 768 bytes and explicitly return a complete RESPONSE_TOO_LONG error instead of sending truncated packets. `tools/test-protocol-reply.ps1` compiles the actual reply function to check packet boundaries and overflow handling.

See [flight log format 2.0](docs/log-format-2.md) for the 1.6.4 logger, retained duration and analysis limits.
