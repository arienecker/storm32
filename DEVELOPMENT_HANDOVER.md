# Development Handover

## Project Status

This repository now contains a clean STM32CubeIDE/HAL bring-up firmware for the STorM32 BGC board, hardware revision v1.32, treated as compatible with the official v1.3-class design. The current milestone is safe bench diagnostics only: no motor drive, no stabilization loop, and no STorM32 GUI protocol.

## Implemented Firmware

- Clocking uses 8 MHz HSE with PLL at 72 MHz.
- SWD remains enabled for ST-Link debugging.
- USB CDC emits a 1 Hz diagnostic stream.
- I2C2 probes the MPU6050 at `0x68` then `0x69`.
- ADC1 channel PA5 reads the battery sense divider.
- PB12/PB13 are LEDs; PC3 is the external `BUT` input.
- Motor PWM/timer outputs remain unconfigured.

Main modules live under `Core`:

- `board`: LED tick and button state.
- `diag`: USB CDC writes and formatted logs.
- `mpu6050`: probe and `WHO_AM_I` read.
- `battery`: raw ADC read and millivolt conversion.

Example USB log:

```text
storm32 bringup uptime_ms=107000 mpu=0x68 mpu_whoami=0x68 vbat_raw=1940 vbat_mv=11986 button=1
```

## Hardware Findings

Bench results confirmed USB CDC, 72 MHz runtime, I2C2 MPU6050 access, battery ADC, and PC3 button input. With a lab supply at exactly 12 V, the firmware reported about `11.986 V`.

The v1.3 schematic/BOM shows the battery divider as `R17 = 10k` high side and `R18 = 1.5k` low side, so:

```text
vbat_mv = raw * 25300 / 4095
```

The button input is not an onboard tactile user switch. `JP10` is the external `BUT` header: upper hole is GND, lower hole is PC3/BUT on the top-side view. The annotated reference image is `storm32-bgc-v130-but-jumper-annotated.png`.

## Build Notes

Debug and Release builds completed in STM32CubeIDE with `0 errors, 0 warnings`. This machine has STM32CubeIDE installed at:

```text
C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\stm32cubeidec.exe
```

Generated build folders `Debug/` and `Release/` are ignored by `.gitignore`.

## New Workspace

The project was copied to the new Git repository:

```text
F:\git\storm32
```

The original `F:\dev\storm32` copy was left intact as a backup. The target repo was empty except for `.git` before the copy. If Git reports dubious ownership from the Codex sandbox account, use:

```powershell
git -c safe.directory=F:/git/storm32 -C F:\git\storm32 status
```

For normal work in your own Windows account, open and continue from `F:\git\storm32`.
