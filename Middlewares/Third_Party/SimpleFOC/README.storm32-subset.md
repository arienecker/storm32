# SimpleFOC subset

This directory vendors a minimal subset of SimpleFOC v2.4.0 for the STorM32 MOT0
bring-up firmware.

Source: https://github.com/simplefoc/Arduino-FOC/releases/tag/v2.4.0
License: MIT, see `LICENSE`.

Included files are limited to `BLDCDriver3PWM` and the headers it needs. The
STM32Cube/HAL PWM backend for this board lives in `Core/Src/simplefoc_stm32_backend.cpp`.
