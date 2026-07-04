# Repository Guidelines

## Project Structure & Module Organization

This is an STM32CubeIDE/CubeMX firmware project for `STM32F103RCTx`. Application code lives under `Core`: headers in `Core/Inc`, C sources in `Core/Src`, and startup assembly in `Core/Startup`. STM32 HAL, CMSIS, DSP, and NN vendor code lives under `Drivers`; avoid editing it unless you are intentionally updating vendor libraries. Project metadata is stored in `.project`, `.cproject`, `.settings/`, and `storm32.ioc`. The linker script is `STM32F103RCTX_FLASH.ld`.

## Build, Test, and Development Commands

- `stm32cubeidec -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data <workspace> -import . -build storm32/Debug`: build the Debug configuration from a shell when STM32CubeIDE is installed.
- `stm32cubeidec -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data <workspace> -import . -build storm32/Release`: build the optimized Release configuration.
- `stm32cubeidec ... -cleanBuild storm32/Debug`: clean and rebuild Debug.

You can also open the folder in STM32CubeIDE and use Project > Build All. Generated build artifacts normally appear in `Debug/` or `Release/`; keep them out of source control.

## Coding Style & Naming Conventions

Follow the existing CubeMX C style: two-space indentation inside functions, braces on their own line for function and control blocks, uppercase macros, and HAL-style names such as `SystemClock_Config` and `Error_Handler`. Put user-maintained code inside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` blocks so CubeMX regeneration preserves it. Keep peripheral initialization consistent with CubeMX output and prefer HAL/CMSIS APIs already included by this project.

## Testing Guidelines

There is no project-specific automated test suite yet. Validate changes by building both Debug and Release, then testing on the target board or emulator if available. For logic that can run off-target, add focused C tests under a future `Tests/` directory and document the runner command here. Do not treat the vendored CMSIS/DSP test suites under `Drivers/` as application tests.

## Commit & Pull Request Guidelines

No local Git history is present in this checkout, so use a simple imperative commit subject such as `Configure system clock` or `Add UART initialization`. Pull requests should describe the firmware behavior changed, list hardware used for validation, include build results, and note any CubeMX regeneration or `.ioc` changes.

## Agent-Specific Instructions

Keep edits scoped to `Core/`, `storm32.ioc`, or project metadata unless a dependency update is requested. Preserve generated comments and section markers.
