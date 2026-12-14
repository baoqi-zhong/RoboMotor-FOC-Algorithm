# RoboMotor-FOC-Algorithm

![Cover](./Image/cover.jpg)

Cross-platform C++20 Field Oriented Control (FOC) algorithm library for BLDC motors in the RoboMotor project.

## Overview

**RoboMotor-FOC-Algorithm** is a deterministic, portable FOC motor control library designed for real-time embedded MCUs. Its core control stack (`Control/`, `Sensor/`, `Utils/`) is decoupled from vendor SDKs through a minimal hardware abstraction layer (`HAL/`), supporting both single-motor and multi-motor systems across platforms such as **STM32** (e.g. STM32G4) and **Infineon PSoC Edge** (e.g. PSE84).

## Key Features

- **Cross-Platform & Multi-Motor Ready**  
  Every motor axis is represented as an independent `Control::MotorController` instance bound to a platform-specific `HAL::MotorHardware` implementation. Multiple motors can run concurrently on one MCU without global state conflicts.
- **Predictable Real-Time Execution**  
  The core control loop runs deterministically inside high-frequency interrupts with zero dynamic memory allocation (`malloc`/`new`), preventing heap fragmentation and timing jitter.
- **Minimal Hardware Abstraction (`HAL/`)**  
  - Power-stage control (gate driver enable/fault/disable and 3-phase PWM duty output) is abstracted via `HAL::MotorHardware`.
  - Blocking delays used by `Control::Calibrator` are routed through `HAL/PlatformDelay.hpp` (`HAL/ST/ST_Delay.hpp` for STM32, `HAL/Infineon/IFX_Delay.hpp` for Infineon PSE84).
- **Optimized Control & Calibration**  
  - Full FOC current loop (Clarke/Park, SVPWM, feedforward) with cascaded position/velocity/torque `Control::MotionController`.
  - Safe cross-context command submission (`submitControlInput`) and separated feedback snapshots (`CalibratorFeedbackSnapshot` for calibration, `TelemetryFeedbackSnapshot` for 1 kHz telemetry and outer-loop control).
  - Built-in `Control::Calibrator` for current-sense gain/offset, phase resistance, Hall Sin/Cos ellipse calibration, electrical zero offset, and encoder periodic error compensation.
- **Configurable Math Backends**  
  Selectable trigonometric backends via `FOCAlgorithmConfig.hpp`:
  - `TRIGONOMETRIC_BACKEND_SOFTWARE`: portable fixed/float software implementation (no vendor math peripheral required).
  - `TRIGONOMETRIC_BACKEND_ST_CORDIC`: hardware CORDIC acceleration on STM32.
  - `TRIGONOMETRIC_BACKEND_LIBM`: standard library `sinf`/`cosf`.

## Porting to a New Platform

1. **Provide `FOCAlgorithmConfig.hpp`** in your application include path to select `HARDWARE_PLATFORM`, `TRIGONOMETRIC_BACKEND`, `USE_FAST_INV_SQRT`, and calibration feature flags.
2. **Implement `HAL::MotorHardware`** for your board's gate driver and 3-phase PWM timer, and supply a delay backend in `HAL/PlatformDelay.hpp` if targeting a new MCU family.
3. **Include `FOCAlgorithm.mk`** in your build system (requires `-std=gnu++20` / C++20) to pull in the portable core sources (`Control/`, `Sensor/`, `Utils/`), then feed ADC currents, bus voltage, and encoder angle from your control ISR into `MotorController::runLoopScheduler()`.

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
