/**
 * @file MotorStatusLed.hpp
 * @brief Platform-independent motor status LED effect generator.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <stdint.h>

#include "Generic/LED.hpp"
#include "Motor.hpp"

namespace Drivers
{
namespace LED
{

/**
 * @brief High-level visual state derived from Control::Motor::MotorState.
 */
enum class MotorLedStatus : uint8_t
{
    FaultOrStopped = 0, // Stop / ADCCalibrating (or persistent active error)
    Starting,           // GateDriverIniting / ChargingBootCap
    Running,            // Running
    Disabled,           // User-requested Disabled (LED off)
};

/**
 * @brief Multi-format LED output computed for one motor tick.
 *
 * The user layer picks whichever output matches the board's LED hardware
 * (mono GPIO LED, red/green dual-color GPIO LED, or RGB/WS2812 LED).
 */
struct MotorLedOutput
{
    MotorLedStatus status = MotorLedStatus::FaultOrStopped;
    bool monoOn = false;
    bool redOn = false;
    bool greenOn = false;
    RGB rgb{};

    constexpr bool operator==(const MotorLedOutput&) const = default;
};

struct MotorStatusLedConfig
{
    uint16_t faultBlinkPeriodMs = 300U;     // Mono LED fast blink: 150 ms ON / 150 ms OFF
    uint16_t startingBlinkPeriodMs = 1000U; // Mono LED slow blink: 500 ms ON / 500 ms OFF
    uint8_t rgbBrightness = 32U;            // Default RGB channel intensity
};

/**
 * @brief Stateful, hardware-free LED effect mapper shared across all motors.
 *
 * Holds a lightweight internal millisecond timer for mono-LED blink cadence
 * and emits synchronized outputs for mono, red/green dual-color, and RGB LEDs.
 */
class MotorStatusLedEffect
{
public:
    constexpr MotorStatusLedEffect() = default;

    explicit constexpr MotorStatusLedEffect(const MotorStatusLedConfig& config_)
        : config(config_)
    {
    }

    static constexpr MotorLedStatus mapState(Control::Motor::MotorState state, uint8_t errorStatus = 0U)
    {
        if (state == Control::Motor::MotorState::Disabled)
        {
            return MotorLedStatus::Disabled;
        }

        if (errorStatus != 0U)
        {
            return MotorLedStatus::FaultOrStopped;
        }

        switch (state)
        {
            case Control::Motor::MotorState::Running:
                return MotorLedStatus::Running;

            case Control::Motor::MotorState::GateDriverIniting:
            case Control::Motor::MotorState::ChargingBootCap:
                return MotorLedStatus::Starting;

            case Control::Motor::MotorState::Stop:
            case Control::Motor::MotorState::ADCCalibrating:
            default:
                return MotorLedStatus::FaultOrStopped;
        }
    }

    void reset()
    {
        hasLastStatus = false;
        lastStatus = MotorLedStatus::FaultOrStopped;
        timerMs = 0U;
    }

    void setConfig(const MotorStatusLedConfig& config_)
    {
        config = config_;
    }

    const MotorStatusLedConfig& getConfig() const
    {
        return config;
    }

    MotorLedOutput update(Control::Motor::MotorState state, uint32_t dtMs, uint8_t errorStatus = 0U)
    {
        const MotorLedStatus status = mapState(state, errorStatus);
        if (!hasLastStatus || status != lastStatus)
        {
            hasLastStatus = true;
            lastStatus = status;
            timerMs = 0U;
        }
        else
        {
            timerMs += dtMs;
        }

        MotorLedOutput output{};
        output.status = status;

        const uint8_t intensity = config.rgbBrightness;
        switch (status)
        {
            case MotorLedStatus::Running:
                output.monoOn = true;
                output.redOn = false;
                output.greenOn = true;
                output.rgb = {0U, intensity, 0U}; // Solid green
                break;

            case MotorLedStatus::Starting:
                output.monoOn = isBlinkOn(config.startingBlinkPeriodMs);
                output.redOn = true;
                output.greenOn = true;
                output.rgb = {intensity, intensity, 0U}; // Solid yellow
                break;

            case MotorLedStatus::Disabled:
                output.monoOn = false;
                output.redOn = false;
                output.greenOn = false;
                output.rgb = {0U, 0U, 0U}; // Off
                break;

            case MotorLedStatus::FaultOrStopped:
            default:
                output.monoOn = isBlinkOn(config.faultBlinkPeriodMs);
                output.redOn = true;
                output.greenOn = false;
                output.rgb = {intensity, 0U, 0U}; // Solid red
                break;
        }

        return output;
    }

    MotorLedOutput update(const Control::TelemetryFeedbackSnapshot& snapshot, uint32_t dtMs)
    {
        return update(static_cast<Control::Motor::MotorState>(snapshot.state), dtMs, snapshot.errorStatus);
    }

private:
    bool isBlinkOn(uint16_t periodMs) const
    {
        if (periodMs == 0U)
        {
            return true;
        }
        return (timerMs % periodMs) < (periodMs / 2U);
    }

    MotorStatusLedConfig config;
    bool hasLastStatus = false;
    MotorLedStatus lastStatus = MotorLedStatus::FaultOrStopped;
    uint32_t timerMs = 0U;
};

} // namespace LED
} // namespace Drivers
