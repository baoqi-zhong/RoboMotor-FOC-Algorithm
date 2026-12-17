/**
 * @file Motor.hpp
 * @brief Motor control state machine and configuration.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <atomic>
#include "stdint.h"

#include "ADC.hpp"
#include "Encoder.hpp"
#include "ErrorHandler.hpp"
#include "MotorHardware.hpp"
#include "MotionController.hpp"
#include "MotorSnapshot.hpp"

namespace Control
{
class Motor
{
public:
    enum class MotorState : uint8_t
    {
        Stop = 0,
        ADCCalibrating,
        GateDriverIniting,
        ChargingBootCap,
        Running,
        Disabled,
    };

    static constexpr uint32_t kDefaultControlInputTimeoutMs = 200U;

    explicit Motor(HAL::MotorHardware& hardware_);

    /**
     * @brief Initialize loop dividers and initial run state.
     * @param highFrequencyHz_ Current-loop frequency in Hz (must be >= 8000 and multiple of 4000).
     * @param controlInputTimeoutMs_ Disconnect timeout in ms. When > 0, motor boots in Disabled
     *        (disconnected) until a fresh control input arrives and auto-disables after silence.
     *        Pass 0 for direct user-code control without comm timeout.
     */
    bool init(
        uint32_t highFrequencyHz_,
        uint32_t controlInputTimeoutMs_ = kDefaultControlInputTimeoutMs);

    void runLoopScheduler();

    void disableMotor();

    bool submitControlInput(const MotionControllerInput& input);

    void setControlInputTimeoutMs(uint32_t timeoutMs);
    uint32_t getControlInputTimeoutMs() const
    {
        return controlInputTimeoutMs.load(std::memory_order_relaxed);
    }
    void resetControlInputTimeout();
    bool isControlInputTimedOut() const;
    uint32_t getControlInputElapsedMs() const
    {
        return controlInputElapsedMs.load(std::memory_order_relaxed);
    }

    HAL::MotorHardware& hardware;
    Sensor::Encoder encoder;
    Sensor::ADC adc;
    ErrorHandler errorHandler;

    MotionController motionController;

    uint32_t delayCounter                           = 0;
    int32_t timeoutCounter                          = 0;
    MotorState state                                = MotorState::Stop;
    bool triggerRecover                             = false;

    MotorControlSnapshot controlSnapshot;
    MotorFeedbackSnapshot feedbackSnapshot;

private:
    void run1KhzLoop();
    void run4KhzLoop();
    void runHighFreqLoop();

    uint32_t highFrequencyLoopsPer4Khz = 0;
    uint32_t highFrequencyLoopsPer1Khz = 0;
    uint32_t highFrequencyLoopPhase = 0;

    std::atomic<uint32_t> controlInputTimeoutMs{kDefaultControlInputTimeoutMs};
    std::atomic<uint32_t> controlInputElapsedMs{kDefaultControlInputTimeoutMs};
    std::atomic<bool> controlInputKeepAlive{false};
};
} // namespace Control
