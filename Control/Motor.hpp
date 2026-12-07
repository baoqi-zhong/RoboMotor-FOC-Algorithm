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

#include "stdint.h"

#include "ADC.hpp"
#include "Trigonometric.hpp"
#include "Encoder.hpp"
#include "ErrorHandler.hpp"
#include "FOC.hpp"
#include "MotorHardware.hpp"
#include "MotionController.hpp"
#include "MotorSnapshot.hpp"

namespace Control::Motor
{
class MotorController
{
public:
    enum class MotorState : uint8_t
    {
        Stop = 0,
        ADCCalibrating,
        GateDriverIniting,
        ChargingBootCap,
        Running,
    };

    explicit MotorController(HAL::MotorHardware& hardware_);

    void init(uint32_t highFrequencyHz_);

    void runLoopScheduler();

    void disableMotor();

    HAL::MotorHardware& hardware;
    Sensor::Encoder encoder;
    Sensor::ADC::ADC adc;
    ErrorHandler::ErrorHandler errorHandler;

    Control::MotionController::MotionController motionController;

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
};
} // namespace Control::Motor
