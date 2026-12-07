/**
 * @file MotionController.hpp
 * @brief High-level torque, speed, position and fixed-voltage motion control.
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
#include "Encoder.hpp"
#include "FOC.hpp"
#include "PositionalPID.hpp"

namespace Control::MotionController
{
enum class MotionControlMode : uint8_t
{
    TorqueControl = 0,
    SpeedToTorqueControl,
    PositionToTorqueControl,
    PositionSpeedToTorqueControl,

    OpenLoopVoltageControl,
    SpeedToOpenLoopVoltageControl,
    PositionSpeedToOpenLoopVoltageControl,
    DirectDutyCycle,
};

enum class TorqueControlMode : uint8_t
{
    CurrentTorqueControl = 0,
    VoltageTorqueControl = 1,
};

struct MotionControllerConfig
{
    float updateFrequency = 20000.0f;

    FOC::FocConfig focConfig = {};
    PIDParameters_t positionToCurrentPIDParameters;
    PIDParameters_t positionToVelocityPIDParameters;
    PIDParameters_t velocityToCurrentPIDParameters;

    float defaultIqLimit = 1.0f;
    float defaultVelocityLimit = 0.0f;
};

struct MotionControllerInput
{
    MotionControlMode motionControlMode = MotionControlMode::TorqueControl;
    TorqueControlMode torqueControlMode = TorqueControlMode::CurrentTorqueControl;

    float targetIq = 0.0f;                  /* A */
    float targetId = 0.0f;                  /* A */
    float targetVelocity = 0.0f;            /* output shaft, rad/s */
    float targetPosition = 0.0f;            /* output shaft, rad */

    /* Fixed voltage vector mode. */
    uint16_t targetElectricAngleQ16 = 0;    /* Q16 electrical angle */
    float targetUq = 0.0f;                  /* V */
    float targetUd = 0.0f;                  /* V */

    /* Direct duty-cycle mode */
    float targetDutyA = 0.0f;
    float targetDutyB = 0.0f;
    float targetDutyC = 0.0f;
};

struct MotionControllerState
{
    float targetVelocity = 0.0f;
    float targetIq = 0.0f;
    float targetId = 0.0f;
    uint16_t outputElectricAngleQ16 = 0;
};

class MotionController
{
public:
    MotionController(Sensor::Encoder& encoder_, Sensor::ADC::ADC& adc_) :
        encoder(encoder_), adc(adc_) {}

    MotionControllerInput& getInput() { return input; }
    const MotionControllerConfig& getConfig() const { return config; }
    float getMeasuredIq() const { return foc.getMeasuredIq(); }
    bool setConfig(const MotionControllerConfig& config_);

    void switchMotionControlMode(MotionControlMode motionControlMode_, 
        TorqueControlMode torqueControlMode_ = TorqueControlMode::CurrentTorqueControl);

    void reset();
    void resetOpenLoopAngle();
    int32_t getOpenLoopAngle() const { return openLoopAngle; }
    int32_t getOpenLoopAngleRemainderQ16() const { return openLoopAngleRemainderQ16; }

    void run1KhzLoop();
    void run4KhzLoop();
    FOC::FOCOutput& runHighFreqLoop(bool sensingOnly);

private:
    static bool isConfigValid(const MotionControllerConfig& config_);
    static bool isTorqueControlMode(MotionControlMode mode);
    int32_t outputPositionToOpenLoopAngle(float positionRad) const;
    int32_t velocityToOpenLoopFractionalIncrement(float velocityRadPerSec) const;
    void addOpenLoopAngleFractionalIncrement(int32_t incrementalAngleQ16);
    void updateOpenLoopSpeed();
    void updateOpenLoopPosition();

    MotionControllerConfig config;

    Sensor::Encoder& encoder;
    Sensor::ADC::ADC& adc;
    FOC::FOC foc;

    Control::PositionalPID positionToCurrentPID;
    Control::PositionalPID positionToVelocityPID;
    Control::PositionalPID velocityToCurrentPID;

    MotionControllerInput input;
    MotionControllerState state;

    int32_t openLoopAngle = 0;              /* Q16 electrical angle, wraps at 32 bits */
    int32_t openLoopAngleRemainderQ16 = 0;  /* Fraction of one Q16 angle count */
};
} // namespace Control::MotionController
