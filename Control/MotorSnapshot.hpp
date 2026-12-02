/**
 * @file MotorSnapshot.hpp
 * @brief Interrupt/main-loop exchange structures for motor commands and feedback.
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

#include "MotionController.hpp"

namespace Control::Motor
{
/* Single-producer/single-consumer command mailbox. */
struct MotorControlSnapshot
{
    volatile bool pending = false;
    MotionController::MotionControllerInput motionControllerInput;
};

/* Single-producer/single-consumer feedback mailbox. */
struct MotorFeedbackSnapshot
{
    volatile bool pending = false;

    bool motionReady = false;
    bool protectionActive = false;

    /* ADC */
    uint16_t rawIA      = 0;
    uint16_t rawIB      = 0;
    uint16_t rawIC      = 0;
    uint16_t rawHallA   = 0;
    uint16_t rawHallB   = 0;
    float measuredIA    = 0.0f;
    float measuredIB    = 0.0f;
    float measuredIC    = 0.0f;
    float measuredVbus  = 0.0f;

    /* Encoder */
    uint16_t Q16_rawEncoder                  = 0;
    uint16_t Q16_encoder                     = 0;
    uint16_t Q16_electricAngle               = 0;
    uint8_t electricAngleReductionRatio       = 1;
    float RAD_accumulatedShaftAngle          = 0.0f;
    float RAD_shaftAngularVelocity           = 0.0f;

    /* Motor */
    uint8_t state = 0;
};
} // namespace Control::Motor
