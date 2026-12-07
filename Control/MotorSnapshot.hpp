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

#include <atomic>

#include "stdint.h"

#include "ADC.hpp"
#include "Encoder.hpp"
#include "ErrorHandler.hpp"
#include "MotionController.hpp"

namespace Control::Motor
{
/* Single-producer/single-consumer command mailbox. */
struct MotorControlSnapshot
{
    volatile bool pending = false;
    MotionController::MotionControllerInput motionControllerInput;
};

struct CalibratorFeedbackSnapshot
{
    uint32_t sequence   = 0;
    bool motorReady     = false;

    /* ADC */
    float measuredIA    = 0.0f;
    float measuredIB    = 0.0f;
    float measuredIC    = 0.0f;
    float measuredVbus  = 0.0f;

    /* Encoder, intentionally unfiltered for calibration accuracy. */
    uint16_t Q16_rawEncoder                  = 0;
    uint16_t Q16_encoder                     = 0;
    uint16_t Q16_electricAngle               = 0;
    float RAD_accumulatedShaftAngle          = 0.0f;
    float RAD_shaftAngularVelocity           = 0.0f;

    /* Motor */
    uint8_t state = 0;
};

struct CANFeedbackSnapshot
{
    uint32_t sequence               = 0;
    float measuredIq                = 0.0f;

    /*
     * Low 16 bits of the filtered, unwrapped encoder position. The receiver
     * reconstructs the accumulated position with:
     * accumulated += static_cast<int16_t>(current - previous);
     */
    uint16_t Q16_encoder            = 0;
    float RAD_shaftAngularVelocity  = 0.0f;
    uint8_t errorStatus             = 0;
};

namespace CANFeedbackErrorBits
{
constexpr uint8_t overUnderVoltage      = 1U << 0U;
constexpr uint8_t overCurrent           = 1U << 1U;
constexpr uint8_t currentSensor         = 1U << 2U;
constexpr uint8_t adcCalibrationTimeout = 1U << 3U;
constexpr uint8_t gateDriverInitTimeout = 1U << 4U;
constexpr uint8_t gateDriver            = 1U << 5U;
} // namespace CANFeedbackErrorBits

class MotorFeedbackSnapshot
{
public:
    MotorFeedbackSnapshot(
        Sensor::Encoder& encoder_,
        Sensor::ADC::ADC& adc_,
        Control::ErrorHandler::ErrorHandler& errorHandler_,
        Control::MotionController::MotionController& motionController_);

    void updateHighFrequency();
    void update1Khz(bool motorRunning, uint8_t motorState);

    CalibratorFeedbackSnapshot getCalibratorFeedbackSnapshot() const;
    CANFeedbackSnapshot getCANFeedbackSnapshot() const;

private:
    Sensor::Encoder& encoder;
    Sensor::ADC::ADC& adc;
    Control::ErrorHandler::ErrorHandler& errorHandler;
    Control::MotionController::MotionController& motionController;

    CalibratorFeedbackSnapshot calibratorFeedbackSnapshot;
    CANFeedbackSnapshot canFeedbackSnapshot;

    /*
     * High-frequency accumulation. Executing a box average at 1 kHz rejects
     * current and velocity ripple without burdening the 20 kHz control path.
     */
    uint32_t sampleCount                    = 0;
    float measuredIqSum                     = 0.0f;
    float RAD_shaftAngularVelocitySum       = 0.0f;

    /*
     * Encoder positions are unwrapped before averaging. Averaging the raw
     * uint16_t angle directly is invalid around the 0/65535 boundary.
     *
     * A 32-bit position naturally wraps modulo 2^32. Each 1 kHz window stores
     * one position reference and accumulates only signed offsets relative to
     * that reference, avoiding both wrap ambiguity and 64-bit arithmetic.
     */
    bool encoderFilterInitialized           = false;
    uint16_t lastEncoderQ16                 = 0;
    uint32_t unwrappedEncoderQ16            = 0;
    uint32_t encoderPositionWindowStartQ16  = 0;
    int32_t encoderPositionOffsetQ16        = 0;
    int32_t encoderPositionOffsetSumQ16     = 0;
    uint32_t filteredAccumulatedEncoderQ16  = 0;

    /* Seqlock for coherent reads from non-ISR contexts. */
    std::atomic<uint32_t> snapshotPublicationSequence {0U};
};
} // namespace Control::Motor
