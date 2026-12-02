/**
 * @file Calibrator.hpp
 * @brief Blocking, binding-configurable motor calibration sequence.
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
#include "MotorSnapshot.hpp"
#include "statisticsCalculator.hpp"

namespace Control
{
struct CalibratorStatus
{
    uint8_t phase                    = 0;
    int32_t currentAngle             = 0;       /* Q16 electrical angle */
    float currentVoltage             = 0.0f;
    uint8_t encoderRecordingStatus   = 0;       /* 0: stopped, 1: forward, 2: reverse */
    float currentError               = 0.0f;
    float display[5]                 = {0.0f};
};

struct CalibrationResult
{
    uint8_t phaseXADCindex[3]       = {0};
    bool phaseXCurrentSign[3]       = {false};
    float phaseInconsistency        = 0.0f;

    /* Current-loop calibration using the six active voltage vectors. */
    float currentGainCorrectionA   = 1.0f;   /* calibrated current = measured current * correction */
    float currentGainCorrectionB   = 1.0f;
    float currentGainRatioOffsetQ  = 1.0f;   /* currentGainCorrectionB / currentGainCorrectionA */
    /* State order matches the continuous scan: AH, CL, BH, AL, CH, BL. */
    float calibrationStateVoltage[6]  = {0.0f};   /* effective high-low bridge voltage */
    float calibrationStateCurrentA[6] = {0.0f};   /* signed nominal A using configured gain */
    float calibrationStateCurrentB[6] = {0.0f};   /* signed nominal A using configured gain */
    float calibrationStateCurrentC[6] = {0.0f};   /* reconstructed signed nominal A */
    uint16_t calibrationStateEncoderRaw[6] = {0};
    int32_t calibrationStateEncoderAccumulated[6] = {0};

    /* Phase resistance used by FOC, including MOSFET on-resistance. */
    float estimatedEffectivePhaseResistance[3] = {0.0f};

    float estimatedMotorResistance = 0.0f;
    float estimatedMotorKV         = 0.0f;
    float estimatedEncoderRatio    = 0.0f;

    int8_t encoderSign                   = 0;
    uint16_t encoderZeroOffset           = 0;
    int16_t encoderCompensationTable[64] = {0};
    int16_t encoderCompensationGain      = 1;
};

class Calibrator
{
public:
    Calibrator() = default;

    Calibrator(const Calibrator&) = delete;
    Calibrator& operator=(const Calibrator&) = delete;

    /*
     * Bind to one motor and run one complete calibration. Calling start() again
     * with another motor's snapshots rebinds this instance.
     */
    bool start(Motor::MotorFeedbackSnapshot& feedback_,
               Motor::MotorControlSnapshot& control_,
               Sensor::ADC::ADCCalibrationData& adcCalibrationData_);

    CalibratorStatus status = {};
    CalibrationResult result = {};

    static constexpr uint8_t maxPolePairs = 16;
    static constexpr uint16_t encoderSamplesPerElectricCycle = 128;

private:
    bool waitForMotorReady();
    bool waitForNextFeedback();
    bool publishControl();
    void updateRawEncoderAccumulation();
    bool moveOpenLoopTo(int32_t angle, float voltage, uint16_t durationMs,
                        bool recordEncoderError);
    bool delayFeedbackTicks(uint16_t ticks);
    void recordEncoderError();
    bool measureCurrentCalibrationState(uint8_t stateIndex, int32_t angle);
    bool runCurrentAndEncoderCalibration(int32_t startAngleQ16);
    void calculateEncoderCompensation();
    float getRawEncoderError(uint16_t index) const;

    Motor::MotorFeedbackSnapshot* feedbackSource = nullptr;
    Motor::MotorControlSnapshot* controlSink = nullptr;
    Motor::MotorFeedbackSnapshot feedback = {};

    uint8_t polePairs = 7;
    uint16_t nextEncoderErrorSampleIndex = 0;
    uint16_t lastRawEncoder = 0;
    int32_t rawEncoderAccumulated = 0;
    int32_t actionStartAngle = 0;

    int16_t encoderErrors[encoderSamplesPerElectricCycle * maxPolePairs] = {0};
    float filteredEncoderErrors[encoderSamplesPerElectricCycle * maxPolePairs] = {0.0f};

    Utils::StatisticsCalculator calibrationVoltageStatistics;
    Utils::StatisticsCalculator calibrationCurrentAStatistics;
    Utils::StatisticsCalculator calibrationCurrentBStatistics;
    Utils::StatisticsCalculator calibrationCurrentCStatistics;
};
} // namespace Control
