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
#include "Encoder.hpp"
#include "MotorSnapshot.hpp"
#include "SinCosEncoder.hpp"

namespace Control::Calibrator
{
enum CalibratorRunState : uint8_t
{
    calibratorRunStateIdle = 0,
    calibratorRunStateCalibrating,
    calibratorRunStateSucceeded,
    calibratorRunStateFailed,
};

enum CalibratorFailureReason : uint8_t
{
    calibratorFailureNone = 0,
    calibratorFailureInvalidConfig,
    calibratorFailureMotorNotReady,
    calibratorFailureEncoderDirectionMismatch,
    calibratorFailureEstimatedEncoderRatioMismatch,
    calibratorFailureSupplyVoltageTooLow,
    calibratorFailurePhaseCurrentCalibration,
    calibratorFailureSinCosRoughCalibration,
    calibratorFailureSinCosPreciseCalibration,
    calibratorFailureEncoderZeroCalibration,
    calibratorFailureEncoderZeroTolerance,
    calibratorFailureEncoderCompensationCalibration,
    calibratorFailureFinalControlMode,
};

enum CalibratorPhase : uint8_t
{
    calibratorPhaseIdle = 0,
    calibratorPhaseWaitingForMotorReady,
    calibratorPhaseCurrentCalibration,
    calibratorPhaseSinCosEncoderRoughCalibration,
    calibratorPhaseSinCosEncoderCalibration,
    calibratorPhaseEncoderZeroCalibration,
    calibratorPhaseEncoderCompensationCalibration,
    calibratorPhaseCompleted,
    calibratorPhaseFailed,
};

enum CalibratorSinCosEncoderMotionPhase : uint8_t
{
    calibratorSinCosEncoderMotionStopped = 0,
    calibratorSinCosEncoderMotionAccelerating,
    calibratorSinCosEncoderMotionCruising,
    calibratorSinCosEncoderMotionDecelerating,
};

struct CalibratorPhaseCurrentCalibrationStatus
{
    uint8_t activeState = 0;
    uint8_t polePairs = 0;
    uint8_t electricAngleReductionRatio = 0;
    uint16_t lastEncoderQ16 = 0;
    int32_t encoderAccumulatedQ16 = 0;
    int32_t encoderDeltaQ16 = 0;

    uint16_t sampleCount = 0;
    float busVoltageSum = 0.0f;
    float currentASum = 0.0f;
    float currentBSum = 0.0f;
    float currentCSum = 0.0f;

    /* State order: AH, CL, BH, AL, CH, BL. */
    float stateMeasuredBusVoltage[6] = {0.0f};
    float stateEffectiveVoltage[6] = {0.0f};
    float stateCurrentA[6] = {0.0f};
    float stateCurrentB[6] = {0.0f};
    float stateCurrentC[6] = {0.0f};
    uint16_t stateEncoderQ16[6] = {0};
    int32_t stateEncoderAccumulatedQ16[6] = {0};

    uint8_t phaseAdcIndex[3] = {0};
    bool phaseCurrentSign[3] = {false};
    float currentGainRatioQ = 1.0f;

    float minimumMeasuredBusVoltage = 0.0f;
    float estimatedElectricAngleReductionRatio = 0.0f;
    bool encoderDirectionValid = false;
    bool electricAngleReductionRatioValid = false;
    bool supplyVoltageValid = false;
};

struct CalibratorSinCosEncoderStatus
{
    bool roughCalibrationApplied = false;
    uint8_t motionPhase = calibratorSinCosEncoderMotionStopped;
    uint32_t motionTick = 0;
    uint32_t targetEncoderDeltaQ16 = 0;
    uint16_t lastEncoderQ16 = 0;
    float commandedRotorVelocity = 0.0f;
    int32_t cruiseEncoderDeltaQ16 = 0;

    uint16_t lastRawA = 0;
    uint16_t lastRawB = 0;
    float lastCalibratedA = 0.0f;
    float lastCalibratedB = 0.0f;

    float roughRawAMax = 0.0f;
    float roughRawAMin = 0.0f;
    float roughRawBMax = 0.0f;
    float roughRawBMin = 0.0f;
    float roughAAmplitude = 0.0f;
    float roughBAmplitude = 0.0f;
    float roughAOffset = 0.0f;
    float roughBOffset = 0.0f;
    float roughAGain = 0.0f;
    float roughBGain = 0.0f;

    /* Arc-length weighted moments and covariance of the residual trajectory. */
    uint32_t sampleCount = 0;
    float arcLength = 0.0f;
    float weightedSumA = 0.0f;
    float weightedSumB = 0.0f;
    float weightedSumAA = 0.0f;
    float weightedSumAB = 0.0f;
    float weightedSumBB = 0.0f;
    float previousA = 0.0f;
    float previousB = 0.0f;
    bool hasPreviousSample = false;

    float meanA = 0.0f;
    float meanB = 0.0f;
    float covarianceAA = 0.0f;
    float covarianceAB = 0.0f;
    float covarianceBB = 0.0f;
    float covarianceLambdaMax = 0.0f;
    float covarianceLambdaMin = 0.0f;
    float residualAxisRatio = 0.0f;
    float residualInverseGain[4] =
        {1.0f, 0.0f, 0.0f, 1.0f};
};

struct CalibratorEncoderCompensationStatus
{
    bool electricAngleZeroCalibrated = false;
    bool compensationTableCalibrated = false;
    uint8_t motionPhase = calibratorSinCosEncoderMotionStopped;
    uint8_t calibrationPass = 0; /* 0: forward, 1: reverse */
    uint32_t motionTick = 0;
    uint32_t sampleCount = 0;

    int32_t openLoopAngleQ16 = 0;
    int32_t measureStartQ16 = 0;
    int32_t measureEndQ16 = 0;
    int32_t preRollTargetQ16 = 0;
    float commandedRotorVelocity = 0.0f;
    float targetRotorVelocity = 0.0f;

    uint16_t electricAngleBeforeZeroQ16 = 0;
    uint16_t electricAngleAfterZeroQ16 = 0;
    uint16_t appliedElectricAngleZeroOffsetQ16 = 0;
    uint16_t electricAngleSampleCount = 0;
    uint16_t electricAngleReferenceQ16 = 0;
    int32_t electricAngleDeltaSumQ16 = 0;

    uint16_t forwardSampleCount[64] = {0};
    uint16_t reverseSampleCount[64] = {0};
    int32_t forwardErrorSumQ16[64] = {0};
    int32_t reverseErrorSumQ16[64] = {0};
    int16_t combinedTableQ16[64] = {0};
};

struct CalibratorStatus
{
    CalibratorRunState runState = calibratorRunStateIdle;
    CalibratorFailureReason failureReason = calibratorFailureNone;
    uint8_t phase = calibratorPhaseIdle;
    int32_t currentAngle = 0;       /* Q16 electrical angle */
    float currentVoltage = 0.0f;

    CalibratorPhaseCurrentCalibrationStatus phaseCurrentCalibration;
    CalibratorSinCosEncoderStatus sinCosEncoder;
    CalibratorEncoderCompensationStatus encoderCompensation;
};

struct CalibrationResult
{
    /* Applied to the ADC calibration data. */
    float adcGainCorrectionA = 1.0f;
    float adcGainCorrectionB = 1.0f;

    /* Phase resistance used by FOC, including MOSFET on-resistance. */
    float estimatedEffectivePhaseResistance[3] = {0.0f};
    float estimatedMotorResistance = 0.0f;
    float phaseResistanceInconsistency = 0.0f;

    int8_t estimatedEncoderDirection = 0;
    uint16_t encoderZeroOffsetQ16 = 0;
    float estimatedElectricAngleReductionRatio = 0.0f;
    float minimumMeasuredBusVoltage = 0.0f;

    /* Final calibration data applied to SinCosEncoder. */
    bool sinCosEncoderCalibrated = false;
    float sinCosEncoderRawAOffset = 0.0f;
    float sinCosEncoderRawBOffset = 0.0f;
    float sinCosEncoderInverseGain[4] =
        {1.0f, 0.0f, 0.0f, 1.0f};

    /* Residual ellipse quality after the rough and precise calibration. */
    float sinCosEncoderResidualAxisRatio = 0.0f;

    /* Final encoder-period Fourier compensation applied to Encoder. */
    bool encoderCompensationCalibrated = false;
    int16_t encoderCompensationTableQ16[64] = {0};
};

struct CalibratorConfig
{
    Motor::MotorFeedbackSnapshot* feedback = nullptr;
    Motor::MotorControlSnapshot* control = nullptr;
    Sensor::ADC::ADCCalibrationData* adcCalibrationData = nullptr;
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder = nullptr;
    Sensor::Encoder* encoder = nullptr;
    MotionController::MotionController* motionController = nullptr;

    /* Motor electrical pole pairs. */
    uint8_t polePairs = 0;
    /* Electrical cycles per encoder period. */
    uint8_t electricAngleReductionRatio = 0;
    /* Output-shaft rotations per encoder rotation. */
    float shaftReductionRatio = 1.0f;
    /* Open-loop Ud used for alignment and calibration rotation. */
    float alignVoltage = 0.0f;
    /* Stronger Ud used to establish the post-matrix electrical-angle zero. */
    float encoderOffsetCalibrationAlignVoltage = 0.0f;
};

extern CalibratorStatus calibratorStatus;
extern CalibrationResult calibratorResult;

/*
 * Bind to one motor and run one complete calibration. Calling start() again
 * with another motor's snapshots rebinds the calibrator. Sin/cos encoder
 * calibration only runs when ENABLE_SINCOS_ENCODER_CALIBRATION is enabled;
 * sinCosEncoder is mandatory in that configuration.
 */
bool start(const CalibratorConfig& config);
} // namespace Control::Calibrator
