/**
 * @file Calibrator.cpp
 * @brief Blocking, binding-configurable motor calibration implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "Calibrator.hpp"

#include <math.h>

#include "Config.hpp"
#include "Math.hpp"
#include "PlatformDelay.hpp"

/**
 * ADC 电流增益使用标称值作为先验, 再通过六个开关状态修正 A/B 两路相对增益.
 * 校准流程:
 *  1. 校准 ADC 零偏.
 *      1.1 实施步骤: 关闭 MOS 情况下读取 ADC 的值.
 *  2. 依次施加 AH/CL/BH/AL/CH/BL 六种状态, 计算两路增益修正系数和三相有效电阻.
 *  3. 校准 TIM CH 与电流 ADC 的对应关系.
 *
 *  4. 校准编码器零点.
 *      4.1 实施步骤: 施加某相位的固定电压, 读取编码器的值, 记录为零点位置.
 *
 *  5. 校准编码器误差.
 *      5.1 实施步骤: 施加极对数个数的不同相位电压(目的是排除齿槽效应影响), 读取编码器的值, 记录误差.
 *      5.2 (可选的)旋转反向进行上述步骤
 *
 *  6. 校准电机参数
 *      5.1 实施步骤: 给定固定 Uq, 记录旋转速度, 计算 KV.
 */

namespace Control::Calibrator
{
CalibratorStatus calibratorStatus = {};
CalibrationResult calibratorResult = {};

static CalibratorConfig calibratorConfig;
static MotionController::MotionControllerInput calibratorMotionControllerInput;

#if ENABLE_CURRENT_SENSE_CALIBRATION
constexpr uint16_t calibratorCurrentCalibrationTransitionTicks = 200;
constexpr uint16_t calibratorCurrentCalibrationSettleTicks = 100;
constexpr uint16_t calibratorCurrentCalibrationSampleTicks = 200;
constexpr int32_t calibratorCurrentCalibrationAngleStep = (65536 + 3) / 6;
#endif
constexpr uint32_t calibratorMotorReadyTimeoutMs = 5000;
constexpr uint32_t calibratorControlAckTimeoutMs = 20;
constexpr uint32_t calibratorFeedbackTimeoutMs = 20;
constexpr float calibratorSinCosEncoderFeedbackPeriod = 0.001f;
#if ENABLE_SINCOS_ENCODER_CALIBRATION
constexpr uint8_t calibratorSinCosEncoderRoughRotorRevolutions = 1;
constexpr uint8_t calibratorSinCosEncoderRotorRevolutions = 4;
constexpr uint8_t calibratorSinCosEncoderRotorRevolutionCount =
    calibratorSinCosEncoderRotorRevolutions * 2;
constexpr float calibratorSinCosEncoderTargetRotorVelocity = TWO_PI * 2.0f;
constexpr float calibratorSinCosEncoderAcceleration = TWO_PI * 4.0f;
constexpr uint32_t calibratorSinCosEncoderPassTimeoutTicks = 30000;
constexpr uint16_t calibratorSinCosEncoderSettleTicks = 200;
constexpr uint16_t calibratorEncoderZeroSettleTicks = 200;
constexpr uint16_t calibratorEncoderZeroAverageSamples = 500;
constexpr uint16_t calibratorEncoderZeroMaxAverageErrorQ16 =
    65536U * 5U / 360U;
#endif
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
constexpr uint16_t calibratorEncoderCompensationSettleTicks = 100;
constexpr uint32_t calibratorEncoderCompensationTimeoutTicks = 30000;
constexpr float calibratorEncoderCompensationRotorVelocity =
    TWO_PI * 0.25f;
constexpr float calibratorEncoderCompensationAcceleration =
    TWO_PI * 0.5f;
constexpr float calibratorEncoderCompensationPreRollRotorRevolutions =
    0.25f;
#endif

#if ENABLE_CURRENT_SENSE_CALIBRATION
enum PhaseCurrentCalibrationStateIndex : uint8_t
{
    calibratorCurrentCalibrationStateAH = 0,
    calibratorCurrentCalibrationStateCL,
    calibratorCurrentCalibrationStateBH,
    calibratorCurrentCalibrationStateAL,
    calibratorCurrentCalibrationStateCH,
    calibratorCurrentCalibrationStateBL,
};
#endif

static Motor::CalibratorFeedbackSnapshot calibratorFeedback = {};
static uint32_t lastCalibratorFeedbackSequence = 0U;

static bool waitForMotorReady();
static bool waitForNextFeedback();
static bool publishControl();
#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static bool disableEncoderCompensation(Sensor::Encoder* encoder);
#endif
static bool enterCurrentTorqueClosedLoop();
#if ENABLE_CURRENT_SENSE_CALIBRATION
static float getPhaseCurrentCalibrationVoltage();
#endif
#if ENABLE_SINCOS_ENCODER_CALIBRATION
static uint32_t getEncoderDeltaQ16ForRotorRevolutions(
    uint8_t rotorRevolutions);
#endif
#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static float getOpenLoopVelocityForRotorVelocity(float rotorVelocity);
#endif
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
static int32_t getOpenLoopDeltaQ16ForRotorRevolutions(
    float rotorRevolutions);
#endif
static void updateRawEncoderAccumulation();
#if (ENABLE_CURRENT_SENSE_CALIBRATION || \
     ENABLE_SINCOS_ENCODER_CALIBRATION)
static bool moveOpenLoopTo(int32_t angle, float voltage, uint16_t durationMs);
#endif
#if (ENABLE_CURRENT_SENSE_CALIBRATION || \
     ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static bool delayFeedbackTicks(uint16_t ticks);
#endif
#if ENABLE_CURRENT_SENSE_CALIBRATION
static bool measurePhaseCurrentCalibrationState(
    uint8_t stateIndex, int32_t angle);
static bool runPhaseCurrentCalibration(int32_t startAngleQ16);
#endif
#if (ENABLE_CURRENT_SENSE_CALIBRATION && \
     ENABLE_PRE_CALIBRATION_HARDWARE_CHECKS)
static CalibratorFailureReason validateCalibrationPrerequisites();
#endif
#if ENABLE_SINCOS_ENCODER_CALIBRATION
enum class SinCosSamplingMode : uint8_t
{
    RoughExtrema,
    CalibratedMoments,
};

static bool runSinCosEncoderRoughCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool applyRoughSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool runSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool runSinCosEncoderMotion(
    bool reverse,
    uint8_t revolutions,
    SinCosSamplingMode samplingMode,
    const Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool measureSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool applySinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder);
static bool measureAverageElectricAngleQ16(uint16_t& averageQ16);
static CalibratorFailureReason calibrateEncoderElectricAngleZero();
#endif
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
static bool calibrateEncoderCompensationTable();
static bool runEncoderCompensationMotion(
    bool reverse,
    int32_t targetOpenLoopAngleQ16,
    bool sampleCalibrationError);
static void accumulateEncoderCompensationSample(bool reverse);
#endif

#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static bool disableEncoderCompensation(Sensor::Encoder* encoder)
{
    if(encoder == nullptr)
        return false;

    Sensor::EncoderConfig encoderConfig = encoder->getConfig();
    encoderConfig.enableCompensation = false;
    return encoder->setConfig(encoderConfig);
}
#endif

bool start(const CalibratorConfig& config)
{
    calibratorStatus = CalibratorStatus{};
    calibratorResult = CalibrationResult{};

    if(config.feedback == nullptr || config.control == nullptr ||
       config.adc == nullptr ||
       config.encoder == nullptr ||
       config.motionController == nullptr ||
       config.polePairs == 0 ||
       config.electricAngleReductionRatio == 0 ||
       config.shaftReductionRatio <= 0.0f ||
       config.alignVoltage <= 0.0f)
    {
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
        if(config.encoder != nullptr)
            disableEncoderCompensation(config.encoder);
#endif
        calibratorStatus.runState = calibratorRunStateFailed;
        calibratorStatus.failureReason = calibratorFailureInvalidConfig;
        calibratorStatus.phase = calibratorPhaseFailed;
        return false;
    }

#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
    if(config.encoderOffsetCalibrationAlignVoltage <= config.alignVoltage)
    {
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
        disableEncoderCompensation(config.encoder);
#endif
        calibratorStatus.runState = calibratorRunStateFailed;
        calibratorStatus.failureReason = calibratorFailureInvalidConfig;
        calibratorStatus.phase = calibratorPhaseFailed;
        return false;
    }
#endif
#if ENABLE_SINCOS_ENCODER_CALIBRATION
    if(config.sinCosEncoder == nullptr)
    {
#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
        disableEncoderCompensation(config.encoder);
#endif
        calibratorStatus.runState = calibratorRunStateFailed;
        calibratorStatus.failureReason = calibratorFailureInvalidConfig;
        calibratorStatus.phase = calibratorPhaseFailed;
        return false;
    }
#endif

    calibratorConfig = config;
    calibratorStatus.runState = calibratorRunStateCalibrating;

    auto fail = [](CalibratorFailureReason reason)
    {
        calibratorStatus.runState = calibratorRunStateFailed;
        calibratorStatus.failureReason = reason;
        calibratorStatus.phase = calibratorPhaseFailed;
        calibratorConfig.control->motionControllerInput =
            MotionController::MotionControllerInput{
                .motionControlMode = MotionController::MotionControlMode::OpenLoopVoltageControl
            };
        calibratorConfig.control->pending = true;
        return false;
    };

#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
    /* The prerequisite check must observe the user-provided encoder baseline. */
    if(!disableEncoderCompensation(calibratorConfig.encoder))
        return fail(calibratorFailureInvalidConfig);
#endif

    calibratorStatus.phase = calibratorPhaseWaitingForMotorReady;
    if(!waitForMotorReady())
        return fail(calibratorFailureMotorNotReady);

    CalibratorPhaseCurrentCalibrationStatus& phaseCurrentCalibration =
        calibratorStatus.phaseCurrentCalibration;
    phaseCurrentCalibration.lastEncoderQ16 =
        calibratorFeedback.Q16_rawEncoder;
    phaseCurrentCalibration.encoderAccumulatedQ16 =
        phaseCurrentCalibration.lastEncoderQ16;

    phaseCurrentCalibration.polePairs = calibratorConfig.polePairs;
    phaseCurrentCalibration.electricAngleReductionRatio =
        calibratorConfig.electricAngleReductionRatio;

#if ENABLE_CURRENT_SENSE_CALIBRATION
    calibratorStatus.phase = calibratorPhaseCurrentCalibration;
    if(!runPhaseCurrentCalibration(calibratorStatus.currentAngle))
        return fail(calibratorFailurePhaseCurrentCalibration);

#if ENABLE_PRE_CALIBRATION_HARDWARE_CHECKS
    const CalibratorFailureReason prerequisiteFailure =
        validateCalibrationPrerequisites();
    if(prerequisiteFailure != calibratorFailureNone)
        return fail(prerequisiteFailure);
#endif

    Sensor::ADC::ADCCalibrationData adcCalibrationData =
        calibratorConfig.adc->getConfig();
    adcCalibrationData.IAGain *= calibratorResult.adcGainCorrectionA;
    adcCalibrationData.IBGain *= calibratorResult.adcGainCorrectionB;
    if(!calibratorConfig.adc->setConfig(adcCalibrationData))
        return fail(calibratorFailurePhaseCurrentCalibration);

    MotionController::MotionControllerConfig motionControllerConfig =
        calibratorConfig.motionController->getConfig();
    motionControllerConfig.focConfig.phaseResistance =
        calibratorResult.estimatedMotorResistance;
    if(!calibratorConfig.motionController->setConfig(
           motionControllerConfig))
        return fail(calibratorFailureFinalControlMode);

    if(!moveOpenLoopTo(calibratorStatus.currentAngle, 0.0f, 200))
        return fail(calibratorFailurePhaseCurrentCalibration);
#endif

#if ENABLE_SINCOS_ENCODER_CALIBRATION
    calibratorStatus.phase = calibratorPhaseSinCosEncoderRoughCalibration;
    if(!runSinCosEncoderRoughCalibration(calibratorConfig.sinCosEncoder))
        return fail(calibratorFailureSinCosRoughCalibration);
    calibratorStatus.phase = calibratorPhaseSinCosEncoderCalibration;
    if(!runSinCosEncoderCalibration(calibratorConfig.sinCosEncoder))
        return fail(calibratorFailureSinCosPreciseCalibration);

    calibratorStatus.phase = calibratorPhaseEncoderZeroCalibration;
    const CalibratorFailureReason encoderZeroFailure =
        calibrateEncoderElectricAngleZero();
    if(encoderZeroFailure != calibratorFailureNone)
        return fail(encoderZeroFailure);
#endif

#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
    calibratorStatus.phase = calibratorPhaseEncoderCompensationCalibration;
    if(!calibrateEncoderCompensationTable())
        return fail(calibratorFailureEncoderCompensationCalibration);
#endif

    if(!enterCurrentTorqueClosedLoop())
        return fail(calibratorFailureFinalControlMode);

    calibratorStatus.runState = calibratorRunStateSucceeded;
    calibratorStatus.failureReason = calibratorFailureNone;
    calibratorStatus.phase = calibratorPhaseCompleted;
    return true;
}

static bool waitForMotorReady()
{
    for(uint32_t elapsed = 0;
        elapsed < calibratorMotorReadyTimeoutMs;
        elapsed++)
    {
        const Motor::CalibratorFeedbackSnapshot feedback =
            calibratorConfig.feedback->getCalibratorFeedbackSnapshot();
        if(feedback.motorReady)
        {
            calibratorFeedback = feedback;
            lastCalibratorFeedbackSequence = feedback.sequence;
            return true;
        }
        HAL::PlatformDelay::milliseconds(1);
    }
    return false;
}

static bool publishControl()
{
    if(calibratorConfig.control == nullptr ||
       calibratorConfig.feedback == nullptr)
        return false;

    if(!calibratorConfig.feedback
            ->getCalibratorFeedbackSnapshot()
            .motorReady)
        return false;

    for(uint32_t elapsed = 0;
        elapsed < calibratorControlAckTimeoutMs &&
        calibratorConfig.control->pending;
        elapsed++)
    {
        if(!calibratorConfig.feedback
                ->getCalibratorFeedbackSnapshot()
                .motorReady)
            return false;
        HAL::PlatformDelay::milliseconds(1);
    }
    if(calibratorConfig.control->pending)
        return false;

    calibratorConfig.control->motionControllerInput =
        calibratorMotionControllerInput;
    calibratorConfig.control->pending = true;
    return true;
}

static bool enterCurrentTorqueClosedLoop()
{
    calibratorMotionControllerInput = {};
    calibratorMotionControllerInput.motionControlMode =
        MotionController::MotionControlMode::TorqueControl;
    calibratorMotionControllerInput.torqueControlMode =
        MotionController::TorqueControlMode::CurrentTorqueControl;
    calibratorMotionControllerInput.targetId = 0.0f;
    calibratorMotionControllerInput.targetIq = 0.0f;

    if(!publishControl())
        return false;
    return waitForNextFeedback();
}

static bool waitForNextFeedback()
{
    if(calibratorConfig.feedback == nullptr)
        return false;

    Motor::CalibratorFeedbackSnapshot feedback;
    uint32_t elapsed = 0;
    for(; elapsed < calibratorFeedbackTimeoutMs; elapsed++)
    {
        feedback =
            calibratorConfig.feedback->getCalibratorFeedbackSnapshot();
        if(!feedback.motorReady)
        {
            calibratorFeedback = feedback;
            lastCalibratorFeedbackSequence = feedback.sequence;
            return false;
        }
        if(feedback.sequence != lastCalibratorFeedbackSequence)
            break;
        HAL::PlatformDelay::milliseconds(1);
    }
    if(elapsed >= calibratorFeedbackTimeoutMs)
        return false;

    calibratorFeedback = feedback;
    lastCalibratorFeedbackSequence = feedback.sequence;

    updateRawEncoderAccumulation();
    return true;
}

#if ENABLE_CURRENT_SENSE_CALIBRATION
static float getPhaseCurrentCalibrationVoltage()
{
    return calibratorConfig.alignVoltage * 2.0f / SQRT3;
}
#endif

#if ENABLE_SINCOS_ENCODER_CALIBRATION
static uint32_t getEncoderDeltaQ16ForRotorRevolutions(
    uint8_t rotorRevolutions)
{
    /*
     * One rotor revolution is polePairs electrical revolutions. One encoder
     * revolution contains electricAngleReductionRatio electrical revolutions.
     */
    const uint32_t numerator =
        static_cast<uint32_t>(rotorRevolutions) *
        calibratorConfig.polePairs * 65536U;
    const uint32_t denominator =
        calibratorConfig.electricAngleReductionRatio;
    const uint32_t rounded =
        (numerator + denominator / 2U) / denominator;
    return static_cast<uint32_t>(rounded);
}
#endif

#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static float getOpenLoopVelocityForRotorVelocity(float rotorVelocity)
{
    /* SpeedToOpenLoopVoltageControl expects output-shaft velocity. */
    return rotorVelocity * calibratorConfig.polePairs /
           calibratorConfig.electricAngleReductionRatio *
           calibratorConfig.shaftReductionRatio;
}
#endif

#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
static int32_t getOpenLoopDeltaQ16ForRotorRevolutions(
    float rotorRevolutions)
{
    return static_cast<int32_t>(
        rotorRevolutions * calibratorConfig.polePairs * 65536.0f);
}
#endif

static void updateRawEncoderAccumulation()
{
    CalibratorPhaseCurrentCalibrationStatus& phaseCurrentCalibration =
        calibratorStatus.phaseCurrentCalibration;
    phaseCurrentCalibration.encoderAccumulatedQ16 += static_cast<int16_t>(
        calibratorFeedback.Q16_rawEncoder -
        phaseCurrentCalibration.lastEncoderQ16);
    phaseCurrentCalibration.lastEncoderQ16 =
        calibratorFeedback.Q16_rawEncoder;
}

#if (ENABLE_CURRENT_SENSE_CALIBRATION || \
     ENABLE_SINCOS_ENCODER_CALIBRATION)
static bool moveOpenLoopTo(int32_t angle, float voltage, uint16_t durationMs)
{
    const int32_t startAngle = calibratorStatus.currentAngle;
    const float startVoltage = calibratorStatus.currentVoltage;

    calibratorMotionControllerInput.motionControlMode =
        MotionController::MotionControlMode::OpenLoopVoltageControl;
    calibratorMotionControllerInput.targetUq = 0.0f;
    calibratorMotionControllerInput.targetUd = voltage;

    if(durationMs == 0)
    {
        calibratorMotionControllerInput.targetElectricAngleQ16 =
            static_cast<uint16_t>(angle);
        if(!publishControl())
            return false;
        calibratorStatus.currentAngle = angle;
        calibratorStatus.currentVoltage = voltage;
        return waitForNextFeedback();
    }

    for(uint16_t elapsed = 1; elapsed <= durationMs; elapsed++)
    {
        const float ratio = static_cast<float>(elapsed) / durationMs;
        const int32_t nextAngle = startAngle +
            static_cast<int32_t>((angle - startAngle) * ratio);
        const float nextVoltage = startVoltage + (voltage - startVoltage) * ratio;

        calibratorMotionControllerInput.targetElectricAngleQ16 =
            static_cast<uint16_t>(nextAngle);
        calibratorMotionControllerInput.targetUd = nextVoltage;
        if(!publishControl())
            return false;

        if(!waitForNextFeedback())
            return false;

        calibratorStatus.currentAngle = nextAngle;
        calibratorStatus.currentVoltage = nextVoltage;
    }

    calibratorStatus.currentAngle = angle;
    calibratorStatus.currentVoltage = voltage;
    return true;
}
#endif

#if (ENABLE_CURRENT_SENSE_CALIBRATION || \
     ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
static bool delayFeedbackTicks(uint16_t ticks)
{
    for(uint16_t elapsed = 0; elapsed < ticks; elapsed++)
    {
        if(!waitForNextFeedback())
            return false;
    }
    return true;
}
#endif

#if ENABLE_CURRENT_SENSE_CALIBRATION
static bool measurePhaseCurrentCalibrationState(
    uint8_t stateIndex, int32_t angle)
{
    if(stateIndex >= 6)
        return false;

    const float phaseCurrentCalibrationVoltage =
        getPhaseCurrentCalibrationVoltage();
    if(!moveOpenLoopTo(angle, phaseCurrentCalibrationVoltage,
                       calibratorCurrentCalibrationTransitionTicks))
        return false;

    CalibratorPhaseCurrentCalibrationStatus& calibration =
        calibratorStatus.phaseCurrentCalibration;
    calibration.activeState = stateIndex;
    calibration.sampleCount = 0;
    calibration.busVoltageSum = 0.0f;
    calibration.currentASum = 0.0f;
    calibration.currentBSum = 0.0f;
    calibration.currentCSum = 0.0f;

    if(!delayFeedbackTicks(calibratorCurrentCalibrationSettleTicks))
        return false;

    for(uint16_t sample = 0;
        sample < calibratorCurrentCalibrationSampleTicks;
        sample++)
    {
        if(!waitForNextFeedback())
            return false;

        calibration.sampleCount++;
        calibration.busVoltageSum += calibratorFeedback.measuredVbus;
        calibration.currentASum += calibratorFeedback.measuredIA;
        calibration.currentBSum += calibratorFeedback.measuredIB;
        calibration.currentCSum += calibratorFeedback.measuredIC;
    }

    const float inverseSampleCount =
        1.0f / static_cast<float>(calibration.sampleCount);
    calibration.stateMeasuredBusVoltage[stateIndex] =
        calibration.busVoltageSum * inverseSampleCount;
    calibration.stateCurrentA[stateIndex] =
        calibration.currentASum * inverseSampleCount;
    calibration.stateCurrentB[stateIndex] =
        calibration.currentBSum * inverseSampleCount;
    calibration.stateCurrentC[stateIndex] =
        calibration.currentCSum * inverseSampleCount;

    if(calibration.stateMeasuredBusVoltage[stateIndex] <=
       phaseCurrentCalibrationVoltage)
        return false;

    calibration.stateEffectiveVoltage[stateIndex] =
        phaseCurrentCalibrationVoltage * SQRT3_OVER_2;
    calibration.stateEncoderQ16[stateIndex] =
        calibratorFeedback.Q16_rawEncoder;
    calibration.stateEncoderAccumulatedQ16[stateIndex] =
        calibration.encoderAccumulatedQ16;
    return true;
}

static bool runPhaseCurrentCalibration(int32_t startAngleQ16)
{
    CalibratorPhaseCurrentCalibrationStatus& calibration =
        calibratorStatus.phaseCurrentCalibration;

    for(uint8_t stateIndex = calibratorCurrentCalibrationStateAH;
        stateIndex <= calibratorCurrentCalibrationStateBL; stateIndex++)
    {
        const int32_t angle =
            startAngleQ16 + stateIndex * calibratorCurrentCalibrationAngleStep;
        if(!measurePhaseCurrentCalibrationState(stateIndex, angle))
            return false;
    }

    /* Finish the final 60 degrees so the voltage vector completes one full turn. */
    if(!moveOpenLoopTo(
           startAngleQ16 + 6 * calibratorCurrentCalibrationAngleStep,
           getPhaseCurrentCalibrationVoltage(),
           calibratorCurrentCalibrationTransitionTicks))
        return false;

    /* Use AH/BH/CH to validate the phase-to-ADC mapping and current direction. */
    constexpr uint8_t phaseUpperStates[3] = {
        calibratorCurrentCalibrationStateAH,
        calibratorCurrentCalibrationStateBH,
        calibratorCurrentCalibrationStateCH,
    };
    constexpr float minimumDominantCurrent = 1e-4f;
    for(uint8_t phase = 0; phase < 3; phase++)
    {
        const uint8_t stateIndex = phaseUpperStates[phase];
        const float phaseCurrents[3] = {
            calibration.stateCurrentA[stateIndex],
            calibration.stateCurrentB[stateIndex],
            calibration.stateCurrentC[stateIndex],
        };

        float maxAbsoluteCurrent = FABS(phaseCurrents[0]);
        calibration.phaseAdcIndex[phase] = 0;
        for(uint8_t adcIndex = 1; adcIndex < 3; adcIndex++)
        {
            const float current = FABS(phaseCurrents[adcIndex]);
            if(current > maxAbsoluteCurrent)
            {
                maxAbsoluteCurrent = current;
                calibration.phaseAdcIndex[phase] = adcIndex;
            }
        }

        calibration.phaseCurrentSign[phase] =
            phaseCurrents[calibration.phaseAdcIndex[phase]] > 0.0f;
        if(maxAbsoluteCurrent < minimumDominantCurrent ||
           calibration.phaseAdcIndex[phase] != phase ||
           calibration.phaseCurrentSign[phase] == false)
            return false;
    }

    for(uint8_t stateIndex = calibratorCurrentCalibrationStateAH;
        stateIndex <= calibratorCurrentCalibrationStateBL; stateIndex++)
    {
        if(calibration.stateEffectiveVoltage[stateIndex] <= 0.0f)
            return false;
    }

    const float yAAH = 0.5f *
        (FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateAH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateAH] +
         FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateAL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateAL]);
    const float yBAH = 0.5f *
        (FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateAH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateAH] +
         FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateAL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateAL]);
    const float yABH = 0.5f *
        (FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateBH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateBH] +
         FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateBL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateBL]);
    const float yBBH = 0.5f *
        (FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateBH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateBH] +
         FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateBL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateBL]);
    const float yACH = 0.5f *
        (FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateCH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateCH] +
         FABS(calibration.stateCurrentA[
                  calibratorCurrentCalibrationStateCL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateCL]);
    const float yBCH = 0.5f *
        (FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateCH]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateCH] +
         FABS(calibration.stateCurrentB[
                  calibratorCurrentCalibrationStateCL]) /
             calibration.stateEffectiveVoltage[
                 calibratorCurrentCalibrationStateCL]);

    constexpr float minimumConductance = 1e-6f;
    if(yAAH < minimumConductance || yBAH < minimumConductance ||
       yABH < minimumConductance || yBBH < minimumConductance ||
       yACH < minimumConductance || yBCH < minimumConductance)
        return false;

    const float a = yBAH / yBCH;
    const float b = a * yACH / yABH;
    const float q = yABH / yBAH;
    if(a <= 0.0f || b <= 0.0f || q <= 0.0f)
        return false;

#if USE_FAST_INV_SQRT
    const float inverseSqrtQ = fastInvSquareRoot(q);
    const float correctionA = inverseSqrtQ;
    const float correctionB = q * inverseSqrtQ;
#else
    const float sqrtQ = sqrtf(q);
    const float correctionA = 1.0f / sqrtQ;
    const float correctionB = sqrtQ;
#endif
    const float p0 = a + b + a * b;
    const float zA = (a + b) / (p0 * correctionA * yAAH);
    const float zB = b * zA;
    const float zC = a * zA;
    if(p0 <= 0.0f || zA <= 0.0f)
        return false;

    calibration.currentGainRatioQ = q;
    calibratorResult.adcGainCorrectionA = correctionA;
    calibratorResult.adcGainCorrectionB = correctionB;
    calibratorResult.estimatedEffectivePhaseResistance[0] = zA;
    calibratorResult.estimatedEffectivePhaseResistance[1] = zB;
    calibratorResult.estimatedEffectivePhaseResistance[2] = zC;

    calibratorResult.estimatedMotorResistance = (zA + zB + zC) / 3.0f;

    if(calibratorResult.estimatedMotorResistance > 0.0f)
    {
        calibratorResult.phaseResistanceInconsistency =
            (FABS(zA - calibratorResult.estimatedMotorResistance) +
             FABS(zB - calibratorResult.estimatedMotorResistance) +
             FABS(zC - calibratorResult.estimatedMotorResistance)) /
            calibratorResult.estimatedMotorResistance / 3.0f;
    }

    /* AH is at 0 degrees and CH is at 240 degrees in the continuous scan. */
    constexpr float AHToCHElectricalAngleQ16 = 2.0f * 65536.0f / 3.0f;
    const int32_t encoderDelta =
        calibration.stateEncoderAccumulatedQ16[
            calibratorCurrentCalibrationStateCH] -
        calibration.stateEncoderAccumulatedQ16[
            calibratorCurrentCalibrationStateAH];
    calibration.encoderDeltaQ16 = encoderDelta;

    const int8_t rawEncoderDirection =
        encoderDelta > 0 ? 1 : (encoderDelta < 0 ? -1 : 0);
    const int8_t configuredEncoderDirection =
        calibratorConfig.encoder->getConfig().electricAngleDirectionReverse
            ? -1
            : 1;
    calibratorResult.estimatedEncoderDirection =
        rawEncoderDirection * configuredEncoderDirection;
    if(encoderDelta != 0)
    {
        calibratorResult.estimatedElectricAngleReductionRatio =
            AHToCHElectricalAngleQ16 / FABS(static_cast<float>(encoderDelta));
    }

    calibratorResult.encoderZeroOffsetQ16 = static_cast<uint16_t>(
        static_cast<int32_t>(
            calibration.stateEncoderQ16[
                calibratorCurrentCalibrationStateAH]) *
        configuredEncoderDirection *
        calibration.electricAngleReductionRatio);

    return true;
}
#endif

#if (ENABLE_CURRENT_SENSE_CALIBRATION && \
     ENABLE_PRE_CALIBRATION_HARDWARE_CHECKS)
static CalibratorFailureReason validateCalibrationPrerequisites()
{
    CalibratorPhaseCurrentCalibrationStatus& calibration =
        calibratorStatus.phaseCurrentCalibration;

    calibration.encoderDirectionValid =
        calibratorResult.estimatedEncoderDirection == 1;
    if(!calibration.encoderDirectionValid)
        return calibratorFailureEncoderDirectionMismatch;

    calibration.estimatedElectricAngleReductionRatio =
        calibratorResult.estimatedElectricAngleReductionRatio;
    constexpr float minimumRatioTolerance = 1.0f;
    const float ratioTolerance = MAX(
        minimumRatioTolerance,
        calibratorConfig.electricAngleReductionRatio * 0.1f);
    calibration.electricAngleReductionRatioValid =
        calibration.estimatedElectricAngleReductionRatio > 0.0f &&
        FABS(calibration.estimatedElectricAngleReductionRatio -
             calibratorConfig.electricAngleReductionRatio) <=
            ratioTolerance;
    if(!calibration.electricAngleReductionRatioValid)
        return calibratorFailureEstimatedEncoderRatioMismatch;

    float requiredBusVoltage = calibratorConfig.alignVoltage;
#if (ENABLE_SINCOS_ENCODER_CALIBRATION || \
     ENABLE_ENCODER_COMPENSATION_CALIBRATION)
    requiredBusVoltage = MAX(
        requiredBusVoltage,
        calibratorConfig.encoderOffsetCalibrationAlignVoltage);
#endif
    requiredBusVoltage *= 1.05f;

    calibration.minimumMeasuredBusVoltage =
        calibration.stateMeasuredBusVoltage[
            calibratorCurrentCalibrationStateAH];
    for(uint8_t stateIndex = calibratorCurrentCalibrationStateCL;
        stateIndex <= calibratorCurrentCalibrationStateBL;
        stateIndex++)
    {
        calibration.minimumMeasuredBusVoltage = MIN(
            calibration.minimumMeasuredBusVoltage,
            calibration.stateMeasuredBusVoltage[stateIndex]);
    }

    calibratorResult.minimumMeasuredBusVoltage =
        calibration.minimumMeasuredBusVoltage;
    calibration.supplyVoltageValid =
        calibration.minimumMeasuredBusVoltage >= requiredBusVoltage;
    if(!calibration.supplyVoltageValid)
        return calibratorFailureSupplyVoltageTooLow;

    return calibratorFailureNone;
}
#endif

#if ENABLE_SINCOS_ENCODER_CALIBRATION
static bool applyRoughSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& calibration =
        calibratorStatus.sinCosEncoder;
    const float rangeA = calibration.roughRawAMax - calibration.roughRawAMin;
    const float rangeB = calibration.roughRawBMax - calibration.roughRawBMin;
    constexpr float minimumRange = 2.0f;
    if(rangeA < minimumRange || rangeB < minimumRange)
        return false;

    calibration.roughAAmplitude = rangeA * 0.5f;
    calibration.roughBAmplitude = rangeB * 0.5f;
    calibration.roughAOffset =
        (calibration.roughRawAMax + calibration.roughRawAMin) * 0.5f;
    calibration.roughBOffset =
        (calibration.roughRawBMax + calibration.roughRawBMin) * 0.5f;
    calibration.roughAGain = 1.0f / calibration.roughAAmplitude;
    calibration.roughBGain = 1.0f / calibration.roughBAmplitude;

    Sensor::SinCosEncoder::SinCosEncoderCalibrationData calibrationData = {
        .rawAOffset = calibration.roughAOffset,
        .rawBOffset = calibration.roughBOffset,
        .inverseGain = {
            calibration.roughAGain, 0.0f,
            0.0f, calibration.roughBGain,
        },
    };
    if(!sinCosEncoder->setConfig(calibrationData))
        return false;
    calibration.roughCalibrationApplied = true;
    return true;
}

static bool runSinCosEncoderRoughCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& calibration =
        calibratorStatus.sinCosEncoder;
    calibration.roughRawAMin = calibration.roughRawAMax =
        static_cast<float>(sinCosEncoder->getRawA());
    calibration.roughRawBMin = calibration.roughRawBMax =
        static_cast<float>(sinCosEncoder->getRawB());

    if(!runSinCosEncoderMotion(
           false, calibratorSinCosEncoderRoughRotorRevolutions,
           SinCosSamplingMode::RoughExtrema, sinCosEncoder))
        return false;

    return applyRoughSinCosEncoderCalibration(sinCosEncoder);
}

static void accumulateSinCosEncoderSample(
    const Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& calibration =
        calibratorStatus.sinCosEncoder;
    const float sampleA = sinCosEncoder->getCalibratedA();
    const float sampleB = sinCosEncoder->getCalibratedB();
    calibration.sampleCount++;

    if(!calibration.hasPreviousSample)
    {
        calibration.previousA = sampleA;
        calibration.previousB = sampleB;
        calibration.hasPreviousSample = true;
        return;
    }

    const float deltaA =
        sampleA - calibration.previousA;
    const float deltaB =
        sampleB - calibration.previousB;
    const float weight = sqrtf(deltaA * deltaA + deltaB * deltaB);
    constexpr float minimumArcLength = 1e-5f;
    if(weight > minimumArcLength)
    {
        const float midpointA =
            0.5f * (calibration.previousA + sampleA);
        const float midpointB =
            0.5f * (calibration.previousB + sampleB);
        calibration.arcLength += weight;
        calibration.weightedSumA += weight * midpointA;
        calibration.weightedSumB += weight * midpointB;
        calibration.weightedSumAA +=
            weight * midpointA * midpointA;
        calibration.weightedSumAB +=
            weight * midpointA * midpointB;
        calibration.weightedSumBB +=
            weight * midpointB * midpointB;
    }

    calibration.previousA = sampleA;
    calibration.previousB = sampleB;
}

static bool runSinCosEncoderMotion(
    bool reverse,
    uint8_t rotorRevolutions,
    SinCosSamplingMode samplingMode,
    const Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& calibration =
        calibratorStatus.sinCosEncoder;

    calibratorMotionControllerInput = {};
    calibratorMotionControllerInput.motionControlMode =
        MotionController::MotionControlMode::SpeedToOpenLoopVoltageControl;
    calibratorMotionControllerInput.targetUq = 0.0f;
    calibratorMotionControllerInput.targetUd =
        calibratorConfig.alignVoltage;
    calibratorMotionControllerInput.targetVelocity = 0.0f;

    if(!publishControl() || !waitForNextFeedback())
        return false;

    calibration.motionPhase = calibratorSinCosEncoderMotionAccelerating;
    calibration.motionTick = 0;
    calibration.targetEncoderDeltaQ16 =
        getEncoderDeltaQ16ForRotorRevolutions(rotorRevolutions);
    calibration.lastEncoderQ16 = calibratorFeedback.Q16_rawEncoder;
    calibration.cruiseEncoderDeltaQ16 = 0;
    calibration.commandedRotorVelocity = 0.0f;
    bool passCompleted = false;

    for(uint32_t tick = 0;
        tick < calibratorSinCosEncoderPassTimeoutTicks;
        tick++)
    {
        calibration.motionTick = tick;
        float nextRotorVelocity = calibration.commandedRotorVelocity;
        if(calibration.motionPhase ==
           calibratorSinCosEncoderMotionAccelerating)
        {
            nextRotorVelocity = MIN(
                calibration.commandedRotorVelocity +
                    calibratorSinCosEncoderAcceleration *
                        calibratorSinCosEncoderFeedbackPeriod,
                calibratorSinCosEncoderTargetRotorVelocity);
            if(nextRotorVelocity >=
               calibratorSinCosEncoderTargetRotorVelocity)
            {
                nextRotorVelocity =
                    calibratorSinCosEncoderTargetRotorVelocity;
                calibration.motionPhase =
                    calibratorSinCosEncoderMotionCruising;
                calibration.cruiseEncoderDeltaQ16 = 0;
                if(samplingMode == SinCosSamplingMode::CalibratedMoments)
                    calibration.hasPreviousSample = false;
            }
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionCruising)
        {
            nextRotorVelocity =
                calibratorSinCosEncoderTargetRotorVelocity;
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionDecelerating)
        {
            nextRotorVelocity = MAX(
                calibration.commandedRotorVelocity -
                    calibratorSinCosEncoderAcceleration *
                        calibratorSinCosEncoderFeedbackPeriod,
                0.0f);
            if(nextRotorVelocity <= 0.0f)
            {
                nextRotorVelocity = 0.0f;
                calibration.motionPhase =
                    calibratorSinCosEncoderMotionStopped;
            }
        }

        calibration.commandedRotorVelocity = nextRotorVelocity;
        const float commandedOutputVelocity =
            getOpenLoopVelocityForRotorVelocity(
                calibration.commandedRotorVelocity);
        calibratorMotionControllerInput.targetVelocity =
            reverse ? -commandedOutputVelocity : commandedOutputVelocity;

        if(!publishControl() || !waitForNextFeedback())
            return false;

        calibration.lastRawA = sinCosEncoder->getRawA();
        calibration.lastRawB = sinCosEncoder->getRawB();
        calibration.lastCalibratedA = sinCosEncoder->getCalibratedA();
        calibration.lastCalibratedB = sinCosEncoder->getCalibratedB();

        const int16_t rawEncoderDelta = static_cast<int16_t>(
            calibratorFeedback.Q16_rawEncoder - calibration.lastEncoderQ16);
        calibration.lastEncoderQ16 = calibratorFeedback.Q16_rawEncoder;

        if(calibration.motionPhase ==
           calibratorSinCosEncoderMotionCruising)
        {
            calibration.cruiseEncoderDeltaQ16 += rawEncoderDelta;
            if(samplingMode == SinCosSamplingMode::RoughExtrema)
            {
                calibration.roughRawAMin = MIN(
                    calibration.roughRawAMin,
                    static_cast<float>(calibration.lastRawA));
                calibration.roughRawAMax = MAX(
                    calibration.roughRawAMax,
                    static_cast<float>(calibration.lastRawA));
                calibration.roughRawBMin = MIN(
                    calibration.roughRawBMin,
                    static_cast<float>(calibration.lastRawB));
                calibration.roughRawBMax = MAX(
                    calibration.roughRawBMax,
                    static_cast<float>(calibration.lastRawB));
            }
            else if(samplingMode == SinCosSamplingMode::CalibratedMoments)
            {
                accumulateSinCosEncoderSample(sinCosEncoder);
            }

            const uint32_t accumulatedMagnitude = static_cast<uint32_t>(
                calibration.cruiseEncoderDeltaQ16 >= 0
                    ? calibration.cruiseEncoderDeltaQ16
                    : -calibration.cruiseEncoderDeltaQ16);
            if(accumulatedMagnitude >= calibration.targetEncoderDeltaQ16)
            {
                calibration.motionPhase =
                    calibratorSinCosEncoderMotionDecelerating;
            }
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionStopped)
        {
            passCompleted = true;
            break;
        }
    }

    calibratorMotionControllerInput.targetVelocity = 0.0f;
    calibration.commandedRotorVelocity = 0.0f;
    calibration.motionPhase = calibratorSinCosEncoderMotionStopped;
    if(!publishControl() ||
       !delayFeedbackTicks(calibratorSinCosEncoderSettleTicks))
        return false;

    return passCompleted;
}

static bool measureSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& calibration =
        calibratorStatus.sinCosEncoder;
    calibration.sampleCount = 0;
    calibration.arcLength = 0.0f;
    calibration.weightedSumA = 0.0f;
    calibration.weightedSumB = 0.0f;
    calibration.weightedSumAA = 0.0f;
    calibration.weightedSumAB = 0.0f;
    calibration.weightedSumBB = 0.0f;
    calibration.previousA = 0.0f;
    calibration.previousB = 0.0f;
    calibration.hasPreviousSample = false;
    calibration.meanA = 0.0f;
    calibration.meanB = 0.0f;
    calibration.covarianceAA = 0.0f;
    calibration.covarianceAB = 0.0f;
    calibration.covarianceBB = 0.0f;
    calibration.covarianceLambdaMax = 0.0f;
    calibration.covarianceLambdaMin = 0.0f;
    calibration.residualAxisRatio = 0.0f;

    if(!runSinCosEncoderMotion(
           false, calibratorSinCosEncoderRotorRevolutions,
           SinCosSamplingMode::CalibratedMoments,
           sinCosEncoder) ||
       !runSinCosEncoderMotion(
           true, calibratorSinCosEncoderRotorRevolutions,
           SinCosSamplingMode::CalibratedMoments,
           sinCosEncoder))
        return false;

    constexpr uint32_t minimumSampleCount =
        calibratorSinCosEncoderRotorRevolutionCount * 64U;
    if(calibration.sampleCount < minimumSampleCount ||
       calibration.arcLength <= 0.0f)
        return false;

    const float sampleWeight = calibration.arcLength;
    calibration.meanA = calibration.weightedSumA / sampleWeight;
    calibration.meanB = calibration.weightedSumB / sampleWeight;
    calibration.covarianceAA =
        calibration.weightedSumAA / sampleWeight -
        calibration.meanA * calibration.meanA;
    calibration.covarianceBB =
        calibration.weightedSumBB / sampleWeight -
        calibration.meanB * calibration.meanB;
    calibration.covarianceAB =
        calibration.weightedSumAB / sampleWeight -
        calibration.meanA * calibration.meanB;

    const float covarianceTrace =
        calibration.covarianceAA + calibration.covarianceBB;
    const float covarianceDiscriminant = sqrtf(
        (calibration.covarianceAA - calibration.covarianceBB) *
            (calibration.covarianceAA - calibration.covarianceBB) +
        4.0f * calibration.covarianceAB * calibration.covarianceAB);
    calibration.covarianceLambdaMax =
        (covarianceTrace + covarianceDiscriminant) * 0.5f;
    calibration.covarianceLambdaMin =
        (covarianceTrace - covarianceDiscriminant) * 0.5f;
    constexpr float minimumEigenvalue = 1e-6f;
    constexpr float maximumAxisRatio = 25.0f;
    if(calibration.covarianceLambdaMin <= minimumEigenvalue)
        return false;
    calibration.residualAxisRatio =
        calibration.covarianceLambdaMax /
        calibration.covarianceLambdaMin;
    if(calibration.residualAxisRatio > maximumAxisRatio)
        return false;

    const float matrixAngle =
        0.5f * atan2f(
            2.0f * calibration.covarianceAB,
            calibration.covarianceAA - calibration.covarianceBB);
    const float matrixCos = cosf(matrixAngle);
    const float matrixSin = sinf(matrixAngle);
    const float inverseSqrtMax =
        1.0f / sqrtf(2.0f * calibration.covarianceLambdaMax);
    const float inverseSqrtMin =
        1.0f / sqrtf(2.0f * calibration.covarianceLambdaMin);

    calibration.residualInverseGain[0] =
        inverseSqrtMax * matrixCos * matrixCos +
        inverseSqrtMin * matrixSin * matrixSin;
    calibration.residualInverseGain[1] =
        (inverseSqrtMax - inverseSqrtMin) *
        matrixCos * matrixSin;
    calibration.residualInverseGain[2] =
        calibration.residualInverseGain[1];
    calibration.residualInverseGain[3] =
        inverseSqrtMax * matrixSin * matrixSin +
        inverseSqrtMin * matrixCos * matrixCos;
    return true;
}

static bool applySinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    CalibratorSinCosEncoderStatus& status =
        calibratorStatus.sinCosEncoder;
    const Sensor::SinCosEncoder::SinCosEncoderCalibrationData current =
        sinCosEncoder->getConfig();
    const float determinant =
        current.inverseGain[0] * current.inverseGain[3] -
        current.inverseGain[1] * current.inverseGain[2];
    const float frobeniusSquared =
        current.inverseGain[0] * current.inverseGain[0] +
        current.inverseGain[1] * current.inverseGain[1] +
        current.inverseGain[2] * current.inverseGain[2] +
        current.inverseGain[3] * current.inverseGain[3];
    constexpr float minimumRelativeDeterminant = 1e-4f;
    if(frobeniusSquared <= 0.0f ||
       FABS(determinant) <=
           0.5f * minimumRelativeDeterminant * frobeniusSquared)
    {
        return false;
    }

    Sensor::SinCosEncoder::SinCosEncoderCalibrationData calibrationData = {
        .rawAOffset =
            current.rawAOffset +
            (current.inverseGain[3] *
                 status.meanA -
             current.inverseGain[1] *
                 status.meanB) /
                determinant,
        .rawBOffset =
            current.rawBOffset +
            (-current.inverseGain[2] *
                 status.meanA +
             current.inverseGain[0] *
                 status.meanB) /
                determinant,
        .inverseGain = {
            status.residualInverseGain[0] *
                    current.inverseGain[0] +
                status.residualInverseGain[1] *
                    current.inverseGain[2],
            status.residualInverseGain[0] *
                    current.inverseGain[1] +
                status.residualInverseGain[1] *
                    current.inverseGain[3],
            status.residualInverseGain[2] *
                    current.inverseGain[0] +
                status.residualInverseGain[3] *
                    current.inverseGain[2],
            status.residualInverseGain[2] *
                    current.inverseGain[1] +
                status.residualInverseGain[3] *
                    current.inverseGain[3],
        },
    };
    if(!sinCosEncoder->setConfig(calibrationData))
        return false;

    calibratorResult.sinCosEncoderCalibrated = true;
    calibratorResult.sinCosEncoderRawAOffset = calibrationData.rawAOffset;
    calibratorResult.sinCosEncoderRawBOffset = calibrationData.rawBOffset;
    calibratorResult.sinCosEncoderInverseGain[0] =
        calibrationData.inverseGain[0];
    calibratorResult.sinCosEncoderInverseGain[1] =
        calibrationData.inverseGain[1];
    calibratorResult.sinCosEncoderInverseGain[2] =
        calibrationData.inverseGain[2];
    calibratorResult.sinCosEncoderInverseGain[3] =
        calibrationData.inverseGain[3];
    calibratorResult.sinCosEncoderResidualAxisRatio =
        status.residualAxisRatio;
    return true;
}

static bool runSinCosEncoderCalibration(
    Sensor::SinCosEncoder::SinCosEncoder* sinCosEncoder)
{
    if(sinCosEncoder == nullptr ||
       !measureSinCosEncoderCalibration(sinCosEncoder))
        return false;

    return applySinCosEncoderCalibration(sinCosEncoder);
}
#endif

#if ENABLE_SINCOS_ENCODER_CALIBRATION
static bool measureAverageElectricAngleQ16(uint16_t& averageQ16)
{
    CalibratorEncoderCompensationStatus& calibration =
        calibratorStatus.encoderCompensation;

    const uint16_t referenceQ16 = calibratorFeedback.Q16_electricAngle;
    int32_t deltaSumQ16 = 0;
    uint16_t validSampleCount = 0;
    for(uint16_t sample = 0;
        sample < calibratorEncoderZeroAverageSamples;
        sample++)
    {
        if(!waitForNextFeedback())
            return false;

        int32_t deltaQ16 =
            static_cast<int32_t>(calibratorFeedback.Q16_electricAngle) -
            static_cast<int32_t>(referenceQ16);
        if(deltaQ16 > INT16_MAX)
            deltaQ16 -= 65536;
        else if(deltaQ16 < INT16_MIN)
            deltaQ16 += 65536;
        deltaSumQ16 += deltaQ16;
        validSampleCount++;
    }

    if(validSampleCount == 0)
        return false;

    const int32_t averageDeltaQ16 =
        deltaSumQ16 / validSampleCount;
    averageQ16 = static_cast<uint16_t>(
        static_cast<int32_t>(referenceQ16) + averageDeltaQ16);

    calibration.electricAngleReferenceQ16 = referenceQ16;
    calibration.electricAngleDeltaSumQ16 = deltaSumQ16;
    calibration.electricAngleSampleCount = validSampleCount;
    return true;
}

static CalibratorFailureReason calibrateEncoderElectricAngleZero()
{
    CalibratorEncoderCompensationStatus& calibration =
        calibratorStatus.encoderCompensation;
    Sensor::EncoderConfig encoderConfig = calibratorConfig.encoder->getConfig();
    const bool compensationEnabled = encoderConfig.enableCompensation;
    if(!disableEncoderCompensation(calibratorConfig.encoder))
        return calibratorFailureEncoderZeroCalibration;

    if(!moveOpenLoopTo(0, calibratorConfig.encoderOffsetCalibrationAlignVoltage,
                       200) ||
       !delayFeedbackTicks(calibratorEncoderZeroSettleTicks))
        return calibratorFailureEncoderZeroCalibration;

    uint16_t averageElectricAngleQ16 = 0;
    if(!measureAverageElectricAngleQ16(averageElectricAngleQ16))
        return calibratorFailureEncoderZeroCalibration;

    calibration.electricAngleBeforeZeroQ16 =
        averageElectricAngleQ16;
    encoderConfig = calibratorConfig.encoder->getConfig();
    encoderConfig.electricAngleZeroOffsetQ16 += averageElectricAngleQ16;
    if(!calibratorConfig.encoder->setConfig(encoderConfig))
        return calibratorFailureEncoderZeroCalibration;

    if(!measureAverageElectricAngleQ16(averageElectricAngleQ16))
        return calibratorFailureEncoderZeroCalibration;

    calibration.electricAngleAfterZeroQ16 = averageElectricAngleQ16;
    calibration.appliedElectricAngleZeroOffsetQ16 =
        calibratorConfig.encoder->getConfig().electricAngleZeroOffsetQ16;

    const int32_t signedAverageErrorQ16 =
        static_cast<int16_t>(averageElectricAngleQ16);
    if(FABS(signedAverageErrorQ16) >
       calibratorEncoderZeroMaxAverageErrorQ16)
        return calibratorFailureEncoderZeroTolerance;

    calibration.electricAngleZeroCalibrated = true;

    calibratorResult.encoderZeroOffsetQ16 =
        calibration.appliedElectricAngleZeroOffsetQ16;

    if(compensationEnabled)
    {
        encoderConfig = calibratorConfig.encoder->getConfig();
        encoderConfig.enableCompensation = true;
        if(!calibratorConfig.encoder->setConfig(encoderConfig))
            return calibratorFailureEncoderZeroCalibration;
    }

    calibratorConfig.motionController->resetOpenLoopAngle();
    return calibratorFailureNone;
}
#endif

#if ENABLE_ENCODER_COMPENSATION_CALIBRATION
static void accumulateEncoderCompensationSample(bool reverse)
{
    CalibratorEncoderCompensationStatus& calibration =
        calibratorStatus.encoderCompensation;

    const uint16_t measuredEncoderQ16 =
        calibratorFeedback.Q16_encoder;
    const uint16_t expectedElectricAngleQ16 =
        static_cast<uint16_t>(calibration.openLoopAngleQ16);
    const uint16_t measuredElectricAngleQ16 =
        calibratorFeedback.Q16_electricAngle;

    int32_t electricErrorQ16 =
        static_cast<int32_t>(measuredElectricAngleQ16) -
        static_cast<int32_t>(expectedElectricAngleQ16);
    if(electricErrorQ16 > INT16_MAX)
        electricErrorQ16 -= 65536;
    else if(electricErrorQ16 < INT16_MIN)
        electricErrorQ16 += 65536;

    const int32_t ratioQ16 =
        calibratorConfig.electricAngleReductionRatio;
    const int32_t encoderOffsetQ16 =
        (electricErrorQ16 >= 0
             ? electricErrorQ16 + ratioQ16 / 2
             : electricErrorQ16 - ratioQ16 / 2) /
        ratioQ16;

    const uint8_t tableIndex = measuredEncoderQ16 >> 10;
    if(reverse)
    {
        calibration.reverseErrorSumQ16[tableIndex] += encoderOffsetQ16;
        calibration.reverseSampleCount[tableIndex]++;
    }
    else
    {
        calibration.forwardErrorSumQ16[tableIndex] += encoderOffsetQ16;
        calibration.forwardSampleCount[tableIndex]++;
    }
    calibration.sampleCount++;
}

static bool runEncoderCompensationMotion(
    bool reverse,
    int32_t targetOpenLoopAngleQ16,
    bool sampleCalibrationError)
{
    CalibratorEncoderCompensationStatus& calibration =
        calibratorStatus.encoderCompensation;

    calibratorMotionControllerInput = {};
    calibratorMotionControllerInput.motionControlMode =
        MotionController::MotionControlMode::SpeedToOpenLoopVoltageControl;
    calibratorMotionControllerInput.targetUq = 0.0f;
    calibratorMotionControllerInput.targetUd =
        calibratorConfig.encoderOffsetCalibrationAlignVoltage;
    calibratorMotionControllerInput.targetVelocity = 0.0f;

    if(!publishControl() || !waitForNextFeedback())
        return false;

    calibration.motionPhase = calibratorSinCosEncoderMotionAccelerating;
    calibration.motionTick = 0;
    calibration.commandedRotorVelocity = 0.0f;
    calibration.targetRotorVelocity =
        calibratorEncoderCompensationRotorVelocity;
    bool targetReached = false;
    bool stopReached = false;

    for(uint32_t tick = 0;
        tick < calibratorEncoderCompensationTimeoutTicks;
        tick++)
    {
        calibration.motionTick = tick;
        calibration.openLoopAngleQ16 =
            calibratorConfig.motionController->getOpenLoopAngle();

        float nextRotorVelocity = calibration.commandedRotorVelocity;
        if(calibration.motionPhase ==
           calibratorSinCosEncoderMotionAccelerating)
        {
            nextRotorVelocity = MIN(
                calibration.commandedRotorVelocity +
                    calibratorEncoderCompensationAcceleration *
                        calibratorSinCosEncoderFeedbackPeriod,
                calibratorEncoderCompensationRotorVelocity);
            if(nextRotorVelocity >=
               calibratorEncoderCompensationRotorVelocity)
            {
                nextRotorVelocity =
                    calibratorEncoderCompensationRotorVelocity;
                calibration.motionPhase =
                    calibratorSinCosEncoderMotionCruising;
            }
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionCruising)
        {
            nextRotorVelocity =
                calibratorEncoderCompensationRotorVelocity;
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionDecelerating)
        {
            nextRotorVelocity = MAX(
                calibration.commandedRotorVelocity -
                    calibratorEncoderCompensationAcceleration *
                        calibratorSinCosEncoderFeedbackPeriod,
                0.0f);
            if(nextRotorVelocity <= 0.0f)
            {
                nextRotorVelocity = 0.0f;
                calibration.motionPhase =
                    calibratorSinCosEncoderMotionStopped;
            }
        }

        calibration.commandedRotorVelocity = nextRotorVelocity;
        const float commandedOutputVelocity =
            getOpenLoopVelocityForRotorVelocity(nextRotorVelocity);
        calibratorMotionControllerInput.targetVelocity =
            reverse ? -commandedOutputVelocity : commandedOutputVelocity;

        if(!publishControl() || !waitForNextFeedback())
            return false;

        calibration.openLoopAngleQ16 =
            calibratorConfig.motionController->getOpenLoopAngle();

        if(sampleCalibrationError &&
           calibration.motionPhase ==
               calibratorSinCosEncoderMotionCruising &&
           calibration.openLoopAngleQ16 >= calibration.measureStartQ16 &&
           calibration.openLoopAngleQ16 <= calibration.measureEndQ16)
        {
            accumulateEncoderCompensationSample(reverse);
        }

        if(!targetReached &&
           ((!reverse &&
             calibration.openLoopAngleQ16 >= targetOpenLoopAngleQ16) ||
            (reverse &&
             calibration.openLoopAngleQ16 <= targetOpenLoopAngleQ16)))
        {
            targetReached = true;
            calibration.motionPhase =
                calibratorSinCosEncoderMotionDecelerating;
        }
        else if(calibration.motionPhase ==
                calibratorSinCosEncoderMotionStopped)
        {
            stopReached = true;
            break;
        }
    }

    calibratorMotionControllerInput.targetVelocity = 0.0f;
    calibration.commandedRotorVelocity = 0.0f;
    if(!publishControl() ||
       !delayFeedbackTicks(calibratorEncoderCompensationSettleTicks))
        return false;

    return targetReached && stopReached;
}

static bool calibrateEncoderCompensationTable()
{
    CalibratorEncoderCompensationStatus& calibration =
        calibratorStatus.encoderCompensation;

    calibration.sampleCount = 0;
    for(uint8_t i = 0; i < 64; i++)
    {
        calibration.forwardSampleCount[i] = 0;
        calibration.reverseSampleCount[i] = 0;
        calibration.forwardErrorSumQ16[i] = 0;
        calibration.reverseErrorSumQ16[i] = 0;
        calibration.combinedTableQ16[i] = 0;
    }

    if(!disableEncoderCompensation(calibratorConfig.encoder))
        return false;
    calibratorConfig.motionController->resetOpenLoopAngle();

    calibration.measureStartQ16 = 0;
    calibration.measureEndQ16 =
        getOpenLoopDeltaQ16ForRotorRevolutions(1.0f);

    calibration.calibrationPass = 0;
    calibration.preRollTargetQ16 =
        -getOpenLoopDeltaQ16ForRotorRevolutions(
            calibratorEncoderCompensationPreRollRotorRevolutions);
    if(!runEncoderCompensationMotion(
           true, calibration.preRollTargetQ16, false) ||
       !runEncoderCompensationMotion(
           false, calibration.measureEndQ16, true))
        return false;

    calibration.calibrationPass = 1;
    calibration.preRollTargetQ16 =
        calibratorConfig.motionController->getOpenLoopAngle() +
        getOpenLoopDeltaQ16ForRotorRevolutions(
            calibratorEncoderCompensationPreRollRotorRevolutions);
    if(!runEncoderCompensationMotion(
           false, calibration.preRollTargetQ16, false) ||
       !runEncoderCompensationMotion(true, 0, true))
        return false;

    for(uint8_t i = 0; i < 64; i++)
    {
        if(calibration.forwardSampleCount[i] == 0 ||
           calibration.reverseSampleCount[i] == 0)
            return false;

        const int32_t forwardMeanQ16 =
            calibration.forwardErrorSumQ16[i] /
            calibration.forwardSampleCount[i];
        const int32_t reverseMeanQ16 =
            calibration.reverseErrorSumQ16[i] /
            calibration.reverseSampleCount[i];
        int32_t combinedQ16 =
            (forwardMeanQ16 + reverseMeanQ16) / 2;
        if(combinedQ16 > INT16_MAX)
            combinedQ16 = INT16_MAX;
        else if(combinedQ16 < INT16_MIN)
            combinedQ16 = INT16_MIN;

        calibration.combinedTableQ16[i] =
            static_cast<int16_t>(combinedQ16);
        calibratorResult.encoderCompensationTableQ16[i] =
            calibration.combinedTableQ16[i];
    }

    Sensor::EncoderConfig encoderConfig =
        calibratorConfig.encoder->getConfig();
    for(uint8_t i = 0; i < 64; i++)
    {
        encoderConfig.compensationTable[i] =
            calibratorResult.encoderCompensationTableQ16[i];
    }
    encoderConfig.enableCompensation = true;
    if(!calibratorConfig.encoder->setConfig(encoderConfig))
        return false;
    calibration.compensationTableCalibrated = true;
    calibratorResult.encoderCompensationCalibrated = true;
    return true;
}
#endif
} // namespace Control::Calibrator
