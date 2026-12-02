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

namespace Control
{
MotionController::MotionControllerInput motionControllerInput;

constexpr float alignVoltage = 1.0f;
constexpr uint16_t encoderCalibrateTimePerElectricCycle = 800;
constexpr uint16_t currentCalibrationTransitionTicks = 200;
constexpr uint16_t currentCalibrationSettleTicks = 100;
constexpr uint16_t currentCalibrationSampleTicks = 200;
constexpr int32_t currentCalibrationAngleStep = (65536 + 3) / 6;
constexpr float currentCalibrationOpenLoopVoltage =
    alignVoltage * 2.0f / SQRT3;

enum CurrentCalibrationStateIndex : uint8_t
{
    currentCalibrationStateAH = 0,
    currentCalibrationStateCL,
    currentCalibrationStateBH,
    currentCalibrationStateAL,
    currentCalibrationStateCH,
    currentCalibrationStateBL,
};


bool Calibrator::start(Motor::MotorFeedbackSnapshot& feedback_,
                       Motor::MotorControlSnapshot& control_,
                       Sensor::ADC::ADCCalibrationData& adcCalibrationData_)
{
    feedbackSource = &feedback_;
    controlSink = &control_;

    status = CalibratorStatus{};
    result = CalibrationResult{};

    nextEncoderErrorSampleIndex = 0;

    for(uint16_t i = 0; i < encoderSamplesPerElectricCycle * maxPolePairs; i++)
    {
        encoderErrors[i] = 0;
        filteredEncoderErrors[i] = 0.0f;
    }
    auto fail = [this]()
    {
        controlSink->motionControllerInput =
            MotionController::MotionControllerInput{
                .motionControlMode = MotionController::MotionControlMode::OpenLoopVoltageControl
            };
        controlSink->pending = true;
        return false;
    };

    if(!waitForMotorReady())
        return fail();

    lastRawEncoder = feedback.Q16_rawEncoder;
    rawEncoderAccumulated = lastRawEncoder;

    polePairs = feedback.electricAngleReductionRatio;
    if(polePairs == 0 || polePairs > maxPolePairs)
        polePairs = 7;

    if(!runCurrentAndEncoderCalibration(status.currentAngle))
        return fail();

    adcCalibrationData_.IAGain *= result.currentGainCorrectionA;
    adcCalibrationData_.IBGain *= result.currentGainCorrectionB;

    /* Repeat the same scan with the corrected gains and keep only this result. */
    result = CalibrationResult{};
    if(!runCurrentAndEncoderCalibration(status.currentAngle))
        return fail();

    if(!moveOpenLoopTo(status.currentAngle, 0.0f, 200, false))
        return fail();

    return true;


    /*
     * Move to a known negative electrical position and then sweep one complete
     * electrical cycle forward and backward while recording encoder error.
     */
    if(!moveOpenLoopTo(-65536, alignVoltage, encoderCalibrateTimePerElectricCycle, false))
        return fail();
    if(!moveOpenLoopTo(0, alignVoltage, encoderCalibrateTimePerElectricCycle, false))
        return fail();

    status.encoderRecordingStatus = 1;
    nextEncoderErrorSampleIndex = 0;
    actionStartAngle = status.currentAngle;
    if(!moveOpenLoopTo(65536 * polePairs, alignVoltage,
                       encoderCalibrateTimePerElectricCycle * polePairs, true))
        return fail();
    status.encoderRecordingStatus = 0;

    if(!moveOpenLoopTo(65536 * (polePairs + 1), alignVoltage,
                       encoderCalibrateTimePerElectricCycle, false))
        return fail();
    if(!moveOpenLoopTo(65536 * polePairs, alignVoltage,
                       encoderCalibrateTimePerElectricCycle, false))
        return fail();

    status.encoderRecordingStatus = 2;
    nextEncoderErrorSampleIndex = 0;
    actionStartAngle = status.currentAngle;
    if(!moveOpenLoopTo(0, alignVoltage,
                       encoderCalibrateTimePerElectricCycle * polePairs, true))
        return fail();
    status.encoderRecordingStatus = 0;

    calculateEncoderCompensation();
    if(!moveOpenLoopTo(0, 0.0f, 200, false))
        return fail();

    return true;
}

bool Calibrator::waitForMotorReady()
{
    while(true)
    {
        if(!waitForNextFeedback())
            return false;
        if(feedback.motionReady)
            return true;
    }
}

bool Calibrator::publishControl()
{
    if(controlSink == nullptr || feedbackSource == nullptr)
        return false;

    while(controlSink->pending)
    {
        if(feedbackSource->pending && !feedbackSource->motionReady)
            return false;
    }

    controlSink->motionControllerInput = motionControllerInput;
    controlSink->pending = true;
    return true;
}

bool Calibrator::waitForNextFeedback()
{
    if(feedbackSource == nullptr)
        return false;

    while(!feedbackSource->pending)
    {
    }

    feedback = *feedbackSource;
    feedbackSource->pending = false;

    if(feedback.protectionActive)
        return false;

    updateRawEncoderAccumulation();
    return true;
}

void Calibrator::updateRawEncoderAccumulation()
{
    rawEncoderAccumulated += static_cast<int16_t>(feedback.Q16_rawEncoder - lastRawEncoder);
    lastRawEncoder = feedback.Q16_rawEncoder;
}

bool Calibrator::moveOpenLoopTo(int32_t angle, float voltage, uint16_t durationMs,
                                bool recordEncoderError)
{
    const int32_t startAngle = status.currentAngle;
    const float startVoltage = status.currentVoltage;

    motionControllerInput.motionControlMode = MotionController::MotionControlMode::OpenLoopVoltageControl;
    motionControllerInput.targetUq = 0.0f;
    motionControllerInput.targetUd = voltage;

    if(durationMs == 0)
    {
        motionControllerInput.targetElectricAngleQ16 = static_cast<uint16_t>(angle);
        if(!publishControl())
            return false;
        status.currentAngle = angle;
        status.currentVoltage = voltage;
        return waitForNextFeedback();
    }

    for(uint16_t elapsed = 1; elapsed <= durationMs; elapsed++)
    {
        const float ratio = static_cast<float>(elapsed) / durationMs;
        const int32_t nextAngle = startAngle +
            static_cast<int32_t>((angle - startAngle) * ratio);
        const float nextVoltage = startVoltage + (voltage - startVoltage) * ratio;

        motionControllerInput.targetElectricAngleQ16 = static_cast<uint16_t>(nextAngle);
        motionControllerInput.targetUd = nextVoltage;
        if(!publishControl())
            return false;

        if(!waitForNextFeedback())
            return false;

        status.currentAngle = nextAngle;
        status.currentVoltage = nextVoltage;
        if(recordEncoderError)
            this->recordEncoderError();
    }

    status.currentAngle = angle;
    status.currentVoltage = voltage;
    return true;
}

bool Calibrator::delayFeedbackTicks(uint16_t ticks)
{
    for(uint16_t elapsed = 0; elapsed < ticks; elapsed++)
    {
        if(!waitForNextFeedback())
            return false;
    }
    return true;
}

bool Calibrator::measureCurrentCalibrationState(uint8_t stateIndex,
                                                 int32_t angle)
{
    if(stateIndex >= 6)
        return false;

    if(!moveOpenLoopTo(angle, currentCalibrationOpenLoopVoltage,
                       currentCalibrationTransitionTicks, false))
        return false;

    calibrationVoltageStatistics.reset();
    calibrationCurrentAStatistics.reset();
    calibrationCurrentBStatistics.reset();
    calibrationCurrentCStatistics.reset();

    if(!delayFeedbackTicks(currentCalibrationSettleTicks))
        return false;

    for(uint16_t sample = 0; sample < currentCalibrationSampleTicks; sample++)
    {
        if(!waitForNextFeedback())
            return false;
        calibrationVoltageStatistics.addData(feedback.measuredVbus);
        calibrationCurrentAStatistics.addData(feedback.measuredIA);
        calibrationCurrentBStatistics.addData(feedback.measuredIB);
        calibrationCurrentCStatistics.addData(feedback.measuredIC);
    }

    if(calibrationVoltageStatistics.getMean() <= currentCalibrationOpenLoopVoltage)
        return false;

    result.calibrationStateVoltage[stateIndex] =
        currentCalibrationOpenLoopVoltage * SQRT3_OVER_2;
    result.calibrationStateCurrentA[stateIndex] =
        calibrationCurrentAStatistics.getMean();
    result.calibrationStateCurrentB[stateIndex] =
        calibrationCurrentBStatistics.getMean();
    result.calibrationStateCurrentC[stateIndex] =
        calibrationCurrentCStatistics.getMean();
    result.calibrationStateEncoderRaw[stateIndex] = feedback.Q16_rawEncoder;
    result.calibrationStateEncoderAccumulated[stateIndex] =
        rawEncoderAccumulated;
    return true;
}

bool Calibrator::runCurrentAndEncoderCalibration(int32_t startAngleQ16)
{
    for(uint8_t stateIndex = currentCalibrationStateAH;
        stateIndex <= currentCalibrationStateBL; stateIndex++)
    {
        const int32_t angle =
            startAngleQ16 + stateIndex * currentCalibrationAngleStep;
        if(!measureCurrentCalibrationState(stateIndex, angle))
            return false;
    }

    /* Finish the final 60 degrees so the voltage vector completes one full turn. */
    if(!moveOpenLoopTo(startAngleQ16 + 6 * currentCalibrationAngleStep,
                       currentCalibrationOpenLoopVoltage,
                       currentCalibrationTransitionTicks,
                       false))
        return false;

    /* Use AH/BH/CH to validate the phase-to-ADC mapping and current direction. */
    constexpr uint8_t phaseUpperStates[3] = {
        currentCalibrationStateAH,
        currentCalibrationStateBH,
        currentCalibrationStateCH,
    };
    constexpr float minimumDominantCurrent = 1e-4f;
    for(uint8_t phase = 0; phase < 3; phase++)
    {
        const uint8_t stateIndex = phaseUpperStates[phase];
        const float phaseCurrents[3] = {
            result.calibrationStateCurrentA[stateIndex],
            result.calibrationStateCurrentB[stateIndex],
            result.calibrationStateCurrentC[stateIndex],
        };

        float maxAbsoluteCurrent = FABS(phaseCurrents[0]);
        result.phaseXADCindex[phase] = 0;
        for(uint8_t adcIndex = 1; adcIndex < 3; adcIndex++)
        {
            const float current = FABS(phaseCurrents[adcIndex]);
            if(current > maxAbsoluteCurrent)
            {
                maxAbsoluteCurrent = current;
                result.phaseXADCindex[phase] = adcIndex;
            }
        }

        result.phaseXCurrentSign[phase] = phaseCurrents[result.phaseXADCindex[phase]] > 0.0f;
        if(maxAbsoluteCurrent < minimumDominantCurrent ||
           result.phaseXADCindex[phase] != phase ||
           result.phaseXCurrentSign[phase] == false)
            return false;
    }

    for(uint8_t stateIndex = currentCalibrationStateAH;
        stateIndex <= currentCalibrationStateBL; stateIndex++)
    {
        if(result.calibrationStateVoltage[stateIndex] <= 0.0f)
            return false;
    }

    const float yAAH = 0.5f *
        (FABS(result.calibrationStateCurrentA[currentCalibrationStateAH]) /
             result.calibrationStateVoltage[currentCalibrationStateAH] +
         FABS(result.calibrationStateCurrentA[currentCalibrationStateAL]) /
             result.calibrationStateVoltage[currentCalibrationStateAL]);
    const float yBAH = 0.5f *
        (FABS(result.calibrationStateCurrentB[currentCalibrationStateAH]) /
             result.calibrationStateVoltage[currentCalibrationStateAH] +
         FABS(result.calibrationStateCurrentB[currentCalibrationStateAL]) /
             result.calibrationStateVoltage[currentCalibrationStateAL]);
    const float yABH = 0.5f *
        (FABS(result.calibrationStateCurrentA[currentCalibrationStateBH]) /
             result.calibrationStateVoltage[currentCalibrationStateBH] +
         FABS(result.calibrationStateCurrentA[currentCalibrationStateBL]) /
             result.calibrationStateVoltage[currentCalibrationStateBL]);
    const float yBBH = 0.5f *
        (FABS(result.calibrationStateCurrentB[currentCalibrationStateBH]) /
             result.calibrationStateVoltage[currentCalibrationStateBH] +
         FABS(result.calibrationStateCurrentB[currentCalibrationStateBL]) /
             result.calibrationStateVoltage[currentCalibrationStateBL]);
    const float yACH = 0.5f *
        (FABS(result.calibrationStateCurrentA[currentCalibrationStateCH]) /
             result.calibrationStateVoltage[currentCalibrationStateCH] +
         FABS(result.calibrationStateCurrentA[currentCalibrationStateCL]) /
             result.calibrationStateVoltage[currentCalibrationStateCL]);
    const float yBCH = 0.5f *
        (FABS(result.calibrationStateCurrentB[currentCalibrationStateCH]) /
             result.calibrationStateVoltage[currentCalibrationStateCH] +
         FABS(result.calibrationStateCurrentB[currentCalibrationStateCL]) /
             result.calibrationStateVoltage[currentCalibrationStateCL]);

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

    result.currentGainRatioOffsetQ = q;
    result.currentGainCorrectionA = correctionA;
    result.currentGainCorrectionB = correctionB;
    result.estimatedEffectivePhaseResistance[0] = zA;
    result.estimatedEffectivePhaseResistance[1] = zB;
    result.estimatedEffectivePhaseResistance[2] = zC;

    result.estimatedMotorResistance = (zA + zB + zC) / 3.0f;

    if(result.estimatedMotorResistance > 0.0f)
    {
        result.phaseInconsistency =
            (FABS(zA - result.estimatedMotorResistance) +
             FABS(zB - result.estimatedMotorResistance) +
             FABS(zC - result.estimatedMotorResistance)) /
            result.estimatedMotorResistance / 3.0f;
    }

    /* AH is at 0 degrees and CH is at 240 degrees in the continuous scan. */
    constexpr float AHToCHElectricalAngleQ16 = 2.0f * 65536.0f / 3.0f;
    const int32_t encoderDelta =
        result.calibrationStateEncoderAccumulated[currentCalibrationStateCH] -
        result.calibrationStateEncoderAccumulated[currentCalibrationStateAH];
    result.encoderSign = encoderDelta > 0 ? 1 : -1;
    if(encoderDelta != 0)
    {
        result.estimatedEncoderRatio =
            AHToCHElectricalAngleQ16 / FABS(static_cast<float>(encoderDelta));
        const uint8_t measuredPolePairs =
            static_cast<uint8_t>(result.estimatedEncoderRatio + 0.5f);
        if(measuredPolePairs > 0 && measuredPolePairs <= maxPolePairs)
            polePairs = measuredPolePairs;
    }

    result.encoderZeroOffset = static_cast<uint16_t>(
        static_cast<int32_t>(
            result.calibrationStateEncoderRaw[currentCalibrationStateAH]) *
        polePairs * result.encoderSign);

    return true;
}


void Calibrator::recordEncoderError()
{
    if(status.encoderRecordingStatus == 0 ||
       nextEncoderErrorSampleIndex >= encoderSamplesPerElectricCycle * polePairs)
        return;

    const uint16_t sampleWidth = 65536 / encoderSamplesPerElectricCycle;
    const uint16_t currentIndex = static_cast<uint16_t>(
        FABS(status.currentAngle - actionStartAngle) / sampleWidth);
    if(currentIndex <= nextEncoderErrorSampleIndex)
        return;

    const int8_t encoderSign = result.encoderSign == 0 ? 1 : result.encoderSign;
    status.currentError = static_cast<int16_t>(
        rawEncoderAccumulated * encoderSign - status.currentAngle / polePairs);

    if(status.encoderRecordingStatus == 1)
    {
        encoderErrors[nextEncoderErrorSampleIndex] = static_cast<int16_t>(status.currentError);
    }
    else
    {
        const uint16_t reverseIndex =
            encoderSamplesPerElectricCycle * polePairs - nextEncoderErrorSampleIndex - 1;
        encoderErrors[reverseIndex] =
            static_cast<int16_t>(encoderErrors[reverseIndex] + status.currentError);
    }
    nextEncoderErrorSampleIndex++;
}

void Calibrator::calculateEncoderCompensation()
{
    const uint16_t sampleCount = encoderSamplesPerElectricCycle * polePairs;
    for(uint16_t i = 0; i < sampleCount; i++)
        encoderErrors[i] = encoderErrors[i] / 2;

    for(uint16_t i = 0; i < sampleCount; i++)
    {
        float sum = 0.0f;
        for(uint16_t j = 0; j < encoderSamplesPerElectricCycle; j++)
            sum += getRawEncoderError(i + j);
        filteredEncoderErrors[(i + encoderSamplesPerElectricCycle / 2) % sampleCount] =
            sum / encoderSamplesPerElectricCycle;
    }

    for(uint8_t tableIndex = 0; tableIndex < 64; tableIndex++)
    {
        const uint16_t sampleIndex = sampleCount * tableIndex / 64;
        float sum = 0.0f;
        for(uint16_t j = 0; j < encoderSamplesPerElectricCycle / 2; j++)
            sum += filteredEncoderErrors[(sampleIndex + j) % sampleCount];

        const float compensation = sum / encoderSamplesPerElectricCycle * 2.0f;
        int32_t value = static_cast<int32_t>(compensation);
        if(value > INT16_MAX) value = INT16_MAX;
        if(value < INT16_MIN) value = INT16_MIN;
        result.encoderCompensationTable[tableIndex] = static_cast<int16_t>(value);
    }

    result.encoderCompensationGain = 1;
}

float Calibrator::getRawEncoderError(uint16_t index) const
{
    const uint16_t sampleCount = encoderSamplesPerElectricCycle * polePairs;
    return encoderErrors[index % sampleCount];
}
} // namespace Control
