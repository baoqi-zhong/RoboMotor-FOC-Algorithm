/**
 * @file MotorSnapshot.cpp
 * @brief Feedback accumulation, filtering and snapshot publication.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */

#include "MotorSnapshot.hpp"

namespace Control
{
namespace
{
uint8_t getErrorStatusBits(
    const Control::ErrorHandler::ErrorStatus& status)
{
    uint8_t result = 0U;
    if(status.overUnderVoltage)
        result |= TelemetryFeedbackErrorBits::overUnderVoltage;
    if(status.overCurrent)
        result |= TelemetryFeedbackErrorBits::overCurrent;
    if(status.currentSensorError)
        result |= TelemetryFeedbackErrorBits::currentSensor;
    if(status.adcCalibrationTimeout)
        result |= TelemetryFeedbackErrorBits::adcCalibrationTimeout;
    if(status.gateDriverInitTimeout)
        result |= TelemetryFeedbackErrorBits::gateDriverInitTimeout;
    if(status.gateDriverError)
        result |= TelemetryFeedbackErrorBits::gateDriver;
    return result;
}
} // namespace

MotorFeedbackSnapshot::MotorFeedbackSnapshot(
    Sensor::Encoder& encoder_,
    Sensor::ADC& adc_,
    Control::ErrorHandler& errorHandler_,
    Control::MotionController& motionController_)
    : encoder(encoder_),
      adc(adc_),
      errorHandler(errorHandler_),
      motionController(motionController_)
{
}

void MotorFeedbackSnapshot::updateHighFrequency()
{
    const uint16_t encoderQ16 = encoder.Q16_encoder;
    int16_t encoderDeltaQ16 = 0;
    if(!encoderFilterInitialized)
    {
        encoderFilterInitialized = true;
        lastEncoderQ16 = encoderQ16;
        unwrappedEncoderQ16 = encoderQ16;
        encoderPositionWindowStartQ16 = encoderQ16;
    }
    else
    {
        encoderDeltaQ16 =
            static_cast<int16_t>(encoderQ16 - lastEncoderQ16);
        unwrappedEncoderQ16 +=
            static_cast<uint32_t>(encoderDeltaQ16);
        encoderPositionOffsetQ16 += encoderDeltaQ16;
        lastEncoderQ16 = encoderQ16;
    }

    encoderPositionOffsetSumQ16 += encoderPositionOffsetQ16;
    measuredIqSum += motionController.getMeasuredIq();
    RAD_shaftAngularVelocitySum += encoder.RAD_shaftAngularVelocity;
    ++sampleCount;
}

void MotorFeedbackSnapshot::update1Khz(
    bool motorRunning, uint8_t motorState)
{
    const uint32_t publicationSequence =
        snapshotPublicationSequence.load(std::memory_order_relaxed);
    snapshotPublicationSequence.store(
        publicationSequence + 1U, std::memory_order_release);

    const uint8_t errorStatus =
        getErrorStatusBits(errorHandler.errorStatus);
    const bool protectionActive = errorStatus != 0U;
    const uint32_t nextSequence = calibratorFeedbackSnapshot.sequence + 1U;

    if(sampleCount != 0U)
    {
        const float inverseSampleCount =
            1.0f / static_cast<float>(sampleCount);
        telemetryFeedbackSnapshot.measuredIq =
            measuredIqSum * inverseSampleCount;
        telemetryFeedbackSnapshot.RAD_shaftAngularVelocity =
            RAD_shaftAngularVelocitySum * inverseSampleCount;

        const int32_t roundingOffset =
            static_cast<int32_t>(sampleCount / 2U);
        const int32_t averagedEncoderOffsetQ16 =
            encoderPositionOffsetSumQ16 >= 0
                ? (encoderPositionOffsetSumQ16 + roundingOffset) /
                    static_cast<int32_t>(sampleCount)
                : (encoderPositionOffsetSumQ16 - roundingOffset) /
                    static_cast<int32_t>(sampleCount);

        filteredAccumulatedEncoderQ16 =
            static_cast<uint32_t>(
                encoderPositionWindowStartQ16 +
                static_cast<uint32_t>(averagedEncoderOffsetQ16));
        telemetryFeedbackSnapshot.Q16_encoder =
            static_cast<uint16_t>(filteredAccumulatedEncoderQ16);

        sampleCount = 0U;
        measuredIqSum = 0.0f;
        RAD_shaftAngularVelocitySum = 0.0f;
        encoderPositionWindowStartQ16 = unwrappedEncoderQ16;
        encoderPositionOffsetQ16 = 0;
        encoderPositionOffsetSumQ16 = 0;
    }

    calibratorFeedbackSnapshot.sequence = nextSequence;
    calibratorFeedbackSnapshot.motorReady =
        motorRunning && !protectionActive;
    calibratorFeedbackSnapshot.measuredIA = adc.analogValues.measuredIA;
    calibratorFeedbackSnapshot.measuredIB = adc.analogValues.measuredIB;
    calibratorFeedbackSnapshot.measuredIC = adc.analogValues.measuredIC;
    calibratorFeedbackSnapshot.measuredVbus = adc.analogValues.Vbus;
    calibratorFeedbackSnapshot.Q16_rawEncoder = encoder.Q16_rawEncoder;
    calibratorFeedbackSnapshot.Q16_encoder = encoder.Q16_encoder;
    calibratorFeedbackSnapshot.Q16_electricAngle =
        encoder.Q16_electricAngle;
    calibratorFeedbackSnapshot.RAD_accumulatedShaftAngle =
        encoder.RAD_accumulatedShaftAngle;
    calibratorFeedbackSnapshot.RAD_shaftAngularVelocity =
        encoder.RAD_shaftAngularVelocity;
    calibratorFeedbackSnapshot.state = motorState;

    telemetryFeedbackSnapshot.sequence = nextSequence;
    telemetryFeedbackSnapshot.state = motorState;
    telemetryFeedbackSnapshot.errorStatus = errorStatus;

    snapshotPublicationSequence.store(
        publicationSequence + 2U, std::memory_order_release);
}

CalibratorFeedbackSnapshot
MotorFeedbackSnapshot::getCalibratorFeedbackSnapshot() const
{
    CalibratorFeedbackSnapshot result;
    while(true)
    {
        const uint32_t sequenceBefore =
            snapshotPublicationSequence.load(std::memory_order_acquire);
        if((sequenceBefore & 1U) != 0U)
            continue;

        result = calibratorFeedbackSnapshot;
        if(snapshotPublicationSequence.load(std::memory_order_acquire) ==
           sequenceBefore)
            break;
    }

    return result;
}

TelemetryFeedbackSnapshot MotorFeedbackSnapshot::getTelemetryFeedbackSnapshot() const
{
    TelemetryFeedbackSnapshot result;
    while(true)
    {
        const uint32_t sequenceBefore =
            snapshotPublicationSequence.load(std::memory_order_acquire);
        if((sequenceBefore & 1U) != 0U)
            continue;

        result = telemetryFeedbackSnapshot;
        if(snapshotPublicationSequence.load(std::memory_order_acquire) ==
           sequenceBefore)
            break;
    }

    return result;
}
} // namespace Control
