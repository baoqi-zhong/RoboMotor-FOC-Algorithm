/**
 * @file ConfigLoader.cpp
 * @brief Single-motor calibration parameter serialization and deserialization implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "ConfigLoader.hpp"

#include <cmath>
#include <string.h>

#include "CRC.hpp"

namespace Control::ConfigLoader
{
namespace
{

uint16_t calculateBlobCrc(const CalibrationBlob& blob)
{
    const uint8_t* rawBytes = reinterpret_cast<const uint8_t*>(&blob);
    return Utils::CRC::calculateCRC16(
        rawBytes,
        static_cast<uint16_t>(sizeof(CalibrationBlob) - sizeof(blob.crc16)));
}

bool isBlobHeaderAndCrcValid(const CalibrationBlob& blob, Status& outStatus)
{
    if (blob.magic[0] != kCalibrationBlobMagic[0] ||
        blob.magic[1] != kCalibrationBlobMagic[1])
    {
        outStatus = Status::InvalidMagic;
        return false;
    }

    const uint16_t expectedCrc = calculateBlobCrc(blob);
    const uint16_t storedCrc = blob.crc16;
    if (storedCrc != expectedCrc)
    {
        outStatus = Status::InvalidCrc;
        return false;
    }

    outStatus = Status::Ok;
    return true;
}

bool isBlobParametersValid(const CalibrationBlob& blob, bool checkSinCos)
{
    if (blob.electricAngleDirectionReverse > 1U ||
        blob.enableCompensation > 1U)
    {
        return false;
    }

    const float shaftAngleZeroOffset = blob.shaftAngleZeroOffset;
    const float iaGain = blob.iaGain;
    const float ibGain = blob.ibGain;
    const float icGain = blob.icGain;
    const float vbusGain = blob.vbusGain;
    const float phaseResistance = blob.phaseResistance;
    const float phaseInductance = blob.phaseInductance;
    const float kv = blob.kv;

    if (!std::isfinite(shaftAngleZeroOffset) ||
        !std::isfinite(iaGain) || iaGain == 0.0f ||
        !std::isfinite(ibGain) || ibGain == 0.0f ||
        !std::isfinite(icGain) || icGain == 0.0f ||
        !std::isfinite(vbusGain) || vbusGain <= 0.0f ||
        !std::isfinite(phaseResistance) || phaseResistance < 0.0f ||
        !std::isfinite(phaseInductance) || phaseInductance < 0.0f ||
        !std::isfinite(kv) || kv < 0.0f)
    {
        return false;
    }

    if (checkSinCos)
    {
        const float rawAOffset = blob.sinCosRawAOffset;
        const float rawBOffset = blob.sinCosRawBOffset;
        const float g0 = blob.sinCosInverseGain[0];
        const float g1 = blob.sinCosInverseGain[1];
        const float g2 = blob.sinCosInverseGain[2];
        const float g3 = blob.sinCosInverseGain[3];

        if (!std::isfinite(rawAOffset) || !std::isfinite(rawBOffset) ||
            !std::isfinite(g0) || !std::isfinite(g1) ||
            !std::isfinite(g2) || !std::isfinite(g3))
        {
            return false;
        }

        const float determinant = g0 * g3 - g1 * g2;
        if (!std::isfinite(determinant) || determinant == 0.0f)
        {
            return false;
        }
    }

    return true;
}

} // namespace

Status pack(const CalibrationTarget& target, CalibrationBlob& outBlob)
{
    if (target.motor == nullptr)
    {
        return Status::InvalidArgument;
    }

    const Sensor::EncoderConfig& encoderConfig = target.motor->encoder.getConfig();
    const Sensor::ADCCalibrationData& adcConfig = target.motor->adc.getConfig();
    const Control::FOCConfig& focConfig = target.motor->motionController.getConfig().focConfig;

    CalibrationBlob blob{};
    blob.magic[0] = kCalibrationBlobMagic[0];
    blob.magic[1] = kCalibrationBlobMagic[1];

    blob.electricAngleDirectionReverse = encoderConfig.electricAngleDirectionReverse ? 1U : 0U;
    blob.enableCompensation = encoderConfig.enableCompensation ? 1U : 0U;
    blob.electricAngleZeroOffsetQ16 = encoderConfig.electricAngleZeroOffsetQ16;
    blob.shaftAngleZeroOffset = encoderConfig.shaftAngleZeroOffset;
    for (uint16_t i = 0U; i < kEncoderCompTableLength; ++i)
    {
        blob.encoderCompensationTable[i] = encoderConfig.compensationTable[i];
    }

    if (target.sinCosEncoder != nullptr)
    {
        const Sensor::SinCosEncoderCalibrationData& sinCosConfig =
            target.sinCosEncoder->getConfig();
        blob.sinCosRawAOffset = sinCosConfig.rawAOffset;
        blob.sinCosRawBOffset = sinCosConfig.rawBOffset;
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            blob.sinCosInverseGain[i] = sinCosConfig.inverseGain[i];
        }
    }
    else
    {
        blob.sinCosRawAOffset = 0.0f;
        blob.sinCosRawBOffset = 0.0f;
        blob.sinCosInverseGain[0] = 1.0f;
        blob.sinCosInverseGain[1] = 0.0f;
        blob.sinCosInverseGain[2] = 0.0f;
        blob.sinCosInverseGain[3] = 1.0f;
    }

    blob.iaOffset = adcConfig.IAOffset;
    blob.ibOffset = adcConfig.IBOffset;
    blob.icOffset = adcConfig.ICOffset;
    blob.iaGain = adcConfig.IAGain;
    blob.ibGain = adcConfig.IBGain;
    blob.icGain = adcConfig.ICGain;
    blob.vbusGain = adcConfig.VbusGain;

    blob.phaseResistance = focConfig.phaseResistance;
    blob.phaseInductance = focConfig.phaseInductance;
    blob.kv = focConfig.kv;

    blob.crc16 = calculateBlobCrc(blob);

    if (!isBlobParametersValid(blob, true))
    {
        return Status::InvalidParameter;
    }

    outBlob = blob;
    return Status::Ok;
}

Status serialize(
    const CalibrationTarget& target,
    uint8_t* outBuffer,
    uint16_t bufferSize,
    uint16_t* outWrittenLength)
{
    if (outWrittenLength != nullptr)
    {
        *outWrittenLength = 0U;
    }

    if (outBuffer == nullptr)
    {
        return Status::InvalidArgument;
    }

    if (bufferSize < kBlobSize)
    {
        return Status::BufferTooSmall;
    }

    CalibrationBlob blob{};
    const Status packStatus = pack(target, blob);
    if (packStatus != Status::Ok)
    {
        return packStatus;
    }

    memcpy(outBuffer, &blob, kBlobSize);
    if (outWrittenLength != nullptr)
    {
        *outWrittenLength = kBlobSize;
    }
    return Status::Ok;
}

Status deserialize(
    const uint8_t* buffer,
    uint16_t length,
    CalibrationBlob& outBlob)
{
    if (buffer == nullptr)
    {
        return Status::InvalidArgument;
    }

    if (length < kBlobSize)
    {
        return Status::BufferTooSmall;
    }

    CalibrationBlob blob{};
    memcpy(&blob, buffer, kBlobSize);

    Status headerStatus = Status::Ok;
    if (!isBlobHeaderAndCrcValid(blob, headerStatus))
    {
        return headerStatus;
    }

    if (!isBlobParametersValid(blob, true))
    {
        return Status::InvalidParameter;
    }

    outBlob = blob;
    return Status::Ok;
}

Status validate(const uint8_t* buffer, uint16_t length)
{
    CalibrationBlob blob{};
    return deserialize(buffer, length, blob);
}

Status apply(const CalibrationTarget& target, const CalibrationBlob& blob)
{
    if (target.motor == nullptr)
    {
        return Status::InvalidArgument;
    }

    Status headerStatus = Status::Ok;
    if (!isBlobHeaderAndCrcValid(blob, headerStatus))
    {
        return headerStatus;
    }

    const bool hasSinCos = (target.sinCosEncoder != nullptr);
    if (!isBlobParametersValid(blob, hasSinCos))
    {
        return Status::InvalidParameter;
    }

    const Sensor::EncoderConfig prevEncoderConfig = target.motor->encoder.getConfig();
    const Sensor::ADCCalibrationData prevAdcConfig = target.motor->adc.getConfig();
    const Control::MotionControllerConfig prevMotionConfig = target.motor->motionController.getConfig();
    const Sensor::SinCosEncoderCalibrationData prevSinCosConfig =
        hasSinCos ? target.sinCosEncoder->getConfig() : Sensor::SinCosEncoderCalibrationData{};

    Sensor::EncoderConfig nextEncoderConfig = prevEncoderConfig;
    nextEncoderConfig.electricAngleDirectionReverse = (blob.electricAngleDirectionReverse != 0U);
    nextEncoderConfig.enableCompensation = (blob.enableCompensation != 0U);
    nextEncoderConfig.electricAngleZeroOffsetQ16 = blob.electricAngleZeroOffsetQ16;
    nextEncoderConfig.shaftAngleZeroOffset = blob.shaftAngleZeroOffset;
    for (uint16_t i = 0U; i < kEncoderCompTableLength; ++i)
    {
        nextEncoderConfig.compensationTable[i] = blob.encoderCompensationTable[i];
    }

    Sensor::ADCCalibrationData nextAdcConfig = prevAdcConfig;
    nextAdcConfig.IAOffset = blob.iaOffset;
    nextAdcConfig.IBOffset = blob.ibOffset;
    nextAdcConfig.ICOffset = blob.icOffset;
    nextAdcConfig.IAGain = blob.iaGain;
    nextAdcConfig.IBGain = blob.ibGain;
    nextAdcConfig.ICGain = blob.icGain;
    nextAdcConfig.VbusGain = blob.vbusGain;

    Control::MotionControllerConfig nextMotionConfig = prevMotionConfig;
    nextMotionConfig.focConfig.phaseResistance = blob.phaseResistance;
    nextMotionConfig.focConfig.phaseInductance = blob.phaseInductance;
    nextMotionConfig.focConfig.kv = blob.kv;

    Sensor::SinCosEncoderCalibrationData nextSinCosConfig = prevSinCosConfig;
    if (hasSinCos)
    {
        nextSinCosConfig.rawAOffset = blob.sinCosRawAOffset;
        nextSinCosConfig.rawBOffset = blob.sinCosRawBOffset;
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            nextSinCosConfig.inverseGain[i] = blob.sinCosInverseGain[i];
        }
    }

    const bool applied =
        target.motor->encoder.setConfig(nextEncoderConfig) &&
        target.motor->adc.setConfig(nextAdcConfig) &&
        target.motor->motionController.setConfig(nextMotionConfig) &&
        (!hasSinCos || target.sinCosEncoder->setConfig(nextSinCosConfig));

    if (!applied)
    {
        (void)target.motor->encoder.setConfig(prevEncoderConfig);
        (void)target.motor->adc.setConfig(prevAdcConfig);
        (void)target.motor->motionController.setConfig(prevMotionConfig);
        if (hasSinCos)
        {
            (void)target.sinCosEncoder->setConfig(prevSinCosConfig);
        }
        return Status::InvalidParameter;
    }

    return Status::Ok;
}

Status deserializeAndApply(
    const CalibrationTarget& target,
    const uint8_t* buffer,
    uint16_t length)
{
    CalibrationBlob blob{};
    const Status status = deserialize(buffer, length, blob);
    if (status != Status::Ok)
    {
        return status;
    }

    return apply(target, blob);
}

} // namespace Control::ConfigLoader
