/**
 * @file ConfigLoader.hpp
 * @brief Single-motor calibration parameter serialization and deserialization.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <stdint.h>

#include "Motor.hpp"
#include "SinCosEncoder.hpp"

namespace Control
{

inline constexpr uint8_t kCalibrationBlobMagic[2] = {'B', 'Q'};
inline constexpr uint16_t kEncoderCompTableLength = 64U;

/**
 * @brief Compact packed single-motor calibration payload for NVM storage and host transfer.
 *
 * Contains only per-motor calibration parameters (fixed board/motor constants such as pole pairs,
 * gear ratio, loop frequencies, PID gains, and protection thresholds remain in firmware defaults).
 * Always transfer to/from raw byte buffers via memcpy to avoid unaligned access UB.
 */
struct __attribute__((packed)) CalibrationBlob
{
    /* Header */
    uint8_t magic[2];                                          /* 'B', 'Q' */

    /* Encoder calibration (Sensor::EncoderConfig) */
    uint8_t electricAngleDirectionReverse;                     /* 0 or 1 */
    uint8_t enableCompensation;                                /* 0 or 1 */
    uint16_t electricAngleZeroOffsetQ16;                       /* Q16 electrical angle zero offset */
    float shaftAngleZeroOffset;                                /* Output shaft zero offset in Q16 units */
    int16_t encoderCompensationTable[kEncoderCompTableLength]; /* 64-point Q16 compensation table */

    /* Hall Sin/Cos encoder calibration (Sensor::SinCosEncoderCalibrationData) */
    float sinCosRawAOffset;
    float sinCosRawBOffset;
    float sinCosInverseGain[4];                                /* Row-major 2x2 inverse gain matrix */

    /* ADC current and VBUS calibration (Sensor::ADCCalibrationData) */
    uint16_t iaOffset;
    uint16_t ibOffset;
    uint16_t icOffset;
    float iaGain;
    float ibGain;
    float icGain;
    float vbusGain;

    /* Motor electrical parameters (Control::FOCConfig) */
    float phaseResistance;
    float phaseInductance;
    float kv;

    /* RoboMaster CRC16 over all preceding bytes */
    uint16_t crc16;
};

namespace ConfigLoader
{

inline constexpr uint16_t kBlobSize = static_cast<uint16_t>(sizeof(CalibrationBlob));

enum class Status : uint8_t
{
    Ok = 0,
    InvalidArgument,
    BufferTooSmall,
    InvalidMagic,
    InvalidCrc,
    InvalidParameter,
};

struct CalibrationTarget
{
    Control::Motor* motor = nullptr;
    Sensor::SinCosEncoder* sinCosEncoder = nullptr; /* Optional: nullptr when not using SinCosEncoder */
};

/**
 * @brief Collect calibration parameters from a motor into a CalibrationBlob with Magic and CRC16.
 */
Status pack(const CalibrationTarget& target, CalibrationBlob& outBlob);

/**
 * @brief Serialize calibration parameters from a motor into a raw byte buffer.
 * @param outBuffer Destination buffer of at least kBlobSize bytes.
 * @param bufferSize Capacity of outBuffer in bytes.
 * @param outWrittenLength Optional pointer receiving kBlobSize on success.
 */
Status serialize(
    const CalibrationTarget& target,
    uint8_t* outBuffer,
    uint16_t bufferSize,
    uint16_t* outWrittenLength = nullptr);

/**
 * @brief Validate Magic, CRC16, and parameter ranges of a raw byte buffer.
 */
Status validate(const uint8_t* buffer, uint16_t length);

/**
 * @brief Deserialize and validate a raw byte buffer into a CalibrationBlob.
 */
Status deserialize(
    const uint8_t* buffer,
    uint16_t length,
    CalibrationBlob& outBlob);

/**
 * @brief Patch calibration parameters from a CalibrationBlob onto a motor.
 *
 * Firmware-initialized non-calibration fields (pole pairs, gear ratio, frequencies,
 * PID gains, stability and protection limits) are preserved. If validation fails,
 * the motor configuration is left unchanged.
 */
Status apply(const CalibrationTarget& target, const CalibrationBlob& blob);

/**
 * @brief Deserialize, validate, and apply a raw calibration byte buffer in one call.
 */
Status deserializeAndApply(
    const CalibrationTarget& target,
    const uint8_t* buffer,
    uint16_t length);

} // namespace ConfigLoader
} // namespace Control
