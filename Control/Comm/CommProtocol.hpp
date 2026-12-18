/**
 * @file CommProtocol.hpp
 * @brief Command IDs and compact CAN/Stream shared payload codecs for FOC communication.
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
#include <string.h>

#include "CommInterface.hpp"
#include "Math.hpp"
#include "MotionController.hpp"
#include "MotorSnapshot.hpp"

namespace Control::Comm
{

/**
 * @brief Unified single-motor protocol command IDs.
 *
 * - 0x0000 .. 0x000F (4-bit): Reserved for CAN-compatible short frames (body <= 7 bytes).
 *   On CAN, Data[0] carries cmdId and Data[1..7] carries the body.
 * - 0x0010 .. 0xFFFF:         Variable-length channels only (USB CDC / UART / etc.).
 *   Sending these on a CanShortFrame transport returns UnsupportedCmdId.
 */
enum class CmdId : uint16_t
{
    /* CAN-compatible short commands (0x0000 .. 0x000F, pure body <= 7 bytes) */
    Heartbeat           = 0x0000U, // body: empty (0B)
    ControlDisable      = 0x0001U, // body: empty (0B)
    ControlTorque       = 0x0002U, // body: [torqueMode:1B][targetIq:f32][opt targetId_mA:i16] (5B or 7B)
    ControlSpeed        = 0x0003U, // body: [torqueMode:1B][targetVelocity:f32] (5B)
    ControlPosition     = 0x0004U, // body: [flags:1B][targetPosition:f32] (5B)
    ControlOpenLoopVolt = 0x0005U, // body: [angleQ16:u16][Ud_mV:i16][Uq_mV:i16] (6B)
    ControlOpenLoopSpd  = 0x0006U, // body: [targetVelocity:f32][Ud_mV:i16] (6B)
    ControlDirectDuty   = 0x0007U, // body: [dutyA_q16:u16][dutyB_q16:u16][dutyC_q16:u16] (6B)

    FeedbackTelemetry   = 0x0008U, // body: [state_err:1B][Iq_mA:i16][Q16_enc:u16][vel_cRadS:i16] (7B)
    CommandAck          = 0x0009U, // body: [ackedCmdId:u16][ackedSeq:1B][errCode:1B] (4B)

    /* 0x000A .. 0x000F reserved for future CAN-compatible short frames */

    /* Variable-length channel commands (0x0010+, not supported on Classic CAN) */
    CalibrationMode     = 0x0010U, // body: [enter:1B] (1 = enter calibration mode, 0 = exit)
    FeedbackCalibration = 0x0011U, // Extended calibration snapshot stream
    ConfigRead          = 0x0012U, // Req body: empty (0B); Resp body: CalibrationBlob (197B)
    ConfigWrite         = 0x0013U, // Req body: CalibrationBlob (197B) -> stages in RAM + CommandAck
    ConfigApply         = 0x0014U, // Req body: empty (0B, apply staged) or CalibrationBlob (197B) -> CommandAck
    ConfigSaveFlash     = 0x0015U, // Req body: empty (0B, save active config to NVM) -> CommandAck
};

enum class CommandAckError : uint8_t
{
    Ok                 = 0x00U,
    InvalidPayload     = 0x01U,
    InvalidMagic       = 0x02U,
    InvalidCrc         = 0x03U,
    InvalidParameter   = 0x04U,
    MotorNotDisabled   = 0x05U,
    NoStagedConfig     = 0x06U,
    StorageError       = 0x07U,
    UnsupportedCommand = 0x08U,
};

inline constexpr uint16_t kCommandAckBodySize = 4U;

namespace CompactTelemetryErrorBits
{
constexpr uint8_t overUnderVoltage = 1U << 0U;
constexpr uint8_t overCurrent      = 1U << 1U;
constexpr uint8_t currentSensor    = 1U << 2U;
constexpr uint8_t initTimeout      = 1U << 3U; // adcCalibrationTimeout | gateDriverInitTimeout
constexpr uint8_t gateDriver       = 1U << 4U;
} // namespace CompactTelemetryErrorBits

inline constexpr uint16_t kCompactTelemetryBodySize = 7U;
inline constexpr uint16_t kCalibrationFeedbackBodySize = 36U;

struct CalibrationFeedbackSample
{
    uint8_t state = 0U;
    uint8_t errorStatus = 0U;
    bool motorReady = false;

    uint16_t rawHallA = 0U;
    uint16_t rawHallB = 0U;
    uint16_t Q16_rawEncoder = 0U;
    uint16_t Q16_encoder = 0U;
    uint16_t Q16_electricAngle = 0U;

    float measuredIA = 0.0f;
    float measuredIB = 0.0f;
    float measuredIC = 0.0f;
    float measuredVbus = 0.0f;
    float RAD_accumulatedShaftAngle = 0.0f;
    float RAD_shaftAngularVelocity = 0.0f;
};

inline uint16_t readLeU16(const uint8_t* ptr)
{
    return static_cast<uint16_t>(
        static_cast<uint16_t>(ptr[0]) |
        (static_cast<uint16_t>(ptr[1]) << 8U));
}

inline int16_t readLeI16(const uint8_t* ptr)
{
    return static_cast<int16_t>(readLeU16(ptr));
}

inline float readLeF32(const uint8_t* ptr)
{
    float value = 0.0f;
    memcpy(&value, ptr, sizeof(float));
    return value;
}

inline void writeLeU16(uint8_t* ptr, uint16_t value)
{
    ptr[0] = static_cast<uint8_t>(value & 0xFFU);
    ptr[1] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
}

inline void writeLeI16(uint8_t* ptr, int16_t value)
{
    writeLeU16(ptr, static_cast<uint16_t>(value));
}

inline void writeLeF32(uint8_t* ptr, float value)
{
    memcpy(ptr, &value, sizeof(float));
}

inline void encodeCommandAck(
    uint16_t ackedCmdId,
    uint8_t ackedSeq,
    CommandAckError errorCode,
    uint8_t outBody[kCommandAckBodySize])
{
    writeLeU16(&outBody[0], ackedCmdId);
    outBody[2] = ackedSeq;
    outBody[3] = static_cast<uint8_t>(errorCode);
}

inline int16_t saturateFloatToI16(float value)
{
    if (value >= 32767.0f)
    {
        return INT16_MAX;
    }
    if (value <= -32768.0f)
    {
        return INT16_MIN;
    }
    return static_cast<int16_t>(value);
}

/**
 * @brief Encode a compact 7-byte TelemetryFeedbackSnapshot body (CAN + Stream compatible).
 *
 * Pure body layout (7 bytes, little-endian):
 *   [0]    : ((state & 0x07) << 5) | compactErrorBits(5 bits)
 *   [1..2] : measuredIq in mA (int16_t, 1 mA/LSB)
 *   [3..4] : Q16_encoder (uint16_t)
 *   [5..6] : shaftAngularVelocity in 0.01 rad/s (int16_t)
 *
 * On CAN:  CAN ID = txBaseId + motorId, Data = [cmdId=0x08][body 0..6] (8 bytes total).
 * On CDC:  cmd_id = 0x0008, data = [motorId][body 0..6] (8 bytes total).
 */
inline void encodeCompactTelemetry(
    const TelemetryFeedbackSnapshot& snapshot,
    uint8_t outBody[kCompactTelemetryBodySize])
{
    uint8_t compactErrors = 0U;
    if ((snapshot.errorStatus & TelemetryFeedbackErrorBits::overUnderVoltage) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::overUnderVoltage;
    }
    if ((snapshot.errorStatus & TelemetryFeedbackErrorBits::overCurrent) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::overCurrent;
    }
    if ((snapshot.errorStatus & TelemetryFeedbackErrorBits::currentSensor) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::currentSensor;
    }
    if ((snapshot.errorStatus &
         (TelemetryFeedbackErrorBits::adcCalibrationTimeout |
          TelemetryFeedbackErrorBits::gateDriverInitTimeout)) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::initTimeout;
    }
    if ((snapshot.errorStatus & TelemetryFeedbackErrorBits::gateDriver) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::gateDriver;
    }

    outBody[0] = static_cast<uint8_t>(((snapshot.state & 0x07U) << 5U) | compactErrors);
    writeLeI16(&outBody[1], saturateFloatToI16(snapshot.measuredIq * 1000.0f));
    writeLeU16(&outBody[3], snapshot.Q16_encoder);
    writeLeI16(&outBody[5], saturateFloatToI16(snapshot.RAD_shaftAngularVelocity * 100.0f));
}

/**
 * @brief Encode a 36-byte FeedbackCalibration (0x0011) body for VariableLength channels.
 */
inline void encodeCalibrationFeedback(
    const CalibrationFeedbackSample& sample,
    uint8_t outBody[kCalibrationFeedbackBodySize])
{
    uint8_t compactErrors = 0U;
    if ((sample.errorStatus & TelemetryFeedbackErrorBits::overUnderVoltage) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::overUnderVoltage;
    }
    if ((sample.errorStatus & TelemetryFeedbackErrorBits::overCurrent) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::overCurrent;
    }
    if ((sample.errorStatus & TelemetryFeedbackErrorBits::currentSensor) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::currentSensor;
    }
    if ((sample.errorStatus &
         (TelemetryFeedbackErrorBits::adcCalibrationTimeout |
          TelemetryFeedbackErrorBits::gateDriverInitTimeout)) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::initTimeout;
    }
    if ((sample.errorStatus & TelemetryFeedbackErrorBits::gateDriver) != 0U)
    {
        compactErrors |= CompactTelemetryErrorBits::gateDriver;
    }

    outBody[0] = static_cast<uint8_t>(((sample.state & 0x07U) << 5U) | compactErrors);
    outBody[1] = sample.motorReady ? 0x01U : 0x00U;
    writeLeU16(&outBody[2], sample.rawHallA);
    writeLeU16(&outBody[4], sample.rawHallB);
    writeLeU16(&outBody[6], sample.Q16_rawEncoder);
    writeLeU16(&outBody[8], sample.Q16_encoder);
    writeLeU16(&outBody[10], sample.Q16_electricAngle);
    writeLeF32(&outBody[12], sample.measuredIA);
    writeLeF32(&outBody[16], sample.measuredIB);
    writeLeF32(&outBody[20], sample.measuredIC);
    writeLeF32(&outBody[24], sample.measuredVbus);
    writeLeF32(&outBody[28], sample.RAD_accumulatedShaftAngle);
    writeLeF32(&outBody[32], sample.RAD_shaftAngularVelocity);
}

/**
 * @brief Decode a CAN-compatible control command body (0x0001..0x0007) into MotionControllerInput.
 * @return true if cmdId is a valid control command with sufficient body length.
 */
inline bool decodeControlCommand(
    uint16_t cmdId,
    const uint8_t* body,
    uint16_t bodyLength,
    MotionControllerInput& outInput)
{
    outInput = {};

    switch (static_cast<CmdId>(cmdId))
    {
        case CmdId::ControlDisable:
            outInput.enable = false;
            return true;

        case CmdId::ControlTorque:
            if (body == nullptr || bodyLength < 5U)
            {
                return false;
            }
            outInput.enable = true;
            outInput.motionControlMode = MotionControlMode::TorqueControl;
            outInput.torqueControlMode = (body[0] != 0U)
                                             ? TorqueControlMode::VoltageTorqueControl
                                             : TorqueControlMode::CurrentTorqueControl;
            outInput.targetIq = readLeF32(&body[1]);
            outInput.targetId = (bodyLength >= 7U)
                                    ? static_cast<float>(readLeI16(&body[5])) * 0.001f
                                    : 0.0f;
            return true;

        case CmdId::ControlSpeed:
            if (body == nullptr || bodyLength < 5U)
            {
                return false;
            }
            outInput.enable = true;
            outInput.motionControlMode = MotionControlMode::SpeedToTorqueControl;
            outInput.torqueControlMode = (body[0] != 0U)
                                             ? TorqueControlMode::VoltageTorqueControl
                                             : TorqueControlMode::CurrentTorqueControl;
            outInput.targetVelocity = readLeF32(&body[1]);
            return true;

        case CmdId::ControlPosition:
            if (body == nullptr || bodyLength < 5U)
            {
                return false;
            }
            outInput.enable = true;
            /* body[0] bit 0: 0 = PositionSpeedToTorque, 1 = PositionToTorque; bit 1: torqueMode */
            outInput.motionControlMode = ((body[0] & 0x01U) != 0U)
                                             ? MotionControlMode::PositionToTorqueControl
                                             : MotionControlMode::PositionSpeedToTorqueControl;
            outInput.torqueControlMode = ((body[0] & 0x02U) != 0U)
                                             ? TorqueControlMode::VoltageTorqueControl
                                             : TorqueControlMode::CurrentTorqueControl;
            outInput.targetPosition = readLeF32(&body[1]);
            return true;

        case CmdId::ControlOpenLoopVolt:
            if (body == nullptr || bodyLength < 6U)
            {
                return false;
            }
            outInput.enable = true;
            outInput.motionControlMode = MotionControlMode::OpenLoopVoltageControl;
            outInput.targetElectricAngleQ16 = readLeU16(&body[0]);
            outInput.targetUd = static_cast<float>(readLeI16(&body[2])) * 0.001f;
            outInput.targetUq = static_cast<float>(readLeI16(&body[4])) * 0.001f;
            return true;

        case CmdId::ControlOpenLoopSpd:
            if (body == nullptr || bodyLength < 6U)
            {
                return false;
            }
            outInput.enable = true;
            outInput.motionControlMode = MotionControlMode::SpeedToOpenLoopVoltageControl;
            outInput.targetVelocity = readLeF32(&body[0]);
            outInput.targetUd = static_cast<float>(readLeI16(&body[4])) * 0.001f;
            outInput.targetUq = 0.0f;
            return true;

        case CmdId::ControlDirectDuty:
            if (body == nullptr || bodyLength < 6U)
            {
                return false;
            }
            outInput.enable = true;
            outInput.motionControlMode = MotionControlMode::DirectDutyCycle;
            outInput.targetDutyA = static_cast<float>(readLeU16(&body[0])) / 65535.0f;
            outInput.targetDutyB = static_cast<float>(readLeU16(&body[2])) / 65535.0f;
            outInput.targetDutyC = static_cast<float>(readLeU16(&body[4])) / 65535.0f;
            return true;

        default:
            return false;
    }
}

} // namespace Control::Comm
