/**
 * @file MotorComm.cpp
 * @brief Single-motor dual-channel communication controller implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "MotorComm.hpp"

namespace Control::Comm
{

MotorComm::MotorComm(Motor& motor_)
    : motor(motor_)
{
}

bool MotorComm::registerShortComm(HAL::CommInterface* shortComm_)
{
    if (shortComm_ != nullptr && shortComm_->getCapability() != HAL::CommCapability::CanShortFrame)
    {
        return false;
    }

    const bool changed = (shortComm != shortComm_);
    shortComm = shortComm_;
    if (changed && !calibrationMode)
    {
        commSeen = false;
        motor.resetControlInputTimeout();
    }
    return true;
}

bool MotorComm::registerLongComm(HAL::CommInterface* longComm_)
{
    if (longComm_ != nullptr && longComm_->getCapability() != HAL::CommCapability::VariableLength)
    {
        return false;
    }

    const bool changed = (longComm != longComm_);
    const bool wasInCalibration = calibrationMode;
    longComm = longComm_;

    if (changed)
    {
        motor.resetControlInputTimeout();
    }

    if (longComm == nullptr && wasInCalibration)
    {
        calibrationMode = false;
        commSeen = false;
        submitDisable();
    }
    return true;
}

void MotorComm::submitDisable()
{
    MotionControllerInput disableInput{};
    disableInput.enable = false;
    motor.controlSnapshot.forceSubmit(disableInput);
}

void MotorComm::setCalibrationMode(bool enableCalibration)
{
    if (enableCalibration)
    {
        if (!calibrationMode)
        {
            calibrationMode = true;
            submitDisable();
        }
        commSeen = true;
        motor.resetControlInputTimeout();
    }
    else
    {
        if (calibrationMode)
        {
            calibrationMode = false;
            submitDisable();
        }
        commSeen = false;
        motor.resetControlInputTimeout();
    }
}

void MotorComm::applyControlOrHeartbeat(const HAL::CommPacketView& packet)
{
    if (packet.cmdId == static_cast<uint16_t>(CmdId::Heartbeat))
    {
        commSeen = true;
        motor.resetControlInputTimeout();
        return;
    }

    MotionControllerInput controlInput{};
    if (decodeControlCommand(
            packet.cmdId,
            packet.payload,
            packet.payloadLength,
            controlInput))
    {
        commSeen = true;
        motor.controlSnapshot.forceSubmit(controlInput);
    }
}

void MotorComm::handleLongPacket(const HAL::CommPacketView& packet)
{
    /* Higher-priority calibration mode switch command (long channel only). */
    if (packet.cmdId == static_cast<uint16_t>(CmdId::CalibrationMode))
    {
        if (packet.payload != nullptr && packet.payloadLength >= 1U)
        {
            setCalibrationMode(packet.payload[0] != 0U);
            (void)sendCommandAck(packet.cmdId, packet.sequence, CommandAckError::Ok);
        }
        else
        {
            (void)sendCommandAck(packet.cmdId, packet.sequence, CommandAckError::InvalidPayload);
        }
        return;
    }

    const bool isControlOrHeartbeat =
        (packet.cmdId == static_cast<uint16_t>(CmdId::Heartbeat)) ||
        (packet.cmdId >= static_cast<uint16_t>(CmdId::ControlDisable) &&
         packet.cmdId <= static_cast<uint16_t>(CmdId::ControlDirectDuty));

    if (isControlOrHeartbeat)
    {
        if (calibrationMode || shortComm == nullptr)
        {
            applyControlOrHeartbeat(packet);
        }
        return;
    }

    /* Keep comm link alive while host executes config / extended commands. */
    commSeen = true;
    motor.resetControlInputTimeout();

    /* Forward extended variable-length commands (config / calibration) to extension handler. */
    if (extendedHandler != nullptr)
    {
        extendedHandler(extendedHandlerContext, packet);
    }
    else
    {
        (void)sendCommandAck(packet.cmdId, packet.sequence, CommandAckError::UnsupportedCommand);
    }
}

void MotorComm::handleShortPacket(const HAL::CommPacketView& packet)
{
    /* Ignore all CAN short-frame control while in calibration mode. */
    if (calibrationMode)
    {
        return;
    }

    applyControlOrHeartbeat(packet);
}

void MotorComm::update()
{
    /* Long channel runs first so calibration mode preempts short CAN frames in the same tick. */
    if (longComm != nullptr)
    {
        longComm->poll();
        HAL::CommPacketView packet{};
        while (longComm->receivePacket(packet) == HAL::CommError::Ok)
        {
            handleLongPacket(packet);
        }
    }

    if (shortComm != nullptr)
    {
        shortComm->poll();
        HAL::CommPacketView packet{};
        while (shortComm->receivePacket(packet) == HAL::CommError::Ok)
        {
            handleShortPacket(packet);
        }
    }

    if (motor.isControlInputTimedOut())
    {
        commSeen = false;
    }
}

HAL::CommInterface* MotorComm::getActiveComm() const
{
    if (calibrationMode)
    {
        return longComm;
    }
    return (shortComm != nullptr) ? shortComm : longComm;
}

HAL::CommError MotorComm::sendTelemetryFeedback()
{
    HAL::CommInterface* activeComm = getActiveComm();
    if (activeComm == nullptr)
    {
        return HAL::CommError::NotReady;
    }

    const TelemetryFeedbackSnapshot snapshot =
        motor.feedbackSnapshot.getTelemetryFeedbackSnapshot();
    uint8_t body[kCompactTelemetryBodySize] = {};
    encodeCompactTelemetry(snapshot, body);

    return activeComm->sendPacket(
        static_cast<uint16_t>(CmdId::FeedbackTelemetry),
        body,
        kCompactTelemetryBodySize);
}

HAL::CommError MotorComm::sendCommandAck(
    uint16_t ackedCmdId,
    uint8_t ackedSeq,
    CommandAckError errorCode)
{
    HAL::CommInterface* targetComm = (longComm != nullptr) ? longComm : getActiveComm();
    if (targetComm == nullptr)
    {
        return HAL::CommError::NotReady;
    }

    uint8_t body[kCommandAckBodySize] = {};
    encodeCommandAck(ackedCmdId, ackedSeq, errorCode, body);
    return targetComm->sendPacket(
        static_cast<uint16_t>(CmdId::CommandAck),
        body,
        kCommandAckBodySize);
}

bool MotorComm::isConnected() const
{
    return commSeen && !motor.isControlInputTimedOut();
}

} // namespace Control::Comm
