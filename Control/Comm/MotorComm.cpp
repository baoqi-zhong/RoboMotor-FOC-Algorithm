/**
 * @file MotorComm.cpp
 * @brief Algorithm-layer dual-channel communication manager implementation.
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
namespace
{

uint8_t collectUniqueInterfaces(
    HAL::CommInterface* const* candidates,
    uint8_t candidateCount,
    HAL::CommInterface** uniqueOut)
{
    uint8_t uniqueCount = 0U;
    for (uint8_t i = 0U; i < candidateCount; ++i)
    {
        HAL::CommInterface* iface = candidates[i];
        if (iface == nullptr)
        {
            continue;
        }

        bool seen = false;
        for (uint8_t j = 0U; j < uniqueCount; ++j)
        {
            if (uniqueOut[j] == iface)
            {
                seen = true;
                break;
            }
        }
        if (!seen)
        {
            uniqueOut[uniqueCount++] = iface;
        }
    }
    return uniqueCount;
}

} // namespace

MotorComm::MotorComm(uint32_t disconnectTimeoutMs_)
    : disconnectTimeoutMs(disconnectTimeoutMs_)
{
}

bool MotorComm::registerMotor(
    uint8_t motorId,
    Motor& motor,
    HAL::CommInterface* shortComm,
    HAL::CommInterface* longComm)
{
    if (motorId >= kMaxMotors)
    {
        return false;
    }
    if (shortComm != nullptr && shortComm->getCapability() != HAL::CommCapability::CanShortFrame)
    {
        return false;
    }
    if (longComm != nullptr && longComm->getCapability() != HAL::CommCapability::VariableLength)
    {
        return false;
    }

    MotorSlot& slot = slots[motorId];
    slot.motor = &motor;
    slot.shortComm = shortComm;
    slot.longComm = longComm;
    slot.msSinceLastRx = 0U;
    slot.connected = false;
    slot.calibrationMode = false;
    slot.timeoutDisableSent = false;
    return true;
}

bool MotorComm::registerShortComm(uint8_t motorId, HAL::CommInterface* shortComm)
{
    if (motorId >= kMaxMotors || slots[motorId].motor == nullptr)
    {
        return false;
    }
    if (shortComm != nullptr && shortComm->getCapability() != HAL::CommCapability::CanShortFrame)
    {
        return false;
    }

    MotorSlot& slot = slots[motorId];
    slot.shortComm = shortComm;
    if (!slot.calibrationMode)
    {
        slot.msSinceLastRx = 0U;
        slot.connected = false;
        slot.timeoutDisableSent = false;
    }
    return true;
}

bool MotorComm::registerLongComm(uint8_t motorId, HAL::CommInterface* longComm)
{
    if (motorId >= kMaxMotors || slots[motorId].motor == nullptr)
    {
        return false;
    }
    if (longComm != nullptr && longComm->getCapability() != HAL::CommCapability::VariableLength)
    {
        return false;
    }

    MotorSlot& slot = slots[motorId];
    const bool wasInCalibration = slot.calibrationMode;
    slot.longComm = longComm;

    if (longComm == nullptr && wasInCalibration)
    {
        slot.calibrationMode = false;
        slot.msSinceLastRx = 0U;
        slot.connected = false;
        slot.timeoutDisableSent = false;
        submitDisable(slot);
    }
    return true;
}

void MotorComm::refreshSlotActivity(MotorSlot& slot)
{
    slot.msSinceLastRx = 0U;
    slot.connected = true;
    slot.timeoutDisableSent = false;
}

void MotorComm::submitDisable(MotorSlot& slot)
{
    if (slot.motor == nullptr)
    {
        return;
    }

    MotionControllerInput disableInput{};
    disableInput.enable = false;
    slot.motor->controlSnapshot.forceSubmit(disableInput);
}

void MotorComm::setCalibrationMode(
    uint8_t motorId,
    HAL::CommInterface* source,
    bool enableCalibration)
{
    const uint8_t startIdx = (motorId == kBroadcastMotorId) ? 0U : motorId;
    const uint8_t endIdx = (motorId == kBroadcastMotorId) ? kMaxMotors : static_cast<uint8_t>(motorId + 1U);

    for (uint8_t i = startIdx; i < endIdx && i < kMaxMotors; ++i)
    {
        MotorSlot& slot = slots[i];
        if (slot.motor == nullptr || slot.longComm != source)
        {
            continue;
        }

        if (enableCalibration)
        {
            if (!slot.calibrationMode)
            {
                slot.calibrationMode = true;
                submitDisable(slot);
            }
            refreshSlotActivity(slot);
        }
        else
        {
            if (slot.calibrationMode)
            {
                slot.calibrationMode = false;
                submitDisable(slot);
            }
            slot.msSinceLastRx = 0U;
            slot.connected = false;
            slot.timeoutDisableSent = false;
        }
    }
}

void MotorComm::applyControlOrHeartbeat(uint8_t motorId, const HAL::CommPacketView& packet)
{
    MotorSlot& slot = slots[motorId];
    if (slot.motor == nullptr)
    {
        return;
    }

    if (packet.cmdId == static_cast<uint16_t>(CmdId::Heartbeat))
    {
        refreshSlotActivity(slot);
        return;
    }

    MotionControllerInput controlInput{};
    if (decodeControlCommand(
            packet.cmdId,
            packet.payload,
            packet.payloadLength,
            controlInput))
    {
        refreshSlotActivity(slot);
        slot.motor->controlSnapshot.forceSubmit(controlInput);
    }
}

void MotorComm::handleLongPacket(HAL::CommInterface* source, const HAL::CommPacketView& packet)
{
    /* Higher-priority calibration mode switch command (long channel only). */
    if (packet.cmdId == static_cast<uint16_t>(CmdId::CalibrationMode))
    {
        if (packet.payload != nullptr && packet.payloadLength >= 1U)
        {
            setCalibrationMode(packet.motorId, source, packet.payload[0] != 0U);
        }
        return;
    }

    const bool isControlOrHeartbeat =
        (packet.cmdId == static_cast<uint16_t>(CmdId::Heartbeat)) ||
        (packet.cmdId >= static_cast<uint16_t>(CmdId::ControlDisable) &&
         packet.cmdId <= static_cast<uint16_t>(CmdId::ControlDirectDuty));

    if (isControlOrHeartbeat)
    {
        const uint8_t startIdx = (packet.motorId == kBroadcastMotorId) ? 0U : packet.motorId;
        const uint8_t endIdx =
            (packet.motorId == kBroadcastMotorId) ? kMaxMotors : static_cast<uint8_t>(packet.motorId + 1U);

        for (uint8_t i = startIdx; i < endIdx && i < kMaxMotors; ++i)
        {
            MotorSlot& slot = slots[i];
            if (slot.motor == nullptr || slot.longComm != source)
            {
                continue;
            }
            /*
             * Long channel handles control when in calibration mode, or when no
             * CAN short channel is bound to this motor.
             */
            if (slot.calibrationMode || slot.shortComm == nullptr)
            {
                applyControlOrHeartbeat(i, packet);
            }
        }
        return;
    }

    /* Forward extended variable-length commands (config / calibration) to extension handler. */
    if (extendedHandler != nullptr)
    {
        extendedHandler(extendedHandlerContext, packet);
    }
}

void MotorComm::handleShortPacket(HAL::CommInterface* source, const HAL::CommPacketView& packet)
{
    const uint8_t startIdx = (packet.motorId == kBroadcastMotorId) ? 0U : packet.motorId;
    const uint8_t endIdx =
        (packet.motorId == kBroadcastMotorId) ? kMaxMotors : static_cast<uint8_t>(packet.motorId + 1U);

    for (uint8_t i = startIdx; i < endIdx && i < kMaxMotors; ++i)
    {
        MotorSlot& slot = slots[i];
        if (slot.motor == nullptr || slot.shortComm != source)
        {
            continue;
        }
        /* Ignore all CAN short-frame control while the motor is in calibration mode. */
        if (slot.calibrationMode)
        {
            continue;
        }
        applyControlOrHeartbeat(i, packet);
    }
}

void MotorComm::pollLongChannels()
{
    HAL::CommInterface* candidates[kMaxMotors] = {};
    HAL::CommInterface* uniqueLongs[kMaxMotors] = {};
    for (uint8_t i = 0U; i < kMaxMotors; ++i)
    {
        candidates[i] = slots[i].longComm;
    }

    const uint8_t count = collectUniqueInterfaces(candidates, kMaxMotors, uniqueLongs);
    for (uint8_t i = 0U; i < count; ++i)
    {
        HAL::CommInterface* iface = uniqueLongs[i];
        iface->poll();

        HAL::CommPacketView packet{};
        while (iface->receivePacket(packet) == HAL::CommError::Ok)
        {
            handleLongPacket(iface, packet);
        }
    }
}

void MotorComm::pollShortChannels()
{
    HAL::CommInterface* candidates[kMaxMotors] = {};
    HAL::CommInterface* uniqueShorts[kMaxMotors] = {};
    for (uint8_t i = 0U; i < kMaxMotors; ++i)
    {
        candidates[i] = slots[i].shortComm;
    }

    const uint8_t count = collectUniqueInterfaces(candidates, kMaxMotors, uniqueShorts);
    for (uint8_t i = 0U; i < count; ++i)
    {
        HAL::CommInterface* iface = uniqueShorts[i];
        iface->poll();

        HAL::CommPacketView packet{};
        while (iface->receivePacket(packet) == HAL::CommError::Ok)
        {
            handleShortPacket(iface, packet);
        }
    }
}

void MotorComm::update(uint32_t dtMs)
{
    /* Advance silence timers before polling so packets received on this tick reset to 0. */
    if (disconnectTimeoutMs > 0U)
    {
        for (uint8_t i = 0U; i < kMaxMotors; ++i)
        {
            MotorSlot& slot = slots[i];
            if (slot.motor == nullptr)
            {
                continue;
            }

            if (slot.msSinceLastRx < disconnectTimeoutMs)
            {
                const uint32_t remaining = disconnectTimeoutMs - slot.msSinceLastRx;
                slot.msSinceLastRx += (dtMs < remaining) ? dtMs : remaining;
            }
        }
    }

    /* Long channel runs first so calibration mode preempts short CAN frames in the same tick. */
    pollLongChannels();
    pollShortChannels();

    if (disconnectTimeoutMs == 0U)
    {
        return;
    }

    /* Enforce communication-loss watchdog: switch to Disabled after disconnectTimeoutMs. */
    for (uint8_t i = 0U; i < kMaxMotors; ++i)
    {
        MotorSlot& slot = slots[i];
        if (slot.motor == nullptr)
        {
            continue;
        }

        if (slot.msSinceLastRx >= disconnectTimeoutMs)
        {
            slot.connected = false;
            if (!slot.timeoutDisableSent)
            {
                submitDisable(slot);
                slot.timeoutDisableSent = true;
            }
        }
    }
}

HAL::CommInterface* MotorComm::getShortComm(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return nullptr;
    }
    return slots[motorId].shortComm;
}

HAL::CommInterface* MotorComm::getLongComm(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return nullptr;
    }
    return slots[motorId].longComm;
}

HAL::CommInterface* MotorComm::getActiveComm(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return nullptr;
    }

    const MotorSlot& slot = slots[motorId];
    if (slot.calibrationMode)
    {
        return slot.longComm;
    }
    return (slot.shortComm != nullptr) ? slot.shortComm : slot.longComm;
}

HAL::CommError MotorComm::sendTelemetryFeedback(uint8_t motorId)
{
    if (motorId >= kMaxMotors || slots[motorId].motor == nullptr)
    {
        return HAL::CommError::InvalidMotorId;
    }

    HAL::CommInterface* activeComm = getActiveComm(motorId);
    if (activeComm == nullptr)
    {
        return HAL::CommError::NotReady;
    }

    const TelemetryFeedbackSnapshot snapshot =
        slots[motorId].motor->feedbackSnapshot.getTelemetryFeedbackSnapshot();
    uint8_t body[kCompactTelemetryBodySize] = {};
    encodeCompactTelemetry(snapshot, body);

    return activeComm->sendPacket(
        motorId,
        static_cast<uint16_t>(CmdId::FeedbackTelemetry),
        body,
        kCompactTelemetryBodySize);
}

void MotorComm::sendConnectedTelemetryFeedback()
{
    for (uint8_t i = 0U; i < kMaxMotors; ++i)
    {
        if (slots[i].motor != nullptr && slots[i].connected)
        {
            (void)sendTelemetryFeedback(i);
        }
    }
}

bool MotorComm::isMotorConnected(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return false;
    }
    return slots[motorId].connected;
}

bool MotorComm::isInCalibrationMode(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return false;
    }
    return slots[motorId].calibrationMode;
}

uint32_t MotorComm::getMotorDisconnectElapsedMs(uint8_t motorId) const
{
    if (motorId >= kMaxMotors)
    {
        return 0U;
    }
    return slots[motorId].msSinceLastRx;
}

} // namespace Control::Comm
