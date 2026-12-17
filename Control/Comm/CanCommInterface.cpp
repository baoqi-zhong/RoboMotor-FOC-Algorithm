/**
 * @file CanCommInterface.cpp
 * @brief CAN short-frame CommInterface implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "CanCommInterface.hpp"

#include <string.h>

namespace Control::Comm
{

CanCommInterface::CanCommInterface(
    uint32_t rxBaseId_,
    uint32_t txBaseId_,
    TransmitFn transmitFn_,
    void* transmitContext_)
    : rxBaseId(rxBaseId_),
      txBaseId(txBaseId_),
      transmitFn(transmitFn_),
      transmitContext(transmitContext_)
{
}

bool CanCommInterface::pushRxCanFrame(uint32_t canId, const uint8_t* data, uint8_t length)
{
    if (canId < rxBaseId || canId > (rxBaseId + kCanBroadcastOffset))
    {
        return false;
    }
    if (data == nullptr || length < 1U || length > kCanMaxFrameSize)
    {
        return false;
    }

    const uint8_t cmdId = data[0];
    if (cmdId > kCanMaxCmdId)
    {
        return false;
    }

    const size_t writeIdx = rxWriteIndex.load(std::memory_order_relaxed);
    const size_t nextWriteIdx = (writeIdx + 1U) & kRxQueueMask;
    if (nextWriteIdx == rxReadIndex.load(std::memory_order_acquire))
    {
        rxOverflowCount += 1U;
        return false;
    }

    const uint8_t motorOffset = static_cast<uint8_t>(canId - rxBaseId);
    const uint8_t bodyLength = static_cast<uint8_t>(length - 1U);

    ShortFrame& slot = rxQueue[writeIdx];
    slot.motorId = (motorOffset == kCanBroadcastOffset)
                       ? HAL::kCommBroadcastMotorId
                       : motorOffset;
    slot.cmdId = cmdId;
    slot.bodyLength = bodyLength;
    if (bodyLength > 0U)
    {
        memcpy(slot.body, &data[1], bodyLength);
    }

    rxWriteIndex.store(nextWriteIdx, std::memory_order_release);
    return true;
}

HAL::CommError CanCommInterface::receivePacket(HAL::CommPacketView& outPacket)
{
    outPacket = {};

    const size_t readIdx = rxReadIndex.load(std::memory_order_relaxed);
    if (readIdx == rxWriteIndex.load(std::memory_order_acquire))
    {
        return HAL::CommError::NoPacket;
    }

    rxStagingFrame = rxQueue[readIdx];
    rxReadIndex.store((readIdx + 1U) & kRxQueueMask, std::memory_order_release);

    outPacket.motorId = rxStagingFrame.motorId;
    outPacket.cmdId = rxStagingFrame.cmdId;
    outPacket.sequence = rxSequence;
    outPacket.payload = (rxStagingFrame.bodyLength > 0U) ? rxStagingFrame.body : nullptr;
    outPacket.payloadLength = rxStagingFrame.bodyLength;
    rxSequence = static_cast<uint8_t>(rxSequence + 1U);
    return HAL::CommError::Ok;
}

HAL::CommError CanCommInterface::sendPacketImpl(
    uint8_t motorId,
    uint16_t cmdId,
    const uint8_t* payload,
    uint16_t payloadLength)
{
    if (transmitFn == nullptr)
    {
        return HAL::CommError::NotReady;
    }

    uint8_t txData[kCanMaxFrameSize] = {};
    txData[0] = static_cast<uint8_t>(cmdId & 0xFFU);
    if (payloadLength > 0U)
    {
        memcpy(&txData[1], payload, payloadLength);
    }

    const uint8_t motorOffset = (motorId == HAL::kCommBroadcastMotorId)
                                    ? kCanBroadcastOffset
                                    : motorId;
    const uint32_t canId = txBaseId + static_cast<uint32_t>(motorOffset);
    const uint8_t dlc = static_cast<uint8_t>(1U + payloadLength);

    if (!transmitFn(transmitContext, canId, txData, dlc))
    {
        return HAL::CommError::TransmitFailed;
    }

    txSequence = static_cast<uint8_t>(txSequence + 1U);
    return HAL::CommError::Ok;
}

} // namespace Control::Comm
