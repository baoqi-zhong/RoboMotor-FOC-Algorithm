/**
 * @file CanCommInterface.hpp
 * @brief Single-motor CAN short-frame CommInterface where CAN ID selects the motor
 *        and payload[0] carries cmdId (0x00..0x0F).
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include "CommInterface.hpp"

namespace Control::Comm
{

/**
 * @brief CAN short-frame transport for one motor endpoint.
 *
 * Mapping:
 *   - RX CAN ID      = rxCanId (plus optional broadcastRxCanId)
 *   - TX CAN ID      = txCanId
 *   - CAN Data[0]    = cmdId (0x00..0x0F)
 *   - CAN Data[1..7] = command/feedback body (0..7 bytes)
 */
class CanCommInterface final : public HAL::CommInterface
{
public:
    using TransmitFn = bool (*)(void* context, uint32_t canId, const uint8_t* data, uint8_t length);

    static constexpr uint32_t kNoBroadcastCanId = 0xFFFFFFFFU;
    static constexpr size_t kRxQueueCapacity = 16U;

    CanCommInterface(
        uint32_t rxCanId_,
        uint32_t txCanId_,
        TransmitFn transmitFn_,
        void* transmitContext_ = nullptr,
        uint32_t broadcastRxCanId_ = kNoBroadcastCanId);

    HAL::CommCapability getCapability() const override
    {
        return HAL::CommCapability::CanShortFrame;
    }

    uint16_t getMaxPayloadSize() const override
    {
        return kCanMaxPayloadSize;
    }

    bool isReady() const override
    {
        return transmitFn != nullptr;
    }

    /**
     * @brief Push one received CAN frame from CAN RX ISR or polling driver (SPSC lock-free).
     * @return true if canId matched rxCanId (or broadcastRxCanId), DLC >= 1, cmdId <= 0x0F,
     *         and the frame was enqueued.
     */
    bool pushRxCanFrame(uint32_t canId, const uint8_t* data, uint8_t length);

    HAL::CommError receivePacket(HAL::CommPacketView& outPacket) override;

    uint32_t getRxCanId() const { return rxCanId; }
    uint32_t getTxCanId() const { return txCanId; }
    uint32_t getRxOverflowCount() const { return rxOverflowCount; }

protected:
    HAL::CommError sendPacketImpl(
        uint16_t cmdId,
        const uint8_t* payload,
        uint16_t payloadLength) override;

private:
    struct ShortFrame
    {
        uint8_t cmdId = 0U;
        uint8_t bodyLength = 0U;
        uint8_t body[kCanMaxPayloadSize] = {};
    };

    static constexpr size_t kRxQueueMask = kRxQueueCapacity - 1U;
    static_assert((kRxQueueCapacity & (kRxQueueCapacity - 1U)) == 0U,
                  "kRxQueueCapacity must be a power of 2.");

    uint32_t rxCanId = 0U;
    uint32_t txCanId = 0U;
    uint32_t broadcastRxCanId = kNoBroadcastCanId;
    TransmitFn transmitFn = nullptr;
    void* transmitContext = nullptr;

    ShortFrame rxQueue[kRxQueueCapacity] = {};
    std::atomic<size_t> rxWriteIndex{0U};
    std::atomic<size_t> rxReadIndex{0U};
    ShortFrame rxStagingFrame = {};

    uint8_t txSequence = 0U;
    uint8_t rxSequence = 0U;
    uint32_t rxOverflowCount = 0U;
};

} // namespace Control::Comm
