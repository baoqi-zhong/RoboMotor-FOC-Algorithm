/**
 * @file StreamCommInterface.hpp
 * @brief Variable-length framed stream transport (RoboMaster-style SOF/CRC8/CRC16)
 *        built on a static 1024-byte RX ring buffer with zero dynamic allocation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Frame layout:
 *   [0]        : SOF = 0xA5
 *   [1..2]     : data_length (uint16_t, little-endian; N = 1 + body_length)
 *   [3]        : seq         (uint8_t)
 *   [4]        : crc8        (CRC8 over bytes [0..3])
 *   [5..6]     : cmd_id      (uint16_t, little-endian; 0x0000..0x000F reserved for CAN)
 *   [7]        : motor_id    (uint8_t; 0..14 or 0xFF broadcast; omitted when N = 0)
 *   [8..6+N]   : body        (N - 1 bytes of command/feedback body)
 *   [7+N..8+N] : crc16       (uint16_t, little-endian, CRC16 over bytes [0..6+N])
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "CommInterface.hpp"

namespace Control::Comm
{

struct StreamCommStats
{
    uint32_t txPacketCount = 0U;
    uint32_t rxPacketCount = 0U;
    uint32_t rxHeaderCrcErrors = 0U;
    uint32_t rxLengthErrors = 0U;
    uint32_t rxPayloadCrcErrors = 0U;
    uint32_t rxRingOverflows = 0U;
    uint32_t rxSequenceGaps = 0U;
};

/**
 * @brief Framed variable-length CommInterface over any HAL::ByteStream (UART / USB CDC).
 *
 * Uses a 1024-byte RX ring buffer and 512-byte contiguous RX/TX staging buffers
 * with no dynamic memory allocation.
 */
class StreamCommInterface final : public HAL::CommInterface
{
public:
    static constexpr uint8_t kFrameSof = 0xA5U;
    static constexpr size_t kFrameHeaderBodySize = 4U;   // SOF(1) + len(2) + seq(1)
    static constexpr size_t kFrameHeaderSize = 5U;       // header body(4) + crc8(1)
    static constexpr size_t kFrameCmdIdSize = 2U;        // cmd_id(2)
    static constexpr size_t kFrameMotorIdSize = 1U;      // motor_id(1) inside data[0]
    static constexpr size_t kFrameTailCrcSize = 2U;      // crc16(2)
    static constexpr size_t kFrameOverheadSize =
        kFrameHeaderSize + kFrameCmdIdSize + kFrameTailCrcSize; // 9 bytes

    static constexpr size_t kRxRingBufferSize = 1024U;   // Power of 2 for fast wrap
    static constexpr size_t kMaxFrameSize = 512U;        // Contiguous assembly / TX buffer
    static constexpr uint16_t kMaxDataFieldSize =
        static_cast<uint16_t>(kMaxFrameSize - kFrameOverheadSize); // 503 bytes (motor_id + body)
    static constexpr uint16_t kMaxPayloadSize =
        static_cast<uint16_t>(kMaxDataFieldSize - kFrameMotorIdSize); // 502 bytes pure body

    static_assert((kRxRingBufferSize & (kRxRingBufferSize - 1U)) == 0U,
                  "kRxRingBufferSize must be a power of 2.");
    static_assert(kMaxFrameSize <= kRxRingBufferSize,
                  "kMaxFrameSize must fit inside kRxRingBufferSize.");

    explicit StreamCommInterface(HAL::ByteStream& stream_);

    HAL::CommCapability getCapability() const override
    {
        return HAL::CommCapability::VariableLength;
    }

    uint16_t getMaxPayloadSize() const override
    {
        return kMaxPayloadSize;
    }

    bool isReady() const override
    {
        return stream.isReady();
    }

    /**
     * @brief Pull available bytes from the underlying ByteStream into the 1 KB RX ring buffer.
     */
    void poll() override;

    /**
     * @brief Push raw bytes directly into the RX ring buffer.
     * @return Number of bytes appended.
     */
    size_t feedRxBytes(const uint8_t* data, size_t length);

    /**
     * @brief Stream-parse the 1 KB RX ring buffer and extract one valid packet into rxAssemblyBuffer.
     */
    HAL::CommError receivePacket(HAL::CommPacketView& outPacket) override;

    void resetRx();
    void resetStats();

    uint8_t getTxSequence() const { return txSequence; }
    uint8_t getLastRxSequence() const { return lastRxSequence; }
    const StreamCommStats& getStats() const { return stats; }
    size_t getRxBufferedBytes() const { return rxCount; }

protected:
    HAL::CommError sendPacketImpl(
        uint8_t motorId,
        uint16_t cmdId,
        const uint8_t* payload,
        uint16_t payloadLength) override;

private:
    static constexpr size_t kRxRingMask = kRxRingBufferSize - 1U;

    uint8_t peekRingByte(size_t offset) const;
    void copyFromRing(size_t offset, uint8_t* destination, size_t length) const;
    void discardFromRing(size_t length);

    HAL::ByteStream& stream;

    uint8_t rxRingBuffer[kRxRingBufferSize] = {};
    size_t rxHead = 0U;
    size_t rxCount = 0U;

    uint8_t rxAssemblyBuffer[kMaxFrameSize] = {};
    uint8_t txFrameBuffer[kMaxFrameSize] = {};

    uint8_t txSequence = 0U;
    uint8_t lastRxSequence = 0U;
    bool hasLastRxSequence = false;

    StreamCommStats stats = {};
};

} // namespace Control::Comm
