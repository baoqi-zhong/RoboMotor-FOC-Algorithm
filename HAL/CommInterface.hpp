/**
 * @file CommInterface.hpp
 * @brief Generic single-endpoint communication transport base classes for algorithm-layer IO.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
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

namespace HAL
{

/**
 * @brief Transport capability tier used to gate unsupported packet types/sizes.
 */
enum class CommCapability : uint8_t
{
    CanShortFrame = 0, // CAN frame for one motor: payload[0]=cmdId (0x00..0x0F) + up to 7-byte body
    VariableLength,    // 16-bit cmdId + variable-length framed payload (UART / USB CDC / etc.)
};

enum class CommError : uint8_t
{
    Ok = 0,
    NotReady,
    UnsupportedCmdId,
    PayloadTooLarge,
    BufferFull,
    TransmitFailed,
    NoPacket,
};

/**
 * @brief Non-owning view of one decoded packet delivered to a single motor controller.
 *
 * The payload pointer remains valid until the next receivePacket() call on the
 * same CommInterface instance.
 */
struct CommPacketView
{
    uint16_t cmdId = 0U;
    uint8_t sequence = 0U;
    const uint8_t* payload = nullptr;
    uint16_t payloadLength = 0U;
};

/**
 * @brief Minimal non-blocking byte stream abstraction for UART / USB CDC bindings.
 */
class ByteStream
{
public:
    virtual ~ByteStream() = default;

    virtual bool isReady() const { return true; }

    /**
     * @brief Non-blocking read of up to maxLength bytes.
     * @return Number of bytes read (0 when no data is available).
     */
    virtual size_t read(uint8_t* buffer, size_t maxLength) = 0;

    /**
     * @brief Write bytes to the underlying stream.
     * @return Number of bytes written.
     */
    virtual size_t write(const uint8_t* data, size_t length) = 0;
};

/**
 * @brief Generic packet-oriented IO handle bound to one motor in the algorithm layer.
 *
 * The algorithm layer is agnostic to multi-motor bus topologies; multi-motor
 * routing/demuxing (if needed) is handled in the user layer behind this interface.
 */
class CommInterface
{
public:
    static constexpr uint16_t kCanMaxCmdId = 0x000FU;  // 4-bit CAN-compatible cmdId
    static constexpr uint16_t kCanMaxFrameSize = 8U;   // 1B cmdId + up to 7B body
    static constexpr uint16_t kCanMaxPayloadSize = 7U; // Pure body length after 1B cmdId

    virtual ~CommInterface() = default;

    virtual CommCapability getCapability() const = 0;
    virtual uint16_t getMaxPayloadSize() const = 0;
    virtual bool isReady() const { return true; }

    /**
     * @brief Pull pending data from hardware/driver buffers into internal RX storage.
     */
    virtual void poll() {}

    /**
     * @brief Validate capability limits and transmit one packet.
     */
    CommError sendPacket(
        uint16_t cmdId,
        const uint8_t* payload,
        uint16_t payloadLength)
    {
        if (!isReady())
        {
            return CommError::NotReady;
        }
        if (payloadLength > 0U && payload == nullptr)
        {
            return CommError::PayloadTooLarge;
        }
        if (getCapability() == CommCapability::CanShortFrame)
        {
            if (cmdId > kCanMaxCmdId)
            {
                return CommError::UnsupportedCmdId;
            }
            if (payloadLength > kCanMaxPayloadSize)
            {
                return CommError::PayloadTooLarge;
            }
        }
        if (payloadLength > getMaxPayloadSize())
        {
            return CommError::PayloadTooLarge;
        }

        return sendPacketImpl(cmdId, payload, payloadLength);
    }

    /**
     * @brief Extract one complete, validated packet into outPacket.
     * @return CommError::Ok on success, CommError::NoPacket if no complete packet is ready.
     */
    virtual CommError receivePacket(CommPacketView& outPacket) = 0;

protected:
    virtual CommError sendPacketImpl(
        uint16_t cmdId,
        const uint8_t* payload,
        uint16_t payloadLength) = 0;
};

} // namespace HAL
