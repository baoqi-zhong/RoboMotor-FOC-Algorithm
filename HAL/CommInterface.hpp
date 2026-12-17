/**
 * @file CommInterface.hpp
 * @brief Generic communication transport base classes for algorithm-layer IO.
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

inline constexpr uint8_t kCommBroadcastMotorId = 0xFFU;

/**
 * @brief Transport capability tier used to gate unsupported packet types/sizes.
 */
enum class CommCapability : uint8_t
{
    CanShortFrame = 0, // CAN ID selects motorId (4-bit); payload[0]=cmdId (0x00..0x0F) + up to 7-byte body
    VariableLength,    // 16-bit cmdId + variable-length framed payload (UART / USB CDC / etc.)
};

enum class CommError : uint8_t
{
    Ok = 0,
    NotReady,
    InvalidMotorId,
    UnsupportedCmdId,
    PayloadTooLarge,
    BufferFull,
    TransmitFailed,
    NoPacket,
};

/**
 * @brief Non-owning view of one decoded packet delivered to the algorithm layer.
 *
 * The payload pointer holds the pure command/feedback body (without transport-level
 * motorId or CAN cmdId byte) and remains valid until the next receivePacket() call
 * on the same CommInterface instance.
 */
struct CommPacketView
{
    uint8_t motorId = 0U;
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
 * @brief Generic packet-oriented IO handle consumed by the FOC algorithm layer.
 *
 * Concrete user/platform bindings (CAN, UART, USB CDC, etc.) implement either
 * CanShortFrame or VariableLength capability. sendPacket() validates motorId,
 * cmdId, and payloadLength against the transport capability before dispatching.
 */
class CommInterface
{
public:
    static constexpr uint8_t kCanMaxMotorId = 0x0EU;       // 0..14 (0x0F reserved for broadcast)
    static constexpr uint8_t kCanBroadcastOffset = 0x0FU;
    static constexpr uint16_t kCanMaxCmdId = 0x000FU;      // 4-bit CAN-compatible cmdId
    static constexpr uint16_t kCanMaxFrameSize = 8U;       // 1B cmdId + up to 7B body
    static constexpr uint16_t kCanMaxPayloadSize = 7U;     // Pure body length after 1B cmdId

    virtual ~CommInterface() = default;

    virtual CommCapability getCapability() const = 0;
    virtual uint16_t getMaxPayloadSize() const = 0;
    virtual bool isReady() const { return true; }

    /**
     * @brief Pull pending data from hardware/driver buffers into internal RX storage.
     */
    virtual void poll() {}

    /**
     * @brief Validate capability limits and transmit one packet for motorId.
     * @param motorId Target/source motor ID (or kCommBroadcastMotorId for broadcast).
     * @param cmdId Protocol command ID (0x0000..0x000F reserved for CAN-compatible commands).
     * @param payload Pure command/feedback body bytes.
     * @param payloadLength Length of payload in bytes.
     */
    CommError sendPacket(
        uint8_t motorId,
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
            if (motorId > kCanMaxMotorId && motorId != kCommBroadcastMotorId)
            {
                return CommError::InvalidMotorId;
            }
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

        return sendPacketImpl(motorId, cmdId, payload, payloadLength);
    }

    /**
     * @brief Extract one complete, validated packet into outPacket.
     * @return CommError::Ok on success, CommError::NoPacket if no complete packet is ready.
     */
    virtual CommError receivePacket(CommPacketView& outPacket) = 0;

protected:
    virtual CommError sendPacketImpl(
        uint8_t motorId,
        uint16_t cmdId,
        const uint8_t* payload,
        uint16_t payloadLength) = 0;
};

} // namespace HAL
