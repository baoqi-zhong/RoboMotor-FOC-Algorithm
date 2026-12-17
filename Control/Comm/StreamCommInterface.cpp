/**
 * @file StreamCommInterface.cpp
 * @brief Framed stream communication transport implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "StreamCommInterface.hpp"

#include <string.h>

#include "CRC.hpp"

namespace Control::Comm
{

StreamCommInterface::StreamCommInterface(HAL::ByteStream& stream_)
    : stream(stream_)
{
}

uint8_t StreamCommInterface::peekRingByte(size_t offset) const
{
    return rxRingBuffer[(rxHead + offset) & kRxRingMask];
}

void StreamCommInterface::copyFromRing(size_t offset, uint8_t* destination, size_t length) const
{
    if (length == 0U)
    {
        return;
    }

    const size_t start = (rxHead + offset) & kRxRingMask;
    const size_t firstChunk = kRxRingBufferSize - start;
    if (length <= firstChunk)
    {
        memcpy(destination, &rxRingBuffer[start], length);
    }
    else
    {
        memcpy(destination, &rxRingBuffer[start], firstChunk);
        memcpy(destination + firstChunk, &rxRingBuffer[0], length - firstChunk);
    }
}

void StreamCommInterface::discardFromRing(size_t length)
{
    if (length >= rxCount)
    {
        rxHead = 0U;
        rxCount = 0U;
        return;
    }

    rxHead = (rxHead + length) & kRxRingMask;
    rxCount -= length;
}

size_t StreamCommInterface::feedRxBytes(const uint8_t* data, size_t length)
{
    if (data == nullptr || length == 0U)
    {
        return 0U;
    }

    const size_t freeSpace = kRxRingBufferSize - rxCount;
    if (length > freeSpace)
    {
        stats.rxRingOverflows += 1U;
        if (length >= kRxRingBufferSize)
        {
            data += (length - kRxRingBufferSize);
            length = kRxRingBufferSize;
            rxHead = 0U;
            rxCount = 0U;
        }
        else
        {
            discardFromRing(length - freeSpace);
        }
    }

    const size_t tail = (rxHead + rxCount) & kRxRingMask;
    const size_t firstChunk = kRxRingBufferSize - tail;
    if (length <= firstChunk)
    {
        memcpy(&rxRingBuffer[tail], data, length);
    }
    else
    {
        memcpy(&rxRingBuffer[tail], data, firstChunk);
        memcpy(&rxRingBuffer[0], data + firstChunk, length - firstChunk);
    }

    rxCount += length;
    return length;
}

void StreamCommInterface::poll()
{
    if (!stream.isReady())
    {
        return;
    }

    constexpr size_t kPollChunkSize = 64U;
    uint8_t tempBuffer[kPollChunkSize];

    for (uint8_t iter = 0U; iter < 4U; ++iter)
    {
        const size_t bytesRead = stream.read(tempBuffer, kPollChunkSize);
        if (bytesRead == 0U)
        {
            break;
        }
        feedRxBytes(tempBuffer, bytesRead);
        if (bytesRead < kPollChunkSize)
        {
            break;
        }
    }
}

HAL::CommError StreamCommInterface::sendPacketImpl(
    uint8_t motorId,
    uint16_t cmdId,
    const uint8_t* payload,
    uint16_t payloadLength)
{
    const uint16_t dataFieldLength = static_cast<uint16_t>(kFrameMotorIdSize + payloadLength);
    const size_t totalFrameLength = kFrameOverheadSize + static_cast<size_t>(dataFieldLength);
    if (totalFrameLength > kMaxFrameSize)
    {
        return HAL::CommError::PayloadTooLarge;
    }

    /* 4-byte header body + 1-byte CRC8 */
    txFrameBuffer[0] = kFrameSof;
    txFrameBuffer[1] = static_cast<uint8_t>(dataFieldLength & 0xFFU);
    txFrameBuffer[2] = static_cast<uint8_t>((dataFieldLength >> 8U) & 0xFFU);
    txFrameBuffer[3] = txSequence;
    Utils::CRC::appendCRC8(txFrameBuffer, kFrameHeaderSize);

    /* 2-byte cmd_id (little-endian) */
    txFrameBuffer[5] = static_cast<uint8_t>(cmdId & 0xFFU);
    txFrameBuffer[6] = static_cast<uint8_t>((cmdId >> 8U) & 0xFFU);

    /* data[0] = motorId, data[1..] = command/feedback body */
    txFrameBuffer[7] = motorId;
    if (payloadLength > 0U)
    {
        memcpy(&txFrameBuffer[8], payload, payloadLength);
    }

    /* 2-byte CRC16 tail over the entire frame prior to CRC16 */
    Utils::CRC::appendCRC16(txFrameBuffer, totalFrameLength);

    const size_t bytesWritten = stream.write(txFrameBuffer, totalFrameLength);
    if (bytesWritten != totalFrameLength)
    {
        return HAL::CommError::TransmitFailed;
    }

    txSequence = static_cast<uint8_t>(txSequence + 1U);
    stats.txPacketCount += 1U;
    return HAL::CommError::Ok;
}

HAL::CommError StreamCommInterface::receivePacket(HAL::CommPacketView& outPacket)
{
    outPacket = {};

    while (rxCount >= kFrameHeaderSize)
    {
        /* 1. Scan forward for SOF = 0xA5. */
        if (peekRingByte(0U) != kFrameSof)
        {
            discardFromRing(1U);
            continue;
        }

        /* 2. Validate 5-byte frame header (4-byte body + 1-byte CRC8). */
        uint8_t header[kFrameHeaderSize];
        copyFromRing(0U, header, kFrameHeaderSize);
        if (!Utils::CRC::verifyCRC8(header, kFrameHeaderSize))
        {
            stats.rxHeaderCrcErrors += 1U;
            discardFromRing(1U);
            continue;
        }

        /* 3. Decode data field length and validate against contiguous assembly buffer. */
        const uint16_t dataFieldLength = static_cast<uint16_t>(
            static_cast<uint16_t>(header[1]) |
            (static_cast<uint16_t>(header[2]) << 8U));
        const size_t totalFrameLength =
            kFrameOverheadSize + static_cast<size_t>(dataFieldLength);

        if (totalFrameLength > kMaxFrameSize)
        {
            stats.rxLengthErrors += 1U;
            discardFromRing(1U);
            continue;
        }

        /* 4. Wait until full frame (header + cmd_id + data + crc16) is buffered. */
        if (rxCount < totalFrameLength)
        {
            return HAL::CommError::NoPacket;
        }

        /* 5. Copy contiguous frame out of ring buffer and verify CRC16 tail. */
        copyFromRing(0U, rxAssemblyBuffer, totalFrameLength);
        if (!Utils::CRC::verifyCRC16(rxAssemblyBuffer, totalFrameLength))
        {
            stats.rxPayloadCrcErrors += 1U;
            discardFromRing(1U);
            continue;
        }

        /* 6. Complete valid packet extracted; consume from ring buffer. */
        discardFromRing(totalFrameLength);

        const uint8_t sequence = rxAssemblyBuffer[3];
        const uint16_t cmdId = static_cast<uint16_t>(
            static_cast<uint16_t>(rxAssemblyBuffer[5]) |
            (static_cast<uint16_t>(rxAssemblyBuffer[6]) << 8U));

        if (hasLastRxSequence)
        {
            const uint8_t expectedSequence = static_cast<uint8_t>(lastRxSequence + 1U);
            if (sequence != expectedSequence)
            {
                stats.rxSequenceGaps += static_cast<uint8_t>(sequence - expectedSequence);
            }
        }
        else
        {
            hasLastRxSequence = true;
        }
        lastRxSequence = sequence;
        stats.rxPacketCount += 1U;

        outPacket.cmdId = cmdId;
        outPacket.sequence = sequence;
        if (dataFieldLength == 0U)
        {
            outPacket.motorId = HAL::kCommBroadcastMotorId;
            outPacket.payload = nullptr;
            outPacket.payloadLength = 0U;
        }
        else
        {
            outPacket.motorId = rxAssemblyBuffer[7];
            outPacket.payloadLength = static_cast<uint16_t>(dataFieldLength - kFrameMotorIdSize);
            outPacket.payload = (outPacket.payloadLength > 0U) ? &rxAssemblyBuffer[8] : nullptr;
        }
        return HAL::CommError::Ok;
    }

    return HAL::CommError::NoPacket;
}

void StreamCommInterface::resetRx()
{
    rxHead = 0U;
    rxCount = 0U;
    hasLastRxSequence = false;
    lastRxSequence = 0U;
}

void StreamCommInterface::resetStats()
{
    stats = {};
}

} // namespace Control::Comm
