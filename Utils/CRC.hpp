/**
 * @file CRC.hpp
 * @brief RoboMaster-compatible CRC8 and CRC16 checksum utilities.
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

#include "FOCAlgorithmConfig.hpp"

#ifndef CRC_BACKEND_SOFTWARE
#define CRC_BACKEND_SOFTWARE (1)
#endif

#ifndef CRC_BACKEND_HARDWARE
#define CRC_BACKEND_HARDWARE (2)
#endif

#ifndef CRC_BACKEND
#define CRC_BACKEND CRC_BACKEND_SOFTWARE
#endif

namespace Utils::CRC
{

inline constexpr uint8_t kCrc8Init = 0xFFU;
inline constexpr uint16_t kCrc16Init = 0xFFFFU;

/**
 * @brief Calculate CRC8 (G(x) = x^8 + x^5 + x^4 + 1, reflected poly 0x8C, init 0xFF).
 */
uint8_t calculateCRC8(const uint8_t* data, size_t length, uint8_t init = kCrc8Init);

/**
 * @brief Verify CRC8 appended as the last byte of data (length = payload + 1).
 */
bool verifyCRC8(const uint8_t* data, size_t length);

/**
 * @brief Compute and write CRC8 into data[length - 1] (length = payload + 1).
 */
void appendCRC8(uint8_t* data, size_t length);

/**
 * @brief Calculate CRC16 (reflected CCITT poly 0x8408, init 0xFFFF).
 */
uint16_t calculateCRC16(const uint8_t* data, size_t length, uint16_t init = kCrc16Init);

/**
 * @brief Verify little-endian CRC16 appended as the last 2 bytes of data (length = payload + 2).
 */
bool verifyCRC16(const uint8_t* data, size_t length);

/**
 * @brief Compute and write little-endian CRC16 into data[length - 2 .. length - 1].
 */
void appendCRC16(uint8_t* data, size_t length);

} // namespace Utils::CRC
