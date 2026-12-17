/**
 * @file LED.hpp
 * @brief Platform-independent LED color and common definitions.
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

namespace Drivers
{

/**
 * @brief 24-bit linear RGB color value.
 */
struct RGB
{
    uint8_t red = 0U;
    uint8_t green = 0U;
    uint8_t blue = 0U;

    constexpr bool operator==(const RGB&) const = default;

    static constexpr RGB scaled(RGB color, uint8_t brightness)
    {
        return {
            static_cast<uint8_t>((static_cast<uint16_t>(color.red) * brightness) / 255U),
            static_cast<uint8_t>((static_cast<uint16_t>(color.green) * brightness) / 255U),
            static_cast<uint8_t>((static_cast<uint16_t>(color.blue) * brightness) / 255U),
        };
    }
};

namespace LED
{
using Drivers::RGB;
} // namespace LED

} // namespace Drivers
