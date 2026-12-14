/**
 * @file IFX_Delay.hpp
 * @brief Infineon PSE84 blocking delay implementation.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include "FOCAlgorithmConfig.hpp"

#if (HARDWARE_PLATFORM == HARDWARE_PLATFORM_PSE84)

#include "stdint.h"
#include "cy_syslib.h"

namespace HAL
{
class IFX_Delay
{
public:
    static void milliseconds(uint32_t duration)
    {
        Cy_SysLib_Delay(duration);
    }

    static void microseconds(uint32_t duration)
    {
        while(duration > 0)
        {
            const uint16_t chunk = duration > UINT16_MAX ? UINT16_MAX : static_cast<uint16_t>(duration);
            Cy_SysLib_DelayUs(chunk);
            duration -= chunk;
        }
    }
};
} // namespace HAL

#endif // HARDWARE_PLATFORM == HARDWARE_PLATFORM_PSE84
