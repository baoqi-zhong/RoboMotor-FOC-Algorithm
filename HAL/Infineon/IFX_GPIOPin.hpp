/**
 * @file IFX_GPIOPin.hpp
 * @brief Infineon PSE84 GPIO pin hardware abstraction implementation.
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

#include <stdint.h>

extern "C"
{
#include "cy_gpio.h"
}

namespace HAL
{

struct IFX_GPIOPinHandle
{
    GPIO_PRT_Type* port = nullptr;
    uint32_t pin = 0U;
};

class IFX_GPIOPin
{
public:
    using Handle = IFX_GPIOPinHandle;

    static bool write(const Handle& handle, bool level)
    {
        if (handle.port == nullptr)
        {
            return false;
        }
        Cy_GPIO_Write(handle.port, handle.pin, level ? 1U : 0U);
        return true;
    }

    static bool read(const Handle& handle, bool& level)
    {
        if (handle.port == nullptr)
        {
            return false;
        }
        level = Cy_GPIO_Read(handle.port, handle.pin) != 0U;
        return true;
    }
};

} // namespace HAL

#endif // HARDWARE_PLATFORM == HARDWARE_PLATFORM_PSE84
