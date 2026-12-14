/**
 * @file PlatformDelay.hpp
 * @brief Selects the blocking delay implementation for the configured platform.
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
#include "Delay.hpp"

#if (HARDWARE_PLATFORM == HARDWARE_PLATFORM_PSE84)

#include "Infineon/IFX_Delay.hpp"

namespace HAL
{
using PlatformDelay = Delay<IFX_Delay>;
}

#elif (HARDWARE_PLATFORM == HARDWARE_PLATFORM_STM32)

#include "ST/ST_Delay.hpp"

namespace HAL
{
using PlatformDelay = Delay<ST_Delay>;
}

#endif
