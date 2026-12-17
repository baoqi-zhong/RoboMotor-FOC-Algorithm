/**
 * @file PwmDma.hpp
 * @brief Hardware abstraction layer for DMA-driven PWM pulse train output.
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

namespace HAL
{

/**
 * @brief Policy-based HAL wrapper for DMA-fed PWM compare streams.
 *
 * Used by pulse-width modulated single-wire protocols such as WS2812.
 * Each platform implementation encapsulates its timer/DMA setup, preload
 * quirks, and idle-low behavior behind this uniform transaction interface.
 */
template <typename Platform>
class PwmDma
{
public:
    using Handle = typename Platform::Handle;
    using PulseType = typename Platform::PulseType;

    static constexpr uint32_t MAX_TRANSFER_ELEMENTS = Platform::MAX_TRANSFER_ELEMENTS;

    static bool init(const Handle& handle)
    {
        return Platform::init(handle);
    }

    static uint32_t getClockHz(const Handle& handle)
    {
        return Platform::getClockHz(handle);
    }

    static bool isBusy(const Handle& handle)
    {
        return Platform::isBusy(handle);
    }

    /**
     * @brief Transmit a sequence of PWM compare values with a fixed period.
     *
     * @param handle       Platform timer + DMA resource handle.
     * @param pulses       Array of compare (high-time) values in timer ticks.
     * @param count        Number of pulses in the sequence.
     * @param periodTicks  PWM period in timer ticks (ARR = periodTicks - 1).
     */
    static bool transmit(const Handle& handle,
                         const PulseType* pulses,
                         uint32_t count,
                         uint32_t periodTicks)
    {
        if (pulses == nullptr || count == 0U || periodTicks == 0U)
        {
            return false;
        }
        return Platform::transmit(handle, pulses, count, periodTicks);
    }

    static void stop(const Handle& handle)
    {
        Platform::stop(handle);
    }
};

} // namespace HAL
