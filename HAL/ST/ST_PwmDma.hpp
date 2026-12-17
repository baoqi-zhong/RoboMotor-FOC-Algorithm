/**
 * @file ST_PwmDma.hpp
 * @brief STM32 TIM + DMA PWM pulse-stream HAL implementation.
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

#if (HARDWARE_PLATFORM == HARDWARE_PLATFORM_STM32)

#include <stdint.h>
#include "main.h"

namespace HAL
{

/**
 * @brief STM32 TIM PWM + DMA resource handle.
 *
 * If busyFlag is provided, call ST_PwmDmaT::onPulseFinished(handle) from
 * HAL_TIM_PWM_PulseFinishedCallback() to stop DMA and release the channel.
 */
struct ST_PwmDmaHandle
{
    TIM_HandleTypeDef* htim = nullptr;
    uint32_t channel = 0U;
    uint32_t clockHz = 0U;
    volatile bool* busyFlag = nullptr;
};

/**
 * @brief STM32 TIM + DMA PWM backend parameterized by DMA memory element width.
 *
 * Match PulseT (uint8_t, uint16_t, or uint32_t) to the CubeMX DMA Memory Data
 * Width configured for the timer channel.
 */
template <typename PulseT = uint16_t>
class ST_PwmDmaT
{
public:
    using Handle = ST_PwmDmaHandle;
    using PulseType = PulseT;

    static constexpr uint32_t MAX_TRANSFER_ELEMENTS = 0xFFFFU;

    static bool init(const Handle& handle)
    {
        if (!isValid(handle))
        {
            return false;
        }

        if (handle.busyFlag != nullptr)
        {
            *handle.busyFlag = false;
        }

        __HAL_TIM_SET_COMPARE(handle.htim, handle.channel, 0U);
        return true;
    }

    static uint32_t getClockHz(const Handle& handle)
    {
        return handle.clockHz;
    }

    static bool isBusy(const Handle& handle)
    {
        if (handle.htim == nullptr)
        {
            return false;
        }
        if (handle.busyFlag != nullptr)
        {
            return *handle.busyFlag;
        }
        return TIM_CHANNEL_STATE_GET(handle.htim, handle.channel) == HAL_TIM_CHANNEL_STATE_BUSY;
    }

    static bool transmit(const Handle& handle,
                         const PulseType* pulses,
                         uint32_t count,
                         uint32_t periodTicks)
    {
        if (!isValid(handle) || pulses == nullptr || count == 0U ||
            count > MAX_TRANSFER_ELEMENTS || periodTicks < 2U)
        {
            return false;
        }

        if (isBusy(handle))
        {
            return false;
        }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
        SCB_CleanDCache_by_Addr(
            reinterpret_cast<uint32_t*>(const_cast<PulseType*>(pulses)),
            static_cast<int32_t>(count * sizeof(PulseType)));
#endif

        __HAL_TIM_SET_AUTORELOAD(handle.htim, periodTicks - 1U);
        __HAL_TIM_SET_COUNTER(handle.htim, 0U);

        if (handle.busyFlag != nullptr)
        {
            *handle.busyFlag = true;
        }

        if (HAL_TIM_PWM_Start_DMA(
                handle.htim,
                handle.channel,
                reinterpret_cast<uint32_t*>(const_cast<PulseType*>(pulses)),
                static_cast<uint16_t>(count)) != HAL_OK)
        {
            if (handle.busyFlag != nullptr)
            {
                *handle.busyFlag = false;
            }
            return false;
        }

        return true;
    }

    static void stop(const Handle& handle)
    {
        if (!isValid(handle))
        {
            return;
        }

        HAL_TIM_PWM_Stop_DMA(handle.htim, handle.channel);
        __HAL_TIM_SET_COMPARE(handle.htim, handle.channel, 0U);
        if (handle.busyFlag != nullptr)
        {
            *handle.busyFlag = false;
        }
    }

    /**
     * @brief Call from HAL_TIM_PWM_PulseFinishedCallback() for this timer/channel.
     */
    static void onPulseFinished(const Handle& handle)
    {
        stop(handle);
    }

private:
    static bool isValid(const Handle& handle)
    {
        return handle.htim != nullptr && handle.clockHz != 0U;
    }
};

using ST_PwmDma16 = ST_PwmDmaT<uint16_t>;
using ST_PwmDma32 = ST_PwmDmaT<uint32_t>;
using ST_PwmDma = ST_PwmDma16;

} // namespace HAL

#endif // HARDWARE_PLATFORM == HARDWARE_PLATFORM_STM32
