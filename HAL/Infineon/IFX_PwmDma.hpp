/**
 * @file IFX_PwmDma.hpp
 * @brief Infineon PSE84 TCPWM + DW DMA PWM pulse-stream HAL implementation.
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
#include "cy_dma.h"
#include "cy_syslib.h"
#include "cy_tcpwm_pwm.h"
}

namespace HAL
{

/**
 * @brief Infineon PSE84 TCPWM + DataWire (DW) resource bundle for one PWM DMA channel.
 */
struct IFX_PwmDmaHandle
{
    TCPWM_Type* tcpwmHw = nullptr;
    uint32_t tcpwmNum = 0U;
    const cy_stc_tcpwm_pwm_config_t* tcpwmConfig = nullptr;

    DW_Type* dmaHw = nullptr;
    uint32_t dmaChannel = 0U;
    cy_stc_dma_descriptor_t* dmaDescriptor = nullptr;
    const cy_stc_dma_descriptor_config_t* dmaDescriptorConfig = nullptr;
    const cy_stc_dma_channel_config_t* dmaChannelConfig = nullptr;

    uint32_t clockHz = 0U;
};

/**
 * @brief PSE84 TCPWM PWM + DW 1D DMA backend.
 *
 * The first two compare values are preloaded into CC0 and CC0_BUFF before
 * starting TCPWM; DW then feeds pulses[2 .. count - 1] into CC0_BUFF on each
 * period event. Trailing 0 compare values naturally hold the line low to form
 * protocol reset gaps (e.g., WS2812 Treset) without blocking the CPU.
 */
class IFX_PwmDma
{
public:
    using Handle = IFX_PwmDmaHandle;
    using PulseType = uint8_t;

    /* 2 preloaded values (CC0, CC0_BUFF) + 256 max 1D X-loop DMA elements. */
    static constexpr uint32_t MAX_TRANSFER_ELEMENTS = 258U;

    static bool init(const Handle& handle)
    {
        if (!isValid(handle))
        {
            return false;
        }

        if (CY_DMA_SUCCESS != Cy_DMA_Descriptor_Init(
                handle.dmaDescriptor,
                handle.dmaDescriptorConfig))
        {
            return false;
        }

        if (CY_DMA_SUCCESS != Cy_DMA_Channel_Init(
                handle.dmaHw,
                handle.dmaChannel,
                handle.dmaChannelConfig))
        {
            return false;
        }

        Cy_DMA_Enable(handle.dmaHw);

        Cy_TCPWM_PWM_Init(handle.tcpwmHw, handle.tcpwmNum, handle.tcpwmConfig);
        Cy_TCPWM_PWM_SetCompare0Val(handle.tcpwmHw, handle.tcpwmNum, 0U);
        Cy_TCPWM_PWM_SetCompare0BufVal(handle.tcpwmHw, handle.tcpwmNum, 0U);
        Cy_TCPWM_PWM_Enable(handle.tcpwmHw, handle.tcpwmNum);
        Cy_TCPWM_TriggerStart_Single(handle.tcpwmHw, handle.tcpwmNum);
        return true;
    }

    static uint32_t getClockHz(const Handle& handle)
    {
        return handle.clockHz;
    }

    static bool isBusy(const Handle& handle)
    {
        if (handle.dmaHw == nullptr)
        {
            return false;
        }
        return Cy_DMA_Channel_IsEnabled(handle.dmaHw, handle.dmaChannel);
    }

    static bool transmit(const Handle& handle,
                         const PulseType* pulses,
                         uint32_t count,
                         uint32_t periodTicks)
    {
        if (!isValid(handle) || pulses == nullptr || count < 3U || periodTicks < 2U)
        {
            return false;
        }

        const uint32_t periodValue = periodTicks - 1U;
        const uint32_t dmaElementCount = count - 2U;
        if (periodValue > 0xFFFFU || dmaElementCount > 256U)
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

        Cy_TCPWM_PWM_Disable(handle.tcpwmHw, handle.tcpwmNum);

        Cy_DMA_Channel_Disable(handle.dmaHw, handle.dmaChannel);
        Cy_DMA_Channel_ClearInterrupt(handle.dmaHw, handle.dmaChannel);

        Cy_DMA_Descriptor_SetSrcAddress(handle.dmaDescriptor, &pulses[2]);
        Cy_DMA_Descriptor_SetDstAddress(
            handle.dmaDescriptor,
            reinterpret_cast<void const*>(const_cast<uint32_t*>(cc0BuffAddress(handle))));
        Cy_DMA_Descriptor_SetXloopDataCount(handle.dmaDescriptor, dmaElementCount);
        Cy_DMA_Channel_SetDescriptor(handle.dmaHw, handle.dmaChannel, handle.dmaDescriptor);
        Cy_DMA_Channel_Enable(handle.dmaHw, handle.dmaChannel);

        Cy_TCPWM_PWM_Init(handle.tcpwmHw, handle.tcpwmNum, handle.tcpwmConfig);
        Cy_TCPWM_PWM_SetPeriod0(handle.tcpwmHw, handle.tcpwmNum, periodValue);
        Cy_TCPWM_PWM_SetCounter(handle.tcpwmHw, handle.tcpwmNum, 0U);
        Cy_TCPWM_PWM_SetCompare0Val(handle.tcpwmHw, handle.tcpwmNum, pulses[0]);
        Cy_TCPWM_PWM_SetCompare0BufVal(handle.tcpwmHw, handle.tcpwmNum, pulses[1]);
        Cy_TCPWM_PWM_Enable(handle.tcpwmHw, handle.tcpwmNum);
        Cy_TCPWM_TriggerStart_Single(handle.tcpwmHw, handle.tcpwmNum);

        return true;
    }

    static void stop(const Handle& handle)
    {
        if (!isValid(handle))
        {
            return;
        }

        Cy_DMA_Channel_Disable(handle.dmaHw, handle.dmaChannel);
        Cy_TCPWM_PWM_SetCompare0Val(handle.tcpwmHw, handle.tcpwmNum, 0U);
        Cy_TCPWM_PWM_SetCompare0BufVal(handle.tcpwmHw, handle.tcpwmNum, 0U);
    }

private:
    static bool isValid(const Handle& handle)
    {
        return handle.tcpwmHw != nullptr &&
               handle.tcpwmConfig != nullptr &&
               handle.dmaHw != nullptr &&
               handle.dmaDescriptor != nullptr &&
               handle.dmaDescriptorConfig != nullptr &&
               handle.dmaChannelConfig != nullptr &&
               handle.clockHz != 0U;
    }

    static volatile uint32_t* cc0BuffAddress(const Handle& handle)
    {
        const uint32_t group = (handle.tcpwmNum >> 8U) & 0xFFU;
        const uint32_t counter = handle.tcpwmNum & 0xFFU;
        return &handle.tcpwmHw->GRP[group].CNT[counter].CC0_BUFF;
    }
};

} // namespace HAL

#endif // HARDWARE_PLATFORM == HARDWARE_PLATFORM_PSE84
