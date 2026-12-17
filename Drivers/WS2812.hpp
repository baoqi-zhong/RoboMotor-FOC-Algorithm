/**
 * @file WS2812.hpp
 * @brief Platform- and transport-independent WS2812 LED strip driver.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <concepts>
#include <limits>
#include <stdint.h>

#include "Generic/LED.hpp"

namespace Drivers
{

enum class WS2812ColorOrder : uint8_t
{
    GRB,
    RGB,
};

struct WS2812Timing
{
    uint32_t bitPeriodNs = 1250U;
    uint32_t zeroHighNs = 400U;
    uint32_t oneHighNs = 800U;
};

namespace detail
{

inline void extractOrderedBytes(RGB color, WS2812ColorOrder order, uint8_t (&bytes)[3])
{
    if (order == WS2812ColorOrder::RGB)
    {
        bytes[0] = color.red;
        bytes[1] = color.green;
        bytes[2] = color.blue;
    }
    else
    {
        bytes[0] = color.green;
        bytes[1] = color.red;
        bytes[2] = color.blue;
    }
}

template <typename SpiHal>
concept AsyncSpiTxHal = requires(const typename SpiHal::Handle& handle,
                                 const uint8_t* txBuffer,
                                 uint32_t length)
{
    { SpiHal::transmitAsyncNoCs(handle, txBuffer, length) } -> std::same_as<bool>;
    { SpiHal::isTxBusy(handle) } -> std::same_as<bool>;
};

} // namespace detail

/**
 * @brief PWM + DMA transport backend for WS2812.
 *
 * Works with any HAL::PwmDma<Platform> implementation (e.g., Infineon TCPWM+DW
 * or STM32 TIM+DMA). Trailing zero slots hold the output low for >= 50 us to
 * latch the LED chain without blocking the CPU.
 */
template <typename PwmDmaHal, uint32_t MaxLeds, uint32_t ResetSlots = 50U>
class WS2812PwmBackend
{
public:
    using Handle = typename PwmDmaHal::Handle;
    using PulseType = typename PwmDmaHal::PulseType;

    static constexpr uint32_t BITS_PER_LED = 24U;
    static constexpr uint32_t MAX_LEDS = MaxLeds;
    static constexpr uint32_t RESET_SLOTS = ResetSlots;
    static constexpr uint32_t BUFFER_SIZE = MaxLeds * BITS_PER_LED + ResetSlots;

    static_assert(MaxLeds > 0U, "WS2812 strip must have at least one LED");
    static_assert(ResetSlots > 0U, "WS2812 PWM backend needs trailing zero slots for reset");
    static_assert(BUFFER_SIZE <= PwmDmaHal::MAX_TRANSFER_ELEMENTS,
                  "WS2812 PWM buffer exceeds single-transfer DMA limit");

    explicit WS2812PwmBackend(const Handle& handle_, WS2812Timing timing_ = {})
        : handle(handle_), timing(timing_)
    {
    }

    bool init()
    {
        if (initialized)
        {
            return true;
        }

        const uint32_t clockHz = PwmDmaHal::getClockHz(handle);
        if (clockHz == 0U)
        {
            return false;
        }

        const uint32_t computedPeriod = nsToTicks(clockHz, timing.bitPeriodNs);
        const uint32_t computedZero = nsToTicks(clockHz, timing.zeroHighNs);
        const uint32_t computedOne = nsToTicks(clockHz, timing.oneHighNs);

        if (computedZero == 0U ||
            computedZero >= computedOne ||
            computedOne >= computedPeriod ||
            computedOne > std::numeric_limits<PulseType>::max())
        {
            return false;
        }

        if (!PwmDmaHal::init(handle))
        {
            return false;
        }

        periodTicks = computedPeriod;
        zeroHighTicks = static_cast<PulseType>(computedZero);
        oneHighTicks = static_cast<PulseType>(computedOne);

        for (uint32_t i = 0U; i < BUFFER_SIZE; ++i)
        {
            buffer[i] = 0U;
        }

        initialized = true;
        return true;
    }

    bool isBusy() const
    {
        return initialized && PwmDmaHal::isBusy(handle);
    }

    bool transmit(const RGB* pixels, uint32_t count, WS2812ColorOrder order)
    {
        if (!initialized && !init())
        {
            return false;
        }
        if (pixels == nullptr || count == 0U || count > MaxLeds || isBusy())
        {
            return false;
        }

        PulseType* dst = buffer;
        for (uint32_t led = 0U; led < count; ++led)
        {
            uint8_t ordered[3];
            detail::extractOrderedBytes(pixels[led], order, ordered);

            for (uint32_t channel = 0U; channel < 3U; ++channel)
            {
                for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U)
                {
                    *dst++ = (ordered[channel] & mask) != 0U ? oneHighTicks : zeroHighTicks;
                }
            }
        }

        for (uint32_t i = 0U; i < ResetSlots; ++i)
        {
            *dst++ = 0U;
        }

        const uint32_t totalPulses = count * BITS_PER_LED + ResetSlots;
        return PwmDmaHal::transmit(handle, buffer, totalPulses, periodTicks);
    }

    void stop()
    {
        if (initialized)
        {
            PwmDmaHal::stop(handle);
        }
    }

private:
    static constexpr uint32_t nsToTicks(uint32_t clockHz, uint32_t durationNs)
    {
        return static_cast<uint32_t>(
            ((static_cast<uint64_t>(clockHz) * durationNs) + 999999999ULL) / 1000000000ULL);
    }

    Handle handle;
    WS2812Timing timing;
    uint32_t periodTicks = 0U;
    PulseType zeroHighTicks = 0U;
    PulseType oneHighTicks = 0U;
    bool initialized = false;

    alignas(32) PulseType buffer[BUFFER_SIZE]{};
};

enum class WS2812SpiEncoding : uint8_t
{
    /* ~3.2 MHz SPI: 4 SPI bits per WS2812 bit ('0' = 0b1000, '1' = 0b1110). */
    Bits4PerSymbol,
    /* ~6.4 MHz SPI: 8 SPI bits per WS2812 bit ('0' = 0xC0, '1' = 0xF8). */
    Bits8PerSymbol,
};

/**
 * @brief SPI (DMA or blocking) transport backend for WS2812.
 *
 * Platform-independent encoder: works with any HAL::SPIBus<Platform> or async
 * SPI DMA HAL providing transmitAsyncNoCs() + isTxBusy().
 */
template <typename SpiHal,
          uint32_t MaxLeds,
          WS2812SpiEncoding Encoding = WS2812SpiEncoding::Bits4PerSymbol,
          uint32_t ResetBytes = (Encoding == WS2812SpiEncoding::Bits4PerSymbol ? 24U : 50U),
          uint32_t LeadZeroBytes = 1U>
class WS2812SpiBackend
{
public:
    using Handle = typename SpiHal::Handle;

    static constexpr uint32_t BYTES_PER_LED =
        (Encoding == WS2812SpiEncoding::Bits4PerSymbol) ? 12U : 24U;
    static constexpr uint32_t BUFFER_SIZE = LeadZeroBytes + MaxLeds * BYTES_PER_LED + ResetBytes;

    static_assert(MaxLeds > 0U, "WS2812 strip must have at least one LED");
    static_assert(ResetBytes > 0U, "WS2812 SPI backend needs trailing zero bytes for reset");

    explicit WS2812SpiBackend(const Handle& handle_, uint32_t timeoutMs_ = 10U)
        : handle(handle_), timeoutMs(timeoutMs_)
    {
    }

    bool init()
    {
        for (uint32_t i = 0U; i < BUFFER_SIZE; ++i)
        {
            buffer[i] = 0U;
        }
        return true;
    }

    bool isBusy() const
    {
        if constexpr (detail::AsyncSpiTxHal<SpiHal>)
        {
            return SpiHal::isTxBusy(handle);
        }
        else
        {
            return false;
        }
    }

    bool transmit(const RGB* pixels, uint32_t count, WS2812ColorOrder order)
    {
        if (pixels == nullptr || count == 0U || count > MaxLeds || isBusy())
        {
            return false;
        }

        uint8_t* dst = buffer;
        for (uint32_t i = 0U; i < LeadZeroBytes; ++i)
        {
            *dst++ = 0U;
        }

        for (uint32_t led = 0U; led < count; ++led)
        {
            uint8_t ordered[3];
            detail::extractOrderedBytes(pixels[led], order, ordered);
            for (uint32_t channel = 0U; channel < 3U; ++channel)
            {
                dst = encodeByte(ordered[channel], dst);
            }
        }

        for (uint32_t i = 0U; i < ResetBytes; ++i)
        {
            *dst++ = 0U;
        }

        const uint32_t totalBytes = LeadZeroBytes + count * BYTES_PER_LED + ResetBytes;
        if constexpr (detail::AsyncSpiTxHal<SpiHal>)
        {
            return SpiHal::transmitAsyncNoCs(handle, buffer, totalBytes);
        }
        else
        {
            return SpiHal::transfer(handle, buffer, totalBytes, nullptr, 0U, timeoutMs, false);
        }
    }

    void stop() {}

private:
    static uint8_t* encodeByte(uint8_t value, uint8_t* dst)
    {
        if constexpr (Encoding == WS2812SpiEncoding::Bits4PerSymbol)
        {
            for (int shift = 6; shift >= 0; shift -= 2)
            {
                const uint8_t hi = ((value >> (shift + 1)) & 0x01U) != 0U ? 0xEU : 0x8U;
                const uint8_t lo = ((value >> shift) & 0x01U) != 0U ? 0xEU : 0x8U;
                *dst++ = static_cast<uint8_t>((hi << 4U) | lo);
            }
        }
        else
        {
            for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U)
            {
                *dst++ = (value & mask) != 0U ? 0xF8U : 0xC0U;
            }
        }
        return dst;
    }

    Handle handle;
    uint32_t timeoutMs;
    alignas(32) uint8_t buffer[BUFFER_SIZE]{};
};

/**
 * @brief Lightweight abstract strip interface for decoupled callers.
 */
class IWS2812Strip
{
public:
    virtual ~IWS2812Strip() = default;

    virtual bool init() = 0;
    virtual uint32_t ledCount() const = 0;
    virtual void setPixel(uint32_t index, RGB color) = 0;
    virtual RGB getPixel(uint32_t index) const = 0;
    virtual void fill(RGB color) = 0;
    virtual void clear() = 0;
    virtual bool isBusy() const = 0;
    virtual bool show() = 0;
    virtual bool flushIfDirty() = 0;
};

/**
 * @brief Reusable WS2812 LED strip driver backed by any transport Backend.
 */
template <typename Backend, uint32_t LedCount, WS2812ColorOrder Order = WS2812ColorOrder::GRB>
class WS2812Strip final : public IWS2812Strip
{
public:
    static constexpr uint32_t LED_COUNT = LedCount;

    template <typename... Args>
    explicit WS2812Strip(Args&&... args)
        : backend(static_cast<Args&&>(args)...)
    {
    }

    bool init() override
    {
        dirty = true;
        return backend.init();
    }

    uint32_t ledCount() const override
    {
        return LedCount;
    }

    void setPixel(uint32_t index, RGB color) override
    {
        if (index >= LedCount)
        {
            return;
        }
        if (pixels[index] != color)
        {
            pixels[index] = color;
            dirty = true;
        }
    }

    RGB getPixel(uint32_t index) const override
    {
        if (index >= LedCount)
        {
            return {};
        }
        return pixels[index];
    }

    void fill(RGB color) override
    {
        for (uint32_t i = 0U; i < LedCount; ++i)
        {
            if (pixels[i] != color)
            {
                pixels[i] = color;
                dirty = true;
            }
        }
    }

    void clear() override
    {
        fill({});
    }

    bool isBusy() const override
    {
        return backend.isBusy();
    }

    bool isDirty() const
    {
        return dirty;
    }

    bool show() override
    {
        if (!backend.transmit(pixels, LedCount, Order))
        {
            return false;
        }
        dirty = false;
        return true;
    }

    bool flushIfDirty() override
    {
        if (!dirty)
        {
            return true;
        }
        return show();
    }

    Backend& getBackend()
    {
        return backend;
    }

private:
    Backend backend;
    RGB pixels[LedCount]{};
    bool dirty = true;
};

} // namespace Drivers
