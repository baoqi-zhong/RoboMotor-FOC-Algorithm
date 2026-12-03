 /**
 * @file Debouncer.hpp
 * @brief A utility class for debouncing signals, providing a delay before confirming/clearing a state.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */

#pragma once

#include "stdint.h"

namespace Utils
{
class Debouncer
{
public:
    bool init(uint32_t activeTimeout_ = 10, uint32_t inactiveTimeout_ = 10)
    {
        if(activeTimeout_ == 0 || inactiveTimeout_ == 0 ||
           activeTimeout_ > UINT32_MAX / inactiveTimeout_)
            return false;

        activeTimeout = activeTimeout_;
        inactiveTimeout = inactiveTimeout_;
        activeThreshold = activeTimeout * inactiveTimeout;
        reset();
        return true;
    }

    Debouncer(uint32_t timeout = 10) { init(timeout, timeout); }
    Debouncer(uint32_t activeTimeout_, uint32_t inactiveTimeout_)
    {
        init(activeTimeout_, inactiveTimeout_);
    }

    bool operator()(bool currentStatus)
    {
        if (currentStatus)
        {
            if (counter < activeThreshold)
            {
                const uint32_t remaining =
                    activeThreshold - counter;
                counter += remaining < inactiveTimeout
                               ? remaining
                               : inactiveTimeout;
            }

            if (counter >= activeThreshold)
            {
                counter = activeThreshold;
                outputActive = true;
            }
        }
        else
        {
            if (counter > 0)
            {
                if (counter > activeTimeout)
                {
                    counter -= activeTimeout;
                }
                else
                {
                    counter = 0;
                }
            }

            if (counter == 0)
            {
                outputActive = false;
            }
            
        }

        return outputActive;
    }

    void reset()
    {
        counter    = 0;
        outputActive = false;
    }

private:
    uint32_t activeTimeout      = 1;
    uint32_t inactiveTimeout    = 1;
    uint32_t activeThreshold    = 1;

    uint32_t counter            = 0;
    bool outputActive           = false;
};

}  // namespace Utils
