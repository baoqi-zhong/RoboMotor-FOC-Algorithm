/**
 * @file LPF.hpp
 * @brief Low-pass filter utility for signal processing.
 * @authorbaoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */

#pragma once

namespace Utils
{
class LPF
{
public:
    LPF(float alpha_ = 0.1f) { setAlpha(alpha_); }

    bool setAlpha(float alpha_)
    {
        if(alpha_ < 0.0f || alpha_ > 1.0f) 
            return false;

        this->alpha = alpha_; 
        return true; 
    }

    float operator()(float value)
    {
        lastValue = alpha * value + (1.0f - alpha) * lastValue;
        return lastValue;
    }

private:
    float alpha     = 0.1f;
    float lastValue = 0.0f;
};
} // namespace Utils