/**
 * @file SinCosEncoder.cpp
 * @brief Sin/cos analog angle estimator.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "SinCosEncoder.hpp"

#include "Trigonometric.hpp"

namespace Sensor::SinCosEncoder
{

uint16_t SinCosEncoder::update(uint16_t rawA_, uint16_t rawB_)
{
    rawA = rawA_;
    rawB = rawB_;

    const float centeredA =
        static_cast<float>(rawA_) - calibrationData.rawAOffset;
    const float centeredB =
        static_cast<float>(rawB_) - calibrationData.rawBOffset;

    calibratedA =
        calibrationData.inverseGain[0] * centeredA
      + calibrationData.inverseGain[1] * centeredB;
    calibratedB =
        calibrationData.inverseGain[2] * centeredA
      + calibrationData.inverseGain[3] * centeredB;

    if(calibratedA == 0.0f && calibratedB == 0.0f)
        return lastAngle;

    lastAngle = Utils::Trigonometric::phaseQ16(calibratedB, calibratedA);
    return lastAngle;
}

} // namespace Sensor::SinCosEncoder
