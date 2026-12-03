/**
 * @file SinCosEncoder.hpp
 * @brief Sin/cos analog angle estimator.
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

namespace Sensor::SinCosEncoder
{
struct SinCosEncoderCalibrationData
{
    float rawAOffset = 0.0f;
    float rawBOffset = 0.0f;

    /*
     * Row-major inverse gain matrix:
     *
     * A_cal = inverseGain[0] * (rawA - rawAOffset)
     *       + inverseGain[1] * (rawB - rawBOffset)
     * B_cal = inverseGain[2] * (rawA - rawAOffset)
     *       + inverseGain[3] * (rawB - rawBOffset)
     */
    float inverseGain[4] =
    {
        1.0f, 0.0f,
        0.0f, 1.0f,
    };
};

class SinCosEncoder
{
public:
    bool setConfig(const SinCosEncoderCalibrationData& calibrationData_)
    {
        if(!isConfigValid(calibrationData_))
            return false;

        calibrationData = calibrationData_;
        lastAngle = 0;
        return true;
    }

    /**
     * @brief Calculate an unsigned Q16 angle from two raw Hall ADC values.
     *
     * q_meas = atan2(B_cal, A_cal)
     *
     * If both calibrated channels are exactly zero, the previous angle is
     * returned until a valid signal is available.
     */
    uint16_t update(uint16_t rawA_, uint16_t rawB_);

    uint16_t getRawA() const { return rawA; }
    uint16_t getRawB() const { return rawB; }
    float getCalibratedA() const { return calibratedA; }
    float getCalibratedB() const { return calibratedB; }
    const SinCosEncoderCalibrationData& getConfig() const
    {
        return calibrationData;
    }
private:
    static bool isConfigValid(
        const SinCosEncoderCalibrationData& calibrationData_)
    {
        const float determinant =
            calibrationData_.inverseGain[0] *
                calibrationData_.inverseGain[3] -
            calibrationData_.inverseGain[1] *
                calibrationData_.inverseGain[2];
        return determinant != 0.0f;
    }

    SinCosEncoderCalibrationData calibrationData = {};
    uint16_t lastAngle = 0;

    uint16_t rawA = 0;
    uint16_t rawB = 0;

    float calibratedA = 0.0f;
    float calibratedB = 0.0f;
};

} // namespace Sensor::SinCosEncoder
