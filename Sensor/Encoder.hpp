/**
 * @file Encoder.hpp
 * @brief Encoder configuration and status definitions.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include "LPF.hpp"
#include "Math.hpp"

#include "stdint.h"

namespace Sensor
{
struct EncoderConfig
{
    float updateFrequency               = 1000.0f;

    uint8_t electricAngleReductionRatio = 1;        /* 编码器一圈, 电角度多少周期 */
    bool electricAngleDirectionReverse  = false;
    uint16_t electricAngleZeroOffset    = 0;        /* 电角度坐标系下, 零点偏移 */

    float shaftReductionRatio           = 1.0f;     /* 编码器一圈, 输出轴多少圈 */
    uint16_t sharftAngleZeroOffset    = 0;        /* 电角度坐标系下, 零点偏移 */


    int8_t compensationTable[64]    = {0};
    float compensationGain          = 1.0f;
    bool enableCompensation         = false;
    float LPFAlpha                  = 0.01f;
};

class Encoder
{
public:
    explicit Encoder(const EncoderConfig& encoderConfig_ = EncoderConfig())
        : encoderConfig(encoderConfig_),
          encoderDifferenceLPF(encoderConfig.LPFAlpha)
    {
    }
    
    void update(uint16_t Q16_encoder_);
    void setZeroSoftware();

    const EncoderConfig& getConfig() const { return encoderConfig; }

    uint16_t    Q16_rawEncoder                  = 0;        /* 未经过校准补偿的编码器值 */
    uint16_t    Q16_encoder                     = 0;        /* 经过校准补偿的编码器值 */

    uint16_t    Q16_electricAngle               = 0;
    int16_t     Q16_deltaElectricAngleLPF       = 0;
    int32_t     Q16_electricAngularVelocity     = 0;
    float       RAD_electricAngularVelocity     = 0.0f;

    float       RAD_accumulatedShaftAngle       = 0.0f;
    float       RAD_shaftAngularVelocity        = 0.0f;
    float       RPM_shaftAngularVelocity        = 0.0f;

private:
    int16_t getCompensation(uint16_t rawAngle) const;

    EncoderConfig encoderConfig;
    Utils::LPF encoderDifferenceLPF;

    bool        initialized                     = false;

    uint16_t    Q16_lastEncoder                 = 0;
    int32_t     Q16_accumulatedEncoder          = 0;

    int16_t     Q16_encoderDifference           = 0;
    float       F16_encoderDifferenceLPF        = 0.0f;
};

inline int16_t Encoder::getCompensation(uint16_t rawAngle) const
{
    uint8_t index = rawAngle >> 10;
    uint8_t nextIndex = (index + 1) % 64;
    uint16_t remainder = rawAngle & 0x3FF;

    int16_t compensation = encoderConfig.compensationTable[index];
    int16_t nextCompensation = encoderConfig.compensationTable[nextIndex];
    compensation += (int32_t)(nextCompensation - compensation) * (int32_t)remainder / 1024;
    return compensation * encoderConfig.compensationGain;
}

inline void Encoder::update(uint16_t Q16_rawEncoder_)
{
    Q16_rawEncoder = Q16_rawEncoder_;
    uint16_t encoder = Q16_rawEncoder;
    if (encoderConfig.electricAngleDirectionReverse)
    {
        encoder = - encoder;
    }

    if(encoderConfig.enableCompensation)
    {
        encoder = encoder - getCompensation(encoder);
    }

    if(!initialized)
    {
        Q16_encoder = encoder;
        Q16_lastEncoder = encoder;
        Q16_accumulatedEncoder = encoder;
        initialized = true;
        return;
    }

    Q16_lastEncoder = Q16_encoder;
    Q16_encoder = encoder;

    Q16_encoderDifference = Q16_encoder - Q16_lastEncoder;
    Q16_accumulatedEncoder += Q16_encoderDifference;
    F16_encoderDifferenceLPF = encoderDifferenceLPF(Q16_encoderDifference);

    /* 电角度 */
    Q16_electricAngle = (Q16_accumulatedEncoder % 65536) * encoderConfig.electricAngleReductionRatio - encoderConfig.electricAngleZeroOffset;

    // float RAD_encoderDifferenceLPFFloat = F16_encoderDifferenceLPF / 65536.0f * TWO_PI * encoderConfig.updateFrequency;
    // RAD_accumulatedShaftAngle = Q16_accumulatedEncoder / 65536.0f * TWO_PI * encoderConfig.shaftReductionRatio;
    // RAD_shaftAngularVelocity = RAD_encoderDifferenceLPFFloat * encoderConfig.shaftReductionRatio;
    // RPM_shaftAngularVelocity = RAD_shaftAngularVelocity * RAD_PER_S_TO_RPM_RATIO;
    // RAD_electricAngularVelocity = RAD_encoderDifferenceLPFFloat * encoderConfig.electricAngleReductionRatio;
    // Q16_electricAngularVelocity = RAD_electricAngularVelocity / TWO_PI * 65536.0f;

}

inline void Encoder::setZeroSoftware()
{
    Q16_accumulatedEncoder        = 0;
    Q16_electricAngle             = 0;
    F16_encoderDifferenceLPF      = 0.0f;
    Q16_encoderDifference         = 0;
    Q16_deltaElectricAngleLPF     = 0;
    Q16_electricAngularVelocity   = 0;
    RAD_electricAngularVelocity   = 0.0f;
    RAD_accumulatedShaftAngle     = 0.0f;
    RAD_shaftAngularVelocity      = 0.0f;
    RPM_shaftAngularVelocity      = 0.0f;
}

} // namespace Sensor
