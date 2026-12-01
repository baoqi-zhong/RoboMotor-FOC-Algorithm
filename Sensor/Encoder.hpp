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
    float sharftAngleZeroOffset         = 0.0f;     /* 输出轴 Q16 坐标系零点偏移 */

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

    /* Capture the current position as both the electrical and output-shaft zero. */
    void setZeroSoftware();

    /* Offsets use Q16 electrical angle and Q16 output-shaft position respectively. */
    void setZeroOffsets(uint16_t electricAngleZeroOffset_, float shaftAngleZeroOffsetQ16_);

    const EncoderConfig& getConfig() const { return encoderConfig; }

    uint16_t    Q16_rawEncoder                  = 0;        /* 未经过校准补偿的编码器值 */
    uint16_t    Q16_encoder                     = 0;        /* 经过校准补偿的编码器值 */

    uint16_t    Q16_electricAngle               = 0;
    int32_t     Q16_deltaElectricAngleLPF       = 0;
    int32_t     Q16_electricAngularVelocity     = 0;
    float       RAD_electricAngularVelocity     = 0.0f;

    float       RAD_accumulatedShaftAngle       = 0.0f;
    float       RAD_shaftAngularVelocity        = 0.0f;
    float       RPM_shaftAngularVelocity        = 0.0f;

private:
    int16_t getCompensation(uint16_t rawAngle) const;
    void updateDerivedOutputs();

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

inline void Encoder::updateDerivedOutputs()
{
    constexpr float Q16_TO_RAD = TWO_PI / 65536.0f;
    const float filteredVelocityScale = F16_encoderDifferenceLPF * Q16_TO_RAD * encoderConfig.updateFrequency;

    const int32_t electricAngle = static_cast<int32_t>(Q16_encoder) * encoderConfig.electricAngleReductionRatio - encoderConfig.electricAngleZeroOffset;
    Q16_electricAngle = static_cast<uint16_t>(electricAngle);

    RAD_electricAngularVelocity = filteredVelocityScale * encoderConfig.electricAngleReductionRatio;
    Q16_electricAngularVelocity = static_cast<int32_t>(F16_encoderDifferenceLPF * encoderConfig.updateFrequency * encoderConfig.electricAngleReductionRatio);
    Q16_deltaElectricAngleLPF = static_cast<int32_t>(F16_encoderDifferenceLPF * encoderConfig.electricAngleReductionRatio);

    const float outputPositionQ16 = Q16_accumulatedEncoder * encoderConfig.shaftReductionRatio - encoderConfig.sharftAngleZeroOffset;
    RAD_accumulatedShaftAngle = outputPositionQ16 * Q16_TO_RAD;
    RAD_shaftAngularVelocity = filteredVelocityScale * encoderConfig.shaftReductionRatio;
    RPM_shaftAngularVelocity = RAD_shaftAngularVelocity * RAD_PER_S_TO_RPM_RATIO;
}

inline void Encoder::update(uint16_t Q16_rawEncoder_)
{
    Q16_rawEncoder = Q16_rawEncoder_;
    uint16_t encoder = Q16_rawEncoder;
    if(encoderConfig.electricAngleDirectionReverse) encoder = -encoder;
    if(encoderConfig.enableCompensation) encoder = encoder - getCompensation(encoder);

    if(!initialized)
    {
        Q16_encoder = encoder;
        Q16_lastEncoder = encoder;
        Q16_accumulatedEncoder = encoder;
        initialized = true;
    }
    else
    {
        Q16_lastEncoder = Q16_encoder;
        Q16_encoder = encoder;
    }

    Q16_encoderDifference = static_cast<int16_t>(Q16_encoder - Q16_lastEncoder);
    Q16_accumulatedEncoder += Q16_encoderDifference;
    F16_encoderDifferenceLPF = encoderDifferenceLPF(Q16_encoderDifference);

    /* 电角度 */
    updateDerivedOutputs();
}

inline void Encoder::setZeroSoftware()
{
    if(!initialized) return;

    const uint16_t electricAngleZeroOffset = static_cast<uint16_t>(
        static_cast<int32_t>(Q16_encoder) * encoderConfig.electricAngleReductionRatio);
    const float shaftAngleZeroOffsetQ16 = Q16_accumulatedEncoder * encoderConfig.shaftReductionRatio;
    setZeroOffsets(electricAngleZeroOffset, shaftAngleZeroOffsetQ16);
}

inline void Encoder::setZeroOffsets(uint16_t electricAngleZeroOffset_, float shaftAngleZeroOffsetQ16_)
{
    encoderConfig.electricAngleZeroOffset = electricAngleZeroOffset_;
    encoderConfig.sharftAngleZeroOffset = shaftAngleZeroOffsetQ16_;
    updateDerivedOutputs();
}
} // namespace Sensor
