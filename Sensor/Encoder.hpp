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
    uint16_t electricAngleZeroOffsetQ16 = 0;       /* Q16 electrical angle */

    float shaftReductionRatio           = 1.0f;     /* 编码器一圈, 输出轴多少圈 */
    float sharftAngleZeroOffset         = 0.0f;     /* 输出轴 Q16 坐标系零点偏移 */

    /* Direct Q16 encoder-angle offsets, linearly interpolated between points. */
    int16_t compensationTable[64] = {0};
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

    void setElectricAngleZeroOffsetQ16(uint16_t electricAngleZeroOffsetQ16_);

    void setCompensationTable(const int16_t* compensationTable_);
    void setCompensationEnabled(bool enabled);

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
    return compensation;
}

inline void Encoder::updateDerivedOutputs()
{
    constexpr float Q16_TO_RAD = TWO_PI / 65536.0f;
    const float filteredVelocityScale = F16_encoderDifferenceLPF * Q16_TO_RAD * encoderConfig.updateFrequency;

    const int32_t electricAngle =
        static_cast<int32_t>(Q16_encoder) *
            encoderConfig.electricAngleReductionRatio -
        encoderConfig.electricAngleZeroOffsetQ16;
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

inline void Encoder::setElectricAngleZeroOffsetQ16(
    uint16_t electricAngleZeroOffsetQ16_)
{
    encoderConfig.electricAngleZeroOffsetQ16 =
        electricAngleZeroOffsetQ16_;
    updateDerivedOutputs();
}

inline void Encoder::setCompensationTable(const int16_t* compensationTable_)
{
    if(compensationTable_ == nullptr) return;

    for(uint8_t i = 0; i < 64; i++)
        encoderConfig.compensationTable[i] = compensationTable_[i];
}

inline void Encoder::setCompensationEnabled(bool enabled)
{
    encoderConfig.enableCompensation = enabled;
}
} // namespace Sensor
