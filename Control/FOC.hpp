/**
 * @file FOC.hpp
 * @brief FOC algorithm configuration, constants and interface.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include "Trigonometric.hpp"
#include "IncrementalPID.hpp"
#include "LPF.hpp"
#include "Math.hpp"

#include "stdint.h"

namespace Control::FOC
{
struct FocConfig
{
    float phaseResistance;                  /* 相电阻, Ohm */
    float phaseInductance;                  /* 相电感, H */
    float kv;                               /* 电机速度常数, RPM/V */

    PIDParameters_t IqPIDParameters;        /* q 轴电流环 PID 参数 */
    PIDParameters_t IdPIDParameters;        /* d 轴电流环 PID 参数 */
};

bool isConfigValid(const FocConfig& config);

struct FOCSensingInput
{
    float measuredIA    = 0.0f;             /* 测量的 A 相电流, A */
    float measuredIB    = 0.0f;             /* 测量的 B 相电流, A */
    float measuredIC    = 0.0f;             /* 测量的 C 相电流, A */
    float measuredVbus  = 0.0f;             /* 测量的总线电压, V */

    uint16_t Q16_electricAngle          = 0;        /* 测量角度转换为电角度, uint16_t Q16 */
    float RAD_electricAngularVelocity   = 0.0f;     /* 电角速度, rad/s */
    float RAD_shaftAngularVelocity      = 0.0f;     /* 输出轴角速度, rad/s */
};

struct FOCControlInput
{
    float targetIq      = 0.0f;             /* 目标 q 轴电流, A */
    float targetId      = 0.0f;             /* 目标 d 轴电流, A */
};

struct FOCOutput
{
    float dutyA         = 0.0f;             /* A 相输出占空比, 0~1 */
    float dutyB         = 0.0f;             /* B 相输出占空比, 0~1 */
    float dutyC         = 0.0f;             /* C 相输出占空比, 0~1 */
};

class FOC
{
public:
    bool setConfig(const FocConfig& focConfig_);

    FOCSensingInput& getFOCSensingInput() { return focSensingInput; }
    const FOCSensingInput& getFOCSensingInput() const { return focSensingInput; }
    FOCControlInput& getFOCControlInput() { return focControlInput; }
    const FOCControlInput& getFOCControlInput() const { return focControlInput; }
    FOCOutput& getFOCOutput() { return focOutput; }
    const FOCOutput& getFOCOutput() const { return focOutput; }
    float getMeasuredIq() const { return measuredIq; }

    /**
     * @brief Clarke/Park 正变换，更新电流环测量值。
     * 调用前需要外部填写 focSensingInput。
     */
    void currentForwardTransform();

    FOCOutput& voltageInverseTransform(
        uint16_t angle, float VBus, float outputUq, float outputUd);

    /**
     * @brief 更新电流环输出，需要在允许输出时调用。
     */
    FOCOutput& runHighFreqLoop(bool enableCurrentCloseLoop);

    Control::IncrementalPID IqPID;
    Control::IncrementalPID IdPID;

private:
    FOCOutput& generateSVPWM(float Dalpha, float Dbeta);

    FocConfig focConfig = {};

    FOCSensingInput focSensingInput;
    FOCControlInput focControlInput;
    FOCOutput focOutput;

    float measuredIalpha            = 0.0f;
    float measuredIbeta             = 0.0f;
    float measuredIq                = 0.0f;
    float measuredId                = 0.0f;

    float backwardEMF               = 0.0f;
    float outputUqFeedForward       = 0.0f;
    float outputUdFeedForward       = 0.0f;
    Utils::LPF measuredIqLPF        {0.01f};
    Utils::LPF measuredIdLPF        {0.01f};
    float measuredIqFiltered        = 0.0f;
    float measuredIdFiltered        = 0.0f;

    float outputUq                  = 0.0f;
    float outputUd                  = 0.0f;
    float outputUqWithFeedForward   = 0.0f;
    float outputUdWithFeedForward   = 0.0f;
    float outputDalpha              = 0.0f;
    float outputDbeta               = 0.0f;
    uint16_t outputAngle            = 0;
};
} // namespace Control::FOC
