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
#include "string.h"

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

struct FOCSensingInput
{
    float measuredIA    = 0.0f;             /* 测量的 A 相电流, A */
    float measuredIB    = 0.0f;             /* 测量的 B 相电流, A */
    float measuredIC    = 0.0f;             /* 测量的 C 相电流, A */
    float measuredVbus  = 0.0f;             /* 测量的总线电压, V */

    uint16_t Q16_electricAngle          = 0;        /* 测量角度转换为电角度, uint16_t Q16 定点数 */
    float RAD_electricAngularVelocity   = 0.0f;     /* 测量的电机角速度, RAD/S */
    float RAD_shaftAngularVelocity      = 0.0f;     /* 测量的输出轴角速度, RAD/S */
};

struct FOCControlInput
{
    float targetIq      = 0.0f;             /* 目标的 q 轴电流, A */
    float targetId      = 0.0f;             /* 目标的 d 轴电流, A */
};

struct FOCOutput
{
    float dutyA         = 0.0f;     /* 输出的 A 相占空比, 0~1 */
    float dutyB         = 0.0f;     /* 输出的 B 相占空比, 0~1 */
    float dutyC         = 0.0f;     /* 输出的 C 相占空比, 0~1 */
};

class FOC
{

public:
    explicit FOC(const FocConfig& focConfig_)
        : IqPID(focConfig_.IqPIDParameters),
          IdPID(focConfig_.IdPIDParameters),
          focConfig(focConfig_)
    {
    }

    void setConfig(const FocConfig& focConfig_)
    {
        focConfig = focConfig_;
        IqPID.setParameters(focConfig_.IqPIDParameters);
        IdPID.setParameters(focConfig_.IdPIDParameters);
    }


    FOCSensingInput& getFOCSensingInput() { return focSensingInput; }
    const FOCSensingInput& getFOCSensingInput() const { return focSensingInput; }
    FOCControlInput& getFOCControlInput() { return focControlInput; }
    const FOCControlInput& getFOCControlInput() const { return focControlInput; }
    FOCOutput& getFOCOutput() { return focOutput; }
    const FOCOutput& getFOCOutput() const { return focOutput; }

    /**
     * @brief Clark, Park 正变换, 更新电流环的测量值, 方便在不使能输出的情况下查看测量值情况
     * 调用前需要外部填充 focSensingInput
     */
    void currentForwardTransform();

    FOCOutput& voltageInverseTransform(uint16_t angle, float VBus, float outputUq, float outputUd);

    /**
     * @brief 更新电流环的输出值, 需要在使能输出的情况下调用
     */
    FOCOutput& runHighFreqLoop(bool enableCurrentCloseLoop);

    Control::IncrementalPID IqPID;
    Control::IncrementalPID IdPID;

private:
    FOCOutput& generateSVPWM(float Dalpha, float Dbeta);

    FocConfig focConfig;

    FOCSensingInput focSensingInput;
    FOCControlInput focControlInput;
    FOCOutput focOutput;

    float measuredIalpha            = 0.0f;
    float measuredIbeta             = 0.0f;
    float measuredIq                = 0.0f;
    float measuredId                = 0.0f;

    /* 前馈项 */
    float backwardEMF = 0;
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

inline float fastInvSquareRoot(float number)
{
    uint32_t i;
    float x2, y;
    constexpr float threehalfs = 1.5f;

    x2 = number * 0.5f;
    y  = number;
    memcpy(&i, &y, sizeof(i));
    i  = 0x5f3759dfU - (i >> 1);
    memcpy(&y, &i, sizeof(y));
    y  = y * (threehalfs - (x2 * y * y));

    return y;
}

inline FOCOutput& FOC::generateSVPWM(float Dalpha, float Dbeta)
{
    uint32_t sector = 0;
    float X = 0, Y = 0;

    float scaleSquare = Dalpha * Dalpha + Dbeta * Dbeta;
    if(scaleSquare > 1.0f)
    {
        float scaleRatio = fastInvSquareRoot(scaleSquare);
        Dalpha *= scaleRatio;
        Dbeta  *= scaleRatio;
    }

    Dalpha *= SQRT3_OVER_2;
    Dbeta *= SQRT3_OVER_2;
    
    float BETA_MUL_2_OVER_SQRT3 =                            Dbeta * TWO_OVER_SQRT3;
    float ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3 =        Dalpha + Dbeta * ONE_OVER_SQRT3;
    float MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3 =- Dalpha + Dbeta * ONE_OVER_SQRT3;
    
    if(Dbeta >= 0.0f)
    {
        // 1, 2, 3 扇区
        if(Dbeta * ONE_OVER_SQRT3 < Dalpha)
            sector = 1;
        else if (-Dbeta * ONE_OVER_SQRT3 < Dalpha)
            sector = 2;
        else
            sector = 3;
    }
    else
    {
        // 4, 5, 6 扇区
        if(Dbeta * ONE_OVER_SQRT3 > Dalpha)
            sector = 4;
        else if (-Dbeta * ONE_OVER_SQRT3 > Dalpha)
            sector = 5;
        else
            sector = 6;
    }

    switch (sector)
    {
    case 1:
        X = - MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        Y =   BETA_MUL_2_OVER_SQRT3;
        focOutput.dutyA = (1 + X + Y) / 2;
        focOutput.dutyB = (1 - X + Y) / 2;
        focOutput.dutyC = (1 - X - Y) / 2;
        break;
    case 2:
        X =   ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        Y =   MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        focOutput.dutyA = (1 + X - Y) / 2;
        focOutput.dutyB = (1 + X + Y) / 2;
        focOutput.dutyC = (1 - X - Y) / 2;
        break;
    case 3:
        X =   BETA_MUL_2_OVER_SQRT3;
        Y = - ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        focOutput.dutyA = (1 - X - Y) / 2;
        focOutput.dutyB = (1 + X + Y) / 2;
        focOutput.dutyC = (1 - X + Y) / 2;
        break;
    case 4:
        X =   MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        Y = - BETA_MUL_2_OVER_SQRT3;
        focOutput.dutyA = (1 - X - Y) / 2;
        focOutput.dutyB = (1 + X - Y) / 2;
        focOutput.dutyC = (1 + X + Y) / 2;
        break;
    case 5:
        X = - ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        Y = - MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        focOutput.dutyA = (1 - X + Y) / 2;
        focOutput.dutyB = (1 - X - Y) / 2;
        focOutput.dutyC = (1 + X + Y) / 2;
        break;
    case 6:
        X = - BETA_MUL_2_OVER_SQRT3;
        Y =   ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3;
        focOutput.dutyA = (1 + X + Y) / 2;
        focOutput.dutyB = (1 - X - Y) / 2;
        focOutput.dutyC = (1 + X - Y) / 2;
        break;
    }

    return focOutput;
}

inline void FOC::currentForwardTransform()
{
    // Clarke 变换
    // measuredIalpha = measuredIA - 0.5f * measuredIB - 0.5f * measuredIphaseC;
    // measuredIbeta = SQRT3_OVER_2 * (measuredIB - measuredIphaseC);
    // 等幅值形式
    measuredIalpha = focSensingInput.measuredIA;
    measuredIbeta = ONE_OVER_SQRT3 *
        (focSensingInput.measuredIA + 2.0f * focSensingInput.measuredIB);

    // Park 变换
    // measuredId = measuredIalpha * cosf(realAngle) + measuredIbeta * sinf(realAngle);
    // measuredIq = measuredIalpha * sinf(realAngle) - measuredIbeta * cosf(realAngle);
    float cordicOutputSin;
    float cordicOutputCos;
    Utils::Trigonometric::sinCos(
        focSensingInput.Q16_electricAngle,
        &cordicOutputSin,
        &cordicOutputCos);

    measuredId = cordicOutputCos * measuredIalpha + cordicOutputSin * measuredIbeta;
    measuredIq = -cordicOutputSin * measuredIalpha + cordicOutputCos * measuredIbeta;
}

inline FOCOutput& FOC::voltageInverseTransform(uint16_t angle, float VBus, float outputUq, float outputUd)
{
    // Inverse Park Transform
    // outputUalpha = outputUd * cosf(angle) - outputUq * sinf(angle);
    // outputUbeta = outputUd * sinf(angle) + outputUq * cosf(angle);
    // outputDalpha = outputUalpha / measuredVbus;
    // outputDalpha = outputUalpha / measuredVbus;

    if (VBus <= 1e-3f)
    {
        outputDalpha = 0.0f;
        outputDbeta = 0.0f;
        return generateSVPWM(outputDalpha, outputDbeta);
    }

    float cordicOutputSin;
    float cordicOutputCos;
    Utils::Trigonometric::sinCos(angle, &cordicOutputSin, &cordicOutputCos);

    float invVbus = 1.0f / VBus;
    outputDalpha = (cordicOutputCos * outputUd - cordicOutputSin * outputUq) * invVbus;
    outputDbeta = (cordicOutputSin * outputUd + cordicOutputCos * outputUq) * invVbus;
    
    return generateSVPWM(outputDalpha, outputDbeta);
}

inline FOCOutput& FOC::runHighFreqLoop(bool enableCurrentCloseLoop)
{
    float outputLimitVoltage = focSensingInput.measuredVbus;

    /*
    float v_d_ff = (1.0f * controller->i_d_ref * R_PHASE - controller->dtheta_elec * L_Q * controller->i_q); // feed-forward voltages
    float v_q_ff = (1.0f * controller->i_q_ref * R_PHASE + controller->dtheta_elec * (L_D * controller->i_d + 1.0f * WB));
    */
    // 反电动势前馈
    if (focConfig.kv <= 1e-3f)
        backwardEMF = 0.0f;
    else
        backwardEMF =
            focSensingInput.RAD_shaftAngularVelocity
            * RAD_PER_S_TO_RPM_RATIO
            / focConfig.kv;
    // DQ 解耦前馈要滤波
    measuredIqFiltered = measuredIqLPF(measuredIq);
    measuredIdFiltered = measuredIdLPF(measuredId);

    outputUqFeedForward =
        focConfig.phaseResistance * focControlInput.targetIq
        + measuredIdFiltered
            * focSensingInput.RAD_electricAngularVelocity
            * focConfig.phaseInductance
        + backwardEMF;
    outputUdFeedForward =
        focConfig.phaseResistance * focControlInput.targetId
        - measuredIqFiltered
            * focSensingInput.RAD_electricAngularVelocity
            * focConfig.phaseInductance;

    if(enableCurrentCloseLoop)
    {
        // 电流 PI
        outputUq = IqPID(focControlInput.targetIq, measuredIq);
        outputUd = IdPID(focControlInput.targetId, measuredId);

        outputUqWithFeedForward = outputUq + outputUqFeedForward;
        outputUdWithFeedForward = outputUd + outputUdFeedForward;

        if(outputUqWithFeedForward > outputLimitVoltage)
        {
            IqPID.setOutput(outputUq - (outputUqWithFeedForward - outputLimitVoltage));
            outputUqWithFeedForward = outputLimitVoltage;
        }
        else if(outputUqWithFeedForward < -outputLimitVoltage)
        {
            IqPID.setOutput(outputUq - (outputUqWithFeedForward + outputLimitVoltage));
            outputUqWithFeedForward = -outputLimitVoltage;
        }
        
        if(outputUdWithFeedForward > outputLimitVoltage)
        {
            IdPID.setOutput(outputUd - (outputUdWithFeedForward - outputLimitVoltage));
            outputUdWithFeedForward = outputLimitVoltage;
        }
        else if(outputUdWithFeedForward < -outputLimitVoltage)
        {
            IdPID.setOutput(outputUd - (outputUdWithFeedForward + outputLimitVoltage));
            outputUdWithFeedForward = -outputLimitVoltage;
        }
    }
    else
    {
        // 不使用电流采样，直接使用前馈电压控制
        outputUq = 0.0f;
        outputUd = 0.0f;

        outputUqWithFeedForward = outputUqFeedForward;
        outputUdWithFeedForward = outputUdFeedForward;

        outputUqWithFeedForward = CLAMP(outputUqWithFeedForward, -outputLimitVoltage, outputLimitVoltage);
        outputUdWithFeedForward = CLAMP(outputUdWithFeedForward, -outputLimitVoltage, outputLimitVoltage);
    }

    outputAngle = focSensingInput.Q16_electricAngle;

    // 电角度补偿：因为会先写入 shadow register，PWM 结果真正生效是在 1.5 周期之后，所以此处需要补偿 1.5 周期
    // outputAngle +=
    //     static_cast<uint16_t>(focSensingInput.Q16_deltaElectricAngleLPF * 1.5f);

    return voltageInverseTransform(
        outputAngle,
        focSensingInput.measuredVbus,
        outputUqWithFeedForward,
        outputUdWithFeedForward);
}
} // namespace Control::FOC


