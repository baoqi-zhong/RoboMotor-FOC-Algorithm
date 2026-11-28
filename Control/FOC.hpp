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
enum class TorqueControlMode : uint8_t
{
    CURRENT_TOURQUE_CONTROL = 0,
    VOLTAGE_TOURQUE_CONTROL,
};

struct FocConfig
{
    float currentLoopFreq;                  /* 电流环频率, Hz */
    TorqueControlMode torqueControlMode;    /* 电流环控制模式 */
    float CurrentCordicBase;                /* 电流环计算时的基准电流, A */

    float phaseResistance;                  /* 相电阻, Ohm */
    float phaseInductance;                  /* 相电感, H */
    float kv;                               /* 电机速度常数, RPM/V */

    PIDParameters_t IqPIDParameters;        /* q 轴电流环 PID 参数 */
    PIDParameters_t IdPIDParameters;        /* d 轴电流环 PID 参数 */
};

struct FOCInput
{
    float measuredIA    = 0.0f;     /* 测量的 A 相电流, A */
    float measuredIB    = 0.0f;     /* 测量的 B 相电流, A */
    float measuredIC    = 0.0f;     /* 测量的 C 相电流, A */
    float measuredVbus  = 0.0f;     /* 测量的总线电压, V */

    float targetIq      = 0.0f;     /* 目标的 q 轴电流, A */
    float targetId      = 0.0f;     /* 目标的 d 轴电流, A */

    uint16_t Q16_electricAngle          = 0;        /* 测量角度转换为电角度, Q16 定点数 */
    float RAD_electricAngularVelocity   = 0.0f;     /* 测量的电机角速度, RAD/S */
    float RAD_shaftAngularVelocity      = 0.0f;     /* 测量的输出轴角速度, RAD/S */
};

struct FOCOutput
{
    float dutyA         = 0.0f;     /* 输出的 A 相占空比, 0~1 */
    float dutyB         = 0.0f;     /* 输出的 B 相占空比, 0~1 */
    float dutyC         = 0.0f;     /* 输出的 C 相占空比, 0~1 */
};

class FOC
{
    FocConfig focConfig;

public:
    explicit FOC(const FocConfig& focConfig_)
        : focConfig(focConfig_),
          IqPID(focConfig_.IqPIDParameters),
          IdPID(focConfig_.IdPIDParameters)
    {
    }

    void setConfig(const FocConfig& focConfig_)
    {
        focConfig = focConfig_;
        IqPID.setParameters(focConfig_.IqPIDParameters);
        IdPID.setParameters(focConfig_.IdPIDParameters);
    }

    FOCInput& getFOCInput() { return focInput; }
    const FOCInput& getFOCInput() const { return focInput; }
    const FOCOutput& getFOCOutput() const { return focOutput; }

    /**
     * @brief 更新电流环的测量值, 方便在不使能输出的情况下查看测量值情况
     * 调用前需要外部填充 focInput
     */
    void updateMeasurement();

    /**
     * @brief 更新电流环的输出值, 需要在使能输出的情况下调用
     */
    FOCOutput& currentLoopCalculateOutput();

    Control::IncrementalPID IqPID;
    Control::IncrementalPID IdPID;

private:
    FOCOutput& generateSVPWM(float Ualpha, float Ubeta);

    FOCInput focInput;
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
    float outputUalpha              = 0.0f;
    float outputUbeta               = 0.0f;
    int16_t outputAngle             = 0;
};

inline float q16ToRadians(uint16_t q16Angle)
{
    return static_cast<float>(q16Angle) * TWO_PI / 65536.0f;
}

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

inline FOCOutput& FOC::generateSVPWM(float Ualpha, float Ubeta)
{
    uint32_t sector = 0;
    float X = 0, Y = 0;

    float scaleSquare = Ualpha * Ualpha + Ubeta * Ubeta;
    if(scaleSquare > 1.0f)
    {
        float scaleRatio = fastInvSquareRoot(scaleSquare);
        Ualpha *= scaleRatio;
        Ubeta  *= scaleRatio;
    }

    Ualpha *= SQRT3_OVER_2;
    Ubeta *= SQRT3_OVER_2;
    
    float BETA_MUL_2_OVER_SQRT3 =                            Ubeta * TWO_OVER_SQRT3;
    float ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3 =        Ualpha + Ubeta * ONE_OVER_SQRT3;
    float MINUS_ALPHA_PLUS_BETA_MUL_1_OVER_SQRT3 =- Ualpha + Ubeta * ONE_OVER_SQRT3;
    
    if(Ubeta >= 0.0f)
    {
        // 1, 2, 3 璞￠檺
        if(Ubeta * ONE_OVER_SQRT3 < Ualpha)
            sector = 1;
        else if (-Ubeta * ONE_OVER_SQRT3 < Ualpha)
            sector = 2;
        else
            sector = 3;
    }
    else
    {
        // 4, 5, 6 璞￠檺
        if(Ubeta * ONE_OVER_SQRT3 > Ualpha)
            sector = 4;
        else if (-Ubeta * ONE_OVER_SQRT3 > Ualpha)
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

inline void FOC::updateMeasurement()
{
    // Clarke 变换
    // measuredIalpha = measuredIA - 0.5f * measuredIB - 0.5f * measuredIphaseC;
    // measuredIbeta = SQRT3_OVER_2 * (measuredIB - measuredIphaseC);
    // 等幅值形式
    measuredIalpha = focInput.measuredIA;
    measuredIbeta = ONE_OVER_SQRT3 * (focInput.measuredIA + 2.0f * focInput.measuredIB);

    // Park 变换
    // measuredId = measuredIalpha * cosf(realAngle) + measuredIbeta * sinf(realAngle);
    // measuredIq = measuredIalpha * sinf(realAngle) - measuredIbeta * cosf(realAngle);
    float electricAngle = q16ToRadians(focInput.Q16_electricAngle);
    float cordicOutputSinMulIalpha;
    float cordicOutputCosMulIalpha;
    Utils::Trigonometric::sinCosMultiply(measuredIalpha / focConfig.CurrentCordicBase, electricAngle, &cordicOutputSinMulIalpha, &cordicOutputCosMulIalpha);

    float cordicOutputSinMulIbeta;
    float cordicOutputCosMulIbeta;
    Utils::Trigonometric::sinCosMultiply(measuredIbeta / focConfig.CurrentCordicBase, electricAngle, &cordicOutputSinMulIbeta, &cordicOutputCosMulIbeta);

    measuredId = (cordicOutputCosMulIalpha + cordicOutputSinMulIbeta) * focConfig.CurrentCordicBase;
    measuredIq = (-cordicOutputSinMulIalpha + cordicOutputCosMulIbeta) * focConfig.CurrentCordicBase;
}

inline FOCOutput& FOC::currentLoopCalculateOutput()
{
    float outputLimitVoltage = focInput.measuredVbus;
    if(focConfig.torqueControlMode == TorqueControlMode::CURRENT_TOURQUE_CONTROL)
    {
        // 电流 PI
        outputUq = IqPID(focInput.targetIq, measuredIq);
        outputUd = IdPID(focInput.targetId, measuredId);

        /*
        float v_d_ff = (1.0f * controller->i_d_ref * R_PHASE - controller->dtheta_elec * L_Q * controller->i_q); // feed-forward voltages
        float v_q_ff = (1.0f * controller->i_q_ref * R_PHASE + controller->dtheta_elec * (L_D * controller->i_d + 1.0f * WB));
        */
        // 反电动势前馈
        backwardEMF = focInput.RAD_shaftAngularVelocity * RAD_PER_S_TO_RPM_RATIO / focConfig.kv;
        // DQ 解耦前馈要滤波
        measuredIqFiltered = measuredIqLPF(measuredIq);
        measuredIdFiltered = measuredIdLPF(measuredId);

        outputUqFeedForward = focConfig.phaseResistance * focInput.targetIq + measuredIdFiltered * focInput.RAD_electricAngularVelocity * focConfig.phaseInductance + backwardEMF;
        outputUdFeedForward = focConfig.phaseResistance * focInput.targetId - measuredIqFiltered * focInput.RAD_electricAngularVelocity * focConfig.phaseInductance;

        if(outputUqFeedForward > outputLimitVoltage)
            outputUqFeedForward = outputLimitVoltage;
        else if(outputUqFeedForward < -outputLimitVoltage)
            outputUqFeedForward = -outputLimitVoltage;
        if(outputUdFeedForward > outputLimitVoltage)
            outputUdFeedForward = outputLimitVoltage;
        else if(outputUdFeedForward < -outputLimitVoltage)
            outputUdFeedForward = -outputLimitVoltage;

        outputUqWithFeedForward = outputUq + outputUqFeedForward;
        outputUdWithFeedForward = outputUd + outputUdFeedForward;

        // if(outputUqWithFeedForward > outputLimitVoltage)
        // {
        //     IqPID.setOutput(outputUq - (outputUqWithFeedForward - outputLimitVoltage));
        //     outputUqWithFeedForward = outputLimitVoltage;
        // }
        // else if(outputUqWithFeedForward < -outputLimitVoltage)
        // {
        //     IqPID.setOutput(outputUq - (outputUqWithFeedForward + outputLimitVoltage));
        //     outputUqWithFeedForward = -outputLimitVoltage;
        // }
        
        // if(outputUdWithFeedForward > outputLimitVoltage)
        // {
        //     IdPID.setOutput(outputUd - (outputUdWithFeedForward - outputLimitVoltage));
        //     outputUdWithFeedForward = outputLimitVoltage;
        // }
        // else if(outputUdWithFeedForward < -outputLimitVoltage)
        // {
        //     IdPID.setOutput(outputUd - (outputUdWithFeedForward + outputLimitVoltage));
        //     outputUdWithFeedForward = -outputLimitVoltage;
        // }
        outputAngle = focInput.Q16_electricAngle;
    }

    else if(focConfig.torqueControlMode == TorqueControlMode::VOLTAGE_TOURQUE_CONTROL)
    {
        // 不使用电流采样，直接使用前馈电压控制

        // 反电动势前馈
        backwardEMF = focInput.RAD_shaftAngularVelocity * RAD_PER_S_TO_RPM_RATIO / focConfig.kv;
        // DQ 解耦前馈要滤波
        measuredIqFiltered = measuredIqLPF(measuredIq);
        measuredIdFiltered = measuredIdLPF(measuredId);

        outputUqWithFeedForward = focConfig.phaseResistance * focInput.targetIq + measuredIdFiltered * focInput.RAD_electricAngularVelocity * focConfig.phaseInductance + backwardEMF;
        outputUdWithFeedForward = focConfig.phaseResistance * focInput.targetId - measuredIqFiltered * focInput.RAD_electricAngularVelocity * focConfig.phaseInductance;

        if(outputUqWithFeedForward > outputLimitVoltage)
            outputUqWithFeedForward = outputLimitVoltage;
        else if(outputUqWithFeedForward < -outputLimitVoltage)
            outputUqWithFeedForward = -outputLimitVoltage;
        if(outputUdWithFeedForward > outputLimitVoltage)
            outputUdWithFeedForward = outputLimitVoltage;
        else if(outputUdWithFeedForward < -outputLimitVoltage)
            outputUdWithFeedForward = -outputLimitVoltage;

        outputAngle = focInput.Q16_electricAngle;
    }

    outputUqWithFeedForward = CLAMP(outputUqWithFeedForward, -outputLimitVoltage, outputLimitVoltage);
    outputUdWithFeedForward = CLAMP(outputUdWithFeedForward, -outputLimitVoltage, outputLimitVoltage);

    // Circular Limitation. 防止 Uq Ud 过大，超出 PWM 可以提供的电压
    // 电角度补偿：因为会先写入 shadow register，PWM 结果真正生效是在 1.5 周期之后，所以此处需要补偿 1.5 周期
    // outputAngle += (int16_t)(focInput.Q16_deltaElectricAngleLPF * 1.5f);

    // Inverse Park Transform
    // outputUalpha = outputUd * cosf(outputAngle) - outputUq * sinf(outputAngle);
    // outputUbeta = outputUd * sinf(outputAngle) + outputUq * cosf(outputAngle);
    float outputAngleRadians = q16ToRadians(outputAngle);
    float cordicOutputSinMulUq;
    float cordicOutputCosMulUq;
    Utils::Trigonometric::sinCosMultiply(outputUqWithFeedForward / focInput.measuredVbus, outputAngleRadians, &cordicOutputSinMulUq, &cordicOutputCosMulUq);

    float cordicOutputSinMulUd;
    float cordicOutputCosMulUd;
    Utils::Trigonometric::sinCosMultiply(outputUdWithFeedForward / focInput.measuredVbus, outputAngleRadians, &cordicOutputSinMulUd, &cordicOutputCosMulUd);

    outputUalpha = (cordicOutputCosMulUd - cordicOutputSinMulUq);
    outputUbeta = (cordicOutputSinMulUd + cordicOutputCosMulUq);
    
    return generateSVPWM(outputUalpha, outputUbeta);
}
} // namespace Control::FOC


