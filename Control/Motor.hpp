/**
 * @file Motor.hpp
 * @brief Motor control state machine and configuration.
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

#include "ADC.hpp"
#include "Trigonometric.hpp"
#include "Encoder.hpp"
#include "ErrorHandler.hpp"
#include "FOC.hpp"
#include "Math.hpp"
#include "MotorHardware.hpp"
#include "PositionalPID.hpp"

namespace Control::Motor
{
struct MotorLoopConfig
{
    bool enableSpeedCloseLoop       = false;
    bool enablePositionCloseLoop    = false;

    float defaultIqLimit            = 1.0f;
    float defaultVelocityLimit      = 0.0f;
};

struct MotorConfig
{
    FOC::FocConfig focConfig;

    Sensor::EncoderConfig encoderConfig;
    Sensor::ADC::ADCCalibrationData adcCalibrationData;
    ErrorHandler::ErrorHandlerConfig errorHandlerConfig;
    MotorLoopConfig motorConfig;

    PIDParameters_t positionToCurrentPIDParameters;
    PIDParameters_t positionToVelocityPIDParameters;
    PIDParameters_t velocityPIDParameters;
};

class MotorController
{
public:
    enum class MotorState : uint8_t
    {
        Stop = 0,           /* 如果不使能 Auto Recovery / 手动触发 Recovery, 则会卡在 Stop 状态 */
        ADCCalibrating,     /* 等待电压电流稳定与 ADC 校准成功 */
        GateDriverIniting,  /* 等待 MOS 驱动初始化完毕 */
        ChargingBootCap,    /* 给 BootCap 电容充电 */
        Running,

        CalibratingMotor
    };

    MotorController(HAL::MotorHardware& hardware_, const MotorConfig& config)
        : hardware(hardware_),
          foc(config.focConfig),
          encoder(config.encoderConfig),
          adc(config.adcCalibrationData),
          errorHandler(config.errorHandlerConfig),
          positionToCurrentPID(config.positionToCurrentPIDParameters),
          positionToVelocityPID(config.positionToVelocityPIDParameters),
          velocityPID(config.velocityPIDParameters),
          enableSpeedCloseLoop(config.motorConfig.enableSpeedCloseLoop),
          enablePositionCloseLoop(config.motorConfig.enablePositionCloseLoop),
          defaultIqLimit(config.motorConfig.defaultIqLimit),
          defaultVelocityLimit(config.motorConfig.defaultVelocityLimit)
    {
    }

    void init();
    void updateEncoder(uint16_t Q16_encoder_);
    void run1KhzLoop();
    void run4KhzLoop();
    void runCurrentLoop();

    void disableMotor();

    HAL::MotorHardware& hardware;
    FOC::FOC foc;
    Sensor::Encoder encoder;
    Sensor::ADC::ADC adc;
    ErrorHandler::ErrorHandler errorHandler;

    Control::PositionalPID positionToCurrentPID;
    Control::PositionalPID positionToVelocityPID;
    Control::PositionalPID velocityPID;

    uint32_t delayCounter                           = 0;    /* Delay Ticks before switching to next state */
    int32_t timeoutCounter                          = 0;    /* Timeout Ticks for each state */
    MotorState state                                = MotorState::Stop;

    bool enableSpeedCloseLoop;
    bool enablePositionCloseLoop;
    float defaultIqLimit;
    float defaultVelocityLimit;

    uint8_t triggerRecover                            = 0;

    float targetIq                                  = 0.0f;
    float targetId                                  = 0.0f;
    float targetVelocity                            = 0.0f;
    float targetPosition                            = 0.0f;

    float targetIqModulation                        = 0.0f; /* independent Iq ripple, A */
};

inline void MotorController::init()
{
    Utils::Trigonometric::init();
    // Control::Calibrator::init();
    // Control::InterBoard::init();

    triggerRecover = 1;
}

inline void MotorController::updateEncoder(uint16_t Q16_encoder_)
{
    encoder.update(Q16_encoder_);
}

inline void MotorController::disableMotor()
{
    hardware.disableGateDriver();
    state = MotorState::Stop;
}

inline void MotorController::run1KhzLoop()
{
    if (delayCounter > 0)
    {
        delayCounter -= 1;
        return;
    }

    if (timeoutCounter > 0)
    {
        timeoutCounter -= 1;
    }

    /* Running 保证最低延迟和最常见情况 */
    if (state == MotorState::Running)
    {
        if(errorHandler.checkError1KHz(adc.analogValues, hardware))
            disableMotor();
        
        if(enablePositionCloseLoop)
        {
            if(enableSpeedCloseLoop)
            {
                positionToVelocityPID.setOutputLimit(FABS(defaultVelocityLimit));
                targetVelocity = positionToVelocityPID(targetPosition, encoder.RAD_accumulatedShaftAngle);
            }
            else
            {
                positionToCurrentPID.setOutputLimit(FABS(defaultIqLimit));
                targetIq = positionToCurrentPID(targetPosition, encoder.RAD_accumulatedShaftAngle);
            }
        }
        else
        {
            if(enableSpeedCloseLoop)
            {
                targetVelocity = defaultVelocityLimit;
            }
            else
            {
                targetIq = defaultIqLimit;
            }
        }
    }

    else if (state == MotorState::Stop)
    {
        hardware.disableGateDriver();
        timeoutCounter = -1; /* 永不超时 */
        if (errorHandler.errorHandlerConfig.enableAutoRecovery || triggerRecover)
        {
            triggerRecover = 0;
            errorHandler.clearError();

            adc.resetStabilityChecker();
            hardware.enterCurrentCalibrationMode();

            /* 在真正进入下一个状态之前延迟 200 个周期 */
            delayCounter = errorHandler.errorHandlerConfig.autoRecoveryTimeout;
            timeoutCounter = 100; /* 等待 ADC 校准成功, 最多等待 100 个周期后重试 */
            state = MotorState::ADCCalibrating;
        }
    }

    else if (state == MotorState::ADCCalibrating)
    {
        if(adc.checkStability())
        {
            hardware.exitCurrentCalibrationMode();

            /* 开 MOS 前, enable 并 Clear Fault */
            hardware.setPWMDutyCycle(0.0f, 0.0f, 0.0f);
            hardware.prepareGateDriver();
            
            delayCounter = 10;      /* 等待 MOS 驱动初始化 */
            timeoutCounter = 500;   /* 等待 MOS 驱动初始化完毕, 最多等待 100 个周期后重试 */
            state = MotorState::GateDriverIniting;
        }

        /* 超时处理 */
        if (timeoutCounter == 0)
        {
            errorHandler.errorStatus.adcCalibrationTimeout = 1;
            state = MotorState::Stop;
        }
    }

    else if (state == MotorState::GateDriverIniting)
    {
        if(hardware.isGateDriverReady())
        {
            hardware.enableLowSideMosfet();
            state = MotorState::ChargingBootCap;
        }

        /* 超时处理 */
        if (timeoutCounter == 0)
        {
            hardware.disableGateDriver();
            errorHandler.errorStatus.gateDriverInitTimeout = 1;
            state = MotorState::Stop;
        }
    }

    else if (state == MotorState::ChargingBootCap)
    {
        hardware.enableHighSideMosfet();

        targetIq = 0;
        targetId = 0;
        targetPosition = 0;
        targetVelocity = 0;
        
        positionToCurrentPID.reset();
        positionToVelocityPID.reset();
        velocityPID.reset();
        foc.IdPID.reset();
        foc.IqPID.reset();

        state = MotorState::Running;
    }

}

inline void MotorController::run4KhzLoop()
{
    if(state != MotorState::Running)
        return;

    if(enableSpeedCloseLoop)
    {
        velocityPID.setOutputLimit(FABS(defaultIqLimit));
        targetIq = velocityPID(targetVelocity, encoder.RAD_shaftAngularVelocity);
    }
}

inline void MotorController::runCurrentLoop()
{
    FOC::FOCInput& focInput = foc.getFOCInput();
    focInput.measuredIA = adc.analogValues.measuredIA;
    focInput.measuredIB = adc.analogValues.measuredIB;
    focInput.measuredIC = adc.analogValues.measuredIC;
    focInput.measuredVbus = adc.analogValues.Vbus;

    /* Speed PID output plus the independently injected torque ripple. */
    focInput.targetIq = targetIq + targetIqModulation;
    focInput.targetId = targetId;
    focInput.Q16_electricAngle = encoder.Q16_electricAngle;
    focInput.RAD_electricAngularVelocity = encoder.RAD_electricAngularVelocity;
    focInput.RAD_shaftAngularVelocity = encoder.RAD_shaftAngularVelocity;

    foc.updateMeasurement();

    /* 只有在 Running 的情况下, 才尝试错误保护和控制 */
    if(state != MotorState::Running)
        return;

    if(errorHandler.checkErrorHighFreq(adc.analogValues))
    {
        disableMotor();
        return;
    }

    FOC::FOCOutput& focOutput = foc.currentLoopCalculateOutput();

    hardware.setPWMDutyCycle(focOutput.dutyA, focOutput.dutyB, focOutput.dutyC);
}

} // namespace Control::Motor

