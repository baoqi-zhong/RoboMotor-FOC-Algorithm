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

#include <assert.h>

#include "stdint.h"

#include "ADC.hpp"
#include "Trigonometric.hpp"
#include "Encoder.hpp"
#include "ErrorHandler.hpp"
#include "FOC.hpp"
#include "MotorHardware.hpp"
#include "MotionController.hpp"
#include "MotorSnapshot.hpp"

namespace Control::Motor
{
class MotorController
{
public:
    enum class MotorState : uint8_t
    {
        Stop = 0,           /* 如果不使能 Auto Recovery / 手动触发 Recovery, 则会卡在 Stop 状态 */
        ADCCalibrating,     /* 等待电压电流稳定与 ADC 校准成功 */
        GateDriverIniting,  /* 等待 MOS 驱动初始化完毕 */
        ChargingBootCap,    /* 给 BootCap 电容充电 */
        Running,            /* 在任意一种 Motion Control 的模式内 */
    };

    explicit MotorController(HAL::MotorHardware& hardware_)
        : hardware(hardware_),
          motionController(encoder, adc)
    {
    }

    void init(uint32_t highFrequencyHz_);

    void run1KhzLoop();
    void run4KhzLoop();
    void runHighFreqLoop();

    void disableMotor();

    void generateSnapshot();

    HAL::MotorHardware& hardware;
    Sensor::Encoder encoder;
    Sensor::ADC::ADC adc;
    ErrorHandler::ErrorHandler errorHandler;

    Control::MotionController::MotionController motionController;

    uint32_t delayCounter                           = 0;    /* Delay Ticks before switching to next state */
    int32_t timeoutCounter                          = 0;    /* Timeout Ticks for each state */
    MotorState state                                = MotorState::Stop;
    bool triggerRecover                             = false;

    MotorControlSnapshot controlSnapshot;
    MotorFeedbackSnapshot feedbackSnapshot;

private:
    void runScheduledLoops();

    uint32_t highFrequencyLoopsPer4Khz = 0;
    uint32_t highFrequencyLoopsPer1Khz = 0;
    uint32_t highFrequencyLoopPhase = 0;
};

inline void MotorController::init(uint32_t highFrequencyHz_)
{
    assert(highFrequencyHz_ >= 8000U);
    assert(highFrequencyHz_ % 4000U == 0U);

    if(highFrequencyHz_ < 8000U || highFrequencyHz_ % 4000U != 0U)
    {
        return;
    }

    highFrequencyLoopsPer4Khz = highFrequencyHz_ / 4000U;
    highFrequencyLoopsPer1Khz = highFrequencyHz_ / 1000U;

    highFrequencyLoopPhase = 0U;
    triggerRecover = true;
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

    if(controlSnapshot.pending)
    {
        motionController.switchMotionControlMode(
            controlSnapshot.motionControllerInput.motionControlMode,
            controlSnapshot.motionControllerInput.torqueControlMode
        );
        motionController.getInput() = controlSnapshot.motionControllerInput;

        controlSnapshot.pending = false;
    }

    /* Running 保证最低延迟和最常见情况 */
    if (state == MotorState::Running)
    {
        if(errorHandler.checkError1KHz(adc.analogValues, hardware))
        {
            disableMotor();
        }
        else
        {
            motionController.run1KhzLoop();
        }
    }

    else if (state == MotorState::Stop)
    {
        hardware.disableGateDriver();
        timeoutCounter = -1; /* 永不超时 */
        if (errorHandler.errorHandlerConfig.enableAutoRecovery || triggerRecover)
        {
            triggerRecover = false;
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
        else if (timeoutCounter == 0)
        {
            hardware.exitCurrentCalibrationMode();
            hardware.disableGateDriver();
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
        else if (timeoutCounter == 0)
        {
            hardware.disableGateDriver();
            errorHandler.errorStatus.gateDriverInitTimeout = 1;
            state = MotorState::Stop;
        }
    }

    else if (state == MotorState::ChargingBootCap)
    {
        hardware.enableHighSideMosfet();

        motionController.reset();
        state = MotorState::Running;
    }

    generateSnapshot();
}

inline void MotorController::run4KhzLoop()
{
    if(state != MotorState::Running)
        return;

    motionController.run4KhzLoop();
}

inline void MotorController::runHighFreqLoop()
{
    if (state == MotorState::Running)
    {
        if(errorHandler.checkErrorHighFreq(adc.analogValues))
        {
            disableMotor();
        }
        else
        {
            FOC::FOCOutput& focOutput = motionController.runHighFreqLoop(false);
            hardware.setPWMDutyCycle(
                focOutput.dutyA, focOutput.dutyB, focOutput.dutyC);
        }
    }
    else
    {
        /* 非 Running 模式下, 只进行 Sensing */
        motionController.runHighFreqLoop(true);
    }

    runScheduledLoops();
}

inline void MotorController::runScheduledLoops()
{
    if(highFrequencyLoopsPer1Khz == 0U)
        return;

    /*
     * Run 1 kHz on the last high-frequency slot before the next 4 kHz slot.
     * so a high-frequency tick runs at most one sub-loop.
     */
    if(highFrequencyLoopPhase == highFrequencyLoopsPer1Khz - 1U)
    {
        run1KhzLoop();
    }
    else if(highFrequencyLoopPhase == 0U ||
            highFrequencyLoopPhase == highFrequencyLoopsPer4Khz ||
            highFrequencyLoopPhase == 2U * highFrequencyLoopsPer4Khz ||
            highFrequencyLoopPhase == 3U * highFrequencyLoopsPer4Khz)
    {
        run4KhzLoop();
    }

    if(++highFrequencyLoopPhase >= highFrequencyLoopsPer1Khz)
    {
        highFrequencyLoopPhase = 0U;
    }
}

inline void MotorController::generateSnapshot()
{
    if(feedbackSnapshot.pending)
        return;

    /* 虽然有些数据是 High Frequency 生成的, 会有脏数据问题,
    但是都是连续性数据 因此问题不大 */
    feedbackSnapshot.protectionActive =
        errorHandler.errorStatus.overUnderVoltage ||
        errorHandler.errorStatus.overCurrent ||
        errorHandler.errorStatus.currentSensorError ||
        errorHandler.errorStatus.adcCalibrationTimeout ||
        errorHandler.errorStatus.gateDriverInitTimeout ||
        errorHandler.errorStatus.gateDriverError;
    feedbackSnapshot.motionReady =
        state == MotorState::Running && !feedbackSnapshot.protectionActive;

    feedbackSnapshot.rawIA = adc.analogValues.rawIA;
    feedbackSnapshot.rawIB = adc.analogValues.rawIB;
    feedbackSnapshot.rawIC = adc.analogValues.rawIC;
    feedbackSnapshot.measuredIA = adc.analogValues.measuredIA;
    feedbackSnapshot.measuredIB = adc.analogValues.measuredIB;
    feedbackSnapshot.measuredIC = adc.analogValues.measuredIC;
    feedbackSnapshot.measuredVbus = adc.analogValues.Vbus;

    feedbackSnapshot.Q16_rawEncoder = encoder.Q16_rawEncoder;
    feedbackSnapshot.Q16_encoder = encoder.Q16_encoder;
    feedbackSnapshot.Q16_electricAngle = encoder.Q16_electricAngle;
    feedbackSnapshot.electricAngleReductionRatio =
        encoder.getConfig().electricAngleReductionRatio;
    feedbackSnapshot.RAD_accumulatedShaftAngle = encoder.RAD_accumulatedShaftAngle;
    feedbackSnapshot.RAD_shaftAngularVelocity = encoder.RAD_shaftAngularVelocity;

    feedbackSnapshot.state = static_cast<uint8_t>(state);
    feedbackSnapshot.pending = true;
}
} // namespace Control::Motor

