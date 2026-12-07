/**
 * @file Motor.cpp
 * @brief Motor control state machine and loop scheduling.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */

#include "Motor.hpp"

#include <assert.h>

namespace Control::Motor
{
MotorController::MotorController(HAL::MotorHardware& hardware_)
    : hardware(hardware_),
      motionController(encoder, adc),
      feedbackSnapshot(encoder, adc, errorHandler, motionController)
{
}

void MotorController::init(uint32_t highFrequencyHz_)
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

void MotorController::disableMotor()
{
    hardware.disableGateDriver();
    state = MotorState::Stop;
}

void MotorController::run1KhzLoop()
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

    /* Running 状态下保证最低延迟和最常见情况 */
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
            timeoutCounter = 100; /* 等待 ADC 校准成功，最多等待 100 个周期后重试 */
            state = MotorState::ADCCalibrating;
        }
    }

    else if (state == MotorState::ADCCalibrating)
    {
        if(adc.checkStability())
        {
            hardware.exitCurrentCalibrationMode();

            /* 开启 MOS 前使能并清除故障 */
            hardware.setPWMDutyCycle(0.0f, 0.0f, 0.0f);
            hardware.prepareGateDriver();
            
            delayCounter = 10;      /* 等待 MOS 驱动初始化 */
            timeoutCounter = 500;   /* 等待 MOS 驱动初始化完成，最多等待 500 个周期后重试 */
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

}

void MotorController::run4KhzLoop()
{
    if(state != MotorState::Running)
        return;

    motionController.run4KhzLoop();
}

void MotorController::runHighFreqLoop()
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
        /* 非 Running 模式下只进行 Sensing */
        motionController.runHighFreqLoop(true);
    }

    feedbackSnapshot.updateHighFrequency();
}

void MotorController::runLoopScheduler()
{
    if(highFrequencyLoopsPer1Khz == 0U)
        return;

    runHighFreqLoop();

    /*
     * Run 1 kHz on the last high-frequency slot before the next 4 kHz slot,
     * so a high-frequency tick runs at most one sub-loop.
     */
    if(highFrequencyLoopPhase == highFrequencyLoopsPer1Khz - 1U)
    {
        run1KhzLoop();
        feedbackSnapshot.update1Khz(
            state == MotorState::Running,
            static_cast<uint8_t>(state));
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

} // namespace Control::Motor
