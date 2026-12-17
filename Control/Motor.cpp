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

namespace Control
{
Motor::Motor(HAL::MotorHardware& hardware_)
    : hardware(hardware_),
      motionController(encoder, adc),
      feedbackSnapshot(encoder, adc, errorHandler, motionController)
{
}

bool Motor::init(uint32_t highFrequencyHz_, uint32_t controlInputTimeoutMs_)
{
    assert(highFrequencyHz_ >= 8000U);
    assert(highFrequencyHz_ % 4000U == 0U);

    if(highFrequencyHz_ < 8000U || highFrequencyHz_ % 4000U != 0U)
    {
        return false;
    }

    highFrequencyLoopsPer4Khz = highFrequencyHz_ / 4000U;
    highFrequencyLoopsPer1Khz = highFrequencyHz_ / 1000U;
    highFrequencyLoopPhase = 0U;

    controlInputTimeoutMs.store(controlInputTimeoutMs_, std::memory_order_relaxed);
    controlInputKeepAlive.store(false, std::memory_order_relaxed);

    if(controlInputTimeoutMs_ > 0U)
    {
        /* Boot disconnected in Disabled so the motor does not energize before first comm input. */
        controlInputElapsedMs.store(controlInputTimeoutMs_, std::memory_order_relaxed);
        motionController.getInput().enable = false;
        hardware.disableGateDriver();
        delayCounter = 0U;
        timeoutCounter = -1;
        triggerRecover = false;
        state = MotorState::Disabled;
    }
    else
    {
        /* Direct user-code control mode: no comm timeout, start up immediately. */
        controlInputElapsedMs.store(0U, std::memory_order_relaxed);
        motionController.getInput().enable = true;
        delayCounter = 0U;
        timeoutCounter = -1;
        triggerRecover = true;
        state = MotorState::Stop;
    }

    feedbackSnapshot.update1Khz(false, static_cast<uint8_t>(state));
    return true;
}

void Motor::disableMotor()
{
    hardware.disableGateDriver();
    state = MotorState::Stop;
}

bool Motor::submitControlInput(const MotionControllerInput& input)
{
    return controlSnapshot.trySubmit(input);
}

void Motor::setControlInputTimeoutMs(uint32_t timeoutMs)
{
    controlInputTimeoutMs.store(timeoutMs, std::memory_order_relaxed);
    resetControlInputTimeout();
}

void Motor::resetControlInputTimeout()
{
    controlInputKeepAlive.store(true, std::memory_order_release);
}

bool Motor::isControlInputTimedOut() const
{
    const uint32_t timeoutMs = controlInputTimeoutMs.load(std::memory_order_relaxed);
    if(timeoutMs == 0U)
    {
        return false;
    }
    return controlInputElapsedMs.load(std::memory_order_relaxed) >= timeoutMs;
}

void Motor::run1KhzLoop()
{
    const uint32_t timeoutMs = controlInputTimeoutMs.load(std::memory_order_relaxed);
    bool hasFreshInput = controlInputKeepAlive.exchange(false, std::memory_order_acq_rel);

    MotionControllerInput pendingInput;
    if(controlSnapshot.consume(pendingInput))
    {
        motionController.switchMotionControlMode(
            pendingInput.motionControlMode,
            pendingInput.torqueControlMode);
        motionController.getInput() = pendingInput;
        hasFreshInput = true;
    }

    if(timeoutMs == 0U || hasFreshInput)
    {
        controlInputElapsedMs.store(0U, std::memory_order_relaxed);
    }
    else
    {
        uint32_t elapsed = controlInputElapsedMs.load(std::memory_order_relaxed);
        if(elapsed < timeoutMs)
        {
            ++elapsed;
            controlInputElapsedMs.store(elapsed, std::memory_order_relaxed);
        }
        if(elapsed >= timeoutMs)
        {
            motionController.getInput().enable = false;
        }
    }

    if(!motionController.getInput().enable)
    {
        if(state == MotorState::ADCCalibrating)
        {
            hardware.exitCurrentCalibrationMode();
        }
        hardware.disableGateDriver();
        delayCounter = 0;
        timeoutCounter = -1;
        triggerRecover = false;
        state = MotorState::Disabled;
        return;
    }

    if (delayCounter > 0)
    {
        delayCounter -= 1;
        return;
    }

    if (timeoutCounter > 0)
    {
        timeoutCounter -= 1;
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

    else if (state == MotorState::Disabled)
    {
        hardware.disableGateDriver();
        timeoutCounter = -1;
        triggerRecover = true;
        /* 能跑到这里, 说明之前处于 Disabled 状态, 但是最新的控制命令已经 enable 了 */
        state = MotorState::Stop;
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

void Motor::run4KhzLoop()
{
    if(state != MotorState::Running)
        return;

    motionController.run4KhzLoop();
}

void Motor::runHighFreqLoop()
{
    if (state == MotorState::Running)
    {
        if(errorHandler.checkErrorHighFreq(adc.analogValues))
        {
            disableMotor();
        }
        else
        {
            FOCOutput& focOutput = motionController.runHighFreqLoop(false);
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

void Motor::runLoopScheduler()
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

} // namespace Control
