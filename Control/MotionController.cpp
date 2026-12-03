#include "MotionController.hpp"

#include "Math.hpp"

namespace Control::MotionController
{
bool MotionController::isConfigValid(const MotionControllerConfig& config_)
{
    return config_.updateFrequency > 0.0f &&
           FOC::isConfigValid(config_.focConfig) &&
           Control::isConfigValid(config_.positionToCurrentPIDParameters) &&
           Control::isConfigValid(config_.positionToVelocityPIDParameters) &&
           Control::isConfigValid(config_.velocityToCurrentPIDParameters) &&
           config_.defaultIqLimit >= 0.0f &&
           config_.defaultVelocityLimit >= 0.0f;
}

bool MotionController::setConfig(const MotionControllerConfig& config_)
{
    if(!isConfigValid(config_))
        return false;

    if(!positionToCurrentPID.setConfig(config_.positionToCurrentPIDParameters) ||
       !positionToVelocityPID.setConfig(config_.positionToVelocityPIDParameters) ||
       !velocityToCurrentPID.setConfig(config_.velocityToCurrentPIDParameters) ||
       !foc.setConfig(config_.focConfig))
        return false;

    config = config_;
    return true;
}

bool MotionController::isTorqueControlMode(MotionControlMode mode)
{
    return mode >= MotionControlMode::TorqueControl &&
           mode <= MotionControlMode::PositionSpeedToTorqueControl;
}

void MotionController::switchMotionControlMode(
    MotionControlMode motionControlMode_,
    TorqueControlMode torqueControlMode_)
{
    if(input.motionControlMode != motionControlMode_)
    {
        input.motionControlMode = motionControlMode_;

        positionToCurrentPID.reset();
        positionToVelocityPID.reset();
        velocityToCurrentPID.reset();
    }

    if(input.torqueControlMode != torqueControlMode_)
    {
        input.torqueControlMode = torqueControlMode_;

        foc.IdPID.reset();
        foc.IqPID.reset();
    }
}

void MotionController::reset()
{
    positionToCurrentPID.reset();
    positionToVelocityPID.reset();
    velocityToCurrentPID.reset();
    foc.IdPID.reset();
    foc.IqPID.reset();

    state = MotionControllerState{};
    resetOpenLoopAngle();
}

void MotionController::resetOpenLoopAngle()
{
    openLoopAngle = 0;
    openLoopAngleRemainderQ16 = 0;
    state.outputElectricAngleQ16 = 0;
}

int32_t MotionController::outputPositionToOpenLoopAngle(float positionRad) const
{
    const Sensor::EncoderConfig& encoderConfig = encoder.getConfig();

    const float angle = positionRad / TWO_PI * encoderConfig.electricAngleReductionRatio /
                        encoderConfig.shaftReductionRatio * 65536.0f;
    if(angle <= -2147483648.0f) return INT32_MIN;
    if(angle >= 2147483647.0f) return INT32_MAX;
    return static_cast<int32_t>(angle);
}

int32_t MotionController::velocityToOpenLoopFractionalIncrement(float velocityRadPerSec) const
{
    const Sensor::EncoderConfig& encoderConfig = encoder.getConfig();

    const float angle = velocityRadPerSec / config.updateFrequency / TWO_PI *
                        encoderConfig.electricAngleReductionRatio /
                        encoderConfig.shaftReductionRatio * 65536.0f * 65536.0f;
    return static_cast<int32_t>(angle);
}

void MotionController::addOpenLoopAngleFractionalIncrement(int32_t incrementalAngleQ16)
{
    const uint32_t incrementMagnitude =
        incrementalAngleQ16 < 0
            ? 0U - static_cast<uint32_t>(incrementalAngleQ16)
            : static_cast<uint32_t>(incrementalAngleQ16);
    int32_t wholeIncrement =
        static_cast<int32_t>(incrementMagnitude >> 16);
    int32_t fractionalIncrement =
        static_cast<int32_t>(incrementMagnitude & 0xFFFFU);
    if(incrementalAngleQ16 < 0)
    {
        wholeIncrement = -wholeIncrement;
        fractionalIncrement = -fractionalIncrement;
    }

    const int32_t accumulatedFraction =
        openLoopAngleRemainderQ16 + fractionalIncrement;
    const int32_t fractionCarry = accumulatedFraction / 65536;
    openLoopAngleRemainderQ16 = accumulatedFraction % 65536;

    openLoopAngle = static_cast<int32_t>(
        static_cast<uint32_t>(openLoopAngle) +
        static_cast<uint32_t>(wholeIncrement) +
        static_cast<uint32_t>(fractionCarry));
}

void MotionController::updateOpenLoopSpeed()
{
    addOpenLoopAngleFractionalIncrement(velocityToOpenLoopFractionalIncrement(input.targetVelocity));
    state.outputElectricAngleQ16 = static_cast<uint16_t>(openLoopAngle);
}

void MotionController::updateOpenLoopPosition()
{
    const int32_t targetAngle = outputPositionToOpenLoopAngle(input.targetPosition);
    const int32_t increment =
        velocityToOpenLoopFractionalIncrement(FABS(input.targetVelocity));
    const uint32_t incrementMagnitude = static_cast<uint32_t>(increment);
    const int32_t remaining = static_cast<int32_t>(
        (static_cast<uint32_t>(targetAngle) << 16) -
        (static_cast<uint32_t>(openLoopAngle) << 16) -
        static_cast<uint32_t>(openLoopAngleRemainderQ16));
    const uint32_t remainingMagnitude =
        remaining < 0
            ? 0U - static_cast<uint32_t>(remaining)
            : static_cast<uint32_t>(remaining);
    if(remaining != 0 && incrementMagnitude != 0)
    {
        const int32_t stepMagnitude = static_cast<int32_t>(
            remainingMagnitude < incrementMagnitude
                ? remainingMagnitude
                : incrementMagnitude);
        addOpenLoopAngleFractionalIncrement(
            remaining < 0 ? -stepMagnitude : stepMagnitude);
    }

    state.outputElectricAngleQ16 = static_cast<uint16_t>(openLoopAngle);
}

void MotionController::run1KhzLoop()
{
    if(!isTorqueControlMode(input.motionControlMode))
        return;

    state.targetId = input.targetId;
    switch(input.motionControlMode)
    {
    case MotionControlMode::TorqueControl:
        state.targetIq = input.targetIq;
        break;

    case MotionControlMode::SpeedToTorqueControl:
        state.targetVelocity = input.targetVelocity;
        break;

    case MotionControlMode::PositionToTorqueControl:
        positionToCurrentPID.setOutputLimit(FABS(config.defaultIqLimit));
        state.targetIq = positionToCurrentPID(
            input.targetPosition,
            encoder.RAD_accumulatedShaftAngle);
        break;

    case MotionControlMode::PositionSpeedToTorqueControl:
        positionToVelocityPID.setOutputLimit(
            FABS(config.defaultVelocityLimit));
        state.targetVelocity = positionToVelocityPID(
            input.targetPosition,
            encoder.RAD_accumulatedShaftAngle);
        break;

    default:
        break;
    }
}

void MotionController::run4KhzLoop()
{
    if( input.motionControlMode != MotionControlMode::SpeedToTorqueControl &&
        input.motionControlMode != MotionControlMode::PositionSpeedToTorqueControl)
    {
        return;
    }

    velocityToCurrentPID.setOutputLimit(FABS(config.defaultIqLimit));
    state.targetIq = velocityToCurrentPID(state.targetVelocity, encoder.RAD_shaftAngularVelocity);
}

FOC::FOCOutput& MotionController::runHighFreqLoop(bool sensingOnly)
{
    FOC::FOCSensingInput& focSensingInput = foc.getFOCSensingInput();
    focSensingInput.measuredIA = adc.analogValues.measuredIA;
    focSensingInput.measuredIB = adc.analogValues.measuredIB;
    focSensingInput.measuredIC = adc.analogValues.measuredIC;
    focSensingInput.measuredVbus = adc.analogValues.Vbus;

    focSensingInput.Q16_electricAngle = encoder.Q16_electricAngle;
    focSensingInput.RAD_electricAngularVelocity =
        encoder.RAD_electricAngularVelocity;
    focSensingInput.RAD_shaftAngularVelocity =
        encoder.RAD_shaftAngularVelocity;

    foc.currentForwardTransform();

    if(sensingOnly)
        return foc.getFOCOutput();

    switch(input.motionControlMode)
    {
    case MotionControlMode::TorqueControl:
    case MotionControlMode::SpeedToTorqueControl:
    case MotionControlMode::PositionToTorqueControl:
    case MotionControlMode::PositionSpeedToTorqueControl:
    {
        FOC::FOCControlInput& focControlInput = foc.getFOCControlInput();
        const float iqLimit = FABS(config.defaultIqLimit);
        focControlInput.targetIq =
            CLAMP(state.targetIq, -iqLimit, iqLimit);
        focControlInput.targetId = state.targetId;

        return foc.runHighFreqLoop(
            input.torqueControlMode ==
            TorqueControlMode::CurrentTorqueControl);
    }

    case MotionControlMode::OpenLoopVoltageControl:
        state.outputElectricAngleQ16 = input.targetElectricAngleQ16;
        return foc.voltageInverseTransform(
            input.targetElectricAngleQ16,
            focSensingInput.measuredVbus,
            input.targetUq,
            input.targetUd);

    case MotionControlMode::SpeedToOpenLoopVoltageControl:
        updateOpenLoopSpeed();
        return foc.voltageInverseTransform(
            state.outputElectricAngleQ16,
            focSensingInput.measuredVbus,
            input.targetUq,
            input.targetUd);

    case MotionControlMode::PositionSpeedToOpenLoopVoltageControl:
        updateOpenLoopPosition();
        return foc.voltageInverseTransform(
            state.outputElectricAngleQ16,
            focSensingInput.measuredVbus,
            input.targetUq,
            input.targetUd);

    case MotionControlMode::DirectDutyCycle:
    {
        FOC::FOCOutput& output = foc.getFOCOutput();
        output.dutyA = input.targetDutyA;
        output.dutyB = input.targetDutyB;
        output.dutyC = input.targetDutyC;
        return output;
    }

    default:
        state.outputElectricAngleQ16 = input.targetElectricAngleQ16;
        return foc.voltageInverseTransform(
            input.targetElectricAngleQ16,
            focSensingInput.measuredVbus,
            0.0f,
            0.0f);
    }
}
} // namespace Control::MotionController
