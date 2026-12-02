#include "MotionController.hpp"

#include "Math.hpp"

namespace Control::MotionController
{
MotionController::MotionController(const MotionControllerConfig& config_,
                                   Sensor::Encoder& encoder_,
                                   Sensor::ADC::ADC& adc_)
    : config(config_),
      encoder(encoder_),
      adc(adc_),
      foc(config_.focConfig),
      positionToCurrentPID(config_.positionToCurrentPIDParameters),
      positionToVelocityPID(config_.positionToVelocityPIDParameters),
      velocityToCurrentPID(config_.velocityToCurrentPIDParameters)
{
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
    if(encoderConfig.shaftReductionRatio <= 0.0f) return 0;

    const float angle = positionRad / TWO_PI * encoderConfig.electricAngleReductionRatio /
                        encoderConfig.shaftReductionRatio * 65536.0f;
    if(angle <= -2147483648.0f) return INT32_MIN;
    if(angle >= 2147483647.0f) return INT32_MAX;
    return static_cast<int32_t>(angle);
}

int64_t MotionController::velocityToOpenLoopFractionalIncrement(float velocityRadPerSec) const
{
    const Sensor::EncoderConfig& encoderConfig = encoder.getConfig();
    if(encoderConfig.shaftReductionRatio <= 0.0f || config.updateFrequency <= 0.0f) return 0;

    const float angle = velocityRadPerSec / config.updateFrequency / TWO_PI *
                        encoderConfig.electricAngleReductionRatio /
                        encoderConfig.shaftReductionRatio * 65536.0f * 65536.0f;
    return static_cast<int64_t>(angle);
}

void MotionController::addOpenLoopAngleFractionalIncrement(int64_t incrementalAngleQ16)
{
    const int64_t accumulatedAngle = openLoopAngleRemainderQ16 + incrementalAngleQ16;
    const int64_t wholeIncrement = accumulatedAngle / 65536;
    openLoopAngleRemainderQ16 = static_cast<int32_t>(accumulatedAngle % 65536);

    const int64_t nextAngle = static_cast<int64_t>(openLoopAngle) + wholeIncrement;
    if(nextAngle > INT32_MAX)
        openLoopAngle = INT32_MAX;
    else if(nextAngle < INT32_MIN)
        openLoopAngle = INT32_MIN;
    else
        openLoopAngle = static_cast<int32_t>(nextAngle);
}

void MotionController::updateOpenLoopSpeed()
{
    addOpenLoopAngleFractionalIncrement(velocityToOpenLoopFractionalIncrement(input.targetVelocity));
    state.outputElectricAngleQ16 = static_cast<uint16_t>(openLoopAngle);
}

void MotionController::updateOpenLoopPosition()
{
    const int32_t targetAngle = outputPositionToOpenLoopAngle(input.targetPosition);
    int64_t increment = velocityToOpenLoopFractionalIncrement(FABS(input.targetVelocity));
    if(increment < 0) increment = -increment;

    const int64_t currentAngle = (static_cast<int64_t>(openLoopAngle) << 16) + openLoopAngleRemainderQ16;
    const int64_t remaining = (static_cast<int64_t>(targetAngle) << 16) - currentAngle;
    if(remaining != 0 && increment != 0)
    {
        const int64_t magnitude = remaining > 0 ? remaining : -remaining;
        const int64_t step = magnitude < increment ? magnitude : increment;
        addOpenLoopAngleFractionalIncrement(remaining > 0 ? step : -step);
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
        output.dutyA = CLAMP(input.targetDutyA, 0.0f, 1.0f);
        output.dutyB = CLAMP(input.targetDutyB, 0.0f, 1.0f);
        output.dutyC = CLAMP(input.targetDutyC, 0.0f, 1.0f);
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
