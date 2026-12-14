/**
 * @file ADC.cpp
 * @brief ADC configuration and calibration logic.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#include "ADC.hpp"
#include "Math.hpp"

namespace Sensor::ADC
{
bool ADC::isConfigValid(
    const ADCCalibrationData& calibrationData)
{
    return calibrationData.IAGain != 0.0f &&
           calibrationData.IBGain != 0.0f &&
           calibrationData.ICGain != 0.0f &&
           calibrationData.VbusGain > 0.0f &&
           calibrationData.vbusStabilityMin >= 0.0f &&
           calibrationData.vbusStabilityMax > calibrationData.vbusStabilityMin &&
           calibrationData.currentStabilityMinMax > 0.0f &&
           calibrationData.currentStabilityVarianceThreshold >= 0.0f &&
           calibrationData.vbusStabilityVarianceThreshold >= 0.0f;
}

bool ADC::setConfig(const ADCCalibrationData& calibrationData)
{
    if(!isConfigValid(calibrationData))
        return false;

    adcCalibrationData = calibrationData;
    return true;
}

void ADC::updatePhaseCurrent(float IA, float IB, float IC)
{
    analogValues.measuredIA = IA;
    analogValues.measuredIB = IB;
    analogValues.measuredIC = IC;
    analogValues.measuredISum = IA + IB + IC;
}

void ADC::updateVbus(float Vbus)
{
    analogValues.Vbus = Vbus;
}

void ADC::updateRawPhaseCurrent(uint16_t rawIA, uint16_t rawIB, uint16_t rawIC)
{
    analogValues.rawIA = rawIA;
    analogValues.rawIB = rawIB;
    analogValues.rawIC = rawIC;
    analogValues.measuredIA = (float)((int16_t)rawIA - adcCalibrationData.IAOffset) * adcCalibrationData.IAGain;
    analogValues.measuredIB = (float)((int16_t)rawIB - adcCalibrationData.IBOffset) * adcCalibrationData.IBGain;
    analogValues.measuredIC = (float)((int16_t)rawIC - adcCalibrationData.ICOffset) * adcCalibrationData.ICGain;
    analogValues.measuredISum = analogValues.measuredIA + analogValues.measuredIB + analogValues.measuredIC;
}

void ADC::updateRawPhaseCurrent(uint16_t rawIA, uint16_t rawIB)
{
    analogValues.rawIA = rawIA;
    analogValues.rawIB = rawIB;
    analogValues.rawIC = 0;
    analogValues.measuredIA = (float)((int16_t)rawIA - adcCalibrationData.IAOffset) * adcCalibrationData.IAGain;
    analogValues.measuredIB = (float)((int16_t)rawIB - adcCalibrationData.IBOffset) * adcCalibrationData.IBGain;
    analogValues.measuredIC = -(analogValues.measuredIA + analogValues.measuredIB);
    analogValues.measuredISum = 0.0f;
}

void ADC::updateRawVbus(uint16_t rawVbus)
{
    analogValues.Vbus = (float)rawVbus * adcCalibrationData.VbusGain;
}

/**
 * 检查 ADC 数据的稳定性. 判定条件:
 * 1. VBUS 电压的方差小于稳定性判定阈值, 且电压在稳定性判定范围内.
 * 2. 三相电流的方差小于稳定性判定阈值, 且三相电流在稳定性判定范围内.
 */
bool ADC::checkStability()
{
    /* 首先要求电压和电流在范围内 */
    if (
        FABS(analogValues.measuredIA) > adcCalibrationData.currentStabilityMinMax ||
        FABS(analogValues.measuredIB) > adcCalibrationData.currentStabilityMinMax ||
        FABS(analogValues.measuredIC) > adcCalibrationData.currentStabilityMinMax ||
        analogValues.Vbus < adcCalibrationData.vbusStabilityMin ||
        analogValues.Vbus > adcCalibrationData.vbusStabilityMax
    )
    {
        resetStabilityChecker();
        return false;
    }
    
    IAStatisticsCalculator.addData(analogValues.measuredIA);
    IBStatisticsCalculator.addData(analogValues.measuredIB);
    ICStatisticsCalculator.addData(analogValues.measuredIC);
    VbusStatisticsCalculator.addData(analogValues.Vbus);

    if (IAStatisticsCalculator.getCount() != 50)
    {
        return false;
    }

    if (
        IAStatisticsCalculator.getVariance() > adcCalibrationData.currentStabilityVarianceThreshold ||
        IBStatisticsCalculator.getVariance() > adcCalibrationData.currentStabilityVarianceThreshold ||
        ICStatisticsCalculator.getVariance() > adcCalibrationData.currentStabilityVarianceThreshold ||
        VbusStatisticsCalculator.getVariance() > adcCalibrationData.vbusStabilityVarianceThreshold
    )
    {
        resetStabilityChecker();
        return false;
    }

    adcCalibrationData.IAOffset += static_cast<int32_t>(
        IAStatisticsCalculator.getMean() / adcCalibrationData.IAGain);
    adcCalibrationData.IBOffset += static_cast<int32_t>(
        IBStatisticsCalculator.getMean() / adcCalibrationData.IBGain);
    adcCalibrationData.ICOffset += static_cast<int32_t>(
        ICStatisticsCalculator.getMean() / adcCalibrationData.ICGain);
    return true;
}


void ADC::resetStabilityChecker()
{
    IAStatisticsCalculator.reset();
    IBStatisticsCalculator.reset();
    ICStatisticsCalculator.reset();
    VbusStatisticsCalculator.reset();
}

} // namespace Sensor::ADC
