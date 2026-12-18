/**
 * @file MotorComm.hpp
 * @brief Single-motor dual-channel (short CAN + long stream) communication controller.
 * @author baoqi-zhong (zzhongas@connect.ust.hk)
 *
 * Part of RoboMotor-FOC-Algorithm.
 * Copyright (c) 2026 baoqi-zhong
 *
 * This file is licensed under the MIT License.
 * See the LICENSE file in the project root for full license text.
 */
#pragma once

#include <stdint.h>

#include "CommInterface.hpp"
#include "CommProtocol.hpp"
#include "Motor.hpp"

namespace Control::Comm
{

/**
 * @brief Communication endpoint bound to a single Control::Motor instance.
 *
 * Supports binding at most one CanShortFrame interface (shortComm) and at most
 * one VariableLength interface (longComm), both changeable at runtime. The long
 * channel has higher priority and can switch this motor into calibration mode
 * via CmdId::CalibrationMode, muting short-channel RX/TX until exited.
 *
 * Disconnect timeout tracking is handled globally inside Control::Motor.
 * Switching interfaces or calibration mode resets the motor's timeout counter.
 */
class MotorComm
{
public:
    using ExtendedPacketHandler = void (*)(void* context, const HAL::CommPacketView& packet);

    explicit MotorComm(Motor& motor_);

    /**
     * @brief Bind or rebind the CanShortFrame interface at runtime (nullptr unbinds).
     */
    bool registerShortComm(HAL::CommInterface* shortComm_);

    /**
     * @brief Bind or rebind the VariableLength interface at runtime (nullptr unbinds).
     */
    bool registerLongComm(HAL::CommInterface* longComm_);

    void setExtendedPacketHandler(ExtendedPacketHandler handler, void* context = nullptr)
    {
        extendedHandler = handler;
        extendedHandlerContext = context;
    }

    /**
     * @brief Poll bound long/short interfaces and dispatch packets to the motor.
     */
    void update();

    /**
     * @brief Send compact 7-byte telemetry body on the currently active channel.
     */
    HAL::CommError sendTelemetryFeedback();

    /**
     * @brief Send a 4-byte CommandAck (0x0009) response on the long channel (or active channel).
     */
    HAL::CommError sendCommandAck(
        uint16_t ackedCmdId,
        uint8_t ackedSeq,
        CommandAckError errorCode);

    bool isConnected() const;
    bool isInCalibrationMode() const { return calibrationMode; }

    HAL::CommInterface* getShortComm() const { return shortComm; }
    HAL::CommInterface* getLongComm() const { return longComm; }
    HAL::CommInterface* getActiveComm() const;

private:
    void handleLongPacket(const HAL::CommPacketView& packet);
    void handleShortPacket(const HAL::CommPacketView& packet);
    void setCalibrationMode(bool enableCalibration);
    void applyControlOrHeartbeat(const HAL::CommPacketView& packet);
    void submitDisable();

    Motor& motor;
    HAL::CommInterface* shortComm = nullptr;
    HAL::CommInterface* longComm = nullptr;

    bool commSeen = false;
    bool calibrationMode = false;

    ExtendedPacketHandler extendedHandler = nullptr;
    void* extendedHandlerContext = nullptr;
};

} // namespace Control::Comm
