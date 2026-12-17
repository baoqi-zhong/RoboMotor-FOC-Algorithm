/**
 * @file MotorComm.hpp
 * @brief Algorithm-layer dual-channel (short CAN + long stream) communication manager.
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
 * @brief Manages per-motor short-frame (CAN) and long-frame (USB CDC / UART)
 *        communication bindings, calibration-mode channel preemption, telemetry
 *        reporting, and 200 ms communication-loss auto-disable.
 *
 * Each motor can bind at most one CanShortFrame interface and at most one
 * VariableLength interface, both changeable at runtime. The long-frame interface
 * has higher priority: receiving CmdId::CalibrationMode(1) switches that motor
 * into calibration mode, muting CAN short-frame RX/TX until CalibrationMode(0).
 */
class MotorComm
{
public:
    static constexpr uint8_t kMaxMotors = 8U;
    static constexpr uint32_t kDefaultDisconnectTimeoutMs = 200U;

    using ExtendedPacketHandler = void (*)(void* context, const HAL::CommPacketView& packet);

    explicit MotorComm(uint32_t disconnectTimeoutMs_ = kDefaultDisconnectTimeoutMs);

    /**
     * @brief Register a motor and optionally bind its initial short/long comm interfaces.
     */
    bool registerMotor(
        uint8_t motorId,
        Motor& motor,
        HAL::CommInterface* shortComm = nullptr,
        HAL::CommInterface* longComm = nullptr);

    /**
     * @brief Bind or rebind a CanShortFrame interface to a motor at runtime (nullptr unbinds).
     */
    bool registerShortComm(uint8_t motorId, HAL::CommInterface* shortComm);

    /**
     * @brief Bind or rebind a VariableLength interface to a motor at runtime (nullptr unbinds).
     */
    bool registerLongComm(uint8_t motorId, HAL::CommInterface* longComm);

    void setDisconnectTimeoutMs(uint32_t timeoutMs)
    {
        disconnectTimeoutMs = timeoutMs;
    }

    void setExtendedPacketHandler(ExtendedPacketHandler handler, void* context = nullptr)
    {
        extendedHandler = handler;
        extendedHandlerContext = context;
    }

    /**
     * @brief Poll all registered long/short transports, dispatch packets with
     *        long-channel calibration priority, and enforce 200 ms disconnect timeout.
     * @param dtMs Elapsed time since the previous update call (e.g. 1 ms).
     */
    void update(uint32_t dtMs);

    /**
     * @brief Send compact 8-byte telemetry on the motor's active channel
     *        (longComm in calibration mode or when shortComm is unbound; otherwise shortComm).
     */
    HAL::CommError sendTelemetryFeedback(uint8_t motorId);

    /**
     * @brief Send compact telemetry for all registered motors that are currently connected.
     */
    void sendConnectedTelemetryFeedback();

    bool isMotorConnected(uint8_t motorId) const;
    bool isInCalibrationMode(uint8_t motorId) const;
    uint32_t getMotorDisconnectElapsedMs(uint8_t motorId) const;

    HAL::CommInterface* getShortComm(uint8_t motorId) const;
    HAL::CommInterface* getLongComm(uint8_t motorId) const;
    HAL::CommInterface* getActiveComm(uint8_t motorId) const;

private:
    struct MotorSlot
    {
        Motor* motor = nullptr;
        HAL::CommInterface* shortComm = nullptr;
        HAL::CommInterface* longComm = nullptr;
        uint32_t msSinceLastRx = 0U;
        bool connected = false;
        bool calibrationMode = false;
        bool timeoutDisableSent = false;
    };

    void pollLongChannels();
    void pollShortChannels();
    void handleLongPacket(HAL::CommInterface* source, const HAL::CommPacketView& packet);
    void handleShortPacket(HAL::CommInterface* source, const HAL::CommPacketView& packet);

    void setCalibrationMode(uint8_t motorId, HAL::CommInterface* source, bool enableCalibration);
    void applyControlOrHeartbeat(uint8_t motorId, const HAL::CommPacketView& packet);
    void refreshSlotActivity(MotorSlot& slot);
    void submitDisable(MotorSlot& slot);

    uint32_t disconnectTimeoutMs = kDefaultDisconnectTimeoutMs;
    MotorSlot slots[kMaxMotors] = {};

    ExtendedPacketHandler extendedHandler = nullptr;
    void* extendedHandlerContext = nullptr;
};

} // namespace Control::Comm
