"""Serial stream protocol codec and client for RoboMotor-FOC-Algorithm."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import struct
import time
from typing import Callable, Optional

import serial
import serial.tools.list_ports

FRAME_SOF = 0xA5
BROADCAST_MOTOR_ID = 0xFF
CALIBRATION_MAGIC = b"BQ"
ENCODER_COMP_TABLE_LEN = 64


def _build_crc8_table(poly: int = 0x8C) -> tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc >> 1) ^ poly) if (crc & 1) else (crc >> 1)
        table.append(crc)
    return tuple(table)


def _build_crc16_table(poly: int = 0x8408) -> tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc >> 1) ^ poly) if (crc & 1) else (crc >> 1)
        table.append(crc)
    return tuple(table)


_CRC8_TABLE = _build_crc8_table()
_CRC16_TABLE = _build_crc16_table()


def crc8(data: bytes, init: int = 0xFF) -> int:
    crc = init
    for byte in data:
        crc = _CRC8_TABLE[crc ^ byte]
    return crc


def crc16(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for byte in data:
        crc = (crc >> 8) ^ _CRC16_TABLE[(crc ^ byte) & 0xFF]
    return crc


class CmdId(IntEnum):
    HEARTBEAT = 0x0000
    CONTROL_DISABLE = 0x0001
    CONTROL_TORQUE = 0x0002
    CONTROL_SPEED = 0x0003
    CONTROL_POSITION = 0x0004
    CONTROL_OPEN_LOOP_VOLT = 0x0005
    CONTROL_OPEN_LOOP_SPD = 0x0006
    CONTROL_DIRECT_DUTY = 0x0007
    FEEDBACK_TELEMETRY = 0x0008
    COMMAND_ACK = 0x0009
    CALIBRATION_MODE = 0x0010
    FEEDBACK_CALIBRATION = 0x0011
    CONFIG_READ = 0x0012
    CONFIG_WRITE = 0x0013
    CONFIG_APPLY = 0x0014
    CONFIG_SAVE_FLASH = 0x0015


class MotorState(IntEnum):
    STOP = 0
    ADC_CALIBRATING = 1
    GATE_DRIVER_INITING = 2
    CHARGING_BOOT_CAP = 3
    RUNNING = 4
    DISABLED = 5


class CommandAckError(IntEnum):
    OK = 0x00
    INVALID_PAYLOAD = 0x01
    INVALID_MAGIC = 0x02
    INVALID_CRC = 0x03
    INVALID_PARAMETER = 0x04
    MOTOR_NOT_DISABLED = 0x05
    NO_STAGED_CONFIG = 0x06
    STORAGE_ERROR = 0x07
    UNSUPPORTED_COMMAND = 0x08


_BLOB_BODY_STRUCT = struct.Struct("<2sBHf64h2f4f3H4f3f")
_BLOB_FULL_STRUCT = struct.Struct("<2sBHf64h2f4f3H4f3fH")
CALIBRATION_BLOB_SIZE = _BLOB_FULL_STRUCT.size  # 197 bytes


@dataclass
class CalibrationBlob:
    enable_compensation: int = 0
    electric_angle_zero_offset_q16: int = 0
    shaft_angle_zero_offset: float = 0.0
    encoder_compensation_table: list[int] = field(
        default_factory=lambda: [0] * ENCODER_COMP_TABLE_LEN
    )
    sincos_raw_a_offset: float = 0.0
    sincos_raw_b_offset: float = 0.0
    sincos_inverse_gain: list[float] = field(
        default_factory=lambda: [1.0, 0.0, 0.0, 1.0]
    )
    ia_offset: int = 8192
    ib_offset: int = 8192
    ic_offset: int = 8192
    ia_gain: float = -8.616728e-5
    ib_gain: float = -8.616728e-5
    ic_gain: float = -8.616728e-5
    vbus_gain: float = 4.064941e-4
    phase_resistance: float = 5.394
    phase_inductance: float = 0.0
    kv: float = 368.0

    def pack(self) -> bytes:
        if len(self.encoder_compensation_table) != ENCODER_COMP_TABLE_LEN:
            raise ValueError("encoder_compensation_table must have 64 entries")
        if len(self.sincos_inverse_gain) != 4:
            raise ValueError("sincos_inverse_gain must have 4 entries")

        payload = _BLOB_BODY_STRUCT.pack(
            CALIBRATION_MAGIC,
            1 if self.enable_compensation else 0,
            int(self.electric_angle_zero_offset_q16) & 0xFFFF,
            float(self.shaft_angle_zero_offset),
            *[int(x) for x in self.encoder_compensation_table],
            float(self.sincos_raw_a_offset),
            float(self.sincos_raw_b_offset),
            *[float(x) for x in self.sincos_inverse_gain],
            int(self.ia_offset) & 0xFFFF,
            int(self.ib_offset) & 0xFFFF,
            int(self.ic_offset) & 0xFFFF,
            float(self.ia_gain),
            float(self.ib_gain),
            float(self.ic_gain),
            float(self.vbus_gain),
            float(self.phase_resistance),
            float(self.phase_inductance),
            float(self.kv),
        )
        checksum = crc16(payload)
        return payload + struct.pack("<H", checksum)

    @classmethod
    def unpack(cls, raw: bytes) -> "CalibrationBlob":
        if len(raw) != CALIBRATION_BLOB_SIZE:
            raise ValueError(
                f"CalibrationBlob size mismatch: got {len(raw)}, expected {CALIBRATION_BLOB_SIZE}"
            )
        fields = _BLOB_FULL_STRUCT.unpack(raw)
        magic = fields[0]
        if magic != CALIBRATION_MAGIC:
            raise ValueError(f"Invalid CalibrationBlob magic: {magic!r}")
        stored_crc = fields[-1]
        calc_crc = crc16(raw[:-2])
        if stored_crc != calc_crc:
            raise ValueError(
                f"Invalid CalibrationBlob CRC16: stored=0x{stored_crc:04X}, calc=0x{calc_crc:04X}"
            )
        idx = 1
        enable_comp = fields[idx]
        idx += 1
        elec_zero = fields[idx]
        idx += 1
        shaft_zero = fields[idx]
        idx += 1
        comp_table = list(fields[idx : idx + ENCODER_COMP_TABLE_LEN])
        idx += ENCODER_COMP_TABLE_LEN
        raw_a_off, raw_b_off = fields[idx : idx + 2]
        idx += 2
        inv_gain = list(fields[idx : idx + 4])
        idx += 4
        ia_off, ib_off, ic_off = fields[idx : idx + 3]
        idx += 3
        ia_gain, ib_gain, ic_gain, vbus_gain = fields[idx : idx + 4]
        idx += 4
        phase_r, phase_l, kv = fields[idx : idx + 3]
        return cls(
            enable_compensation=enable_comp,
            electric_angle_zero_offset_q16=elec_zero,
            shaft_angle_zero_offset=shaft_zero,
            encoder_compensation_table=comp_table,
            sincos_raw_a_offset=raw_a_off,
            sincos_raw_b_offset=raw_b_off,
            sincos_inverse_gain=inv_gain,
            ia_offset=ia_off,
            ib_offset=ib_off,
            ic_offset=ic_off,
            ia_gain=ia_gain,
            ib_gain=ib_gain,
            ic_gain=ic_gain,
            vbus_gain=vbus_gain,
            phase_resistance=phase_r,
            phase_inductance=phase_l,
            kv=kv,
        )


_CALIB_FB_STRUCT = struct.Struct("<BB5H6f")
_TELEM_FB_STRUCT = struct.Struct("<BhHh")
_ACK_STRUCT = struct.Struct("<HBB")


@dataclass
class CalibrationFeedback:
    motor_id: int
    seq: int
    state: MotorState
    error_bits: int
    motor_ready: bool
    raw_hall_a: int
    raw_hall_b: int
    q16_raw_encoder: int
    q16_encoder: int
    q16_electric_angle: int
    measured_ia: float
    measured_ib: float
    measured_ic: float
    measured_vbus: float
    rad_accumulated_shaft_angle: float
    rad_shaft_angular_velocity: float

    @classmethod
    def unpack(cls, motor_id: int, seq: int, body: bytes) -> "CalibrationFeedback":
        if len(body) < _CALIB_FB_STRUCT.size:
            raise ValueError(f"CalibrationFeedback too short: {len(body)}")
        (
            state_err,
            flags,
            raw_a,
            raw_b,
            q16_raw_enc,
            q16_enc,
            q16_elec,
            ia,
            ib,
            ic,
            vbus,
            acc_angle,
            vel,
        ) = _CALIB_FB_STRUCT.unpack_from(body, 0)
        state_val = (state_err >> 5) & 0x07
        try:
            state = MotorState(state_val)
        except ValueError:
            state = MotorState.STOP
        return cls(
            motor_id=motor_id,
            seq=seq,
            state=state,
            error_bits=state_err & 0x1F,
            motor_ready=(flags & 0x01) != 0,
            raw_hall_a=raw_a,
            raw_hall_b=raw_b,
            q16_raw_encoder=q16_raw_enc,
            q16_encoder=q16_enc,
            q16_electric_angle=q16_elec,
            measured_ia=ia,
            measured_ib=ib,
            measured_ic=ic,
            measured_vbus=vbus,
            rad_accumulated_shaft_angle=acc_angle,
            rad_shaft_angular_velocity=vel,
        )


@dataclass
class TelemetryFeedback:
    motor_id: int
    seq: int
    state: MotorState
    error_bits: int
    measured_iq: float
    q16_encoder: int
    rad_shaft_angular_velocity: float

    @classmethod
    def unpack(cls, motor_id: int, seq: int, body: bytes) -> "TelemetryFeedback":
        if len(body) < _TELEM_FB_STRUCT.size:
            raise ValueError(f"TelemetryFeedback too short: {len(body)}")
        state_err, iq_ma, q16_enc, vel_crad = _TELEM_FB_STRUCT.unpack_from(body, 0)
        return cls(
            motor_id=motor_id,
            seq=seq,
            state=MotorState((state_err >> 5) & 0x07),
            error_bits=state_err & 0x1F,
            measured_iq=iq_ma * 0.001,
            q16_encoder=q16_enc,
            rad_shaft_angular_velocity=vel_crad * 0.01,
        )


@dataclass
class CommandAck:
    motor_id: int
    seq: int
    acked_cmd_id: int
    acked_seq: int
    error_code: CommandAckError

    @classmethod
    def unpack(cls, motor_id: int, seq: int, body: bytes) -> "CommandAck":
        if len(body) < _ACK_STRUCT.size:
            raise ValueError(f"CommandAck too short: {len(body)}")
        acked_cmd, acked_seq, err = _ACK_STRUCT.unpack_from(body, 0)
        try:
            err_enum = CommandAckError(err)
        except ValueError:
            err_enum = CommandAckError.UNSUPPORTED_COMMAND
        return cls(
            motor_id=motor_id,
            seq=seq,
            acked_cmd_id=acked_cmd,
            acked_seq=acked_seq,
            error_code=err_enum,
        )


@dataclass
class Packet:
    motor_id: int
    cmd_id: int
    seq: int
    body: bytes


def find_usb_cdc_port() -> Optional[str]:
    """Auto-detect an attached E84TriFOC USB CDC COM port."""
    candidates = []
    for port in serial.tools.list_ports.comports():
        desc = (port.description or "").lower()
        hwid = (port.hwid or "").lower()
        if "e84trifoc" in desc or "058b:0282" in hwid:
            return port.device
        if "usb" in hwid and ("serial" in desc or "串行" in desc or "cdc" in desc):
            candidates.append(port.device)
    if len(candidates) == 1:
        return candidates[0]
    return None


class StreamClient:
    """Framed USB CDC / UART client implementing the RoboMotor-FOC stream protocol."""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 0.002):
        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=timeout,
            write_timeout=0.5,
        )
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()
        self._rx_buf = bytearray()
        self._tx_seq = 0
        self.rx_crc8_errors = 0
        self.rx_crc16_errors = 0

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()

    def __enter__(self) -> "StreamClient":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def clear_rx(self) -> None:
        self._rx_buf.clear()
        self._ser.reset_input_buffer()

    def send_packet(self, motor_id: int, cmd_id: int, body: bytes = b"") -> int:
        data = bytes([motor_id & 0xFF]) + body
        seq = self._tx_seq
        self._tx_seq = (self._tx_seq + 1) & 0xFF

        header_body = struct.pack("<BHB", FRAME_SOF, len(data), seq)
        header_crc = crc8(header_body)
        frame_no_crc16 = header_body + bytes([header_crc]) + struct.pack("<H", cmd_id) + data
        frame_crc16 = crc16(frame_no_crc16)
        frame = frame_no_crc16 + struct.pack("<H", frame_crc16)

        self._ser.write(frame)
        return seq

    def poll_packets(self, read_budget_bytes: int = 4096) -> list[Packet]:
        waiting = self._ser.in_waiting
        to_read = min(max(waiting, 1), read_budget_bytes)
        chunk = self._ser.read(to_read)
        if chunk:
            self._rx_buf.extend(chunk)

        packets: list[Packet] = []
        buf = self._rx_buf
        while len(buf) >= 5:
            sof_idx = buf.find(FRAME_SOF)
            if sof_idx < 0:
                buf.clear()
                break
            if sof_idx > 0:
                del buf[:sof_idx]
            if len(buf) < 5:
                break

            header_body = bytes(buf[:4])
            if crc8(header_body) != buf[4]:
                self.rx_crc8_errors += 1
                del buf[0]
                continue

            data_len = buf[1] | (buf[2] << 8)
            frame_len = 9 + data_len
            if frame_len > 512:
                del buf[0]
                continue
            if len(buf) < frame_len:
                break

            frame = bytes(buf[:frame_len])
            stored_crc16 = frame[-2] | (frame[-1] << 8)
            if crc16(frame[:-2]) != stored_crc16:
                self.rx_crc16_errors += 1
                del buf[0]
                continue

            seq = frame[3]
            cmd_id = frame[5] | (frame[6] << 8)
            data = frame[7 : 7 + data_len]
            del buf[:frame_len]

            if data_len >= 1:
                packets.append(Packet(motor_id=data[0], cmd_id=cmd_id, seq=seq, body=data[1:]))
            else:
                packets.append(Packet(motor_id=BROADCAST_MOTOR_ID, cmd_id=cmd_id, seq=seq, body=b""))

        return packets

    def send_and_wait_ack(
        self,
        motor_id: int,
        cmd_id: int,
        body: bytes = b"",
        timeout_s: float = 0.5,
        retries: int = 3,
    ) -> CommandAck:
        last_err = "timeout"
        for _ in range(retries):
            seq = self.send_packet(motor_id, cmd_id, body)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                for pkt in self.poll_packets():
                    if pkt.cmd_id == CmdId.COMMAND_ACK and pkt.motor_id == motor_id:
                        ack = CommandAck.unpack(pkt.motor_id, pkt.seq, pkt.body)
                        if ack.acked_cmd_id == cmd_id and ack.acked_seq == seq:
                            return ack
            last_err = f"no CommandAck for cmd=0x{cmd_id:04X} seq={seq} motor={motor_id}"
        raise TimeoutError(last_err)

    def set_calibration_mode(self, motor_id: int, enter: bool) -> CommandAck:
        ack = self.send_and_wait_ack(
            motor_id, CmdId.CALIBRATION_MODE, bytes([1 if enter else 0])
        )
        if ack.error_code != CommandAckError.OK:
            raise RuntimeError(
                f"CalibrationMode({enter}) failed on motor {motor_id}: {ack.error_code.name}"
            )
        return ack

    def send_heartbeat(self, motor_id: int) -> int:
        return self.send_packet(motor_id, CmdId.HEARTBEAT)

    def send_disable(self, motor_id: int) -> int:
        return self.send_packet(motor_id, CmdId.CONTROL_DISABLE)

    def send_open_loop_volt(
        self, motor_id: int, angle_q16: int, ud_v: float, uq_v: float = 0.0
    ) -> int:
        ud_mv = max(-32768, min(32767, int(round(ud_v * 1000.0))))
        uq_mv = max(-32768, min(32767, int(round(uq_v * 1000.0))))
        body = struct.pack("<Hhh", int(angle_q16) & 0xFFFF, ud_mv, uq_mv)
        return self.send_packet(motor_id, CmdId.CONTROL_OPEN_LOOP_VOLT, body)

    def send_open_loop_speed(
        self, motor_id: int, velocity_rad_s: float, ud_v: float
    ) -> int:
        ud_mv = max(-32768, min(32767, int(round(ud_v * 1000.0))))
        body = struct.pack("<fh", float(velocity_rad_s), ud_mv)
        return self.send_packet(motor_id, CmdId.CONTROL_OPEN_LOOP_SPD, body)

    def read_config(
        self, motor_id: int, timeout_s: float = 0.5, retries: int = 3
    ) -> CalibrationBlob:
        for _ in range(retries):
            seq = self.send_packet(motor_id, CmdId.CONFIG_READ)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                for pkt in self.poll_packets():
                    if pkt.motor_id != motor_id:
                        continue
                    if pkt.cmd_id == CmdId.CONFIG_READ and len(pkt.body) == CALIBRATION_BLOB_SIZE:
                        return CalibrationBlob.unpack(pkt.body)
                    if pkt.cmd_id == CmdId.COMMAND_ACK:
                        ack = CommandAck.unpack(pkt.motor_id, pkt.seq, pkt.body)
                        if ack.acked_cmd_id == CmdId.CONFIG_READ and ack.acked_seq == seq:
                            raise RuntimeError(
                                f"ConfigRead rejected on motor {motor_id}: {ack.error_code.name}"
                            )
        raise TimeoutError(f"ConfigRead timed out on motor {motor_id}")

    def write_config(self, motor_id: int, blob: CalibrationBlob) -> CommandAck:
        ack = self.send_and_wait_ack(motor_id, CmdId.CONFIG_WRITE, blob.pack())
        if ack.error_code != CommandAckError.OK:
            raise RuntimeError(
                f"ConfigWrite failed on motor {motor_id}: {ack.error_code.name}"
            )
        return ack

    def apply_config(
        self, motor_id: int, blob: Optional[CalibrationBlob] = None
    ) -> CommandAck:
        body = blob.pack() if blob is not None else b""
        ack = self.send_and_wait_ack(motor_id, CmdId.CONFIG_APPLY, body)
        if ack.error_code != CommandAckError.OK:
            raise RuntimeError(
                f"ConfigApply failed on motor {motor_id}: {ack.error_code.name}"
            )
        return ack

    def save_flash(self, motor_id: int) -> CommandAck:
        ack = self.send_and_wait_ack(
            motor_id, CmdId.CONFIG_SAVE_FLASH, b"", timeout_s=1.0
        )
        if ack.error_code != CommandAckError.OK:
            raise RuntimeError(
                f"ConfigSaveFlash failed on motor {motor_id}: {ack.error_code.name}"
            )
        return ack

    def collect_calibration_feedback(
        self,
        motor_id: int,
        count: int,
        timeout_s: float = 5.0,
        keepalive_fn: Optional[Callable[[], None]] = None,
        keepalive_period_s: float = 0.05,
    ) -> list[CalibrationFeedback]:
        samples: list[CalibrationFeedback] = []
        deadline = time.monotonic() + timeout_s
        next_keepalive = time.monotonic()
        while len(samples) < count and time.monotonic() < deadline:
            now = time.monotonic()
            if keepalive_fn is not None and now >= next_keepalive:
                keepalive_fn()
                next_keepalive = now + keepalive_period_s
            for pkt in self.poll_packets():
                if pkt.motor_id == motor_id and pkt.cmd_id == CmdId.FEEDBACK_CALIBRATION:
                    samples.append(CalibrationFeedback.unpack(pkt.motor_id, pkt.seq, pkt.body))
                    if len(samples) >= count:
                        break
        if len(samples) < count:
            raise TimeoutError(
                f"Collected only {len(samples)}/{count} calibration samples for motor {motor_id}"
            )
        return samples
