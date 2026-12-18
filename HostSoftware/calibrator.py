"""Host-driven single-motor calibration algorithms for RoboMotor-FOC-Algorithm."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Optional

from protocol import (
    CalibrationBlob,
    CalibrationFeedback,
    CmdId,
    MotorState,
    StreamClient,
)

TWO_PI = 2.0 * math.pi
SQRT3 = math.sqrt(3.0)
SQRT3_OVER_2 = SQRT3 * 0.5


def signed_i16(value: int) -> int:
    value &= 0xFFFF
    return value - 65536 if value >= 32768 else value


def circular_mean_q16(samples: list[int]) -> int:
    if not samples:
        raise ValueError("Cannot average empty angle list")
    ref = samples[0] & 0xFFFF
    delta_sum = 0
    for angle in samples:
        delta_sum += signed_i16((angle & 0xFFFF) - ref)
    avg_delta = int(round(delta_sum / len(samples)))
    return (ref + avg_delta) & 0xFFFF


def sincos_to_q16(
    raw_a: float,
    raw_b: float,
    raw_a_offset: float,
    raw_b_offset: float,
    inverse_gain: list[float],
) -> int:
    ca = raw_a - raw_a_offset
    cb = raw_b - raw_b_offset
    a_cal = inverse_gain[0] * ca + inverse_gain[1] * cb
    b_cal = inverse_gain[2] * ca + inverse_gain[3] * cb
    angle = math.atan2(b_cal, a_cal)
    if angle < 0.0:
        angle += TWO_PI
    return int(round(angle / TWO_PI * 65536.0)) & 0xFFFF


@dataclass
class CalibrationSettings:
    pole_pairs: int = 7
    electric_angle_reduction_ratio: int = 7
    shaft_reduction_ratio: float = 1.0
    electric_angle_direction_reverse: bool = True
    sensed_phase_count: int = 2  # A/B sensing, C reconstructed by KCL

    align_voltage: float = 2.0
    sweep_voltage: float = 2.5
    encoder_zero_align_voltage: float = 3.0

    fixed_phase_inductance: float = 0.0
    fixed_kv: float = 368.0

    # Rough + precise Sin/Cos sweep parameters
    sincos_sweep_revolutions: float = 2.4  # sweep >2 full turns; trimmed to exact integer turns (2.0)
    sincos_target_rotor_velocity: float = TWO_PI * 1.0  # 1.0 rev/s (60 RPM, high margin)
    sincos_acceleration: float = TWO_PI * 1.5           # 1.5 rev/s^2
    encoder_zero_max_error_deg: float = 5.0


@dataclass
class PhaseCurrentResult:
    adc_gain_correction_a: float
    adc_gain_correction_b: float
    gain_ratio_q: float
    effective_phase_resistance: tuple[float, float, float]
    estimated_motor_resistance: float
    resistance_inconsistency: float
    min_bus_voltage: float
    ia_offset: int
    ib_offset: int
    ic_offset: int


@dataclass
class SinCosResult:
    raw_a_offset: float
    raw_b_offset: float
    inverse_gain: list[float]
    rough_raw_a_offset: float
    rough_raw_b_offset: float
    rough_inverse_gain: list[float]
    residual_axis_ratio: float
    sample_count: int
    estimated_encoder_direction: int
    estimated_elec_ratio: float


@dataclass
class MotorCalibrationReport:
    motor_id: int
    initial_raw_hall_a: float
    initial_raw_hall_b: float
    rough_zero_q16: int
    exact_zero_q16: int
    phase_current: PhaseCurrentResult
    sincos: SinCosResult
    electric_angle_zero_q16: int
    electric_zero_verify_error_deg: float
    final_blob: CalibrationBlob
    saved_to_nvm: bool


class HostMotorCalibrator:
    """Executes the full host-side calibration sequence for one motor."""

    def __init__(self, client: StreamClient, settings: Optional[CalibrationSettings] = None):
        self.client = client
        self.settings = settings or CalibrationSettings()

    def ensure_disabled(self, motor_id: int, timeout_s: float = 2.0) -> CalibrationFeedback:
        deadline = time.monotonic() + timeout_s
        next_send = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                self.client.send_disable(motor_id)
                next_send = now + 0.02
            for pkt in self.client.poll_packets():
                if pkt.motor_id == motor_id and pkt.cmd_id == CmdId.FEEDBACK_CALIBRATION:
                    fb = CalibrationFeedback.unpack(pkt.motor_id, pkt.seq, pkt.body)
                    if fb.state == MotorState.DISABLED:
                        return fb
        raise TimeoutError(f"Motor {motor_id} did not enter DISABLED state")

    def wait_motor_ready(
        self, motor_id: int, angle_q16: int = 0, ud_v: float = 0.0, timeout_s: float = 5.0
    ) -> CalibrationFeedback:
        deadline = time.monotonic() + timeout_s
        next_send = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                self.client.send_open_loop_volt(motor_id, angle_q16, ud_v, 0.0)
                next_send = now + 0.02
            for pkt in self.client.poll_packets():
                if pkt.motor_id == motor_id and pkt.cmd_id == CmdId.FEEDBACK_CALIBRATION:
                    fb = CalibrationFeedback.unpack(pkt.motor_id, pkt.seq, pkt.body)
                    if fb.motor_ready:
                        return fb
        raise TimeoutError(f"Motor {motor_id} did not become motorReady within {timeout_s}s")

    def capture_initial_hall_zero(
        self, motor_id: int, sample_count: int = 60
    ) -> tuple[float, float]:
        self.ensure_disabled(motor_id)
        samples = self.client.collect_calibration_feedback(
            motor_id=motor_id,
            count=sample_count,
            timeout_s=2.0,
            keepalive_fn=lambda: self.client.send_disable(motor_id),
            keepalive_period_s=0.04,
        )
        avg_a = sum(s.raw_hall_a for s in samples) / len(samples)
        avg_b = sum(s.raw_hall_b for s in samples) / len(samples)
        return avg_a, avg_b

    def _ramp_open_loop_volt(
        self,
        motor_id: int,
        start_angle: int,
        end_angle: int,
        start_ud: float,
        end_ud: float,
        duration_s: float,
    ) -> None:
        t0 = time.monotonic()
        step_period = 0.005
        while True:
            elapsed = time.monotonic() - t0
            ratio = min(1.0, elapsed / max(duration_s, 1e-4))
            angle = int(round(start_angle + (end_angle - start_angle) * ratio))
            ud = start_ud + (end_ud - start_ud) * ratio
            self.client.send_open_loop_volt(motor_id, angle, ud, 0.0)
            self.client.poll_packets()
            if ratio >= 1.0:
                break
            time.sleep(step_period)

    def _hold_and_sample_open_loop_volt(
        self,
        motor_id: int,
        angle_q16: int,
        ud_v: float,
        settle_s: float,
        sample_count: int,
    ) -> list[CalibrationFeedback]:
        # Settle phase
        settle_end = time.monotonic() + settle_s
        next_cmd = 0.0
        while time.monotonic() < settle_end:
            now = time.monotonic()
            if now >= next_cmd:
                self.client.send_open_loop_volt(motor_id, angle_q16, ud_v, 0.0)
                next_cmd = now + 0.015
            self.client.poll_packets()

        # Sample phase
        samples: list[CalibrationFeedback] = []
        deadline = time.monotonic() + max(2.0, sample_count * 0.005)
        next_cmd = 0.0
        while len(samples) < sample_count and time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_cmd:
                self.client.send_open_loop_volt(motor_id, angle_q16, ud_v, 0.0)
                next_cmd = now + 0.015
            for pkt in self.client.poll_packets():
                if pkt.motor_id == motor_id and pkt.cmd_id == CmdId.FEEDBACK_CALIBRATION:
                    fb = CalibrationFeedback.unpack(pkt.motor_id, pkt.seq, pkt.body)
                    if not fb.motor_ready:
                        raise RuntimeError(
                            f"Motor {motor_id} lost ready state during sampling: "
                            f"state={fb.state.name}, err=0x{fb.error_bits:02X}"
                        )
                    samples.append(fb)
                    if len(samples) >= sample_count:
                        break
        if len(samples) < sample_count:
            raise TimeoutError(
                f"Only got {len(samples)}/{sample_count} samples during open-loop hold"
            )
        return samples

    def calibrate_phase_current(self, motor_id: int) -> PhaseCurrentResult:
        """6-state open-loop voltage scan matching legacy Calibrator.cpp."""
        s = self.settings
        phase_cal_voltage = s.align_voltage * 2.0 / SQRT3
        effective_voltage = phase_cal_voltage * SQRT3_OVER_2
        angle_step = (65536 + 3) // 6  # 10923 Q16 (60 deg)

        # Wake motor and wait for ADCCalibrating -> Running so MCU measures fresh IA/IB/IC offsets
        self.wait_motor_ready(motor_id, angle_q16=0, ud_v=0.0, timeout_s=5.0)
        fresh_cfg = self.client.read_config(motor_id)

        state_ia = [0.0] * 6
        state_ib = [0.0] * 6
        state_ic = [0.0] * 6
        state_vbus = [0.0] * 6

        cur_angle = 0
        cur_ud = 0.0
        for state_idx in range(6):
            target_angle = state_idx * angle_step
            self._ramp_open_loop_volt(
                motor_id, cur_angle, target_angle, cur_ud, phase_cal_voltage, duration_s=0.20
            )
            cur_angle = target_angle
            cur_ud = phase_cal_voltage

            samples = self._hold_and_sample_open_loop_volt(
                motor_id, target_angle, phase_cal_voltage, settle_s=0.10, sample_count=150
            )
            n = float(len(samples))
            state_vbus[state_idx] = sum(x.measured_vbus for x in samples) / n
            state_ia[state_idx] = sum(x.measured_ia for x in samples) / n
            state_ib[state_idx] = sum(x.measured_ib for x in samples) / n
            state_ic[state_idx] = sum(x.measured_ic for x in samples) / n

            if state_vbus[state_idx] <= phase_cal_voltage:
                raise RuntimeError(
                    f"Motor {motor_id}: Vbus ({state_vbus[state_idx]:.2f}V) <= cal voltage ({phase_cal_voltage:.2f}V)"
                )

        # Complete full electrical turn and ramp voltage down cleanly
        self._ramp_open_loop_volt(
            motor_id, cur_angle, 6 * angle_step, cur_ud, phase_cal_voltage, duration_s=0.20
        )
        self._ramp_open_loop_volt(
            motor_id, 6 * angle_step, 6 * angle_step, phase_cal_voltage, 0.0, duration_s=0.15
        )

        # Validate sensed phase-to-ADC channel mapping and polarity (AH=0, BH=2, CH=4)
        phase_upper_states = (0, 2, 4)
        for phase in range(s.sensed_phase_count):
            st = phase_upper_states[phase]
            currents = (state_ia[st], state_ib[st], state_ic[st])
            sensed = currents[: s.sensed_phase_count]
            dom_idx = max(range(s.sensed_phase_count), key=lambda k: abs(sensed[k]))
            dom_val = sensed[dom_idx]
            if abs(dom_val) < 1e-4 or dom_idx != phase or dom_val <= 0.0:
                raise RuntimeError(
                    f"Motor {motor_id}: phase {phase} current channel/sign check failed "
                    f"(state={st}, currents={currents})"
                )

        min_vbus = min(state_vbus)
        required_vbus = max(s.align_voltage, s.encoder_zero_align_voltage) * 1.05
        if min_vbus < required_vbus:
            raise RuntimeError(
                f"Motor {motor_id}: supply voltage too low ({min_vbus:.2f}V < {required_vbus:.2f}V)"
            )

        # Conductance matrix (AH=0, CL=1, BH=2, AL=3, CH=4, BL=5)
        y_a_ah = 0.5 * (abs(state_ia[0]) + abs(state_ia[3])) / effective_voltage
        y_b_ah = 0.5 * (abs(state_ib[0]) + abs(state_ib[3])) / effective_voltage
        y_a_bh = 0.5 * (abs(state_ia[2]) + abs(state_ia[5])) / effective_voltage
        y_b_bh = 0.5 * (abs(state_ib[2]) + abs(state_ib[5])) / effective_voltage
        y_a_ch = 0.5 * (abs(state_ia[4]) + abs(state_ia[1])) / effective_voltage
        y_b_ch = 0.5 * (abs(state_ib[4]) + abs(state_ib[1])) / effective_voltage

        if min(y_a_ah, y_b_ah, y_a_bh, y_b_bh, y_a_ch, y_b_ch) < 1e-6:
            raise RuntimeError(f"Motor {motor_id}: measured phase current too small")

        a = y_b_ah / y_b_ch
        b = a * y_a_ch / y_a_bh
        q = y_a_bh / y_b_ah
        if a <= 0.0 or b <= 0.0 or q <= 0.0:
            raise RuntimeError(f"Motor {motor_id}: invalid conductance ratios a={a}, b={b}, q={q}")

        sqrt_q = math.sqrt(q)
        corr_a = 1.0 / sqrt_q
        corr_b = sqrt_q

        p0 = a + b + a * b
        z_a = (a + b) / (p0 * corr_a * y_a_ah)
        z_b = b * z_a
        z_c = a * z_a
        est_r = (z_a + z_b + z_c) / 3.0
        inconsistency = (abs(z_a - est_r) + abs(z_b - est_r) + abs(z_c - est_r)) / (3.0 * est_r)

        return PhaseCurrentResult(
            adc_gain_correction_a=corr_a,
            adc_gain_correction_b=corr_b,
            gain_ratio_q=q,
            effective_phase_resistance=(z_a, z_b, z_c),
            estimated_motor_resistance=est_r,
            resistance_inconsistency=inconsistency,
            min_bus_voltage=min_vbus,
            ia_offset=fresh_cfg.ia_offset,
            ib_offset=fresh_cfg.ib_offset,
            ic_offset=fresh_cfg.ic_offset,
        )

    def _run_open_loop_sweep(
        self, motor_id: int, reverse: bool, revolutions: float
    ) -> list[tuple[int, int]]:
        """Trapezoidal open-loop speed sweep capturing raw (HallA, HallB) during cruise."""
        s = self.settings
        vel_scale = (
            s.pole_pairs / s.electric_angle_reduction_ratio * s.shaft_reduction_ratio
        )
        sign = -1.0 if reverse else 1.0
        target_vel = s.sincos_target_rotor_velocity
        accel = s.sincos_acceleration
        ramp_s = target_vel / accel
        cruise_s = (revolutions * TWO_PI) / target_vel
        total_s = ramp_s + cruise_s + ramp_s

        # Ramp Ud smoothly at zero speed so the rotor locks cleanly before accelerating
        lock_duration = 0.20
        t_lock = time.monotonic()
        while True:
            elapsed_lock = time.monotonic() - t_lock
            ratio_lock = min(1.0, elapsed_lock / lock_duration)
            self.client.send_open_loop_speed(motor_id, 0.0, s.sweep_voltage * ratio_lock)
            self.client.poll_packets()
            if ratio_lock >= 1.0:
                break
            time.sleep(0.005)
        time.sleep(0.10)

        captured: list[tuple[int, int]] = []
        t0 = time.monotonic()
        next_cmd = t0
        cmd_period = 0.005

        while True:
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= total_s:
                break

            if elapsed < ramp_s:
                rotor_vel = accel * elapsed
                in_cruise = False
            elif elapsed < ramp_s + cruise_s:
                rotor_vel = target_vel
                in_cruise = True
            else:
                rem = max(0.0, total_s - elapsed)
                rotor_vel = accel * rem
                in_cruise = False

            if now >= next_cmd:
                out_vel = sign * rotor_vel * vel_scale
                self.client.send_open_loop_speed(motor_id, out_vel, s.sweep_voltage)
                next_cmd = now + cmd_period

            for pkt in self.client.poll_packets():
                if pkt.motor_id == motor_id and pkt.cmd_id == CmdId.FEEDBACK_CALIBRATION:
                    fb = CalibrationFeedback.unpack(pkt.motor_id, pkt.seq, pkt.body)
                    if not fb.motor_ready:
                        raise RuntimeError(
                            f"Motor {motor_id} lost ready state during Sin/Cos sweep "
                            f"(state={fb.state.name}, err=0x{fb.error_bits:02X})"
                        )
                    if in_cruise:
                        captured.append((fb.raw_hall_a, fb.raw_hall_b))

        # Stop smoothly and settle
        stop_end = time.monotonic() + 0.15
        next_cmd = 0.0
        while time.monotonic() < stop_end:
            now = time.monotonic()
            if now >= next_cmd:
                self.client.send_open_loop_speed(motor_id, 0.0, s.sweep_voltage)
                next_cmd = now + 0.015
            self.client.poll_packets()

        return captured

    @staticmethod
    def _trim_to_integer_turns(
        samples: list[tuple[int, int]],
        off_a: float,
        off_b: float,
        inv_gain: list[float],
    ) -> tuple[list[tuple[int, int]], int]:
        """Trim a continuous sweep segment to an exact integer number of full mechanical turns."""
        if len(samples) < 100:
            return samples, 0

        angles = [sincos_to_q16(a, b, off_a, off_b, inv_gain) for a, b in samples]
        unwrapped = [0]
        acc = 0
        for prev, curr in zip(angles, angles[1:]):
            acc += signed_i16(curr - prev)
            unwrapped.append(acc)

        total_turns = abs(acc) // 65536
        if total_turns < 1:
            return samples, 0

        target_mag = total_turns * 65536
        end_idx = len(samples)
        for idx, val in enumerate(unwrapped):
            if abs(val) >= target_mag:
                end_idx = idx + 1
                break
        return samples[:end_idx], total_turns

    @staticmethod
    def _fit_sincos_ellipse(
        fwd_samples: list[tuple[int, int]],
        rev_samples: list[tuple[int, int]],
    ) -> tuple[float, float, list[float], float, float, list[float], float]:
        """Two-stage rough min/max + exact-integer-turn arc-length-weighted ellipse whitening."""
        all_samples = fwd_samples + rev_samples
        if len(all_samples) < 200:
            raise RuntimeError(f"Insufficient Sin/Cos samples: {len(all_samples)}")

        min_a = float(min(p[0] for p in all_samples))
        max_a = float(max(p[0] for p in all_samples))
        min_b = float(min(p[1] for p in all_samples))
        max_b = float(max(p[1] for p in all_samples))
        range_a = max_a - min_a
        range_b = max_b - min_b
        if range_a < 10.0 or range_b < 10.0:
            raise RuntimeError(
                f"Hall signal amplitude too small: rangeA={range_a:.1f}, rangeB={range_b:.1f}"
            )

        rough_off_a = 0.5 * (max_a + min_a)
        rough_off_b = 0.5 * (max_b + min_b)
        rough_inv_gain = [2.0 / range_a, 0.0, 0.0, 2.0 / range_b]

        # Trim forward and reverse sweeps to exact integer turns so the circle is uniformly covered
        fwd_trimmed, fwd_turns = HostMotorCalibrator._trim_to_integer_turns(
            fwd_samples, rough_off_a, rough_off_b, rough_inv_gain
        )
        rev_trimmed, rev_turns = HostMotorCalibrator._trim_to_integer_turns(
            rev_samples, rough_off_a, rough_off_b, rough_inv_gain
        )
        if fwd_turns < 1 or rev_turns < 1:
            raise RuntimeError(
                f"Motor completed fewer than 1 full revolution (fwd_turns={fwd_turns}, rev_turns={rev_turns})"
            )

        off_a = rough_off_a
        off_b = rough_off_b
        inv_gain = list(rough_inv_gain)
        axis_ratio = 999.0

        # Run 2 iterations of arc-length weighted covariance whitening, plus 1 final check
        for iteration in range(3):
            arc_len = 0.0
            sum_a = 0.0
            sum_b = 0.0
            sum_aa = 0.0
            sum_ab = 0.0
            sum_bb = 0.0

            for segment in (fwd_trimmed, rev_trimmed):
                has_prev = False
                prev_a = 0.0
                prev_b = 0.0
                for raw_a, raw_b in segment:
                    ca = float(raw_a) - off_a
                    cb = float(raw_b) - off_b
                    sa = inv_gain[0] * ca + inv_gain[1] * cb
                    sb = inv_gain[2] * ca + inv_gain[3] * cb
                    if not has_prev:
                        prev_a, prev_b = sa, sb
                        has_prev = True
                        continue
                    da = sa - prev_a
                    db = sb - prev_b
                    w = math.hypot(da, db)
                    if w > 1e-5:
                        ma = 0.5 * (prev_a + sa)
                        mb = 0.5 * (prev_b + sb)
                        arc_len += w
                        sum_a += w * ma
                        sum_b += w * mb
                        sum_aa += w * ma * ma
                        sum_ab += w * ma * mb
                        sum_bb += w * mb * mb
                    prev_a, prev_b = sa, sb

            if arc_len <= 0.0:
                raise RuntimeError("Sin/Cos arc length is zero (motor may not have rotated)")

            mean_a = sum_a / arc_len
            mean_b = sum_b / arc_len
            cov_aa = sum_aa / arc_len - mean_a * mean_a
            cov_bb = sum_bb / arc_len - mean_b * mean_b
            cov_ab = sum_ab / arc_len - mean_a * mean_b

            trace = cov_aa + cov_bb
            disc = math.hypot(cov_aa - cov_bb, 2.0 * cov_ab)
            lam_max = 0.5 * (trace + disc)
            lam_min = 0.5 * (trace - disc)
            if lam_min <= 1e-6:
                raise RuntimeError(f"Degenerate Hall ellipse covariance: lam_min={lam_min}")

            axis_ratio = lam_max / lam_min
            if axis_ratio > 25.0:
                raise RuntimeError(f"Hall ellipse axis ratio too large: {axis_ratio:.3f}")

            if iteration == 2:
                break

            theta = 0.5 * math.atan2(2.0 * cov_ab, cov_aa - cov_bb)
            c = math.cos(theta)
            s_val = math.sin(theta)
            inv_sqrt_max = 1.0 / math.sqrt(2.0 * lam_max)
            inv_sqrt_min = 1.0 / math.sqrt(2.0 * lam_min)

            r00 = inv_sqrt_max * c * c + inv_sqrt_min * s_val * s_val
            r01 = (inv_sqrt_max - inv_sqrt_min) * c * s_val
            r10 = r01
            r11 = inv_sqrt_max * s_val * s_val + inv_sqrt_min * c * c

            det = inv_gain[0] * inv_gain[3] - inv_gain[1] * inv_gain[2]
            if abs(det) <= 1e-12:
                raise RuntimeError("Singular inverseGain matrix")

            off_a = off_a + (inv_gain[3] * mean_a - inv_gain[1] * mean_b) / det
            off_b = off_b + (-inv_gain[2] * mean_a + inv_gain[0] * mean_b) / det
            inv_gain = [
                r00 * inv_gain[0] + r01 * inv_gain[2],
                r00 * inv_gain[1] + r01 * inv_gain[3],
                r10 * inv_gain[0] + r11 * inv_gain[2],
                r10 * inv_gain[1] + r11 * inv_gain[3],
            ]

        return (
            off_a,
            off_b,
            inv_gain,
            rough_off_a,
            rough_off_b,
            rough_inv_gain,
            axis_ratio,
        )

    def calibrate_sincos_encoder(self, motor_id: int) -> SinCosResult:
        s = self.settings
        fwd_samples = self._run_open_loop_sweep(
            motor_id, reverse=False, revolutions=s.sincos_sweep_revolutions
        )
        rev_samples = self._run_open_loop_sweep(
            motor_id, reverse=True, revolutions=s.sincos_sweep_revolutions
        )

        (
            off_a,
            off_b,
            inv_gain,
            rough_off_a,
            rough_off_b,
            rough_inv_gain,
            axis_ratio,
        ) = self._fit_sincos_ellipse(fwd_samples, rev_samples)

        # Verify unwrapped mechanical rotation direction & ratio from forward sweep
        q16_angles = [sincos_to_q16(a, b, off_a, off_b, inv_gain) for a, b in fwd_samples]
        unwrapped_delta = 0
        for prev, curr in zip(q16_angles, q16_angles[1:]):
            unwrapped_delta += signed_i16(curr - prev)

        raw_dir = 1 if unwrapped_delta > 0 else (-1 if unwrapped_delta < 0 else 0)
        cfg_dir = -1 if s.electric_angle_direction_reverse else 1
        est_dir = raw_dir * cfg_dir
        expected_elec_q16 = s.sincos_sweep_revolutions * s.pole_pairs * 65536.0
        est_ratio = (
            expected_elec_q16 / abs(unwrapped_delta) if unwrapped_delta != 0 else 0.0
        )

        if est_dir != 1:
            raise RuntimeError(
                f"Motor {motor_id}: encoder direction mismatch during sweep "
                f"(unwrapped_delta={unwrapped_delta}, reverse={s.electric_angle_direction_reverse})"
            )

        ratio_tol = max(1.0, s.electric_angle_reduction_ratio * 0.15)
        if abs(est_ratio - s.electric_angle_reduction_ratio) > ratio_tol:
            raise RuntimeError(
                f"Motor {motor_id}: estimated pole/encoder ratio {est_ratio:.2f} "
                f"differs from configured {s.electric_angle_reduction_ratio}"
            )

        return SinCosResult(
            raw_a_offset=off_a,
            raw_b_offset=off_b,
            inverse_gain=inv_gain,
            rough_raw_a_offset=rough_off_a,
            rough_raw_b_offset=rough_off_b,
            rough_inverse_gain=rough_inv_gain,
            residual_axis_ratio=axis_ratio,
            sample_count=len(fwd_samples) + len(rev_samples),
            estimated_encoder_direction=est_dir,
            estimated_elec_ratio=est_ratio,
        )

    def calibrate_electric_angle_zero(
        self, motor_id: int, blob: CalibrationBlob
    ) -> tuple[int, float]:
        """Measure electrical zero across all pole pairs to cancel mechanical Hall harmonics."""
        s = self.settings
        align_v = s.encoder_zero_align_voltage
        num_poles = max(1, s.electric_angle_reduction_ratio)

        # First apply intermediate blob with electric_angle_zero_offset_q16 = 0
        blob.electric_angle_zero_offset_q16 = 0
        self.ensure_disabled(motor_id)
        self.client.write_config(motor_id, blob)
        self.client.apply_config(motor_id)

        # Wake motor and ramp Ud up at electrical angle 0
        self.wait_motor_ready(motor_id, angle_q16=0, ud_v=0.0, timeout_s=5.0)
        self._ramp_open_loop_volt(motor_id, 0, 0, 0.0, align_v, duration_s=0.20)

        pole_offsets: list[int] = []
        for pole in range(num_poles):
            if pole > 0:
                self._ramp_open_loop_volt(
                    motor_id, 0, 65536, align_v, align_v, duration_s=0.22
                )
            samples = self._hold_and_sample_open_loop_volt(
                motor_id, angle_q16=0, ud_v=align_v, settle_s=0.12, sample_count=80
            )
            pole_offsets.append(circular_mean_q16([x.q16_electric_angle for x in samples]))

        zero_offset_q16 = circular_mean_q16(pole_offsets)
        last_pole_expected_after = (pole_offsets[-1] - zero_offset_q16) & 0xFFFF
        pole_spread_deg = max(
            abs(signed_i16(p - zero_offset_q16)) * 360.0 / 65536.0 for p in pole_offsets
        )

        # Ramp down, disable, apply averaged electrical zero offset
        self._ramp_open_loop_volt(motor_id, 0, 0, align_v, 0.0, duration_s=0.10)
        self.ensure_disabled(motor_id)
        blob.electric_angle_zero_offset_q16 = zero_offset_q16
        self.client.write_config(motor_id, blob)
        self.client.apply_config(motor_id)

        # Verify at the current pole (rotor stays at the last pole position)
        self.wait_motor_ready(motor_id, angle_q16=0, ud_v=0.0, timeout_s=5.0)
        self._ramp_open_loop_volt(motor_id, 0, 0, 0.0, align_v, duration_s=0.20)
        verify_samples = self._hold_and_sample_open_loop_volt(
            motor_id, angle_q16=0, ud_v=align_v, settle_s=0.15, sample_count=120
        )
        avg_after_q16 = circular_mean_q16([x.q16_electric_angle for x in verify_samples])
        apply_err_q16 = signed_i16(avg_after_q16 - last_pole_expected_after)
        apply_err_deg = apply_err_q16 * 360.0 / 65536.0

        self._ramp_open_loop_volt(motor_id, 0, 0, align_v, 0.0, duration_s=0.10)
        self.ensure_disabled(motor_id)

        print(
            f"  [M{motor_id}]   {num_poles}-pole zero spread=+/-{pole_spread_deg:.2f} deg, "
            f"apply_verify_err={apply_err_deg:+.2f} deg"
        )
        if abs(apply_err_deg) > s.encoder_zero_max_error_deg:
            raise RuntimeError(
                f"Motor {motor_id}: electric zero verification failed "
                f"(apply_err={apply_err_deg:.2f} deg > {s.encoder_zero_max_error_deg:.2f} deg)"
            )

        return zero_offset_q16, apply_err_deg

    def calibrate_motor(
        self,
        motor_id: int,
        initial_hall_zero: tuple[float, float],
        save_to_nvm: bool = True,
    ) -> MotorCalibrationReport:
        s = self.settings
        base_blob = self.client.read_config(motor_id)

        # 1. Phase current channel check + gain correction + effective phase resistance
        print(f"  [M{motor_id}] Step 1/4: Phase current & resistance calibration...")
        phase_res = self.calibrate_phase_current(motor_id)
        print(
            f"  [M{motor_id}]   q={phase_res.gain_ratio_q:.4f}, "
            f"corrA={phase_res.adc_gain_correction_a:.4f}, corrB={phase_res.adc_gain_correction_b:.4f}, "
            f"R={phase_res.estimated_motor_resistance:.3f} Ohm "
            f"(inconsistency={phase_res.resistance_inconsistency * 100:.2f}%), "
            f"Vbus_min={phase_res.min_bus_voltage:.2f}V"
        )

        # 2. Sin/Cos Hall encoder rough + precise ellipse calibration
        print(f"  [M{motor_id}] Step 2/4: Sin/Cos Hall encoder full-turn sweep...")
        sincos_res = self.calibrate_sincos_encoder(motor_id)
        print(
            f"  [M{motor_id}]   samples={sincos_res.sample_count}, "
            f"offset=({sincos_res.raw_a_offset:.1f}, {sincos_res.raw_b_offset:.1f}), "
            f"axis_ratio={sincos_res.residual_axis_ratio:.5f}, "
            f"ratio={sincos_res.estimated_elec_ratio:.2f}"
        )

        # 3. Compute shaft zero offset from the initial pre-motion Hall reading
        init_a, init_b = initial_hall_zero
        rough_raw_zero = sincos_to_q16(
            init_a,
            init_b,
            sincos_res.rough_raw_a_offset,
            sincos_res.rough_raw_b_offset,
            sincos_res.rough_inverse_gain,
        )
        exact_raw_zero = sincos_to_q16(
            init_a,
            init_b,
            sincos_res.raw_a_offset,
            sincos_res.raw_b_offset,
            sincos_res.inverse_gain,
        )
        if s.electric_angle_direction_reverse:
            rough_enc_zero = (-rough_raw_zero) & 0xFFFF
            exact_enc_zero = (-exact_raw_zero) & 0xFFFF
        else:
            rough_enc_zero = rough_raw_zero
            exact_enc_zero = exact_raw_zero
        shaft_zero_offset = float(exact_enc_zero) * s.shaft_reduction_ratio

        print(
            f"  [M{motor_id}]   initial Hall=({init_a:.1f}, {init_b:.1f}) -> "
            f"rough_zero={rough_enc_zero}, exact_zero={exact_enc_zero} "
            f"({exact_enc_zero * 360.0 / 65536.0:.2f} deg)"
        )
        if exact_enc_zero < 2730 or exact_enc_zero > 62805:
            print(
                f"  [M{motor_id}]   WARNING: zero position is within 15 deg of Q16 wrap seam (0/65535)"
            )

        # Build updated CalibrationBlob (keep inductance & KV hardcoded, no comp table)
        updated_blob = CalibrationBlob(
            enable_compensation=0,
            electric_angle_zero_offset_q16=0,
            shaft_angle_zero_offset=shaft_zero_offset,
            encoder_compensation_table=[0] * 64,
            sincos_raw_a_offset=sincos_res.raw_a_offset,
            sincos_raw_b_offset=sincos_res.raw_b_offset,
            sincos_inverse_gain=list(sincos_res.inverse_gain),
            ia_offset=phase_res.ia_offset,
            ib_offset=phase_res.ib_offset,
            ic_offset=phase_res.ic_offset,
            ia_gain=base_blob.ia_gain * phase_res.adc_gain_correction_a,
            ib_gain=base_blob.ib_gain * phase_res.adc_gain_correction_b,
            ic_gain=base_blob.ic_gain,
            vbus_gain=base_blob.vbus_gain,
            phase_resistance=phase_res.estimated_motor_resistance,
            phase_inductance=s.fixed_phase_inductance,
            kv=s.fixed_kv,
        )

        # 4. Electrical angle zero offset calibration + verification
        print(f"  [M{motor_id}] Step 3/4: Electrical angle zero offset calibration...")
        elec_zero_q16, verify_err_deg = self.calibrate_electric_angle_zero(
            motor_id, updated_blob
        )
        print(
            f"  [M{motor_id}]   electricAngleZeroOffsetQ16={elec_zero_q16}, "
            f"verify_err={verify_err_deg:+.2f} deg"
        )

        # 5. Save to NVM & read back verify
        saved = False
        if save_to_nvm:
            print(f"  [M{motor_id}] Step 4/4: Saving calibration blob to RRAM...")
            # Sync live ADC offsets (updated by ADCCalibrating during zero verification)
            live_before_save = self.client.read_config(motor_id)
            updated_blob.ia_offset = live_before_save.ia_offset
            updated_blob.ib_offset = live_before_save.ib_offset
            updated_blob.ic_offset = live_before_save.ic_offset

            self.client.save_flash(motor_id)
            readback = self.client.read_config(motor_id)
            if readback.pack() != updated_blob.pack():
                raise RuntimeError(f"Motor {motor_id}: ConfigRead readback mismatch after save")
            updated_blob = readback
            saved = True
            print(f"  [M{motor_id}]   Saved & verified in RRAM.")
        else:
            print(f"  [M{motor_id}] Step 4/4: Skipping RRAM save (--skip-save).")

        return MotorCalibrationReport(
            motor_id=motor_id,
            initial_raw_hall_a=init_a,
            initial_raw_hall_b=init_b,
            rough_zero_q16=rough_enc_zero,
            exact_zero_q16=exact_enc_zero,
            phase_current=phase_res,
            sincos=sincos_res,
            electric_angle_zero_q16=elec_zero_q16,
            electric_zero_verify_error_deg=verify_err_deg,
            final_blob=updated_blob,
            saved_to_nvm=saved,
        )
