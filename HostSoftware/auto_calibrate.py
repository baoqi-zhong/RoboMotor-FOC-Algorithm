"""CLI auto-calibration tool for E84TriFOC / RoboMotor-FOC-Algorithm over USB CDC."""

from __future__ import annotations

import argparse
import sys
import time

from calibrator import CalibrationSettings, HostMotorCalibrator, MotorCalibrationReport
from protocol import CalibrationBlob, StreamClient, find_usb_cdc_port


def print_blob(motor_id: int, blob: CalibrationBlob) -> None:
    print(f"=== Motor {motor_id} CalibrationBlob ===")
    print(f"  enableCompensation          : {blob.enable_compensation}")
    print(f"  electricAngleZeroOffsetQ16  : {blob.electric_angle_zero_offset_q16}")
    print(
        f"  shaftAngleZeroOffset        : {blob.shaft_angle_zero_offset:.2f} "
        f"({blob.shaft_angle_zero_offset * 360.0 / 65536.0:.2f} deg)"
    )
    print(
        f"  sinCosOffset                : ({blob.sincos_raw_a_offset:.2f}, "
        f"{blob.sincos_raw_b_offset:.2f})"
    )
    print(
        f"  sinCosInverseGain           : [{blob.sincos_inverse_gain[0]:.6e}, "
        f"{blob.sincos_inverse_gain[1]:.6e}, {blob.sincos_inverse_gain[2]:.6e}, "
        f"{blob.sincos_inverse_gain[3]:.6e}]"
    )
    print(
        f"  adcOffsets (IA/IB/IC)       : ({blob.ia_offset}, {blob.ib_offset}, {blob.ic_offset})"
    )
    print(
        f"  adcGains (IA/IB/IC/Vbus)    : ({blob.ia_gain:.6e}, {blob.ib_gain:.6e}, "
        f"{blob.ic_gain:.6e}, {blob.vbus_gain:.6e})"
    )
    print(
        f"  R / L / KV                  : R={blob.phase_resistance:.4f} Ohm, "
        f"L={blob.phase_inductance:.6f} H, KV={blob.kv:.1f} RPM/V"
    )


def print_summary(reports: list[MotorCalibrationReport]) -> None:
    print("\n================ CALIBRATION SUMMARY ================")
    for r in reports:
        b = r.final_blob
        print(
            f"Motor {r.motor_id}: "
            f"R={b.phase_resistance:.3f} Ohm | "
            f"IAGain={b.ia_gain:.6e}, IBGain={b.ib_gain:.6e} | "
            f"HallOff=({b.sincos_raw_a_offset:.1f},{b.sincos_raw_b_offset:.1f}) "
            f"AxisRatio={r.sincos.residual_axis_ratio:.5f} | "
            f"ElecZero={b.electric_angle_zero_offset_q16} (err={r.electric_zero_verify_error_deg:+.2f} deg) | "
            f"ShaftZero={b.shaft_angle_zero_offset:.1f} | "
            f"Saved={r.saved_to_nvm}"
        )
    print("=====================================================\n")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Host-side automatic calibration for RoboMotor-FOC-Algorithm"
    )
    parser.add_argument(
        "--port",
        type=str,
        default=None,
        help="Serial port (e.g. COM6). Auto-detected if omitted.",
    )
    parser.add_argument(
        "--motors",
        type=int,
        nargs="+",
        default=[0, 1, 2],
        help="Motor IDs to calibrate sequentially (default: 0 1 2).",
    )
    parser.add_argument(
        "--read-only",
        action="store_true",
        help="Only read and display current CalibrationBlob from each motor.",
    )
    parser.add_argument(
        "--skip-save",
        action="store_true",
        help="Apply calibrated parameters in RAM without saving to RRAM.",
    )
    parser.add_argument(
        "--no-prompt",
        action="store_true",
        help="Do not pause for manual zero-position alignment before calibration.",
    )
    parser.add_argument(
        "--align-voltage",
        type=float,
        default=2.0,
        help="Open-loop Ud alignment/sweep voltage in Volts (default: 2.0).",
    )
    parser.add_argument(
        "--zero-voltage",
        type=float,
        default=3.0,
        help="Stronger Ud voltage for electrical-angle zero alignment (default: 3.0).",
    )
    parser.add_argument(
        "--kv",
        type=float,
        default=368.0,
        help="Hardcoded KV (RPM/V) written into CalibrationBlob (default: 368.0).",
    )
    parser.add_argument(
        "--inductance",
        type=float,
        default=0.0,
        help="Hardcoded phase inductance (H) written into CalibrationBlob (default: 0.0).",
    )
    return parser.parse_args()


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)
    args = parse_args()
    port = args.port or find_usb_cdc_port()
    if not port:
        print("ERROR: Could not auto-detect USB CDC port. Pass --port COMx.", file=sys.stderr)
        return 1

    print(f"Connecting to {port}...")
    with StreamClient(port) as client:
        if args.read_only:
            for motor_id in args.motors:
                blob = client.read_config(motor_id)
                print_blob(motor_id, blob)
            return 0

        settings = CalibrationSettings(
            align_voltage=args.align_voltage,
            encoder_zero_align_voltage=args.zero_voltage,
            fixed_phase_inductance=args.inductance,
            fixed_kv=args.kv,
        )
        calibrator = HostMotorCalibrator(client, settings)
        entered_motors: list[int] = []

        try:
            # 1. Enter calibration mode on all target motors so demo motion pauses & motors disable
            print(f"Entering calibration mode on motors {args.motors}...")
            for motor_id in args.motors:
                client.set_calibration_mode(motor_id, True)
                entered_motors.append(motor_id)
                calibrator.ensure_disabled(motor_id)

            if not args.no_prompt:
                print(
                    "\nAll motors are now DISABLED (free to rotate by hand).\n"
                    "Please align all target motors to their desired mechanical zero positions,\n"
                    "then press Enter to capture zeros and start automatic calibration..."
                )
                input()

            # 2. Capture initial raw Hall readings for all target motors BEFORE moving anything
            print("Capturing initial mechanical-zero Hall readings...")
            initial_zeros: dict[int, tuple[float, float]] = {}
            for motor_id in args.motors:
                raw_a, raw_b = calibrator.capture_initial_hall_zero(motor_id)
                initial_zeros[motor_id] = (raw_a, raw_b)
                print(f"  [M{motor_id}] initial rawHall = ({raw_a:.1f}, {raw_b:.1f})")

            # 3. Sequentially calibrate each motor
            reports: list[MotorCalibrationReport] = []
            for motor_id in args.motors:
                print(f"\n--- Calibrating Motor {motor_id} ---")
                report = calibrator.calibrate_motor(
                    motor_id=motor_id,
                    initial_hall_zero=initial_zeros[motor_id],
                    save_to_nvm=not args.skip_save,
                )
                reports.append(report)

            print_summary(reports)

            # 4. Exit calibration mode so the board resumes normal operation / demo motion
            print("Exiting calibration mode -> board will resume demo motion...")
            for motor_id in entered_motors:
                client.set_calibration_mode(motor_id, False)
            entered_motors.clear()
            time.sleep(0.1)
            print("Done!")
            return 0

        except Exception as exc:
            print(f"\nCALIBRATION FAILED: {exc}", file=sys.stderr)
            for motor_id in entered_motors:
                try:
                    client.send_disable(motor_id)
                except Exception:
                    pass
            return 1


if __name__ == "__main__":
    raise SystemExit(main())
