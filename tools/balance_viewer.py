"""Live balance_car_new telemetry, bounded-gain commands, and optional CSV log."""
import argparse
from collections import deque
import csv
from math import nan
import sys
import time

try:
    from auto_pid import AutoPid
    from balance_protocol import FIELDS, MOTOR_TEST_FIELDS, parse_motor_config, parse_sample
except ModuleNotFoundError:
    from tools.auto_pid import AutoPid
    from tools.balance_protocol import FIELDS, MOTOR_TEST_FIELDS, parse_motor_config, parse_sample

def main():
    parser = argparse.ArgumentParser(description="Plot and control balance_car_new")
    parser.add_argument("--port", help="ESP32 serial port, e.g. COM10")
    parser.add_argument("--seconds", type=float, default=20, help="Visible history in seconds")
    parser.add_argument("--csv", help="Save raw telemetry to a new CSV file")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    try:
        import serial
        from serial.tools import list_ports
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        from matplotlib.widgets import Button, TextBox
    except ImportError as exc:
        print(f"Missing dependency: {exc}. Install: python -m pip install pyserial matplotlib", file=sys.stderr)
        return 1
    port = args.port
    if not port:
        ports = list(list_ports.comports())
        if len(ports) != 1:
            print("Specify --port COM10. Available ports:", file=sys.stderr)
            for item in ports:
                print(f"  {item.device}: {item.description}", file=sys.stderr)
            return 1
        port = ports[0].device
    log = None
    if args.csv:
        try:
            log = open(args.csv, "x", newline="", encoding="utf-8")
        except OSError as exc:
            print(f"Cannot create CSV (existing files are not overwritten): {exc}", file=sys.stderr)
            return 1
    try:
        connection = serial.Serial(port, 115200, timeout=0, write_timeout=0.1)
    except (serial.SerialException, OSError) as exc:
        if log:
            log.close()
        print(f"Cannot open {port}: {exc}. Close PlatformIO Monitor first.", file=sys.stderr)
        return 1
    writer = csv.DictWriter(log, fieldnames=(*FIELDS, "guard", *MOTOR_TEST_FIELDS, "body_kp", "body_ki", "raw_zero")) if log else None
    if writer:
        writer.writeheader()
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    fig.canvas.manager.set_window_title(f"Balance Viewer - {port}")
    fig.subplots_adjust(left=0.09, right=0.98, top=0.97, bottom=0.45, hspace=0.15)
    groups = (("pitch", "set", "target", "lean"), ("rate",), ("u", "test_u"), ("wl", "wr", "avg", "speed_ref"))
    labels = ("Pitch (deg)", "Rate (deg/s)", "Uq cmd (V)", "Wheel (rad/s)")
    line_labels = {"lean": "speed lean", "avg": "mean", "test_u": "test Uq", "speed_ref": "speed reference"}
    plots = {}
    for axis, keys, label in zip(axes, groups, labels):
        for key in keys:
            style = "--" if key == "speed_ref" else "-"
            plots[key], = axis.plot([], [], linestyle=style, label=line_labels.get(key, key))
        axis.set_ylabel(label)
        axis.grid(True, alpha=0.3)
        axis.legend(loc="upper right", ncol=2 if len(keys) > 2 else 1, fontsize=8)
    axes[-1].set_xlabel("Time (s)")
    status = fig.text(0.02, 0.266, "Waiting for balance telemetry; startup messages are in terminal.")
    notice = fig.text(0.02, 0.235, "Gains apply only while stopped. FOC alignment moves wheels at reset.", fontsize=9)
    motor_settings = fig.text(0.02, 0.359, "Motor configuration unavailable. When stopped, press MOTOR M.", fontsize=9)
    motor_limits = fig.text(0.02, 0.335, "", fontsize=9)
    motor_speed_pi = fig.text(0.02, 0.311, "", fontsize=9)
    imu_angles = fig.text(0.02, 0.289, "MPU zero (raw_zero): --", fontsize=9, weight="bold", color="#176180")
    init_label = fig.text(0.98, 0.977, "Waiting for board", ha="right", fontsize=9, weight="bold")

    def show_init(label, color="darkorange"):
        init_label.set_text(label)
        init_label.set_color(color)
        if color != "seagreen":
            imu_angles.set_text("MPU zero (raw_zero): --")

    speed_test_keys = ("B", "b", "N", "n")
    motor_config = None
    buttons = []
    latest_sample = None
    fault_status = None

    def write_command(command):
        payload = command.encode("ascii")
        if connection.write(payload) != len(payload):
            raise OSError("serial command not fully written")

    tuner = AutoPid(write_command)

    def show_motor_settings(sample=None):
        if motor_config is None:
            return
        cfg = motor_config
        current = "phase current sensed" if cfg["current_sense"] else "phase current not sensed"
        motor_settings.set_text(
            f"Voltage mode | {current} | bus {cfg['bus_v']:.2f} V configured | "
            f"driver limit {cfg['driver_max_v']:.2f} V | {int(cfg['poles'])} pole pairs"
        )
        mode = ""
        if sample and sample["A"] and abs(sample["u"]) >= cfg["uq_max_v"] - 0.005:
            mode = " | Balance Uq at limit"
        if sample and sample["T"] and sample.get("speed_ref") and "test_u" in sample:
            if abs(sample["test_u"]) >= cfg["test_max_v"] - 0.005:
                mode = " | Speed test Uq at limit"
        motor_limits.set_text(
            f"Balance Uq +/-{cfg['uq_max_v']:.2f} V | align {cfg['align_v']:.2f} V | "
            f"wheel feedback LPF {cfg['filter_ms']:.0f} ms{mode}"
        )
        motor_speed_pi.set_text(
            f"Speed test +/-{cfg['test_ref']:g} rad/s | Uq +/-{cfg['test_max_v']:.2f} V | "
            f"PI L {cfg['motor_kp']:.3f}/{cfg['motor_ki']:.3f} "
            f"R {cfg['right_motor_kp']:.3f}/{cfg['right_motor_ki']:.3f} | "
            f"Travel PI {cfg['speed_kp']:.3f}/{cfg['speed_ki']:.3f}"
        )

    def send(command):
        if command == "AUTO":
            if tuner.active:
                tuner.cancel("operator stop")
            elif last_sample_wall is None or time.monotonic() - last_sample_wall > 0.5:
                notice.set_text("Auto PID needs fresh telemetry.")
                return
            else:
                tuner.begin(latest_sample, time.monotonic())
            notice.set_text(tuner.message)
            return
        if tuner.active:
            if command in ("X", "x"):
                tuner.cancel("operator stop")
                notice.set_text(tuner.message)
            else:
                notice.set_text("Auto PID running: use STOP X to cancel.")
            return
        if command in speed_test_keys:
            if motor_config is None:
                notice.set_text("Read motor configuration with MOTOR M before the speed test.")
                return
            if (latest_sample is None or time.monotonic() - last_sample_wall > 1.0
                    or latest_sample["A"] or latest_sample["T"] or latest_sample["F"]):
                notice.set_text("Speed tests require fresh telemetry, stopped wheels, and no fault.")
                return
        if command == "M" and latest_sample and (latest_sample["A"] or latest_sample["T"]):
            notice.set_text("Stop the motors to refresh motor configuration.")
            return
        if command in ("+", "-") and latest_sample and (latest_sample["A"] or latest_sample["T"]):
            notice.set_text("Stop the motors before adjusting balance trim.")
            return
        try:
            write_command(command)
            notice.set_text(f"Sent {command}; check serial output for acceptance.")
        except (serial.SerialException, OSError) as exc:
            notice.set_text(f"Serial send failed: {exc}; cut motor power if necessary.")

    def apply_wheel_pi(side, step=None):
        live_body = side == "Body" and latest_sample and "body_kp" in latest_sample and "body_ki" in latest_sample
        if not live_body and motor_config is None:
            notice.set_text("Read motor configuration with MOTOR M before editing.")
            return
        if not live_body and not motor_config["body_pi_edit" if side == "Body" else "motor_pi_edit"]:
            notice.set_text("Update firmware to edit this speed PI.")
            return
        if (tuner.active or latest_sample is None or time.monotonic() - last_sample_wall > 1.0
                or any(latest_sample.get(key) for key in ("A", "T", "F", "guard"))):
            notice.set_text("Speed PI edits require fresh telemetry, stopped motors, and no fault.")
            return
        try:
            if step:
                index, delta = step
                values = [latest_sample["body_kp"], latest_sample["body_ki"]] if live_body else [motor_config["speed_kp"], motor_config["speed_ki"]]
                values[index] = max(0, min(1, values[index] + delta))
                kp, ki = values
            else:
                kp, ki = (float(field.text) for field in wheel_pi_fields[side])
        except ValueError:
            kp = ki = nan
        if not (0.0 <= kp <= 1.0 and 0.0 <= ki <= 1.0):
            notice.set_text("Enter speed Kp and Ki between 0 and 1.")
            return
        channel = {"L": "<", "R": ">", "Body": "S"}[side]
        try:
            write_command(f"@{channel} {kp:.3f} {ki:.3f}\n")
            notice.set_text(f"Sent {side} PI. Waiting for board confirmation.")
        except (serial.SerialException, OSError) as exc:
            notice.set_text(f"Wheel PI send failed: {exc}")

    commands = (("START A", "A"), ("STOP X", "X"), ("CAL C", "C"), ("LEFT L", "L"), ("RIGHT R", "R"),
                ("Kp +", "1"), ("Kp -", "0"), ("Ki +", "5"),
                ("Ki -", "4"), ("Kd +", "3"), ("Kd -", "2"), ("AUTO PID", "AUTO"),
                ("Body Kp +", (0, .05)), ("Body Kp -", (0, -.05)),
                ("Body Ki +", (1, .01)), ("Body Ki -", (1, -.01)))
    for i, (title, key) in enumerate(commands):
        row, col = divmod(i, 8)
        rect = (0.02 + col * 0.121, 0.085 if row == 0 else 0.02, 0.114, 0.05)
        button = Button(fig.add_axes(rect), title, color="lightcoral" if key == "X" else "0.85")
        if isinstance(key, tuple):
            button.on_clicked(lambda event, step=key: apply_wheel_pi("Body", step))
        else:
            button.on_clicked(lambda event, command=key: send(command))
        buttons.append(button)
    auxiliary_commands = (("MOTOR M", "M"), ("L SPEED +", "B"), ("L SPEED -", "b"),
                          ("R SPEED +", "N"), ("R SPEED -", "n"), ("TRIM +", "+"), ("TRIM -", "-"))
    for i, (title, key) in enumerate(auxiliary_commands):
        rect = (0.02 + i * 0.138, 0.142, 0.128, 0.032)
        button = Button(fig.add_axes(rect), title, color="0.85")
        button.on_clicked(lambda event, command=key: send(command))
        buttons.append(button)
    wheel_pi_fields = {}
    for side, offset in (("L", 0.0), ("R", 0.32), ("Body", 0.66)):
        wheel_pi_fields[side] = (
            TextBox(fig.add_axes((0.071 + offset, 0.187, 0.063, 0.033)), f"{side} Kp"),
            TextBox(fig.add_axes((0.158 + offset, 0.187, 0.06, 0.033)), "Ki"),
        )
        button = Button(fig.add_axes((0.225 + offset, 0.187, 0.106, 0.033)), f"Apply {side}", color="0.85")
        button.on_clicked(lambda event, wheel=side: apply_wheel_pi(wheel))
        buttons.append(button)
    capacity = max(100, int(args.seconds * 40))
    times = deque(maxlen=capacity)
    data = {key: deque(maxlen=capacity) for keys in groups for key in keys}
    pending = bytearray()
    origin = last_time = last_sample_wall = None

    def update(_):
        nonlocal origin, last_time, last_sample_wall, latest_sample, fault_status, motor_config
        if tuner.active:
            tuner.tick(time.monotonic())
            notice.set_text(tuner.message)
        try:
            pending.extend(connection.read(min(connection.in_waiting, 8192)))
        except (serial.SerialException, OSError) as exc:
            show_motor_settings()
            tuner.cancel("serial disconnected; cut motor power")
            show_init("Disconnected", "firebrick")
            status.set_text(f"Serial disconnected: {exc}; cut motor power if necessary.")
            notice.set_text(tuner.message)
            return []
        while b"\n" in pending:
            raw, _, rest = pending.partition(b"\n")
            pending[:] = rest
            line = raw.decode("utf-8", errors="replace").strip()
            config = parse_motor_config(line)
            if config is not None:
                for side, prefix in (("L", ""), ("R", "right_")):
                    for field, gain in zip(wheel_pi_fields[side], ("motor_kp", "motor_ki")):
                        key = prefix + gain
                        if motor_config is None or field.text == f"{motor_config[key]:.3f}":
                            field.set_val(f"{config[key]:.3f}")
                if config["body_pi_edit"]:
                    for field, key in zip(wheel_pi_fields["Body"], ("speed_kp", "speed_ki")):
                        field.set_val(f"{config[key]:.3f}")
                    notice.set_text("Board PI values loaded. Changes reset at reboot.")
                motor_config = config
                show_motor_settings()
                continue
            sample = parse_sample(line)
            if sample is None:
                if line:
                    print(line, flush=True)
                    if line.startswith(("V1_06_", "CALIBRATE:", "rst:")):
                        show_init("Initializing - hold still")
                        last_sample_wall = latest_sample = fault_status = None
                    elif line.startswith(("Ready but disarmed", "IMU calibrated.")):
                        show_init("Initialization complete", "seagreen")
                    encoder_fault = line.startswith("MT6701 ") and ": I2C_" in line
                    if line.startswith(("FAULT:", "CALIBRATION FAILED")) or encoder_fault:
                        show_init("Fault - check terminal", "firebrick")
                        fault_status = line
                    if encoder_fault or "FAULT" in line or "FAILED" in line or "Cannot start" in line:
                        if tuner.active:
                            tuner.cancel(fault_status or line)
                            notice.set_text(tuner.message)
                        status.set_text(fault_status or line)
                    if not tuner.active and line.startswith(("Wheel test:", "Wheel speed test:", "BALANCE ARMED", "Cannot start:",
                                                            "Wheel PI applied:", "Wheel PI rejected.",
                                                            "STOP:", "OVERSPEED:", "Ready but disarmed",
                                                            "IMU calibrated.", "IMU WAIT:", "IMU RECOVERED:",
                                                            "WARNING: MPU6050 DATA_RANGE:")):
                        notice.set_text(line)
                continue
            if sample["F"]:
                show_init("Fault", "firebrick")
            else:
                show_init("Balancing" if sample["A"] else "Wheel test" if sample["T"] else "Initialization complete", "seagreen")
            now = sample["ms"] / 1000.0
            if origin is None or (last_time is not None and now < last_time):
                origin = now
                times.clear()
                for column in data.values():
                    column.clear()
            last_time = now
            if "raw_zero" in sample and not sample["F"]:
                zero = sample["raw_zero"]
                absolute = (zero + sample["pitch"] + 180) % 360 - 180
                base = (zero + sample["set"] + 180) % 360 - 180
                imu_angles.set_text(f"MPU zero (raw_zero): {zero:+.2f}°    |    Current angle: {absolute:+.2f}°    |    Zero + Trim: {base:+.2f}°")
            else:
                imu_angles.set_text("MPU zero (raw_zero): --")
            last_sample_wall = time.monotonic()
            latest_sample = sample
            show_motor_settings(sample)
            if tuner.active:
                tuner.on_sample(sample, last_sample_wall)
                notice.set_text(tuner.message)
            times.append(now - origin)
            for key in data:
                if key == "target":
                    value = (sample["set"] + sample["lean"] + 180) % 360 - 180
                elif key == "avg":
                    value = (sample["wl"] + sample["wr"]) / 2 if sample["A"] else nan
                elif key == "speed_ref" and sample["A"] and not sample["T"]:
                    value = sample.get("speed_ref", nan)
                elif key in MOTOR_TEST_FIELDS:
                    value = sample.get(key, nan) if sample["T"] else nan
                    if key == "speed_ref" and value == 0.0:
                        value = nan
                else:
                    value = sample[key]
                data[key].append(value)
            if writer:
                writer.writerow(sample)
                log.flush()
            if not sample["F"]:
                fault_status = None
            body = "Body Kp=-- Ki=--"
            if "body_kp" in sample and "body_ki" in sample:
                body = f"Body Kp={sample['body_kp']:.3f} Ki={sample['body_ki']:.3f}"
            elif motor_config and motor_config["body_pi_edit"]:
                body = f"Body Kp={motor_config['speed_kp']:.3f} Ki={motor_config['speed_ki']:.3f}"
            travel = bool(sample["A"] and (sample.get("body_kp", 0) or sample.get("body_ki", 0)))
            status.set_text(fault_status or f"{port} | A={int(sample['A'])} T={int(sample['T'])} F={int(sample['F'])} | "
                            f"Kp={sample['kp']:.2f} Ki={sample['ki']:.2f} Kd={sample['kd']:.2f} | "
                            f"Trim {sample['set']:+.2f} deg | {body} | Travel PI {'ON' if travel else 'OFF'}")
        if len(pending) > 16384:
            pending.clear()
        if fault_status is None and last_sample_wall is not None and time.monotonic() - last_sample_wall > 1:
            show_motor_settings()
            show_init("No recent data", "firebrick")
            status.set_text("Telemetry stale (>1 s): do not rely on display; check serial and cut power if needed.")
        if times:
            for key, line in plots.items():
                line.set_data(times, data[key])
            for axis in axes:
                axis.relim()
                axis.autoscale_view(scalex=False, scaley=True)
                axis.set_xlim(max(0, times[-1] - args.seconds), max(args.seconds, times[-1]))
        return []

    animation = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    fig._balance_animation = animation
    fig._balance_buttons = buttons
    fig._wheel_pi_fields = wheel_pi_fields
    try:
        plt.show()
    finally:
        tuner.cancel("window closed")
        try:
            connection.write(b"X")
        except (serial.SerialException, OSError):
            pass
        connection.close()
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
