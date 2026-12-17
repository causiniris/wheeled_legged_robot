"""Live balance_car_new telemetry, bounded-gain commands, and optional CSV log."""
import argparse
from collections import deque
import csv
from math import nan
import sys
import time

try:
    from auto_pid import AutoPid
    from body_id_capture import BodyIdCapture
    from balance_protocol import FIELDS, MOTOR_TEST_FIELDS, parse_motor_config, parse_sample
except ModuleNotFoundError:
    from tools.auto_pid import AutoPid
    from tools.body_id_capture import BodyIdCapture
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
    writer = csv.DictWriter(log, fieldnames=(*FIELDS, "guard", *MOTOR_TEST_FIELDS)) if log else None
    if writer:
        writer.writeheader()
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    fig.canvas.manager.set_window_title(f"Balance Viewer - {port}")
    fig.subplots_adjust(left=0.09, right=0.98, top=0.97, bottom=0.49, hspace=0.15)
    groups = (("pitch", "set", "target"), ("rate",), ("u", "test_u"), ("wl", "wr", "speed_ref"))
    labels = ("Pitch (deg)", "Rate (deg/s)", "Uq cmd (V)", "Wheel (rad/s)")
    line_labels = {"test_u": "test Uq", "speed_ref": "speed reference"}
    plots = {}
    for axis, keys, label in zip(axes, groups, labels):
        for key in keys:
            style = "--" if key == "speed_ref" else "-"
            plots[key], = axis.plot([], [], linestyle=style, label=line_labels.get(key, key))
        axis.set_ylabel(label)
        axis.grid(True, alpha=0.3)
        axis.legend(loc="upper right")
    axes[-1].set_xlabel("Time (s)")
    status = fig.text(0.02, 0.266, "Waiting for balance telemetry; startup messages are in terminal.")
    notice = fig.text(0.02, 0.235, "Gains apply only while stopped. FOC alignment moves wheels at reset.", fontsize=9)
    motor_settings = fig.text(0.02, 0.359, "Motor configuration unavailable. When stopped, press MOTOR M.", fontsize=9)
    motor_limits = fig.text(0.02, 0.335, "", fontsize=9)
    motor_speed_pi = fig.text(0.02, 0.311, "", fontsize=9)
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
    capture = BodyIdCapture(write_command, port)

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
            f"Zero-speed PI {cfg['speed_kp']:.2f}/{cfg['speed_ki']:.2f}"
        )

    def send(command):
        if capture.active:
            if command in ("X", "x"):
                try:
                    write_command("X")
                finally:
                    capture.abort("operator stop X")
                notice.set_text("STOP X sent; measurement saved as incomplete.")
                return
            else:
                notice.set_text("测量中，可再次点击当前测量按钮结束，或 STOP X 停机。")
                return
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

    def apply_wheel_pi(side):
        if motor_config is None:
            notice.set_text("Read motor configuration with MOTOR M before editing.")
            return
        if not motor_config["motor_pi_edit"]:
            notice.set_text("Update firmware to edit wheel speed PI.")
            return
        if (tuner.active or latest_sample is None or time.monotonic() - last_sample_wall > 1.0
                or any(latest_sample.get(key) for key in ("A", "T", "F", "guard"))):
            notice.set_text("Wheel PI edits require fresh telemetry, stopped motors, and no fault.")
            return
        try:
            kp, ki = (float(field.text) for field in wheel_pi_fields[side])
        except ValueError:
            kp = ki = nan
        if not (0.0 <= kp <= 1.0 and 0.0 <= ki <= 1.0):
            notice.set_text("Enter wheel Kp and Ki between 0 and 1.")
            return
        channel = "<" if side == "L" else ">"
        try:
            write_command(f"@{channel} {kp:.3f} {ki:.3f}\n")
            notice.set_text(f"Sent {side} wheel PI. Waiting for board confirmation.")
        except (serial.SerialException, OSError) as exc:
            notice.set_text(f"Wheel PI send failed: {exc}")

    commands = (("START A", "A"), ("STOP X", "X"), ("CAL C", "C"), ("LEFT L", "L"), ("RIGHT R", "R"),
                ("Kp +", "1"), ("Kp -", "0"), ("Ki +", "5"),
                ("Ki -", "4"), ("Kd +", "3"), ("Kd -", "2"), ("AUTO PID", "AUTO"))
    for i, (title, key) in enumerate(commands):
        rect = (0.02 + (i % 6) * 0.16, 0.085 if i < 6 else 0.02, 0.14, 0.05)
        button = Button(fig.add_axes(rect), title, color="lightcoral" if key == "X" else "0.85")
        button.on_clicked(lambda event, command=key: send(command))
        buttons.append(button)
    sine_hz = TextBox(fig.add_axes((0.055, 0.397, 0.075, 0.031)), "Hz", initial="1.0")
    sine_amp = TextBox(fig.add_axes((0.205, 0.397, 0.075, 0.031)), "m/s", initial="0.01")
    sine_button = Button(fig.add_axes((0.315, 0.395, 0.20, 0.036)), "开始正弦测量", color="#d9ece4")
    pulse_amp = TextBox(fig.add_axes((0.575, 0.397, 0.075, 0.031)), "V", initial="0.10")
    pulse_button = Button(fig.add_axes((0.68, 0.395, 0.20, 0.036)), "开始双脉冲测量", color="#d9ece4")
    for button in (sine_button, pulse_button):
        button.label.set_fontfamily("Microsoft YaHei")
    capture_status = fig.text(0.02, 0.446, capture.message, fontsize=9, family="Microsoft YaHei")

    def update_capture_controls():
        mode = capture.meta['mode'] if capture.active else None
        capture_status.set_text(capture.message)
        sine_button.label.set_text("结束正弦测量" if mode == "sine" else "开始正弦测量")
        pulse_button.label.set_text("结束双脉冲测量" if mode == "pulse" else "开始双脉冲测量")

    def start_measurement(mode):
        try:
            if capture.active:
                if capture.meta['mode'] != mode:
                    raise ValueError("请先结束当前测量")
                capture.stop()
            elif tuner.active:
                raise ValueError("自动调参结束后再开始测量")
            elif last_sample_wall is None or time.monotonic()-last_sample_wall > 1:
                raise ValueError("需要新鲜的平衡遥测数据")
            elif mode == "sine":
                capture.begin(float(sine_hz.text), float(sine_amp.text), latest_sample, time.monotonic())
            else:
                capture.begin_pulse(float(pulse_amp.text), latest_sample, time.monotonic())
        except (ValueError, OSError, serial.SerialException) as exc:
            capture.message = str(exc)
        update_capture_controls()

    sine_button.on_clicked(lambda _: start_measurement("sine"))
    pulse_button.on_clicked(lambda _: start_measurement("pulse"))
    auxiliary_commands = (("MOTOR M", "M"), ("L SPEED +", "B"), ("L SPEED -", "b"),
                          ("R SPEED +", "N"), ("R SPEED -", "n"), ("TRIM +", "+"), ("TRIM -", "-"))
    for i, (title, key) in enumerate(auxiliary_commands):
        rect = (0.02 + i * 0.138, 0.142, 0.128, 0.032)
        button = Button(fig.add_axes(rect), title, color="0.85")
        button.on_clicked(lambda event, command=key: send(command))
        buttons.append(button)
    wheel_pi_fields = {}
    for side, offset in (("L", 0.0), ("R", 0.5)):
        wheel_pi_fields[side] = (
            TextBox(fig.add_axes((0.083 + offset, 0.187, 0.105, 0.033)), f"{side} Kp"),
            TextBox(fig.add_axes((0.242 + offset, 0.187, 0.095, 0.033)), "Ki"),
        )
        button = Button(fig.add_axes((0.358 + offset, 0.187, 0.116, 0.033)), f"Apply {side}", color="0.85")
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
            capture.tick(time.monotonic())
        except (ValueError, OSError, serial.SerialException) as exc:
            capture.abort(str(exc))
        try:
            pending.extend(connection.read(min(connection.in_waiting, 8192)))
        except (serial.SerialException, OSError) as exc:
            show_motor_settings()
            capture.abort("serial disconnected")
            update_capture_controls()
            tuner.cancel("serial disconnected; cut motor power")
            status.set_text(f"Serial disconnected: {exc}; cut motor power if necessary.")
            notice.set_text(tuner.message)
            return []
        while b"\n" in pending:
            raw, _, rest = pending.partition(b"\n")
            pending[:] = rest
            line = raw.decode("utf-8", errors="replace").strip()
            try:
                handled = capture.on_line(line, time.monotonic())
            except (ValueError, OSError, KeyError, serial.SerialException) as exc:
                capture.abort(str(exc))
                handled = True
            if handled:
                continue
            config = parse_motor_config(line)
            if config is not None:
                for side, prefix in (("L", ""), ("R", "right_")):
                    for field, gain in zip(wheel_pi_fields[side], ("motor_kp", "motor_ki")):
                        key = prefix + gain
                        if motor_config is None or field.text == f"{motor_config[key]:.3f}":
                            field.set_val(f"{config[key]:.3f}")
                motor_config = config
                show_motor_settings()
                continue
            sample = parse_sample(line)
            if sample is None:
                if line:
                    print(line, flush=True)
                    encoder_fault = line.startswith("MT6701 ") and ": I2C_" in line
                    if line.startswith(("FAULT:", "CALIBRATION FAILED")) or encoder_fault:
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
            now = sample["ms"] / 1000.0
            if origin is None or (last_time is not None and now < last_time):
                origin = now
                times.clear()
                for column in data.values():
                    column.clear()
            last_time = now
            last_sample_wall = time.monotonic()
            latest_sample = sample
            if motor_config and motor_config.get("body_id"):
                try:
                    capture.configure(sample, last_sample_wall)
                except (OSError, serial.SerialException) as exc:
                    capture.message = str(exc)
            show_motor_settings(sample)
            if tuner.active:
                tuner.on_sample(sample, last_sample_wall)
                notice.set_text(tuner.message)
            times.append(now - origin)
            for key in data:
                if key == "target":
                    value = (sample["set"] + sample["lean"] + 180) % 360 - 180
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
            status.set_text(fault_status or f"{port} | A={int(sample['A'])} T={int(sample['T'])} F={int(sample['F'])} | "
                            f"Kp={sample['kp']:.2f} Ki={sample['ki']:.2f} Kd={sample['kd']:.2f} | "
                            f"Trim {sample['set']:+.2f} deg")
        update_capture_controls()
        if len(pending) > 16384:
            pending.clear()
        if fault_status is None and last_sample_wall is not None and time.monotonic() - last_sample_wall > 1:
            show_motor_settings()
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
    fig._sine_button = sine_button
    fig._sine_fields = (sine_hz, sine_amp)
    fig._pulse_button = pulse_button
    fig._pulse_field = pulse_amp
    fig._body_id_capture = capture
    try:
        plt.show()
    finally:
        try:
            capture.abort("window closed")
        except (OSError, serial.SerialException):
            pass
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
