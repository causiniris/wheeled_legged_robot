"""Identify the mounted IMU's signed axes using the sensor_viewer firmware."""

import argparse
import math
from statistics import fmean, pstdev
import sys
import time

if __package__:
    from .sensor_viewer import parse_sample
else:
    from sensor_viewer import parse_sample


MOTIONS = (
    ("Pitch 俯仰", "车身上端朝车头倾", "车身上端朝车尾倾"),
    ("Roll 横滚", "车身上端朝右侧倾", "车身上端朝左侧倾"),
    ("Yaw 偏航", "车头朝左转（从上往下看为逆时针）", "车头朝右转（从上往下看为顺时针）"),
)


def capture_samples(connection, seconds):
    connection.reset_input_buffer()
    deadline = time.monotonic() + seconds + 5.0
    samples = []
    while time.monotonic() < deadline:
        line = connection.read_until(size=256)
        if not line.endswith(b"\n"):
            continue
        sample = parse_sample(line.decode("ascii", errors="replace"))
        if sample is None or not sample[11] or not all(math.isfinite(value) for value in sample[3:9]):
            continue
        if samples and sample[0] < samples[-1][0]:
            raise RuntimeError("采集时 ESP32 已复位，请重新运行测试。")
        samples.append(sample)
        if sample[0] - samples[0][0] >= 1000.0 * seconds:
            return samples
    raise RuntimeError("未收到完整的 IMU 数据。请确认已烧录 sensor_viewer 固件，并检查串口和 MPU6050 接线。")


def integrate_gyro(samples, bias):
    angles = [0.0, 0.0, 0.0]
    for previous, current in zip(samples, samples[1:]):
        dt = (current[0] - previous[0]) / 1000.0
        if not 0.0 < dt <= 0.20:
            raise ValueError("有效样本不连续")
        for axis, offset in enumerate(bias, start=1):
            if max(abs(previous[axis]), abs(current[axis])) >= 249.0:
                raise ValueError("陀螺仪接近量程上限，请放慢动作")
            angles[axis - 1] += (0.5 * (previous[axis] + current[axis]) - offset) * dt
    return tuple(angles)


def confirm_axis(positive, negative):
    results = []
    for angles in (positive, negative):
        index = max(range(3), key=lambda axis: abs(angles[axis]))
        dominant = angles[index]
        if abs(dominant) < 10.0:
            raise ValueError("转角太小，或在采样结束前回到了原位")
        if abs(dominant) < 0.94 * math.hypot(*angles):
            raise ValueError("有多个轴明显参与，请只绕指定车身轴转动")
        results.append(("XYZ"[index], 1 if dominant > 0 else -1))
    axis, sign = results[0]
    if results[1] != (axis, -sign):
        raise ValueError("正反两次没有得到同一根轴的相反符号")
    return axis, sign


def capture_motion(connection, instruction, bias):
    input(f"车身回到起始姿态后按 Enter。动作是{instruction}。")
    print("开始。转约 20–30° 后保持，等读数打印后再回正。", flush=True)
    samples = capture_samples(connection, 3.0)
    angles = integrate_gyro([(sample[0], *sample[6:9]) for sample in samples], bias)
    print("累计转角 " + "  ".join(f"{axis} {angle:+.1f}°" for axis, angle in zip("XYZ", angles)))
    return angles


def run_test(connection):
    print("用车头箭头定义前方，从车尾面向车头区分左右。")
    while True:
        input("扶稳车身后按 Enter，保持静止约 2 秒。")
        samples = capture_samples(connection, 2.0)
        gyro = list(zip(*(sample[6:9] for sample in samples)))
        bias = tuple(fmean(axis) for axis in gyro)
        if max(pstdev(axis) for axis in gyro) <= 3.0 and max(map(abs, bias)) <= 15.0:
            break
        print("静止时角速度仍偏大。让车身停稳后重试。")
    accel = (fmean(axis) for axis in zip(*(sample[3:6] for sample in samples)))
    print("静止加速度 " + "  ".join(f"A{axis.lower()} {g:+.2f} g" for axis, g in zip("XYZ", accel)))

    mapping = {}
    for name, positive, negative in MOTIONS:
        print(f"\n{name}")
        while True:
            try:
                forward = capture_motion(connection, positive, bias)
                reverse = capture_motion(connection, negative, bias)
                mapping[name] = confirm_axis(forward, reverse)
            except ValueError as exc:
                print(f"{exc}。请重做这一组。")
                continue
            break

    print("\n安装方向（每行对应上面的第一个动作）")
    for name, (axis, sign) in mapping.items():
        print(f"{name}  {'+' if sign > 0 else '-'}{axis}")
    if len({axis for axis, _ in mapping.values()}) != len(MOTIONS):
        print("多组动作对应同一根传感器轴。请核对安装与手动动作后重测。")
        return 1
    axis, sign = mapping[MOTIONS[0][0]]
    print(f"\nIMU_PITCH_AXIS = '{axis}'")
    print(f"IMU_PITCH_SIGN = {float(sign):.1f}f")
    return 0


def main():
    parser = argparse.ArgumentParser(description="测试 MPU6050 安装后的 XYZ 轴和正负方向")
    parser.add_argument("--port", required=True, help="ESP32 串口，例如 COM8")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        print("请先安装 pyserial 依赖。python -m pip install pyserial", file=sys.stderr)
        return 1
    try:
        with serial.Serial(args.port, 115200, timeout=0.25) as connection:
            return run_test(connection)
    except (KeyboardInterrupt, EOFError):
        print("\n测试结束。")
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"测试未完成。{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    raise SystemExit(main())
