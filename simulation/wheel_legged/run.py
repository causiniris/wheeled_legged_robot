"""Run the articulated wheel-legged robot with physical contacts and torque control."""

import argparse
import csv
import json
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, sqrt
from pathlib import Path

import mujoco

from simulation.wheel_legged.cad_model import load_model
from simulation.wheel_legged.motor import Motor

HERE = Path(__file__).resolve().parent
CASES = ("stand", "lift", "drive", "combined")
BRANCHES = ("left_front", "left_rear", "right_front", "right_rear")
CONTROL_DT = 0.005
PHYSICS_DT = 0.001
SPEED_KP = 0.42
SPEED_KI = 0.12
PITCH_KP = 63.0
PITCH_KD = 2.5
WHEEL_RADIUS_M = 0.04250
STAND_START_HEIGHT_M = -0.017


def clamp(value, limit):
    return max(-limit, min(value, limit))


def smooth(t, start, duration):
    x = max(0.0, min(1.0, (t - start) / duration))
    return x * x * (3.0 - 2.0 * x)


def target(case, t):
    height = speed = 0.0
    if case == "stand":
        height = STAND_START_HEIGHT_M * (1.0 - smooth(t, 1.4, 1.8))
    if case in ("lift", "combined"):
        height = 0.026 * smooth(t, 0.8, 1.6) - 0.043 * smooth(t, 4.0, 2.4) + 0.017 * smooth(t, 8.0, 1.8)
    if case in ("drive", "combined"):
        speed = 0.12 * smooth(t, 1.0, 1.2) - 0.22 * smooth(t, 4.0, 1.6) + 0.10 * smooth(t, 8.0, 1.6)
    return height, speed


class Robot:
    def __init__(self, friction=0.6, start_pitch_deg=2.0):
        if not isfinite(friction) or friction < 0:
            raise ValueError("Friction must be finite and nonnegative.")
        self.model = load_model()
        self.model.geom_friction[:, 0] = friction
        self.data = mujoco.MjData(self.model)
        self.wheels = tuple(self.data.joint(f"{s}_wheel_joint") for s in ("left", "right"))
        self.wheel_bodies = tuple(self.data.body(f"{s}_wheel") for s in ("left", "right"))
        self.tires = tuple(self.model.geom(f"{s}_tire").id for s in ("left", "right"))
        self.ground = self.model.geom("ground").id
        self.hips = tuple(self.data.joint(f"{branch}_hip") for branch in BRANCHES)
        self.knees = tuple(self.data.joint(f"{branch}_knee") for branch in BRANCHES)
        self.drive_links = tuple(
            (self.model.body(f"{s}_front_thigh").pos,
             self.model.body(f"{s}_front_shank").pos, self.model.body(f"{s}_wheel").pos)
            for s in ("left", "right")
        )
        self.imu_acc = self.data.sensor("accel").data
        self.imu_gyro = self.data.sensor("gyro").data
        self.ankles = tuple(self.data.site(f"{branch}_ankle").xpos for branch in BRANCHES)
        self.base = self.data.body("base")
        self.motor = Motor()
        self.reset(start_pitch_deg)

    def reset(self, pitch_deg=2.0, height=0.0):
        mujoco.mj_resetData(self.model, self.data)
        half_pitch = radians(pitch_deg) / 2
        self.data.qpos[2] += height
        self.data.qpos[3:7] = (cos(half_pitch), 0, sin(half_pitch), 0)
        for branch, hip, knee in zip(BRANCHES, self.hips, self.knees):
            hip.qpos[0], knee.qpos[0] = self.leg_angles(branch, height)
        self.pitch_estimate = 2 * half_pitch
        self.speed = self.speed_integral = self.left_uq = self.right_uq = 0.0
        self.target_height = height
        self.target_speed = 0.0
        self.steps = 0
        self.fallen = False
        mujoco.mj_forward(self.model, self.data)

    def leg_angles(self, branch, height):
        knee = self.model.body(f"{branch}_shank").pos
        ankle = self.model.site(f"{branch}_ankle").pos
        dx = knee[0] + ankle[0]
        dz = knee[2] + ankle[2] - height
        upper = hypot(knee[0], knee[2])
        lower = hypot(ankle[0], ankle[2])
        d = hypot(dx, dz)
        along = (upper**2 - lower**2 + d**2) / (2 * d)
        across = sqrt(max(0, upper**2 - along**2))
        side = 1 if branch.endswith("front") else -1
        knee_x = (along * dx - side * across * dz) / d
        knee_z = (along * dz + side * across * dx) / d
        hip_angle = atan2(knee[2], knee[0]) - atan2(knee_z, knee_x)
        shin_angle = atan2(ankle[2], ankle[0]) - atan2(dz - knee_z, dx - knee_x)
        return hip_angle, shin_angle - hip_angle

    def base_angles(self):
        rotation = self.base.xmat
        pitch = atan2(-rotation[6], hypot(rotation[0], rotation[3]))
        roll = atan2(rotation[7], rotation[8])
        yaw = atan2(rotation[3], rotation[0])
        return pitch, roll, yaw

    def encoder_speed(self, pitch_rate):
        # Straight rolling: wheel absolute angular speed times radius gives hub speed.
        # Subtract the hub motion due to body pitch and both leg joints.
        speeds = []
        for hip, knee, wheel, links in zip(self.hips[::2], self.knees[::2], self.wheels, self.drive_links):
            angles = (self.pitch_estimate, self.pitch_estimate + hip.qpos[0],
                      self.pitch_estimate + hip.qpos[0] + knee.qpos[0])
            rates = (pitch_rate, pitch_rate + hip.qvel[0], pitch_rate + hip.qvel[0] + knee.qvel[0])
            hub_offset_speed = sum(rate * (-sin(angle) * link[0] + cos(angle) * link[2])
                                   for angle, rate, link in zip(angles, rates, links))
            speeds.append(WHEEL_RADIUS_M * (rates[-1] + wheel.qvel[0]) - hub_offset_speed)
        return 0.5 * (speeds[0] + speeds[1])

    def step(self, height, speed):
        if self.fallen:
            return
        self.target_height = clamp(height, 0.035)
        self.target_speed = clamp(speed, 0.16)
        if self.steps % 5 == 0:
            _, _, yaw = self.base_angles()
            pitch_rate = float(self.imu_gyro[1])
            self.pitch_estimate += CONTROL_DT * pitch_rate
            self.pitch_estimate += CONTROL_DT / (1.75 + CONTROL_DT) * (
                atan2(-self.imu_acc[0], self.imu_acc[2]) - self.pitch_estimate
            )
            self.speed += CONTROL_DT / (0.06 + CONTROL_DT) * (self.encoder_speed(pitch_rate) - self.speed)
            error = self.target_speed - self.speed
            candidate = clamp(self.speed_integral + CONTROL_DT * error, 0.20)
            lean = SPEED_KP * error + SPEED_KI * candidate
            if abs(lean) <= 0.045 or lean * error < 0:
                self.speed_integral = candidate
            lean = clamp(SPEED_KP * error + SPEED_KI * self.speed_integral, 0.045)
            common = PITCH_KP * (self.pitch_estimate - lean) + PITCH_KD * pitch_rate
            yaw_correction = 3.0 * yaw + 0.25 * self.imu_gyro[2]
            self.left_uq = common + yaw_correction
            self.right_uq = common - yaw_correction
        for i, (branch, hip) in enumerate(zip(BRANCHES, self.hips)):
            error = self.leg_angles(branch, self.target_height)[0] - hip.qpos[0]
            self.data.ctrl[i] = clamp(11.0 * error - 0.26 * hip.qvel[0], 1.2)
        for i, (uq, wheel) in enumerate(zip((self.left_uq, self.right_uq), self.wheels), start=4):
            self.data.ctrl[i] = self.motor.output(uq, 12.0, wheel.qvel[0], True)[2]
        mujoco.mj_step(self.model, self.data)
        self.steps += 1
        mujoco.mj_forward(self.model, self.data)
        pitch, roll, _ = self.base_angles()
        self.fallen = max(abs(degrees(pitch)), abs(degrees(roll))) >= 35 or self.base.xpos[2] < 0.07
        if self.fallen:
            self.data.ctrl[:] = 0.0

    def observe(self):
        pitch, roll, yaw = self.base_angles()
        contact_ids = set()
        for hit in self.data.contact:
            if hit.geom1 == self.ground:
                contact_ids.add(hit.geom2)
            elif hit.geom2 == self.ground:
                contact_ids.add(hit.geom1)
        return dict(
            t_s=self.steps * PHYSICS_DT, height_m=float(self.base.xpos[2]),
            height_target_offset_m=self.target_height, x_m=float(self.base.xpos[0]),
            vx_m_s=float(self.data.qvel[0]), vx_estimate_m_s=self.speed, vx_target_m_s=self.target_speed,
            pitch_deg=degrees(pitch), pitch_estimate_deg=degrees(self.pitch_estimate),
            roll_deg=degrees(roll), yaw_deg=degrees(yaw),
            left_contact=int(self.tires[0] in contact_ids), right_contact=int(self.tires[1] in contact_ids),
            closure_error_m=max(hypot(*(a - b)) for a, b in zip(self.ankles[::2], self.ankles[1::2])),
            uq_l_v=clamp(self.left_uq, 3.0) if not self.fallen else 0.0,
            uq_r_v=clamp(self.right_uq, 3.0) if not self.fallen else 0.0,
            omega_l_rad_s=float(self.wheels[0].qvel[0]), omega_r_rad_s=float(self.wheels[1].qvel[0]),
            hip_lf_rad=float(self.hips[0].qpos[0]), hip_lr_rad=float(self.hips[1].qpos[0]),
            hip_rf_rad=float(self.hips[2].qpos[0]), hip_rr_rad=float(self.hips[3].qpos[0]),
            max_servo_nm=float(max(abs(t) for t in self.data.ctrl[:4])),
            tau_l_nm=float(self.data.ctrl[4]), tau_r_nm=float(self.data.ctrl[5]),
            fallen=int(self.fallen),
        )


def simulate(case, seconds=11, start_pitch_deg=2, friction=0.6):
    robot = Robot(friction=friction, start_pitch_deg=start_pitch_deg)
    robot.reset(start_pitch_deg, target(case, 0)[0])
    rows = [robot.observe()]
    for step in range(round(seconds / PHYSICS_DT)):
        robot.step(*target(case, step * PHYSICS_DT))
        if robot.steps % 5 == 0 or robot.fallen:
            rows.append(robot.observe())
        if robot.fallen:
            break
    return rows


def summarize(rows):
    tracking = [row for row in rows if row["t_s"] >= 1.0] or rows
    return dict(
        seconds=rows[-1]["t_s"], fallen=bool(rows[-1]["fallen"]),
        peak_pitch_deg=max(abs(row["pitch_deg"]) for row in rows),
        final_pitch_deg=rows[-1]["pitch_deg"],
        height_travel_m=max(row["height_m"] for row in rows) - min(row["height_m"] for row in rows),
        min_speed_m_s=min(row["vx_m_s"] for row in rows),
        max_speed_m_s=max(row["vx_m_s"] for row in rows),
        final_speed_m_s=rows[-1]["vx_m_s"],
        speed_rmse_m_s=sqrt(sum((r["vx_m_s"] - r["vx_target_m_s"])**2 for r in tracking) / len(tracking)),
        both_contact_fraction=sum(row["left_contact"] * row["right_contact"] for row in rows) / len(rows),
        max_closure_error_m=max(row["closure_error_m"] for row in rows),
        peak_servo_nm=max(row["max_servo_nm"] for row in rows),
        peak_uq_v=max(max(abs(row["uq_l_v"]), abs(row["uq_r_v"])) for row in rows),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, default="combined")
    parser.add_argument("--seconds", type=float, default=11)
    parser.add_argument("--friction", type=float, default=0.6)
    parser.add_argument("--pitch-deg", type=float, default=2)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--fps", type=int, choices=(15, 30, 60), default=30, help="viewer frame-rate cap")
    args = parser.parse_args()
    if not isfinite(args.seconds) or args.seconds <= 0 or not isfinite(args.pitch_deg):
        parser.error("Specify a finite initial tilt and a positive duration.")
    if args.viewer:
        from simulation.wheel_legged.viewer import show
        show(args.case, args.friction, args.pitch_deg, args.seconds, fps=args.fps)
        return

    rows = simulate(args.case, args.seconds, args.pitch_deg, args.friction)
    output = args.output or HERE / "output" / f"{args.case}.csv"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(dict(case=args.case, friction=args.friction, **summarize(rows), output=str(output))))


if __name__ == "__main__":
    main()
