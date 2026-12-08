"""Train a single straight-up hop by searching the existing height controller's setpoints."""

import argparse
import csv
from dataclasses import asdict, dataclass
from datetime import datetime
import json
from pathlib import Path

import numpy as np

from simulation.wheel_legged.run import PHYSICS_DT, Robot, smooth

OUTPUT = Path(__file__).resolve().parent / "output" / "jump"
DURATION = 2.3
TAKEOFF = 0.7
SETTLE_MS = 250
MIN_FLIGHT_MS = 35
MIN_CLEARANCE_MM = 8
MIN_COM_RISE_MM = 2


@dataclass(frozen=True)
class Motion:
    crouch_m: float
    extend_m: float
    extension_s: float
    hold_s: float
    tuck_m: float

    def height(self, t):
        return (self.crouch_m + (self.extend_m - self.crouch_m) * smooth(t, TAKEOFF, self.extension_s)
                + (self.tuck_m - self.extend_m) * smooth(t, TAKEOFF + self.extension_s + self.hold_s, 0.045)
                - self.tuck_m * smooth(t, 1.18, 0.30))

    def vector(self):
        return tuple(asdict(self).values())


BASELINE = Motion(-0.025, 0.005, 0.15, 0.04, -0.020)
STARTERS = (
    BASELINE,
    Motion(-0.035, 0.030, 0.055, 0.120, -0.032),
    Motion(-0.035, 0.030, 0.018, 0.040, -0.032),
    Motion(-0.035, 0.035, 0.100, 0.040, -0.032),
)
LOWER = np.array([-0.035, 0.012, 0.012, 0.020, -0.035])
UPPER = np.array([-0.022, 0.035, 0.120, 0.140, -0.008])
SEARCH_SCALE = np.array([0.004, 0.006, 0.026, 0.026, 0.010])


class Episode:
    def __init__(self, robot, motion, pitch_deg=0.0):
        self.robot = robot
        self.motion = motion
        self.robot.reset(pitch_deg, motion.crouch_m)
        self.done = False
        self.seen_support = False
        self.body_hits = 0
        self.air_steps = self.flight_steps = self.settled = 0
        self.clearance_mm = self.com_rise_mm = self.peak_pitch_deg = 0.0
        self.current_clearance_mm = self.current_com_rise_mm = 0.0
        self.landed = False
        geom_ids = robot.tires
        model = robot.model
        self.tire_geoms = tuple(robot.data.geom(geom) for geom in geom_ids)
        self.verts = []
        for geom in geom_ids:
            mesh = model.geom_dataid[geom]
            start = model.mesh_vertadr[mesh]
            self.verts.append(model.mesh_vert[start:start + model.mesh_vertnum[mesh]])
        self.base_id = model.body("base").id
        self.last_com_z = float(robot.data.subtree_com[self.base_id, 2])
        self.takeoff_com_z = self.last_com_z

    def advance(self, steps):
        robot = self.robot
        data = robot.data
        for _ in range(steps):
            if self.done:
                break
            robot.step(self.motion.height(robot.steps * PHYSICS_DT), 0.0)
            supports = set()
            for hit in data.contact:
                if robot.ground == hit.geom1:
                    supports.add(hit.geom2)
                elif robot.ground == hit.geom2:
                    supports.add(hit.geom1)
            left, right = robot.tires
            both = left in supports and right in supports
            self.seen_support |= both
            self.body_hits += bool(supports - {left, right})
            pitch, roll, _ = np.rad2deg(robot.base_angles())
            self.peak_pitch_deg = max(self.peak_pitch_deg, abs(pitch))
            com_z = float(data.subtree_com[self.base_id, 2])

            t = robot.steps * PHYSICS_DT
            if not supports and self.seen_support and TAKEOFF <= t <= 1.25:
                if not self.air_steps:
                    self.takeoff_com_z = self.last_com_z
                    self.current_clearance_mm = self.current_com_rise_mm = 0.0
                self.air_steps += 1
                self.current_com_rise_mm = max(self.current_com_rise_mm, (com_z - self.takeoff_com_z) * 1000)
                if self.air_steps == 1 or self.air_steps % 4 == 0:
                    low_point = min(float(geom.xpos[2]) + float(np.einsum("ij,j->i", vertices, geom.xmat[6:9]).min())
                                    for geom, vertices in zip(self.tire_geoms, self.verts))
                    self.current_clearance_mm = max(self.current_clearance_mm, 1000 * low_point)
                if self.air_steps > self.flight_steps:
                    self.flight_steps = self.air_steps
                    self.clearance_mm = self.current_clearance_mm
                    self.com_rise_mm = self.current_com_rise_mm
                    self.landed = False
            elif supports:
                self.air_steps = 0
                if both and self.flight_steps >= MIN_FLIGHT_MS:
                    self.landed = True
            self.last_com_z = com_z
            healthy = (both and not self.body_hits and abs(pitch) <= 5 and abs(roll) <= 5
                       and abs(data.qvel[0]) <= 0.10 and abs(data.qvel[2]) <= 0.08)
            self.settled = self.settled + 1 if healthy else 0
            self.done = robot.fallen or t >= DURATION

    def result(self):
        flight_ms = self.flight_steps
        settled_ms = self.settled
        stable = (self.done and not self.robot.fallen and self.body_hits == 0 and self.landed
                  and flight_ms >= MIN_FLIGHT_MS and self.clearance_mm >= MIN_CLEARANCE_MM
                  and self.com_rise_mm >= MIN_COM_RISE_MM and settled_ms >= SETTLE_MS)
        score = (1000 * stable + self.clearance_mm + 0.10 * flight_ms + 0.4 * self.com_rise_mm
                 + 0.02 * min(settled_ms, SETTLE_MS) - 0.2 * self.peak_pitch_deg
                 - 100 * self.robot.fallen - 20 * bool(self.body_hits))
        return dict(stable_landing=bool(stable), fallen=bool(self.robot.fallen), flight_ms=flight_ms,
                    clearance_mm=self.clearance_mm, com_rise_mm=self.com_rise_mm,
                    settled_ms=settled_ms, non_tire_contact=bool(self.body_hits),
                    peak_pitch_deg=float(self.peak_pitch_deg), score=float(score))


def train(robot, output, generations, population, seed):
    output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    center = np.array([-0.033, 0.030, 0.058, 0.060, -0.027])
    spread = SEARCH_SCALE.copy()
    best = None
    with (output / "trials.csv").open("w", newline="", encoding="utf-8") as file:
        writer = None
        index = 0
        for generation in range(1, generations + 1):
            ranked = []
            for slot in range(population):
                if generation == 1 and slot < len(STARTERS):
                    motion = STARTERS[slot]
                else:
                    motion = Motion(*map(float, np.clip(rng.normal(center, spread), LOWER, UPPER)))
                index += 1
                episode = Episode(robot, motion)
                yield generation, slot + 1, episode, best
                if not episode.done:
                    return
                result = episode.result()
                row = dict(generation=generation, trial=index, **asdict(motion), **result)
                if writer is None:
                    writer = csv.DictWriter(file, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                file.flush()
                ranked.append((result["score"], motion))
                if result["stable_landing"] and (best is None or result["score"] > best["score"]):
                    best = row
                    (output / "best.json").write_text(json.dumps(best, indent=2) + "\n", encoding="utf-8")
                print(json.dumps(row), flush=True)
            ranked.sort(key=lambda item: item[0], reverse=True)
            elite = np.array([motion.vector() for _, motion in ranked[:max(2, population // 3)]])
            center = elite.mean(axis=0)
            spread = np.maximum(0.22 * SEARCH_SCALE, elite.std(axis=0))
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--generations", type=int, default=3)
    parser.add_argument("--population", type=int, default=6)
    parser.add_argument("--seed", type=int, default=8)
    parser.add_argument("--output", type=Path, help="training log directory (defaults to a new run folder)")
    parser.add_argument("--replay", type=Path, metavar="BEST_JSON")
    args = parser.parse_args()
    if args.generations < 1 or args.population < 4:
        parser.error("Use at least one generation and four candidates per generation.")
    robot = Robot()
    if args.replay:
        row = json.loads(args.replay.read_text(encoding="utf-8"))
        motion = Motion(**{key: row[key] for key in Motion.__dataclass_fields__})
        episodes = iter([(1, 1, Episode(robot, motion), row)])
    else:
        folder = args.output or OUTPUT / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        print(f"Jump training output: {folder.resolve()}", flush=True)
        episodes = train(robot, folder, args.generations, args.population, args.seed)
    if args.headless:
        for _, _, episode, _ in episodes:
            while not episode.done:
                episode.advance(30)
            if args.replay:
                print(json.dumps(episode.result()))
    else:
        from simulation.wheel_legged.jump_viewer import show
        show(robot, episodes, args.generations, args.population, args.replay is not None)


if __name__ == "__main__":
    main()
