"""Parse balance firmware telemetry and define the viewer CSV columns."""

import math


FIELDS = ("ms", "pitch", "set", "rate", "wl", "wr", "u", "lean", "A", "T", "F", "kp", "ki", "kd")


MOTOR_TEST_FIELDS = ("speed_ref", "test_u")
MOTOR_CONFIG_FIELDS = (
    "bus_v", "uq_max_v", "driver_max_v", "poles", "align_v", "filter_ms",
    "motor_kp", "motor_ki", "test_max_v", "test_ref", "speed_kp", "speed_ki", "lean_deg",
)


def key_values(line):
    return dict(token.split("=", 1) for token in line.split() if "=" in token)


def parse_motor_config(line):
    if not line.startswith("MOTOR_CFG "):
        return None
    fields = key_values(line)
    if fields.get("mode") != "voltage" or fields.get("current_sense") not in ("0", "1"):
        return None
    try:
        config = {key: float(fields[key]) for key in MOTOR_CONFIG_FIELDS}
        if "right_motor_kp" in fields or "right_motor_ki" in fields:
            config["right_motor_kp"] = float(fields["right_motor_kp"])
            config["right_motor_ki"] = float(fields["right_motor_ki"])
        else:
            config["right_motor_kp"] = config["motor_kp"]
            config["right_motor_ki"] = config["motor_ki"]
    except (KeyError, ValueError):
        return None
    if not all(math.isfinite(value) and value >= 0.0 for value in config.values()):
        return None
    if not all(config[key] > 0 for key in ("bus_v", "uq_max_v", "test_max_v", "test_ref", "poles")):
        return None
    if not config["poles"].is_integer():
        return None
    config["mode"] = fields["mode"]
    config["current_sense"] = int(fields["current_sense"])
    config["motor_pi_edit"] = fields.get("motor_pi_edit") == "1"
    config["body_pi_edit"] = fields.get("body_pi_edit") == "1"
    return config


def parse_sample(line):
    fields = key_values(line)
    if not all(key in fields for key in FIELDS):
        return None
    try:
        sample = {key: float(fields[key]) for key in FIELDS}
    except ValueError:
        return None
    if not all(math.isfinite(value) for value in sample.values()):
        return None
    if sample["ms"] < 0 or sample["A"] not in (0, 1) or sample["F"] not in (0, 1) or sample["T"] not in (0, 1, 2):
        return None
    if "guard" in fields:
        if fields["guard"] not in ("0", "1"):
            return None
        sample["guard"] = int(fields["guard"])
    for key in (*MOTOR_TEST_FIELDS, "body_kp", "body_ki", "raw_zero"):
        try:
            value = float(fields[key])
        except (KeyError, ValueError):
            continue
        if math.isfinite(value):
            sample[key] = value
    return sample
