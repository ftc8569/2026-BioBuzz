#!/usr/bin/env python3
"""Offline replay and characterization for BioBuzz flywheel trial captures."""

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from uuid import uuid4


COLUMNS = (
    "time_seconds", "rpm", "duty", "battery_volts", "battery_valid",
    "requested_volts", "trim_volts", "control_dt_seconds",
)
MAX_FRAMES = 16_384


@dataclass(frozen=True)
class Controller:
    kV: float = 0.00240
    kA: float = 0.00015
    rpm_tolerance: float = 10.0
    voltage_tolerance: float = 3.0
    static_volts: float = 0.0


@dataclass(frozen=True)
class Settings:
    target_rpm: float = 3240.0
    duration_seconds: float = 6.0
    trim_gain: float = 0.008
    controller: Controller = field(default_factory=Controller)


@dataclass(frozen=True)
class Scenario:
    kV: float = 0.00240
    kA: float = 0.00015
    intervals_seconds: tuple = (0.020,)
    battery_volts: tuple = (12.0,)
    starting_rpm: float = 0.0
    disturbance_seconds: float = 2.0
    disturbance_rpm: float = 0.0


def number(name, value, minimum=0, maximum=math.inf, strict=False):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or not minimum <= value <= maximum or (strict and value == minimum)):
        raise ValueError(f"Invalid {name}: {value!r}")
    return value


def read_settings(values):
    values = dict(values)
    model = Controller(**values.pop("controller", {}))
    for name, value in asdict(model).items():
        number(name, value, strict=name != "static_volts")
    settings = Settings(controller=model, **values)
    number("target_rpm", settings.target_rpm, 100, 4500)
    number("duration_seconds", settings.duration_seconds, 0.1, 10)
    number("trim_gain", settings.trim_gain)
    return settings


def read_scenario(values):
    scenario = Scenario(**values)
    number("plant kV", scenario.kV, strict=True)
    number("plant kA", scenario.kA, strict=True)
    number("starting_rpm", scenario.starting_rpm)
    number("disturbance_seconds", scenario.disturbance_seconds)
    number("disturbance_rpm", scenario.disturbance_rpm)
    for values, name, lo, hi in (
        (scenario.intervals_seconds, "intervals_seconds", 0.0001, 1.0),
        (scenario.battery_volts, "battery_volts", 0.1, 20.0),
    ):
        if not isinstance(values, (list, tuple)) or not values:
            raise ValueError(f"{name} requires a nonempty array")
        for value in values:
            number(name, value, lo, hi)
    return scenario


def discretize(kv, ka, dt):
    decay_loss = -math.expm1(-kv / ka * dt)
    return 1.0 - decay_loss, decay_loss / kv


def lqr_voltage(rpm, target, dt, controller):
    a, b = discretize(controller.kV, controller.kA, dt)
    tolerance_ratio = controller.voltage_tolerance / controller.rpm_tolerance
    normalized_b = b * tolerance_ratio
    b_squared = normalized_b ** 2
    c = 1.0 - a * a - b_squared
    discriminant = math.hypot(c, 2.0 * normalized_b)
    p = 2.0 / (c + discriminant) if c >= 0 else (discriminant - c) / (2.0 * b_squared)
    gain = normalized_b * p * a / (1.0 + b_squared * p) * tolerance_ratio
    feedforward = controller.static_volts + controller.kV * target if target > 0.0 else 0.0
    return feedforward + gain * (target - rpm)


class Simulation:
    def __init__(self, settings, scenario):
        self.settings = settings
        self.plant = scenario
        self.id = str(uuid4())
        self.time = 0.0
        self.dt = 0.020
        self.rpm = self.plant.starting_rpm
        self.trim = 0.0
        self.disturbed = False
        self.frames = []
        self.end = "RUNNING"

    def advance(self, max_frames):
        for _ in range(max_frames):
            if self.end != "RUNNING":
                break
            self.step()
        return self.result()

    def step(self):
        settings, plant = self.settings, self.plant
        index = len(self.frames)
        battery = plant.battery_volts[index % len(plant.battery_volts)]
        if not self.disturbed and self.time >= plant.disturbance_seconds:
            self.rpm = max(0.0, self.rpm - plant.disturbance_rpm)
            self.disturbed = True
        base = lqr_voltage(self.rpm, settings.target_rpm, self.dt, settings.controller)
        error = settings.target_rpm - self.rpm
        change = error * settings.trim_gain * min(self.dt, 0.05)
        current = base + self.trim
        if change > 0 and current < battery:
            self.trim = min(1.0, self.trim + min(change, battery - current))
        elif change < 0 and current > 0:
            self.trim = max(-1.0, self.trim + max(change, -current))
        requested = max(0.0, base + self.trim)
        duty = min(1.0, requested / battery)
        self.frames.append([self.time, self.rpm, duty, battery, True, requested, self.trim, self.dt])
        self.dt = plant.intervals_seconds[index % len(plant.intervals_seconds)]
        a, b = discretize(plant.kV, plant.kA, self.dt)
        self.rpm = a * self.rpm + b * duty * battery
        self.time += self.dt
        if self.time + 1e-12 >= settings.duration_seconds:
            self.end = "COMPLETED"
        elif len(self.frames) >= MAX_FRAMES:
            self.end = "BUFFER_FULL"

    def result(self):
        return {
            "schema_version": 1, "trial_id": self.id, "source": "simulation",
            "end": self.end, "stopped_seconds": self.time,
            "settings": asdict(self.settings), "columns": list(COLUMNS), "frames": self.frames,
        }


def simulate(settings, scenario):
    return Simulation(settings, scenario).advance(MAX_FRAMES)


def parse_capture(capture):
    if capture["schema_version"] != 1 or tuple(capture["columns"]) != COLUMNS:
        raise ValueError("Unsupported capture schema")
    settings = read_settings(capture["settings"])
    stopped = number("stopped_seconds", capture["stopped_seconds"])
    rows = capture["frames"]
    if not rows or len(rows) > MAX_FRAMES:
        raise ValueError("Expected a nonempty bounded capture")
    previous = -1.0
    for row in rows:
        if len(row) != len(COLUMNS):
            raise ValueError("Unexpected number of frame columns")
        time, rpm, duty, battery, valid, requested, trim, dt = row
        number("time_seconds", time, maximum=stopped)
        if time <= previous:
            raise ValueError("Frame timestamps must strictly increase")
        previous = time
        if rpm is not None:
            number("rpm", rpm)
        number("duty", duty, maximum=1.0)
        number("battery_volts", battery, strict=True)
        if type(valid) is not bool:
            raise ValueError("battery_valid must be boolean")
        if requested is not None:
            number("requested_volts", requested)
        number("trim_volts", trim, -1.0, 1.0)
        number("control_dt_seconds", dt, strict=True)
    return settings, stopped, rows


def score(capture):
    settings, stopped, rows = parse_capture(capture)
    target = settings.target_rpm
    tolerance = 0.01 * target
    first_ready = tail_ready = None
    absolute_error = valid_time = window_error = window_time = saturated_time = battery_time = 0.0
    peak = None
    window_start = stopped - 1.0
    for row, end in zip(rows, [next_row[0] for next_row in rows[1:]] + [stopped]):
        time, rpm, duty, _, valid, *_ = row
        dt = end - time
        saturated_time += dt if duty >= 1.0 else 0.0
        battery_time += dt if valid else 0.0
        if rpm is None:
            tail_ready = None
            continue
        peak = rpm if peak is None else max(peak, rpm)
        error = rpm - target
        absolute_error += abs(error) * dt
        valid_time += dt
        overlap = max(0.0, end - max(time, window_start))
        window_error += error * overlap
        window_time += overlap
        if abs(error) <= tolerance:
            if first_ready is None:
                first_ready = time
            if tail_ready is None:
                tail_ready = time
        else:
            tail_ready = None
    span = stopped - rows[0][0]
    if valid_time == 0 or span == 0:
        raise ValueError("No measurable RPM interval")
    return {
        "trial_id": capture["trial_id"],
        "end": capture["end"],
        "mean_absolute_error_rpm": absolute_error / valid_time,
        "final_second_bias_rpm": window_error / window_time if window_time else None,
        "overshoot_rpm": max(0.0, peak - target),
        "first_ready_seconds": first_ready,
        "settling_seconds": tail_ready if tail_ready is not None and stopped - tail_ready >= 0.25 else None,
        "saturated_fraction": saturated_time / span,
        "valid_rpm_fraction": valid_time / span,
        "valid_battery_fraction": battery_time / span,
    }


def fit(captures):
    """Fit the exact held-voltage transition by profiling out the inverse of kV."""
    samples = []
    for capture in captures:
        _, _, rows = parse_capture(capture)
        if capture["end"] != "COMPLETED":
            raise ValueError("Fit requires completed trials")
        for row, following in zip(rows, rows[1:]):
            time, rpm, duty, battery, valid, *_ = row
            next_time, next_rpm, *_ = following
            if valid and rpm is not None and next_rpm is not None:
                samples.append((next_time - time, rpm, next_rpm, duty * battery))
    if len(samples) < 20 or max(rpm for _, rpm, _, _ in samples) - min(rpm for _, rpm, _, _ in samples) < 100:
        raise ValueError("Fit requires at least 20 valid transitions covering 100 RPM or more")

    def error(log_tau):
        tau = math.exp(log_tau)
        pairs = []
        for dt, rpm, next_rpm, volts in samples:
            loss = -math.expm1(-dt / tau)
            pairs.append((loss * volts, next_rpm - (1.0 - loss) * rpm))
        denominator = sum(x * x for x, _ in pairs)
        inverse_kv = sum(x * y for x, y in pairs) / denominator if denominator else 0.0
        if inverse_kv <= 0:
            return math.inf, inverse_kv
        return sum((x * inverse_kv - y) ** 2 for x, y in pairs), inverse_kv

    lower, upper = math.log(0.001), math.log(10.0)
    grid = [lower + (upper - lower) * index / 80 for index in range(81)]
    best = min(range(len(grid)), key=lambda index: error(grid[index])[0])
    if best in (0, len(grid) - 1):
        raise ValueError("Data does not identify a time constant between 1 ms and 10 s")
    low, high = grid[best - 1], grid[best + 1]
    for _ in range(45):
        left, right = (2 * low + high) / 3, (low + 2 * high) / 3
        if error(left)[0] < error(right)[0]:
            high = right
        else:
            low = left
    best_log_tau = (low + high) / 2
    sse, inverse_kv = error(best_log_tau)
    kv = 1.0 / inverse_kv
    tau = math.exp(best_log_tau)
    return {"kV": kv, "kA": kv * tau, "time_constant_seconds": tau,
            "one_step_rmse_rpm": math.sqrt(sse / len(samples)), "transitions": len(samples)}


def compare(values):
    plant = read_scenario(values.get("scenario", {}))
    results = []
    for name, candidate in values["candidates"].items():
        summary = score(simulate(read_settings(candidate), plant))
        results.append({"candidate": name, **summary})
    return sorted(results, key=lambda row: row["mean_absolute_error_rpm"])


class Session:
    """JSON-line request handler. Only observe advances the local simulated clock."""

    def __init__(self):
        self.settings = Settings()
        self.trial = None

    def handle(self, request):
        action = request["action"]
        if action == "read":
            return {"settings": asdict(self.settings), "state": self.trial.end if self.trial else "IDLE"}
        if action in ("apply", "run") and self.trial and self.trial.end == "RUNNING":
            raise ValueError("Finish or stop the running trial first")
        if action == "apply":
            self.settings = read_settings(request["settings"])
            return self.handle({"action": "read"})
        if action == "run":
            self.trial = Simulation(self.settings, read_scenario(request.get("scenario", {})))
            return {"trial_id": self.trial.id, "state": self.trial.end}
        if action in ("observe", "stop"):
            if self.trial is None:
                raise ValueError("No trial to observe or stop")
            if action == "stop":
                if self.trial.end == "RUNNING":
                    self.trial.end = "CANCELED"
                return self.trial.result()
            limit = request.get("max_frames", 250)
            if type(limit) is not int or not 1 <= limit <= MAX_FRAMES:
                raise ValueError(f"max_frames must be an integer between 1 and {MAX_FRAMES}")
            return self.trial.advance(limit)
        raise ValueError(f"Unknown action {action!r}")


def serve():
    session = Session()
    for line in sys.stdin:
        request_id = None
        try:
            request = json.loads(line)
            if not isinstance(request, dict):
                raise ValueError("Expected a JSON object")
            if type(request.get("request_id")) not in (type(None), str, int):
                raise ValueError("request_id must be a string, an integer or null")
            request_id = request.get("request_id")
            result = session.handle(request)
            output = json.dumps(
                {"schema_version": 1, "request_id": request_id, "result": result}, allow_nan=False,
            )
        except (KeyError, ValueError, TypeError, ArithmeticError) as error:
            output = json.dumps({"schema_version": 1, "request_id": request_id, "error": str(error)})
        print(output, flush=True)


def load(path):
    return json.loads(Path(path).read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    simulation = subparsers.add_parser("simulate")
    simulation.add_argument("request", nargs="?")
    for name in ("score", "compare"):
        subparsers.add_parser(name).add_argument("input")
    subparsers.add_parser("fit").add_argument("captures", nargs="+")
    subparsers.add_parser("session")
    args = parser.parse_args()
    try:
        if args.command == "simulate":
            request = load(args.request) if args.request else {}
            result = simulate(read_settings(request.get("settings", {})), read_scenario(request.get("scenario", {})))
        elif args.command == "fit":
            result = fit([load(path) for path in args.captures])
        elif args.command == "score":
            result = score(load(args.input))
        elif args.command == "compare":
            result = compare(load(args.input))
        else:
            serve()
            return
        print(json.dumps(result, allow_nan=False, indent=2))
    except (OSError, ValueError, TypeError, KeyError, ArithmeticError) as error:
        parser.exit(2, f"{error}\n")


if __name__ == "__main__":
    main()
