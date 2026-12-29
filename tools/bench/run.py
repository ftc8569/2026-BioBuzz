#!/usr/bin/env python3
"""Run identical traces in fresh processes. Time batches, never compilation, printing or JVM startup."""
import argparse
import json
import math
import os
import pathlib
import platform
import random
import statistics
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD = ROOT / "TeamCode/build/bench"
CASES = {  # frames per batch, warmup batches, measured batches
    "control": (256, 32000, 10000),
    "auto": (256, 64000, 20000),
    "mech": (256, 32000, 10000),
    "hive": (256, 18000, 8000),
    "dog": (256, 1800, 800),
    "solver": (8, 500, 250),
}


def command(runtime):
    BUILD.mkdir(parents=True, exist_ok=True)
    if runtime == "blood":
        binary = BUILD / "biobuzz"
        subprocess.run(["blood", "build", "--release", "-o", binary], cwd=ROOT / "blood", check=True)
        return [binary]
    subprocess.run(["./gradlew", "-q", "-I", "tools/bench/classpath.gradle",
                    ":TeamCode:benchmarkClasspath"], cwd=ROOT, check=True)
    java = pathlib.Path(os.environ["JAVA_HOME"]) / "bin/java" if "JAVA_HOME" in os.environ else "java"
    return [java, "-Xms384m", "-Xmx384m", "-cp", (BUILD / "classpath").read_text(),
            "org.firstinspires.ftc.teamcode.bench.Bench"]


def verify(name, expected, actual):
    if len(expected) != len(actual):
        raise ValueError(f"{name} trace length changed")
    for i, (a, b) in enumerate(zip(expected, actual)):
        if not math.isfinite(b) or not math.isclose(a, b, rel_tol=1e-10, abs_tol=1e-8):
            raise ValueError(f"{name} diverged at frame {i + 1}: {a} vs {b}")


def check_match(cmd, runtime):
    """Compare every physical port, including unchanged frames, in both TeleOp modes."""
    if runtime == "blood":
        replay = [*cmd, "match"]
    else:
        replay = [*cmd[:-1], "org.firstinspires.ftc.teamcode.bench.MatchReplay"]
    lines = subprocess.check_output(replay, text=True).splitlines()
    rows = [list(map(float, line.split()[1:])) for line in lines if line.startswith("frame ")]
    runs = json.loads((ROOT / "docs/performance/actuators.json").read_text())
    expected = [values for count, *values in runs for _ in range(count)]
    if len(rows) != len(expected) or len(rows) != 442:
        raise ValueError("missing match frames")
    for i, (a, b) in enumerate(zip(expected, rows)):
        verify(f"match row {i}", a, b)
    print("442 match frames agree on all 8 motors and the blocker", flush=True)


def measure(cmd, name, reference):
    n, warm, samples = CASES[name]
    out = subprocess.check_output([*cmd, name, str(n), str(warm), str(samples)], text=True)
    data = {k: list(map(float, vs)) for k, *vs in (row.split() for row in out.splitlines())}
    trace = data["trace"]
    times = sorted(t / n for t in data["ns"])
    if len(times) != samples or len(trace) != n or any(not math.isfinite(t) or t <= 0 for t in times):
        raise ValueError(f"invalid {name} measurement")
    verify(name, reference if reference is not None else trace, trace)
    return trace, dict(median=statistics.median(times), p95=times[math.ceil(samples * .95) - 1],
                       p99=times[math.ceil(samples * .99) - 1], mean=statistics.mean(times),
                       bytes_per_frame=data.get("bytes", [None])[0])


def load_reference(path):
    data = json.loads(path.read_text())
    if data.get("cases") != {name: list(spec) for name, spec in CASES.items()}:
        raise ValueError("reference uses a different replay or sampling protocol")
    traces = data.get("traces")
    if not isinstance(traces, dict) or traces.keys() != CASES.keys():
        raise ValueError("reference must include exactly the six workloads")
    for name, (size, _, _) in CASES.items():
        trace = traces[name]
        if not isinstance(trace, list) or len(trace) != size:
            raise ValueError(f"reference is missing frames for {name}")
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in trace):
            raise ValueError(f"reference has invalid values for {name}")
    return traces


def main():
    p = argparse.ArgumentParser()
    p.add_argument("runtime", choices=["jvm", "blood"])
    p.add_argument("output", type=pathlib.Path)
    p.add_argument("--reference", type=pathlib.Path)
    p.add_argument("--forks", type=int, default=5)
    args = p.parse_args()
    if args.forks < 1:
        p.error("need at least one fork")
    if args.reference and args.reference.resolve() == args.output.resolve():
        p.error("choose an output path distinct from the reference")
    reference = load_reference(args.reference) if args.reference else {}
    cmd = command(args.runtime)
    check_match(cmd, args.runtime)
    results = dict(runtime=args.runtime, platform=platform.platform(), cases=CASES, traces={},
                   forks={name: [] for name in CASES})
    for fork in range(args.forks):
        order = list(CASES)
        random.Random(8569 + fork).shuffle(order)
        for name in order:
            trace, record = measure(cmd, name, reference.get(name, results["traces"].get(name)))
            results["traces"][name] = trace
            results["forks"][name].append(record)
            print(f'{fork+1} {name:8} {record["median"]:9.1f} ns/frame (batch p95 {record["p95"]:.1f})', flush=True)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
