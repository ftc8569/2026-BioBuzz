#!/usr/bin/env python3
"""Compare the saved forks, refusing incompatible traces or protocols."""
import argparse
import json
from pathlib import Path
from statistics import median

from run import CASES, ROOT, load_reference, verify

SAVED = ROOT / "docs/performance"


def compare(paths):
    reports = [json.loads(p.read_text()) for p in paths]
    inputs = [load_reference(p) for p in paths]
    if [r["runtime"] for r in reports] != ["jvm", "blood", "jvm"]:
        raise ValueError("expected the baseline JVM, native Blood and final JVM reports in order")
    if len({r["platform"] for r in reports}) != 1:
        raise ValueError("platforms differ")
    counts = {len(r["forks"][name]) for r in reports for name in CASES}
    if len(counts) != 1 or 0 in counts:
        raise ValueError("all workloads need the same number of forks")

    for name in CASES:
        for traces in inputs[1:]:
            verify(name, inputs[0][name], traces[name])

    print(f'{reports[0]["platform"]}, {counts.pop()} processes per workload per implementation')
    for metric in ("median", "p95", "p99", "bytes_per_frame"):
        units = "B" if metric == "bytes_per_frame" else "ns"
        print(f"\n{metric} ({units}/frame)")
        print(f"{'case':10} {'baseline':>14} {'Blood':>14} {'Kotlin':>14} {'JVM change':>12}")
        for name in CASES:
            def value(report):
                values = [r[metric] for r in report["forks"][name]]
                return None if any(x is None or x < 0 for x in values) else median(values)
            original, native, final = map(value, reports)
            formatted = ["—" if x is None else f"{x:,.2f}" for x in (original, native, final)]
            delta = "—" if not original or final is None else f"{final / original - 1:+.1%}"
            print(f"{name:10} {formatted[0]:>14} {formatted[1]:>14} {formatted[2]:>14} {delta:>12}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for stage in ("baseline", "blood", "kotlin"):
        parser.add_argument("--" + stage, type=Path, default=SAVED / f"{stage}.json")
    args = parser.parse_args()
    compare([args.baseline, args.blood, args.kotlin])
