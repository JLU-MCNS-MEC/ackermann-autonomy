"""Summarize real-time LightNav replies without counting the stationary warm-up."""

import argparse
import itertools
import json
import statistics
from collections import Counter
from pathlib import Path


def summarize(records):
    if len(records) < 2:
        raise ValueError("At least two predictions are needed")
    live = records[1:]
    arrivals = [r["capture_s"] + r["age_s"] for r in records]
    if any(b <= a for a, b in itertools.pairwise(arrivals)):
        raise ValueError("Expected strictly increasing response timestamps")
    ages = [r["age_s"] for r in live]
    if any(age < 0 for age in ages):
        raise ValueError("Reply latency cannot be negative")
    report = {
        "replies": len(live),
        "frequency_hz": len(live) / (arrivals[-1] - arrivals[0]),
        "median_age_s": statistics.median(ages),
        "age_p95_s": sorted(ages)[(95 * len(ages) + 99) // 100 - 1],
        "over_one_second": sum(a > 1 + 1e-9 for a in ages),
        "sources": dict(Counter(r["target_source"] for r in live)),
        "median_generation_ms": statistics.median(r["latency_ms"] for r in live),
    }
    if all("timing_ms" in r for r in live):
        report["median_ms"] = {
            key: statistics.median(r["timing_ms"][key] for r in live)
            for key in live[0]["timing_ms"]
        }
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    for folder in parser.parse_args().runs:
        with (folder / "rounds.jsonl").open() as stream:
            print(folder)
            print(json.dumps(summarize(list(map(json.loads, stream))), indent=2))
