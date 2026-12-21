"""LightNav HF inference process shared by Habitat and MuJoCo."""

import argparse
import json
import os
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

# Checkpoint speed priors for decoding, independent of the actual controller limits.
BODY = {
    "base_type": "Ackermann steering",
    "radius_m": 0.35,
    "height_m": 0.75,
    "max_lin_vel_mps": 1.52,
    "max_ang_vel_radps": 3.142,
}


class Observations:
    """Keep official episode history by default, or replay a bounded RGB window."""

    def __init__(self, agent, limit=0):
        if limit < 0:
            raise ValueError("History length must be nonnegative")
        self.agent = agent
        self.recent = deque(maxlen=limit)
        if not limit:
            agent.reset("", embodiment=BODY, camera="pinhole")

    def observe(self, instruction, frames):
        if self.recent.maxlen:
            # SlowFast retains the full episode even with num_history_frames set.
            # Using reset explicitly discards older frames and restarts timestamps.
            self.recent.extend(frame.copy() for frame in frames[-self.recent.maxlen :])
            frames = self.recent
            self.agent.reset(instruction, embodiment=BODY, camera="pinhole")
        else:
            self.agent.instruction = instruction
        for frame in frames:
            self.agent.observe(frame)
        return len(frames)


def main():
    parser = argparse.ArgumentParser()
    for key in ("source", "model", "ipc"):
        parser.add_argument(key, type=Path)
    parser.add_argument(
        "--recent-frames",
        type=int,
        default=0,
        help="Experimental sliding RGB history. 0 keeps the checkpoint policy.",
    )
    args = parser.parse_args()
    if args.recent_frames < 0:
        parser.error("--recent-frames must be nonnegative")
    sys.path.insert(0, str(args.source / "src"))
    from lightnav.agent import build_agent

    agent = build_agent(str(args.model), task="vlnce", backend="hf")
    observations = Observations(agent, args.recent_frames)
    request = args.ipc / "request.npz"
    while True:
        if not request.exists():
            time.sleep(0.005)
            continue
        received = time.monotonic()
        with np.load(request) as data:
            instruction = str(data["instruction"])
            frames = data["frames"]
        request.unlink()
        loaded = time.monotonic()
        length = observations.observe(instruction, frames)
        prepared = time.monotonic()
        pred = agent.predict()
        done = time.monotonic()
        result = {
            "waypoints": pred.waypoints.tolist(),
            "stop": pred.is_stop,
            "codes": pred.codes,
            "raw": pred.text,
            "latency_ms": pred.latency_ms,
            "recent_frames": args.recent_frames,
            "observed_frames": length,
            "worker_received": received,
            "worker_done": done,
            "timing_ms": {
                "read": (loaded - received) * 1000,
                "observe": (prepared - loaded) * 1000,
                "predict": (done - prepared) * 1000,
                "generate": pred.latency_ms,
            },
        }
        temp = args.ipc / "response.tmp"
        temp.write_text(json.dumps(result))
        os.replace(temp, args.ipc / "response.json")


if __name__ == "__main__":
    main()
