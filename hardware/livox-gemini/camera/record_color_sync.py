"""Record untouched JPEGs with the same host timestamps as live fusion."""
import argparse
import csv
import json
from pathlib import Path
import time

from rgb_livox import ColorFeed, CONFIG, COLOR_PROFILE


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("seconds", type=float)
    args = parser.parse_args()
    if not 3 <= args.seconds <= 30:
        parser.error("Duration must be between 3 and 30 seconds")
    folder = args.directory
    folder.mkdir(parents=True, exist_ok=True)
    count = 0
    last = 0
    with (folder / "rgb-timestamps.csv").open("x", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["host_receive_ns", "frame_file"])
        feed = ColorFeed()
        try:
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                if feed.failed:
                    raise RuntimeError(feed.failed)
                for frame in feed.colors():
                    if frame.stamp_ns <= last:
                        continue
                    if not count:
                        feed.decode(frame)
                    name = f"rgb-{count:05d}.jpg"
                    with (folder / name).open("xb") as image:
                        image.write(frame.data)
                    writer.writerow([frame.stamp_ns, name])
                    last = frame.stamp_ns
                    count += 1
                time.sleep(.005)
        finally:
            feed.close()
    if count < 15:
        raise RuntimeError("Insufficient RGB frames")
    metadata = dict(width=feed.intrinsics["width"], height=feed.intrinsics["height"],
                    frame_count=count, timestamp_source="ColorFeed.host_receive_ns",
                    profile=COLOR_PROFILE, rgb_intrinsics=feed.intrinsics)
    (folder / "rgb-stream.json").write_text(json.dumps(metadata, indent=2) + "\n")
    (folder / "extrinsics.json").write_bytes((CONFIG / "livox-gemini-extrinsics.json").read_bytes())


if __name__ == "__main__":
    main()
