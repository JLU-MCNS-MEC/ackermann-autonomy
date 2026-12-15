#!/usr/bin/env python3
"""Request a saved scene from the running Gemini and Livox preview."""

import argparse
from pathlib import Path
import subprocess
import sys

import rclpy
from std_srvs.srv import Trigger


def capture():
    node = rclpy.create_node("gemini_livox_save_scene")
    try:
        client = node.create_client(Trigger, "/gemini_livox/save_scene")
        if not client.wait_for_service(timeout_sec=4):
            raise RuntimeError("请先双击桌面上的「Gemini + Livox 实时彩色点云」。")
        result = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, result, timeout_sec=30)
        if not result.done():
            raise RuntimeError("保存场景超时，请查看实时彩色点云日志。")
        response = result.result()
        if not response.success:
            raise RuntimeError(response.message)
        return Path(response.message)
    finally:
        node.destroy_node()


def notify(title, detail):
    subprocess.run(["notify-send", title, detail], check=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--open", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    try:
        path = capture()
    except RuntimeError as error:
        print(error, file=sys.stderr)
        if args.open:
            notify("保存三维场景", str(error))
        return 1
    finally:
        rclpy.shutdown()
    print(path)
    if args.open:
        notify("三维场景已保存", str(path.parent))
        subprocess.Popen(["xdg-open", str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
