#!/usr/bin/env python3
"""Publish the calibrated Gemini RGB optical frame to ROS TF."""

import json
from pathlib import Path

from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from tf2_ros import StaticTransformBroadcaster
import yaml

WORKSPACE = Path(__file__).resolve().parents[1]


def as_tf(node, parent, child, rotation, translation):
    q = Rotation.from_matrix(rotation).as_quat()
    message = TransformStamped()
    message.header.stamp = node.get_clock().now().to_msg()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = map(float, translation)
    message.transform.rotation.x, message.transform.rotation.y, message.transform.rotation.z, message.transform.rotation.w = map(float, q)
    return message


def main():
    config = WORKSPACE / "config"
    result = json.loads((config / "livox-gemini-extrinsics.json").read_text())
    rgb_from_livox = np.asarray(result["T_rgb_from_livox"], dtype=np.float64)
    if result["state"] != "validation_passed" or rgb_from_livox.shape != (4, 4) or not np.isfinite(rgb_from_livox).all():
        raise ValueError("The Livox-to-Gemini transform must be validated and finite.")
    r = rgb_from_livox[:3, :3]
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-6) or abs(np.linalg.det(r) - 1) > 1e-6:
        raise ValueError("The camera extrinsic rotation is invalid.")
    if not np.allclose(rgb_from_livox[3], [0, 0, 0, 1]):
        raise ValueError("The camera extrinsic homogeneous row is invalid.")

    with (config / "fastlio-mid360s.yaml").open() as stream:
        mapping = yaml.safe_load(stream)["/**"]["ros__parameters"]["mapping"]

    rclpy.init()
    node = rclpy.create_node("livox_gemini_extrinsics")
    broadcaster = StaticTransformBroadcaster(node)
    # TF stores the child pose in the parent, so invert the calibrated point transform.
    transforms = [as_tf(node, "livox_frame", "gemini_rgb_optical_frame", r.T, -r.T @ rgb_from_livox[:3, 3])]
    if not mapping["extrinsic_est_en"]:
        transforms.append(as_tf(node, "body", "livox_frame",
                                np.asarray(mapping["extrinsic_R"]).reshape(3, 3),
                                np.asarray(mapping["extrinsic_T"])))
    broadcaster.sendTransform(transforms)
    node.get_logger().info("Published the calibrated Livox/Gemini RGB transform.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
