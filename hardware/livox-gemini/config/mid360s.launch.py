from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).resolve().parent
    return LaunchDescription([
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_lidar_publisher",
            output="screen",
            parameters=[{
                "xfer_format": 1,
                "multi_topic": 0,
                "data_src": 0,
                "publish_freq": 30.0,
                "output_data_type": 0,
                "frame_id": "livox_frame",
                "user_config_path": str(config / "mid360s.json"),
            }],
        ),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            output="screen",
            parameters=[str(config / "fastlio-mid360s.yaml")],
        ),
    ])
