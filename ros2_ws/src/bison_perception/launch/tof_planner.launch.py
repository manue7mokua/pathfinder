from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="bison_perception",
                executable="tof_planner_node",
                name="tof_planner_node",
                output="screen",
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[
                    {"port": 8765},
                    {"address": "0.0.0.0"},
                    {"send_buffer_limit": 10_000_000},
                ],
            ),
        ]
    )

