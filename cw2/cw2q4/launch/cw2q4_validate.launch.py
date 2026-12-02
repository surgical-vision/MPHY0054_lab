#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='cw2q4',
                executable='cw2q4_validate.py',
                output='screen',
            )
        ]
    )
