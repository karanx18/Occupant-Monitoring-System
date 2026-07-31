import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory(
        "occupant_sensor_pipeline"
    )

    parameter_file = os.path.join(
        package_share,
        "config",
        "pipeline_params.yaml",
    )

    return LaunchDescription([
        Node(
            package="occupant_sensor_pipeline",
            executable="live_gemini_camera_publisher",
            name="live_gemini_camera_publisher",
            output="screen",
        ),

        Node(
            package="occupant_sensor_pipeline",
            executable="live_hx711_loadcell_publisher",
            name="live_hx711_loadcell_publisher",
            output="screen",
            parameters=[parameter_file],
        ),

        Node(
            package="occupant_sensor_pipeline",
            executable="sync_node",
            name="sync_node",
            output="screen",
            parameters=[parameter_file],
        ),
    ])