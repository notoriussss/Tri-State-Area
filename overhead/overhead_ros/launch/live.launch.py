"""Launch file for a live run: overhead node plus the Perry simulator, no viewer, no relay."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# Two participants that start in the same instant can race for the same Fast DDS unicast
# ports, and then the robots never match the Perry simulator (seen live on 2026-12-01).
OVERHEAD_START_DELAY_S: float = 4.0


def generate_launch_description() -> LaunchDescription:
    """Generates the launch description for the overhead node and the Perry simulator."""
    launch_dir = os.path.join(
        get_package_share_directory("overhead_ros"),
        "launch",
    )

    video_source_arg = DeclareLaunchArgument(
        "video_source",
        default_value="",
        description="Still image path or HTTP(S) frame URL; empty opens the live camera.",
    )
    use_perry_sim_arg = DeclareLaunchArgument(
        "use_perry_sim",
        default_value="true",
        description="Launch the Perry simulator; set false when the real Perry is present.",
    )

    overhead = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "overhead.launch.py")),
        launch_arguments={
            "video_source": LaunchConfiguration("video_source"),
            "use_viewer": "false",
            "use_relay": "false",
        }.items(),
    )
    perry_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "perry_sim.launch.py")),
        condition=IfCondition(LaunchConfiguration("use_perry_sim")),
    )

    return LaunchDescription(
        [
            video_source_arg,
            use_perry_sim_arg,
            perry_sim,
            TimerAction(
                period=OVERHEAD_START_DELAY_S,
                actions=[overhead],
            ),
        ]
    )
