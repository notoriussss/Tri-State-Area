"""Launch file for a live run: overhead node plus the Perry simulator, no viewer, no relay."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
)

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
        description="Launch the Perry simulator; ignored when perry_url is set.",
    )
    perry_url_arg = DeclareLaunchArgument(
        "perry_url",
        default_value="",
        description="Base URL of the real Perry web panel; enables the Perry ROS 2 bridge.",
    )
    perry_bridge_script_arg = DeclareLaunchArgument(
        "perry_bridge_script",
        default_value="",
        description="Path to the Perry ROS 2 bridge wrapper script.",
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
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("use_perry_sim"),
                    "'.lower() in ('true', '1') and '",
                    LaunchConfiguration("perry_url"),
                    "' == ''",
                ]
            )
        ),
    )
    perry_bridge = ExecuteProcess(
        cmd=[
            "python3",
            LaunchConfiguration("perry_bridge_script"),
        ],
        additional_env={
            "PERRY_API": LaunchConfiguration("perry_url"),
        },
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("perry_url"),
                    "' != ''",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            video_source_arg,
            use_perry_sim_arg,
            perry_url_arg,
            perry_bridge_script_arg,
            perry_sim,
            perry_bridge,
            TimerAction(
                period=OVERHEAD_START_DELAY_S,
                actions=[overhead],
            ),
        ]
    )
