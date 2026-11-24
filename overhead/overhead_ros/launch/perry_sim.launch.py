"""Launch file for the Perry simulator node and its puppeteer web panel."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from overhead_core.constants import (
    PERRY_PANEL_PORT,
    PerrySimMode,
)


def generate_launch_description() -> LaunchDescription:
    """Generates the launch description for perry_sim_node."""
    panel_port_arg = DeclareLaunchArgument(
        "panel_port",
        default_value=str(PERRY_PANEL_PORT),
        description="TCP port for the Perry simulator HTTP control panel (<0 disables it).",
    )

    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value=PerrySimMode.AUTO.value,
        description="Initial simulator mode: 'auto' or 'manual'.",
    )

    perry_sim_node = Node(
        package="overhead_ros",
        executable="perry_sim",
        name="perry_sim_node",
        parameters=[
            {
                "panel_port": ParameterValue(
                    LaunchConfiguration("panel_port"),
                    value_type=int,
                ),
                "mode": ParameterValue(
                    LaunchConfiguration("mode"),
                    value_type=str,
                ),
            },
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            panel_port_arg,
            mode_arg,
            perry_sim_node,
        ]
    )
