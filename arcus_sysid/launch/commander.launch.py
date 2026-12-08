import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("arcus_sysid"), "config", "commander.yaml")

    arguments = [
        DeclareLaunchArgument(
            "profile", description="Profile name (from share/arcus_sysid/profiles) or path to a YAML file"
        ),
        DeclareLaunchArgument("max_speed", default_value="3.0", description="Hard speed limit (m/s)"),
        DeclareLaunchArgument("surface", default_value="unknown-surface", description="Surface label in the bag name"),
        DeclareLaunchArgument("variant", default_value="default", description="Variant label in the bag name"),
        DeclareLaunchArgument("note", default_value="", description="Free text stored in sysid_run.yaml"),
        DeclareLaunchArgument("record", default_value="true", description="Record a bag of the run"),
        DeclareLaunchArgument("storage", default_value="mcap", description="rosbag2 storage: mcap or sqlite3"),
    ]

    node = Node(
        package="arcus_sysid",
        executable="sysid_commander",
        name="sysid_commander",
        parameters=[
            params,
            {
                "profile": LaunchConfiguration("profile"),
                "max_speed": ParameterValue(LaunchConfiguration("max_speed"), value_type=float),
                "surface": LaunchConfiguration("surface"),
                "variant": LaunchConfiguration("variant"),
                "note": ParameterValue(LaunchConfiguration("note"), value_type=str),
                "record": ParameterValue(LaunchConfiguration("record"), value_type=bool),
                "storage": LaunchConfiguration("storage"),
            },
        ],
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription([*arguments, node])
