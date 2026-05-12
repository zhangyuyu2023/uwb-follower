from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    localization_default = (
        get_package_share_directory("uwb_follower_localization")
        + "/config/localization.yaml"
    )
    controller_default = (
        get_package_share_directory("uwb_follower_controller")
        + "/config/controller.yaml"
    )

    localization_arg = DeclareLaunchArgument(
        "localization_params",
        default_value=localization_default,
        description="Path to the UWB localization parameter file.",
    )
    controller_arg = DeclareLaunchArgument(
        "controller_params",
        default_value=controller_default,
        description="Path to the follower controller parameter file.",
    )

    localization_node = Node(
        package="uwb_follower_localization",
        executable="uwb_localization_node",
        name="uwb_localization_node",
        output="screen",
        parameters=[LaunchConfiguration("localization_params")],
    )

    controller_node = Node(
        package="uwb_follower_controller",
        executable="uwb_follower_controller_node",
        name="uwb_follower_controller_node",
        output="screen",
        parameters=[LaunchConfiguration("controller_params")],
    )

    return LaunchDescription(
        [
            localization_arg,
            controller_arg,
            localization_node,
            controller_node,
        ]
    )
