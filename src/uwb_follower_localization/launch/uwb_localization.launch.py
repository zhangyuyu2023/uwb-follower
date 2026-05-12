from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = (
        get_package_share_directory("uwb_follower_localization")
        + "/config/localization.yaml"
    )

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Path to the localization parameter file.",
    )

    localization_node = Node(
        package="uwb_follower_localization",
        executable="uwb_localization_node",
        name="uwb_localization_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([params_arg, localization_node])
