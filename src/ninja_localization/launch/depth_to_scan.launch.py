from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),

        Node(
            package="depthimage_to_laserscan",
            executable="depthimage_to_laserscan_node",
            name="depthimage_to_laserscan",
            output="screen",
            parameters=[
                PathJoinSubstitution([FindPackageShare("ninja_localization"), "config", "depth_to_scan.yaml"]),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
            remappings=[
                ("depth", "/camera/camera/depth/image_rect_raw"),
                ("depth_camera_info", "/camera/camera/depth/camera_info"),
                ("scan", "/scan"),
            ],
        ),
    ])
