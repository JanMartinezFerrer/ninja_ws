from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


#lanza solo el ekf y su lifecycle
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),

        # nodo lifecycle: autostart lo configura y lo activa
        LifecycleNode(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            namespace="",
            output="screen",
            autostart=True,
            parameters=[
                PathJoinSubstitution([FindPackageShare("ninja_localization"), "config", "ekf.yaml"]),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
    ])
