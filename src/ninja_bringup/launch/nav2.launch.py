from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# nav2 sobre el mapa que va haciendo slam_toolbox
def generate_launch_description():
    def include(package, launch_file, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
            launch_arguments=args.items(),
        )

    return LaunchDescription([
        include("ninja_bringup", "bringup.launch.py", {"rviz": "false"}),
        include("ninja_localization", "slam_toolbox.launch.py", {"use_sim_time": "false"}),
        include("ninja_navigation", "navigation.launch.py", {"use_sim_time": "false"}),

        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("ninja_description"), "rviz", "nav2.rviz"])],
        ),
    ])
