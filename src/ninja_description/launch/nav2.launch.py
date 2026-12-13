from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# nav2 sobre el mapa que va haciendo slam_toolbox
def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    def include(package, launch_file, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
            launch_arguments=args.items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),

        include("ninja_description", "simulation.launch.py", {"use_sim_time": use_sim_time, "rviz": "false"}),
        include("ninja_localization", "slam_toolbox.launch.py", {"use_sim_time": use_sim_time}),
        include("ninja_navigation", "navigation.launch.py", {"use_sim_time": use_sim_time}),

        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("ninja_description"), "rviz", "nav2.rviz"])],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
    ])
