from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


#lanza slam_toolbox
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("slam_params_file", default_value=PathJoinSubstitution(
            [FindPackageShare("ninja_localization"), "config", "slam_toolbox.yaml"])),

        Node(
            package="slam_toolbox",
            executable="sync_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[LaunchConfiguration("slam_params_file"),
                        {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),
        Node( #ahora se lanza con lifecycle_manager por si falla el arranque (antes pasaba)
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_slam",
            output="screen",
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": True,
                "node_names": ["slam_toolbox"],
                "bond_timeout": 0.0,
            }],
        ),
    ])
