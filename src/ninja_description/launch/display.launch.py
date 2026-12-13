from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("ninja_description")

    urdf_path = PathJoinSubstitution([pkg, "urdf", "ninja.urdf.xacro"])
    rviz_path = PathJoinSubstitution([pkg, "rviz", "ninja.rviz"])

    return LaunchDescription([
        DeclareLaunchArgument("urdf", default_value=urdf_path),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(
                Command(["xacro ", LaunchConfiguration("urdf"), " use_sim:=false"]), value_type=str)}],
        ),

        # sin ros2_control: /joint_states de las ruedas
        Node(package="joint_state_publisher", executable="joint_state_publisher"),

        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_path]),
    ])
