from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# robot real: equivalente a ninja_description/simulation.launch.py
def generate_launch_description():
    description = FindPackageShare("ninja_description")

    urdf_path = PathJoinSubstitution([description, "urdf", "ninja.urdf.xacro"])
    rviz_path = PathJoinSubstitution([description, "rviz", "ninja.rviz"])
    controllers_path = PathJoinSubstitution([description, "config", "controllers.yaml"])
    realsense_path = PathJoinSubstitution([FindPackageShare("ninja_bringup"), "config", "realsense.yaml"])

    def include(package, launch_file, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
            launch_arguments=args.items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument("use_mock", default_value="false"),   # true: sin robot (mock_components, sin imu)
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(
                Command(["xacro ", urdf_path, " use_sim:=false use_mock:=", LaunchConfiguration("use_mock")]),
                value_type=str)}],
        ),

        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[controllers_path],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "omni_wheel_controller", "imu_sensor_broadcaster",
                       "--param-file", controllers_path],
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_mock")),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "omni_wheel_controller", "--param-file", controllers_path],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_mock")),
        ),

        # forwarding=False: rs_launch avisa de cualquier argumento que no sea suyo
        GroupAction(
            forwarding=False,
            condition=IfCondition(LaunchConfiguration("camera")),
            actions=[include("realsense2_camera", "rs_launch.py", {"config_file": realsense_path})],
        ),

        include("ninja_localization", "ekf.launch.py", {"use_sim_time": "false"}),
        include("ninja_localization", "depth_to_scan.launch.py", {"use_sim_time": "false"}),

        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_path, "-f", "odom"],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
