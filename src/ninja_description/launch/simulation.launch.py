from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ros_gz_bridge.actions import RosGzBridge


def generate_launch_description():
    pkg = FindPackageShare("ninja_description")
    use_sim_time = LaunchConfiguration("use_sim_time")

    urdf_path = PathJoinSubstitution([pkg, "urdf", "ninja.urdf.xacro"])
    world_path = PathJoinSubstitution([pkg, "world", "F2_office_f30x20_r08_d1.sdf"])
    rviz_path = PathJoinSubstitution([pkg, "rviz", "ninja.rviz"])
    bridge_path = PathJoinSubstitution([pkg, "config", "ros2_gz_bridge.yaml"])
    controllers_path = PathJoinSubstitution([pkg, "config", "controllers.yaml"])

    def include(package, launch_file, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
            launch_arguments=args.items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("urdf", default_value=urdf_path),
        DeclareLaunchArgument("world", default_value=world_path),
        DeclareLaunchArgument("rviz", default_value="true"),

        # gazebo busca "package://<paquete>/..." dentro de GZ_SIM_RESOURCE_PATH (mallas del ninja y de la d415)
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            [EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
             ":", PathJoinSubstitution([pkg, ".."]),
             ":", PathJoinSubstitution([FindPackageShare("realsense2_description"), ".."])], #aqui esta la mesh
        ),

        include("ros_gz_sim", "gz_sim.launch.py", {"gz_args": ["-r ", LaunchConfiguration("world")]}),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": ParameterValue(
                    Command(["xacro ", LaunchConfiguration("urdf"), " use_sim:=true"]), value_type=str),
                "use_sim_time": use_sim_time,
            }],
        ),

        # "world" ha de coincidir con <world name> del sdf; posición = spawn S1 del mundo, escalado como el sdf
        include("ros_gz_sim", "gz_spawn_model.launch.py", {
            "world": "f2_office_f30x20_r08_d1",
            "topic": "/robot_description",
            "entity_name": "ninja",
            "x": "4.4111",
            "y": "0.9667",
            "z": "0.05",
            "Y": "1.5708",
        }),

        RosGzBridge(
            bridge_name="ros_gz_bridge",
            config_file=bridge_path,
            container_name="ros_gz_container",
            create_own_container=True,
            use_composition=True,
        ),

        # el controller_manager lo arranca gz_ros2_control dentro de gazebo
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "omni_wheel_controller", "imu_sensor_broadcaster",
                       "--param-file", controllers_path, "--controller-manager-timeout", "60"],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),

        include("ninja_localization", "ekf.launch.py", {"use_sim_time": use_sim_time}),
        include("ninja_localization", "depth_to_scan.launch.py", {"use_sim_time": use_sim_time}),

        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_path, "-f", "odom"],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
