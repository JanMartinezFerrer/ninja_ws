from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


# nodos de nav2 (el mapa lo da slam_toolbox)
def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration("params_file"),
            param_rewrites={"use_sim_time": use_sim_time, "autostart": autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )
    bt_xml_file = PathJoinSubstitution(
        [FindPackageShare("ninja_navigation"), "behavior_trees", "navigate_to_pose_w_initial_exploration.xml"]
    )

    def nav2_node(package, executable, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            output="screen",
            parameters=[configured_params],
            remappings=list(remappings),
        )

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution(
            [FindPackageShare("ninja_navigation"), "config", "nav2_params.yaml"])),

        nav2_node("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
        nav2_node("nav2_smoother", "smoother_server"),
        nav2_node("nav2_planner", "planner_server"),
        nav2_node("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
        # cmd_vel_nav -> velocity_smoother -> omni_wheel_controller
        nav2_node("nav2_velocity_smoother", "velocity_smoother", [
            ("cmd_vel", "cmd_vel_nav"),
            ("cmd_vel_smoothed", "/omni_wheel_controller/cmd_vel"),
        ]),
        nav2_node("nav2_waypoint_follower", "waypoint_follower"),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[configured_params, {'default_nav_to_pose_bt_xml': bt_xml_file}], #aqui todos los parametros por retocat
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_nav2",
            output="screen",
            parameters=[configured_params],
        ),
    ])
