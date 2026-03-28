import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory("ddsm115_mecanum_drive_controller")
    nav2_config = os.path.join(package_share, "config", "nav2_amcl.yaml")
    mecanum_config = os.path.join(package_share, "config", "ddsm115_mecanum_drive.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    map_yaml = LaunchConfiguration("map")
    nav2_params = LaunchConfiguration("nav2_params_file")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_params,
            param_rewrites={"autostart": autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Absolute path to the saved map yaml"),
        DeclareLaunchArgument("nav2_params_file", default_value=nav2_config),
        DeclareLaunchArgument("mecanum_params_file", default_value=mecanum_config),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("laser_frame_id", default_value="laser"),
        DeclareLaunchArgument("laser_x", default_value="0.0"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.0"),
        DeclareLaunchArgument("laser_roll", default_value="0.0"),
        DeclareLaunchArgument("laser_pitch", default_value="0.0"),
        DeclareLaunchArgument("laser_yaw", default_value="3.14159"),
        Node(
            package="ddsm115_mecanum_drive_controller",
            executable="ddsm115_mecanum_drive_node",
            name="ddsm115_mecanum_drive_node",
            output="screen",
            parameters=[LaunchConfiguration("mecanum_params_file")],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_laser_tf",
            output="screen",
            arguments=[
                "--x", LaunchConfiguration("laser_x"),
                "--y", LaunchConfiguration("laser_y"),
                "--z", LaunchConfiguration("laser_z"),
                "--roll", LaunchConfiguration("laser_roll"),
                "--pitch", LaunchConfiguration("laser_pitch"),
                "--yaw", LaunchConfiguration("laser_yaw"),
                "--frame-id", "base_link",
                "--child-frame-id", LaunchConfiguration("laser_frame_id"),
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[configured_params, {"yaml_filename": map_yaml}],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            arguments=["--ros-args", "--log-level", "info"],
            parameters=[{"autostart": autostart}, {"node_names": ["map_server", "amcl"]}],
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", "info"],
            remappings=remappings,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            arguments=["--ros-args", "--log-level", "info"],
            parameters=[{
                "autostart": autostart,
                "node_names": [
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "velocity_smoother",
                    "collision_monitor",
                    "bt_navigator",
                    "waypoint_follower",
                ],
            }],
        ),
    ])
