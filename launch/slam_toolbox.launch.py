from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_share = get_package_share_directory("ddsm115_mecanum_drive_controller")
    slam_config = os.path.join(package_share, "config", "slam_toolbox.yaml")
    mecanum_config = os.path.join(package_share, "config", "ddsm115_mecanum_drive.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("slam_params_file", default_value=slam_config),
        DeclareLaunchArgument("mecanum_params_file", default_value=mecanum_config),
        DeclareLaunchArgument("laser_frame_id", default_value="laser"),
        DeclareLaunchArgument("laser_x", default_value="0.0"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.0"),
        DeclareLaunchArgument("laser_roll", default_value="0.0"),
        DeclareLaunchArgument("laser_pitch", default_value="0.0"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0"),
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
            package="slam_toolbox",
            executable="sync_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[LaunchConfiguration("slam_params_file")],
        ),
    ])
