from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("ddsm115_mecanum_drive_controller"),
        "config",
        "ddsm115_mecanum_drive.yaml",
    )

    joy_config = os.path.join(
        get_package_share_directory("ddsm115_mecanum_drive_controller"),
        "config",
        "twist_joy.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_config,
            description="Path to the mecanum drive controller parameter file",
        ),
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
            parameters=[LaunchConfiguration("params_file")],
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
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'dev': '/dev/input/js0'}]
        ),
        # Teleopノード（Twist変換とリマップ）
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[joy_config],
            remappings=[('/cmd_vel', '/cmd_vel_joy')] # ここで名前を変更
        ),
    ])
