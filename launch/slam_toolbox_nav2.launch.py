from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription # ← 追加
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource # ← 追加
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    package_share = get_package_share_directory("ddsm115_mecanum_drive_controller")
    slam_config = os.path.join(package_share, "config", "slam_toolbox.yaml")
    mecanum_config = os.path.join(package_share, "config", "ddsm115_mecanum_drive.yaml")
    nav2_config = os.path.join(package_share, "config", "nav2_amcl.yaml")

    # 公式slam_toolboxのLaunchファイルへのパスを取得（追加）
    slam_toolbox_share = get_package_share_directory("slam_toolbox")
    slam_launch_file = os.path.join(slam_toolbox_share, "launch", "online_async_launch.py")

    #nav2のLaunchファイルへのパスを取得（追加）
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    nav2_lanunch_file = os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("slam_params_file", default_value=slam_config),
        DeclareLaunchArgument("mecanum_params_file", default_value=mecanum_config),
        DeclareLaunchArgument("nav2_config", default_value=nav2_config),
        DeclareLaunchArgument("laser_frame_id", default_value="laser"),
        DeclareLaunchArgument("laser_x", default_value="0.0"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.0"),
        DeclareLaunchArgument("laser_roll", default_value="0.0"),
        DeclareLaunchArgument("laser_pitch", default_value="0.0"),
        DeclareLaunchArgument("laser_yaw", default_value="3.14159"),
        
        # 1. メカナムのノード（そのまま）
        Node(
            package="ddsm115_mecanum_drive_controller",
            executable="ddsm115_mecanum_drive_node",
            name="ddsm115_mecanum_drive_node",
            output="screen",
            parameters=[LaunchConfiguration("mecanum_params_file")],
        ),
        
        # 2. 静的TFのノード（そのまま）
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
        
        # 3. SLAM Toolbox（NodeからIncludeに置き換え！）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_file),
            launch_arguments={
                'slam_params_file': LaunchConfiguration("slam_params_file"),
                'use_sim_time': 'false'
            }.items(),
        ),

        # 4. Nav2のLaunchファイルをInclude（追加）amclやmap_serverは含まれない
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_lanunch_file),
            launch_arguments={
                'params_file': LaunchConfiguration("nav2_config"),
                'use_sim_time': 'false'
            }.items(),
        ),
    ])