"""Simülasyonu başlatır: Gazebo + ROS<->Gazebo köprüsü.

Kullanım:
  ros2 launch ika_sim sim.launch.py                    # pencereli, hemen çalışır
  ros2 launch ika_sim sim.launch.py gz_flags:="-s -r"  # pencere yok (sadece sunucu), testler için
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Paketlerin install/share altındaki yerini ROS'a sorarak buluyoruz (yol gömmüyoruz).
    ika_sim_dir = get_package_share_directory('ika_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    world = os.path.join(ika_sim_dir, 'worlds', 'ika_world.sdf')
    bridge_config = os.path.join(ika_sim_dir, 'config', 'ros_gz_bridge.yaml')

    # Launch argümanı: komut satırından değiştirilebilen ayar (gz_flags:=...).
    # -r = simülasyonu duraklatmadan başlat, -s = sadece sunucu (pencere açma).
    gz_flags = DeclareLaunchArgument(
        'gz_flags', default_value='-r',
        description='gz sim bayrakları (örn. "-r" ya da penceresiz için "-s -r")')

    # ros_gz_sim'in hazır launch dosyasını çağırıyoruz; `gz sim <bayraklar> <dünya>` çalıştırır.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [LaunchConfiguration('gz_flags'), ' ', world]}.items(),
    )

    # Köprü: hangi topic'lerin Gazebo<->ROS arasında geçeceği config/ros_gz_bridge.yaml'da.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    return LaunchDescription([gz_flags, gz_sim, bridge])
