"""Simülasyonu başlatır: Gazebo'yu ika_world.sdf dünyasıyla açar.

Kullanım:  ros2 launch ika_sim sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # Paketlerin install/share altındaki yerini ROS'a sorarak buluyoruz (yol gömmüyoruz).
    ika_sim_dir = get_package_share_directory('ika_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    world = os.path.join(ika_sim_dir, 'worlds', 'ika_world.sdf')

    # ros_gz_sim'in hazır launch dosyasını çağırıyoruz; `gz sim -r <dünya>` komutunu çalıştırır.
    # -r = simülasyonu duraklatmadan hemen başlat.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items(),
    )

    return LaunchDescription([gz_sim])
