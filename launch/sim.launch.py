"""Simülasyonu başlatır: Gazebo + ROS<->Gazebo köprüsü + RViz2.

Kullanım:
  ros2 launch ika_sim sim.launch.py                    # Gazebo penceresi + RViz2
  ros2 launch ika_sim sim.launch.py rviz:=false        # RViz2 olmadan
  ros2 launch ika_sim sim.launch.py gz_flags:="-s -r"  # Gazebo penceresiz (sadece sunucu), testler için
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Paketlerin install/share altındaki yerini ROS'a sorarak buluyoruz (yol gömmüyoruz).
    ika_sim_dir = get_package_share_directory('ika_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    world = os.path.join(ika_sim_dir, 'worlds', 'ika_world.sdf')
    bridge_config = os.path.join(ika_sim_dir, 'config', 'ros_gz_bridge.yaml')
    rviz_config = os.path.join(ika_sim_dir, 'config', 'ika.rviz')

    # Launch argümanları: komut satırından değiştirilebilen ayarlar (isim:=değer).
    # gz_flags: -r = simülasyonu duraklatmadan başlat, -s = sadece sunucu (pencere açma).
    gz_flags = DeclareLaunchArgument(
        'gz_flags', default_value='-r',
        description='gz sim bayrakları (örn. "-r" ya da penceresiz için "-s -r")')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='RViz2 açılsın mı (true/false)')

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

    # RViz2: aracı ve TF'yi gösterir. use_sim_time=True: RViz saati bilgisayar saatinden değil,
    # Gazebo'nun yayınladığı /clock'tan alır. Aksi halde TF damgalarıyla saat uyuşmaz ve
    # RViz mesajları "çok eski/yeni" diye atar.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([gz_flags, rviz_arg, gz_sim, bridge, rviz])
