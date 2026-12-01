"""Simülasyonu başlatır: Gazebo + araç + ROS<->Gazebo köprüsü + RViz2.

Kullanım:
  ros2 launch ika_sim sim.launch.py                    # parkur + Gazebo penceresi + RViz2
  ros2 launch ika_sim sim.launch.py parkur:=false      # boş dünya + test bloğu
  ros2 launch ika_sim sim.launch.py rviz:=false        # RViz2 olmadan
  ros2 launch ika_sim sim.launch.py gz_flags:="-s -r"  # Gazebo penceresiz (sadece sunucu), testler için
"""
import os
import subprocess
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Paketlerin install/share altındaki yerini ROS'a sorarak buluyoruz (yol gömmüyoruz).
    ika_sim_dir = get_package_share_directory('ika_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    world = os.path.join(ika_sim_dir, 'worlds', 'ika_world.sdf')
    xacro_file = os.path.join(ika_sim_dir, 'urdf', 'ika.urdf.xacro')
    params_file = os.path.join(ika_sim_dir, 'config', 'vehicle_params.yaml')
    bridge_config = os.path.join(ika_sim_dir, 'config', 'ros_gz_bridge.yaml')
    rviz_config = os.path.join(ika_sim_dir, 'config', 'ika.rviz')

    # Aracı yere değdirmeden hemen üstte doğurmak için tekerlek yarıçapını parametre dosyasından okuyoruz.
    with open(params_file) as f:
        params = yaml.safe_load(f)
    spawn_z = params['wheel']['radius'] + 0.02

    # Launch argümanları: komut satırından değiştirilebilen ayarlar (isim:=değer).
    # gz_flags: -r = simülasyonu duraklatmadan başlat, -s = sadece sunucu (pencere açma).
    gz_flags = DeclareLaunchArgument(
        'gz_flags', default_value='-r',
        description='gz sim bayrakları (örn. "-r" ya da penceresiz için "-s -r")')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='RViz2 açılsın mı (true/false)')

    parkur_arg = DeclareLaunchArgument(
        'parkur', default_value='true',
        description='true: yarışma parkuru, false: boş dünya + test bloğu')

    # parkur:=true ise önce parkur dünyasını üretip geçici bir dosyaya yazıyoruz, sonra Gazebo'yu açıyoruz.
    # OpaqueFunction: launch argümanlarının değeri belli olduktan SONRA çalışan Python parçası.
    def start_gazebo(context):
        world_file = world
        extra = []
        if LaunchConfiguration('parkur').perform(context).lower() == 'true':
            parkour_params = os.path.join(ika_sim_dir, 'config', 'parkour_params.yaml')
            world_file = os.path.join(tempfile.mkdtemp(prefix='ika_parkur_'), 'ika_parkur.sdf')
            subprocess.run(
                [sys.executable, os.path.join(ika_sim_dir, 'scripts', 'parkour_generator.py'),
                 parkour_params, world, world_file],
                check=True)
            # Kayar engeli gidip getiren küçük düğüm.
            extra.append(ExecuteProcess(
                cmd=[sys.executable, os.path.join(ika_sim_dir, 'scripts', 'kayar_engel.py'),
                     parkour_params, '--ros-args', '-p', 'use_sim_time:=true'],
                output='screen'))
        # ros_gz_sim'in hazır launch dosyasını çağırıyoruz; `gz sim <bayraklar> <dünya>` çalıştırır.
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [LaunchConfiguration('gz_flags'), ' ', world_file]}.items(),
        )] + extra

    gz_sim = OpaqueFunction(function=start_gazebo)

    # xacro programını çalıştırıp URDF metnini üretir (ölçüler vehicle_params.yaml'dan gelir).
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' params_file:=', params_file]),
        value_type=str)

    # robot_state_publisher: URDF'i /robot_description topic'inde yayınlar ve /joint_states'i
    # okuyup tekerlek/direksiyon TF'lerini (/tf) üretir.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # Spawn: /robot_description'daki modeli çalışan Gazebo dünyasına ekler.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'ika_rover', '-z', str(spawn_z)],
        output='screen',
    )

    # Köprü: hangi topic'lerin Gazebo<->ROS arasında geçeceği config/ros_gz_bridge.yaml'da.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    # RViz2: use_sim_time=True: RViz saati bilgisayar saatinden değil, Gazebo'nun /clock'undan alır.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        gz_flags, rviz_arg, parkur_arg, gz_sim, robot_state_publisher, spawn, bridge, rviz])
