"""Kayar engeli hareket ettiren ROS 2 düğümü (şartname 6.8: 20 cm/s, uçlarda beklemeden git-gel).

Kullanım:  python3 kayar_engel.py <parkour_params.yaml> --ros-args -p use_sim_time:=true
Normalde elle çalıştırılmaz; sim.launch.py parkurla birlikte başlatır.

Her adımda "pano şu an nerede olmalı" değerini (m, yol ortasından) /parkur/kayar_engel/komut
topic'ine yayınlar. Bu topic yalnız simülasyonun iç işidir: GERÇEK ARAÇTA YOKTUR,
takım kodu engelin yerini buradan okumamalı, LiDAR/kamera ile bulmalıdır.
"""
import sys

import rclpy
import yaml
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Float64


def position(distance, travel):
    """Üçgen dalga: ortadan başlar, +travel'a gider, -travel'a döner... distance = toplam alınan yol."""
    phase = (distance + travel) % (4 * travel)
    return phase - travel if phase < 2 * travel else 3 * travel - phase


class KayarEngel(Node):

    def __init__(self, travel, speed):
        super().__init__('kayar_engel')
        self.travel, self.speed = travel, speed
        self.start = None
        self.publisher = self.create_publisher(Float64, '/parkur/kayar_engel/komut', 10)
        self.create_timer(0.02, self.tick)     # use_sim_time ile simülasyon saatine göre 50 Hz

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:                         # simülasyon saati henüz gelmedi
            return
        if self.start is None:
            self.start = now
        self.publisher.publish(
            Float64(data=position(self.speed * (now - self.start), self.travel)))


def main():
    arguments = remove_ros_args(sys.argv)
    with open(arguments[1]) as f:
        cfg = yaml.safe_load(f)['sliding_obstacle']
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(KayarEngel(cfg['travel'], cfg['speed']))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
