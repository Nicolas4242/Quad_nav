"""Arrêter la marche quand un obstacle est trop proche du LiDAR.

Le nœud lit /scan (pilote LiDAR) et /command. Pendant la marche, si un point de
la zone dans le sens de marche est plus proche que stop_distance sur consecutive_scans relevés
consécutifs, il publie 'stand' sur /command ; serial_bridge le transmet à
l'Arduino comme une commande tapée dans command_emit.
"""

import math

import rclpy
from quadruped_control.robot_config import settings
from quadruped_control.remote import REVERSE, REMOTE
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from quadruped_behaviors.obstacle_logic import ObstacleGuard, closest_in_sector, wrap_angle

WALK_COMMANDS = {'start', 'back', *REMOTE}
HALT_COMMANDS = {'stand', 'stop', 'quit'}


class ObstacleStop(Node):
    """Envoyer 'stand' si un obstacle entre dans la zone d'arrêt pendant la marche."""

    def __init__(self):
        super().__init__('obstacle_stop')
        self.cfg = settings(self, 'obstacle_stop')
        stop_distance = self.cfg.stop_distance
        self.half_width = math.radians(self.cfg.front_half_angle_deg)
        self.forward_angle = math.radians(self.cfg.forward_angle_deg)
        self.sector = self.forward_angle
        self.min_valid_range = self.cfg.min_valid_range
        self.guard = ObstacleGuard(stop_distance, self.cfg.consecutive_scans)
        self.walking = False

        self.command_publisher = self.create_publisher(String, self.cfg.topics.command, self.cfg.command_depth)
        self.distance_publisher = self.create_publisher(Float32, self.cfg.topics.distance, self.cfg.distance_depth)
        qos = QoSProfile(depth=self.cfg.scan_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, self.cfg.topics.scan, self.scan_callback, qos)
        self.create_subscription(String, self.cfg.topics.command, self.command_callback, self.cfg.command_depth)
        self.get_logger().info(
            f'Arrêt automatique à {stop_distance:.2f} m, zone ±'
            f'{math.degrees(self.half_width):.0f}° autour de '
            f'{math.degrees(self.forward_angle):.0f}°.')

    def command_callback(self, msg):
        command = msg.data.strip().lower()
        if command in WALK_COMMANDS:
            sector = self.forward_angle + (math.pi if command in ('back', *REVERSE) else 0.0)
            if sector != self.sector:
                self.guard.reset()
                self.sector = sector
            self.walking = True
        elif command in HALT_COMMANDS:
            self.walking = False

    def scan_callback(self, msg):
        closest = closest_in_sector(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            msg.range_max, self.sector, self.half_width, self.min_valid_range)
        distance = closest[0] if closest else None
        self.distance_publisher.publish(
            Float32(data=float(distance) if distance is not None else math.nan))
        if not self.guard.update(distance, self.walking):
            return
        self.walking = False
        self.command_publisher.publish(String(data='stand'))
        angle = math.degrees(wrap_angle(closest[1] - self.sector))
        self.get_logger().warning(
            f'Obstacle à {distance:.2f} m ({angle:+.0f}° du sens de marche) : '
            'commande "stand" envoyée.')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ObstacleStop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
