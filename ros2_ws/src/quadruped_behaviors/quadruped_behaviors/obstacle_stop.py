"""Arrêter la marche quand un obstacle est trop proche du LiDAR.

Le nœud lit /scan (pilote LiDAR) et /command. Pendant la marche, si un point de
la zone avant est plus proche que STOP_DISTANCE_M sur CONSECUTIVE_SCANS relevés
consécutifs, il publie 'stand' sur /command ; serial_bridge le transmet à
l'Arduino comme une commande tapée dans command_emit.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from quadruped_behaviors.obstacle_logic import ObstacleGuard, closest_in_sector, wrap_angle

# ===================== Réglages =====================
STOP_DISTANCE_M = 1.0        # Distance d'arrêt (m) : à modifier ici.
FRONT_HALF_ANGLE_DEG = 45.0  # Demi-largeur de la zone surveillée (180 = tout autour).
FORWARD_ANGLE_DEG = 0.0      # Angle du LiDAR qui pointe vers l'avant du robot.
MIN_VALID_RANGE_M = 0.15     # Plus près : supposé être le robot lui-même, ignoré.
CONSECUTIVE_SCANS = 2        # Relevés successifs requis avant l'arrêt (anti-bruit).
# ====================================================

WALK_COMMANDS = {'start'}
HALT_COMMANDS = {'stand', 'stop', 'quit'}


class ObstacleStop(Node):
    """Envoyer 'stand' si un obstacle entre dans la zone d'arrêt pendant la marche."""

    def __init__(self):
        super().__init__('obstacle_stop')
        # Les constantes ci-dessus servent de valeurs par défaut aux paramètres ROS.
        self.declare_parameter('stop_distance', float(STOP_DISTANCE_M))
        self.declare_parameter('front_half_angle_deg', float(FRONT_HALF_ANGLE_DEG))
        self.declare_parameter('forward_angle_deg', float(FORWARD_ANGLE_DEG))
        self.declare_parameter('min_valid_range', float(MIN_VALID_RANGE_M))
        self.declare_parameter('consecutive_scans', int(CONSECUTIVE_SCANS))
        stop_distance = self.get_parameter('stop_distance').value
        self.half_width = math.radians(self.get_parameter('front_half_angle_deg').value)
        self.forward_angle = math.radians(self.get_parameter('forward_angle_deg').value)
        self.min_valid_range = self.get_parameter('min_valid_range').value
        self.guard = ObstacleGuard(stop_distance, self.get_parameter('consecutive_scans').value)
        self.walking = False

        self.command_publisher = self.create_publisher(String, 'command', 10)
        self.distance_publisher = self.create_publisher(Float32, 'obstacle/distance', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos)
        self.create_subscription(String, 'command', self.command_callback, 10)
        self.get_logger().info(
            f'Arrêt automatique à {stop_distance:.2f} m, zone ±'
            f'{math.degrees(self.half_width):.0f}° autour de '
            f'{math.degrees(self.forward_angle):.0f}°.')

    def command_callback(self, msg):
        command = msg.data.strip().lower()
        if command in WALK_COMMANDS:
            self.walking = True
        elif command in HALT_COMMANDS:
            self.walking = False

    def scan_callback(self, msg):
        closest = closest_in_sector(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            msg.range_max, self.forward_angle, self.half_width, self.min_valid_range)
        distance = closest[0] if closest else None
        self.distance_publisher.publish(
            Float32(data=float(distance) if distance is not None else math.nan))
        if not self.guard.update(distance, self.walking):
            return
        self.walking = False
        self.command_publisher.publish(String(data='stand'))
        angle = math.degrees(wrap_angle(closest[1] - self.forward_angle))
        self.get_logger().warning(
            f'Obstacle à {distance:.2f} m ({angle:+.0f}° de l\'avant) : '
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
