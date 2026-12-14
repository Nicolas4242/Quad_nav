"""Surveiller /imu/data : chute, choc, déviation de trajectoire et blocage.

Le nœud lit les mesures publiées par serial_bridge et suit /command pour savoir
si le robot est censé marcher. Il n'ouvre aucun port série. Les événements sont
écrits dans le journal et publiés sur /robot/events (std_msgs/String).
"""

from dataclasses import fields

import rclpy
from quadruped_control.robot_config import settings
from quadruped_control.remote import REMOTE
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from quadruped_behaviors.imu_logic import ImuEventDetector, ImuThresholds

WALK_COMMANDS = {'start', 'back', *REMOTE}
HALT_COMMANDS = {'stand', 'stop', 'quit'}


class ImuMonitor(Node):
    """Relier les mesures ROS au détecteur d'événements."""

    def __init__(self):
        super().__init__('imu_monitor')
        self.cfg = settings(self, 'imu_monitor')
        values = {f.name: getattr(self.cfg, f.name) for f in fields(ImuThresholds)}
        self.detector = ImuEventDetector(ImuThresholds(**values))
        self.event_publisher = self.create_publisher(String, self.cfg.topics.events, self.cfg.event_depth)
        self.command_publisher = self.create_publisher(String, self.cfg.topics.command, self.cfg.command_depth)
        self.create_subscription(Imu, self.cfg.topics.imu, self.imu_callback, self.cfg.imu_depth)
        self.create_subscription(String, self.cfg.topics.command, self.command_callback, self.cfg.command_depth)
        self.get_logger().info(
            'Surveillance IMU active : chute, choc, déviation, blocage. '
            f'Axes : haut={values["up_axis"]}, avant={values["forward_axis"]}.')

    def command_callback(self, msg):
        """Suivre les commandes de marche, qu'elles viennent du clavier ou d'un nœud."""
        command = msg.data.strip().lower()
        if command in WALK_COMMANDS:
            self.detector.set_walking(True)
            self.get_logger().info('Marche commandée : cap remis à zéro.')
        elif command in HALT_COMMANDS:
            if self.detector.walking:
                self.get_logger().info(
                    f'Fin de marche : rotation cumulée {self.detector.heading_deg:+.1f}°.')
            self.detector.set_walking(False)

    def imu_callback(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        acc = msg.linear_acceleration
        gyro = msg.angular_velocity
        events = self.detector.update(t, (acc.x, acc.y, acc.z), (gyro.x, gyro.y, gyro.z))
        for event in events:
            self.report(event)

    def report(self, event):
        text = event.to_text()
        self.get_logger().warning(f'Événement IMU : {text}')
        self.event_publisher.publish(String(data=text))
        if event.kind == 'FALL' and self.cfg.stop_on_fall:
            self.send_command('stop', 'chute détectée')
        elif event.kind == 'IMPACT' and self.cfg.stand_on_impact and self.detector.walking:
            self.send_command('stand', 'choc détecté')
        elif event.kind == 'STUCK' and self.cfg.stand_on_stuck and self.detector.walking:
            self.send_command('stand', 'robot bloqué')

    def send_command(self, command, reason):
        self.command_publisher.publish(String(data=command))
        self.get_logger().warning(f'Commande "{command}" envoyée : {reason}.')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ImuMonitor()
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
