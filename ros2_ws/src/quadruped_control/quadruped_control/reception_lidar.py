"""Afficher le dernier scan LiDAR dans le navigateur, sans bureau sur le Pi."""

import math

import matplotlib
import matplotlib.pyplot as plt
import rclpy
from quadruped_control.robot_config import settings
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tornado.ioloop import IOLoop, PeriodicCallback


class LidarSubscriber(Node):
    """Recevoir /scan et remplacer les points du graphique à chaque relevé."""

    def __init__(self):
        super().__init__('lidar_subscriber')
        self.cfg = settings(self, 'lidar_subscriber')
        matplotlib.rcParams.update({
            'webagg.address': self.cfg.bind_address,
            'webagg.port': self.cfg.port,
            'webagg.port_retries': 1,
            'webagg.open_in_browser': False,
        })
        self.figure, self.axes = plt.subplots(figsize=(7, 7))
        self.points, = self.axes.plot([], [], '.', markersize=self.cfg.point_size)
        self.axes.plot(0, 0, 'r+', markersize=12, label='LiDAR')
        self.axes.set(
            xlim=(-self.cfg.view_range_m, self.cfg.view_range_m), ylim=(-self.cfg.view_range_m, self.cfg.view_range_m),
            xlabel='x du LiDAR (m)', ylabel='y du LiDAR (m)',
            title='En attente de /scan', aspect='equal',
        )
        self.axes.grid(True)
        self.axes.legend(loc='upper right')
        self.figure.tight_layout()

        # Une seule mesure en attente : les anciens scans ne s'accumulent pas.
        qos = QoSProfile(depth=self.cfg.scan_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            LaserScan, self.cfg.topics.scan, self.scan_callback, qos)

    def scan_callback(self, msg):
        """Convertir les distances et angles en coordonnées dans le repère LiDAR."""
        x, y = [], []
        for i, distance in enumerate(msg.ranges):
            if math.isfinite(distance) and msg.range_min <= distance <= msg.range_max:
                angle = msg.angle_min + i * msg.angle_increment
                x.append(distance * math.cos(angle))
                y.append(distance * math.sin(angle))

        # set_data remplace le relevé précédent, même si aucun point n'est valide.
        self.points.set_data(x, y)
        self.axes.set_title(
            f'Dernier relevé : {len(x)} points valides — {msg.header.frame_id}')
        self.figure.canvas.draw_idle()


def main(args=None):
    """Laisser WebAgg gérer le navigateur et traiter ROS sans attente bloquante."""
    matplotlib.use('WebAgg')
    rclpy.init(args=args)
    node = None
    timer = None
    try:
        node = LidarSubscriber()

        def update():
            if not rclpy.ok():
                IOLoop.current().stop()
                return
            try:
                rclpy.spin_once(node, timeout_sec=0.0)
            except ExternalShutdownException:
                IOLoop.current().stop()

        # La boucle web consulte ROS à la période configurée, sans thread supplémentaire.
        timer = PeriodicCallback(update, node.cfg.refresh_ms)
        timer.start()
        node.get_logger().info(
            f'Graphique : http://IP_DU_PI:{node.cfg.port} — Ctrl+C pour arrêter.')
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if timer is not None:
            timer.stop()
        plt.close('all')
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
