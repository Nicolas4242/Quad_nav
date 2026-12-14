"""Carte 2D de l'environnement et trajectoire du robot : LiDAR + IMU + GPS.

Entrées, toutes facultatives (le nœud s'adapte à celles qui fonctionnent) :
  /scan      sensor_msgs/LaserScan   LiDAR : construit la carte et recale la position
  /imu/data  sensor_msgs/Imu         IMU : rotation du robot entre deux scans
  /fix       sensor_msgs/NavSatFix   GPS : position absolue, utile surtout dehors
  /command   std_msgs/String         marche (start) ou arrêt (stand, stop, quit)

Sorties :
  /map              nav_msgs/OccupancyGrid  carte d'occupation
  /slam/pose        PoseStamped             position et cap du robot
  /slam/path        nav_msgs/Path           trajectoire
  /slam/map_image   sensor_msgs/Image       carte + trajectoire, visible dans le navigateur :
                    http://IP_DU_PI:8080/stream_viewer?topic=/slam/map_image
  /slam/status      std_msgs/String         capteurs présents et mode utilisé (JSON)
  TF map -> base_link (désactivable avec publish_tf:=false)

Enregistrement (carte PNG avec trajectoire, PGM/YAML, CSV) dans ~/maps/slam_*/ :
taper « savemap » dans command_emit, appeler le service /slam/save_map, ou
arrêter le nœud (Ctrl+C).

L'algorithme est dans slam_core.py (testable sans ROS).
"""

from dataclasses import fields
import json
import math
import os
import time

import cv2
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, LaserScan, NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from quadruped_behaviors.slam_core import (
    SlamConfig, SlamCore, grid_to_pgm, grid_yaml, map_image)

# ===================== Réglages du nœud =====================
MAP_PERIOD_S = 1.0         # Publication de la carte, de l'image et de l'état.
TICK_PERIOD_S = 0.1        # Mise à jour de la position entre deux mesures.
SAVE_DIR = '~/maps'
SAVE_WORD = 'savemap'      # Mot à taper dans command_emit pour enregistrer.
SAVE_ON_EXIT = True
# Les réglages de l'algorithme (résolution, fenêtres de recherche, GPS...) sont
# dans SlamConfig (slam_core.py) ; chacun est aussi un paramètre ROS.
# ============================================================

SENSOR_NAMES = {'lidar': 'LiDAR', 'imu': 'IMU', 'gps': 'GPS'}


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SlamMapper(Node):
    def __init__(self):
        super().__init__('slam_mapper')
        defaults = SlamConfig()
        values = {}
        for field in fields(SlamConfig):
            self.declare_parameter(field.name, getattr(defaults, field.name))
            values[field.name] = self.get_parameter(field.name).value
        params = {
            'scan_topic': 'scan', 'imu_topic': 'imu/data', 'gps_topic': 'fix',
            'command_topic': 'command', 'map_frame': 'map', 'base_frame': 'base_link',
            'publish_tf': True, 'save_dir': SAVE_DIR,
        }
        for name, default in params.items():
            self.declare_parameter(name, default)
        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.map_frame = get('map_frame')
        self.base_frame = get('base_frame')
        self.publish_tf = get('publish_tf')
        self.save_dir = os.path.expanduser(get('save_dir'))

        self.core = SlamCore(SlamConfig(**values))
        self.sensor_state = {}
        self.last_mode = None
        self.scan_time_ms = 0.0

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', map_qos)
        self.pose_pub = self.create_publisher(PoseStamped, 'slam/pose', 10)
        self.path_pub = self.create_publisher(Path, 'slam/path', 1)
        self.image_pub = self.create_publisher(Image, 'slam/map_image', 1)
        self.status_pub = self.create_publisher(String, 'slam/status', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, get('scan_topic'), self.scan_callback, sensor_qos)
        self.create_subscription(Imu, get('imu_topic'), self.imu_callback, 50)
        self.create_subscription(NavSatFix, get('gps_topic'), self.gps_callback, 10)
        self.create_subscription(String, get('command_topic'), self.command_callback, 10)
        self.create_service(Trigger, 'slam/save_map', self.save_service)
        self.create_timer(TICK_PERIOD_S, self.tick)
        self.create_timer(MAP_PERIOD_S, self.publish_map)
        self.get_logger().info(
            f'SLAM prêt. Carte : /map ; image : /slam/map_image ; '
            f'taper « {SAVE_WORD} » pour enregistrer.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ----- entrées -----
    def scan_callback(self, msg):
        start = time.monotonic()
        self.core.on_scan(self.now(), msg.ranges, msg.angle_min, msg.angle_increment,
                          msg.range_min, msg.range_max)
        self.scan_time_ms = 1000.0 * (time.monotonic() - start)
        self.publish_pose()

    def imu_callback(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        values = (a.x, a.y, a.z, w.x, w.y, w.z)
        if all(math.isfinite(v) for v in values):
            self.core.on_imu(self.now(), values[:3], values[3:])

    def gps_callback(self, msg):
        sigma = None
        if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            variance = max(msg.position_covariance[0], msg.position_covariance[4])
            sigma = math.sqrt(variance) if variance > 0 else None
        fix_ok = msg.status.status >= 0  # STATUS_NO_FIX = -1
        self.core.on_gps(self.now(), msg.latitude, msg.longitude, fix_ok, sigma)

    def command_callback(self, msg):
        command = msg.data.strip().lower()
        if command == SAVE_WORD:
            self.save()
        else:
            self.core.on_command(command)

    def save_service(self, request, response):
        response.success, response.message = self.save()
        return response

    # ----- sorties -----
    def tick(self):
        self.core.tick(self.now())
        self.publish_pose()

    def publish_pose(self):
        x, y, yaw = self.core.pose
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        self.pose_pub.publish(pose)
        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.map_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = qx, qy, qz, qw
            self.tf_broadcaster.sendTransform(tf)

    def publish_map(self):
        stamp = self.get_clock().now().to_msg()
        grid = self.core.grid
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.info.resolution = float(grid.resolution)
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x = float(grid.origin[0])
        msg.info.origin.position.y = float(grid.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.to_ros_data().ravel().tolist()
        self.map_pub.publish(msg)

        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = self.map_frame
        for t, x, y, yaw in self.core.path:
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp.sec = int(t)
            pose.header.stamp.nanosec = int((t % 1.0) * 1e9)
            pose.pose.position.x, pose.pose.position.y = x, y
            o = pose.pose.orientation
            o.x, o.y, o.z, o.w = yaw_to_quaternion(yaw)
            path.poses.append(pose)
        self.path_pub.publish(path)

        image = map_image(grid, self.core.path, self.core.pose)
        out = Image()
        out.header.stamp = stamp
        out.header.frame_id = self.map_frame
        out.height, out.width = image.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = image.tobytes()
        self.image_pub.publish(out)
        self.report_status()

    def report_status(self):
        status = self.core.status(self.now())
        status['scan_ms'] = round(self.scan_time_ms, 1)
        for key, present in status['sensors'].items():
            if self.sensor_state.get(key) != present:
                if key in self.sensor_state or present:
                    log = self.get_logger().info if present else self.get_logger().warning
                    log(f'{SENSOR_NAMES[key]} {"présent" if present else "absent"}.')
                self.sensor_state[key] = present
        if status['mode'] != self.last_mode:
            self.get_logger().info(f'Mode : {status["mode"]}.')
            self.last_mode = status['mode']
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    # ----- enregistrement -----
    def save(self):
        core = self.core
        if not core.path and core.grid.occupied_count() == 0:
            return self.fail('rien à enregistrer : ni carte ni trajectoire')
        folder = os.path.join(self.save_dir, time.strftime('slam_%Y%m%d_%H%M%S'))
        os.makedirs(folder, exist_ok=True)
        cv2.imwrite(os.path.join(folder, 'carte_trajectoire.png'),
                    map_image(core.grid, core.path, core.pose, min_size=1000))
        with open(os.path.join(folder, 'carte.pgm'), 'wb') as handle:
            handle.write(grid_to_pgm(core.grid))
        with open(os.path.join(folder, 'carte.yaml'), 'w', encoding='utf-8') as handle:
            handle.write(grid_yaml('carte.pgm', core.grid))
        with open(os.path.join(folder, 'trajectoire.csv'), 'w', encoding='utf-8') as handle:
            handle.write('t_s,x_m,y_m,cap_deg\n')
            for t, x, y, yaw in core.path:
                handle.write(f'{t:.3f},{x:.4f},{y:.4f},{math.degrees(yaw):.2f}\n')
        length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(core.path, core.path[1:]))
        message = f'carte et trajectoire ({length:.2f} m) enregistrées dans {folder}'
        self.get_logger().info(message)
        return True, message

    def fail(self, reason):
        self.get_logger().warning(f'Enregistrement impossible : {reason}.')
        return False, reason


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SlamMapper()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if SAVE_ON_EXIT:
                try:
                    node.save()
                except Exception as error:  # Ne pas bloquer l'arrêt.
                    node.get_logger().error(f'Enregistrement à l\'arrêt impossible : {error}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
