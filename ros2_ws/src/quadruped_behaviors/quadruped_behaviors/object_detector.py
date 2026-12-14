"""Reconnaître les objets vus par la caméra quand on le demande.

Déclencheurs : taper 'detect' dans command_emit (topic /command) ou appeler le
service /detect_objects.

Si le robot marche, le nœud l'arrête d'abord ('stand'), attend qu'il soit
immobile, analyse une image prise après cet arrêt, puis relance la marche
dans le sens initial ('start' ou 'back'). Si le robot est déjà arrêté, l'analyse est immédiate.

Résultats : journal, /camera/detections (JSON dans std_msgs/String),
/camera/detections/image (image annotée, visible avec web_video_server) et
une copie JPEG dans save_dir.
"""

import json
import os
import time

import cv2
import rclpy
from quadruped_control.robot_config import settings
from quadruped_control.remote import REMOTE
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from quadruped_behaviors.vision_utils import (
    SsdMobilenetDetector, draw_detections, image_to_bgr)

WALK_COMMANDS = {'start', 'back', *REMOTE}
HALT_COMMANDS = {'stand', 'stop', 'quit'}


class ObjectDetector(Node):
    """Lancer la détection sur une image nette, à la demande."""

    def __init__(self):
        super().__init__('object_detector')
        self.cfg = settings(self, 'object_detector')
        self.trigger_word = self.cfg.trigger_word.strip().lower()
        self.save_dir = os.path.expanduser(self.cfg.save_dir)

        self.last_image = None
        self.last_image_time = 0.0
        self.last_annotated = None
        # État de marche, déduit de /command comme dans les autres nœuds.
        self.walking = False
        self.walk_command = None
        # Pause en cours : moment à partir duquel l'image est considérée nette.
        self.busy = False
        self.resume_after = False
        self.settled_at = 0.0
        self.pause_timer = None
        # Nos propres commandes reviennent par /command : les reconnaître.
        self.own_commands = []
        self.detector = self.load_model()

        self.result_publisher = self.create_publisher(String, self.cfg.topics.detections, self.cfg.result_depth)
        self.image_publisher = self.create_publisher(Image, self.cfg.topics.annotated, self.cfg.annotated_depth)
        self.command_publisher = self.create_publisher(String, self.cfg.topics.command, self.cfg.command_depth)
        self.create_subscription(
            Image, self.cfg.topics.image, self.image_callback,
            QoSProfile(depth=self.cfg.image_depth, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, self.cfg.topics.command, self.command_callback, self.cfg.command_depth)
        self.create_service(Trigger, self.cfg.topics.detect_service, self.service_callback)
        # Republier la dernière image annotée pour qu'elle reste visible dans le navigateur.
        self.create_timer(self.cfg.annotated_period_s, self.republish_annotated)
        self.get_logger().info(
            f'Détection prête : taper "{self.trigger_word}" dans command_emit '
            f'ou appeler le service {self.cfg.topics.detect_service}.')

    def load_model(self):
        model_dir = os.path.expanduser(self.cfg.model_dir)
        weights = os.path.join(model_dir, self.cfg.weights_file)
        config = os.path.join(model_dir, self.cfg.config_file)
        missing = [path for path in (weights, config) if not os.path.isfile(path)]
        if missing:
            self.get_logger().error(
                'Modèle introuvable : ' + ', '.join(missing) +
                '. Voir la section "Modèle" du README de quadruped_behaviors.')
            return None
        try:
            detector = SsdMobilenetDetector(
                weights, config, self.cfg.input_size, self.cfg.input_mean,
                self.cfg.input_divisor, self.cfg.swap_rb)
        except cv2.error as error:
            self.get_logger().error(f'Chargement du modèle impossible : {error}')
            return None
        self.get_logger().info(f'Modèle chargé depuis {model_dir}.')
        return detector

    def image_callback(self, msg):
        # Conserver seulement la dernière image : aucun calcul ici.
        self.last_image = msg
        self.last_image_time = time.monotonic()

    def command_callback(self, msg):
        command = msg.data.strip().lower()
        if self.own_commands and command == self.own_commands[0]:
            self.own_commands.pop(0)  # Commande envoyée par ce nœud : déjà prise en compte.
            return
        if command == self.trigger_word:
            self.request_detection()
        elif command in WALK_COMMANDS:
            self.walking = True
            self.walk_command = command
            if self.busy and self.resume_after:
                self.resume_after = False
                self.get_logger().warning(
                    'Marche relancée pendant la pause : image peut-être floue.')
        elif command in HALT_COMMANDS:
            self.walking = False
            if self.busy and self.resume_after:
                # L'utilisateur ou un autre nœud veut l'arrêt : ne pas relancer.
                self.resume_after = False
                self.get_logger().info(f'"{command}" reçu : la marche ne sera pas relancée.')

    def service_callback(self, request, response):
        response.success, response.message = self.request_detection()
        return response

    def request_detection(self):
        """Détecter tout de suite, ou arrêter d'abord le robot s'il marche."""
        if self.busy:
            return self.fail('une détection est déjà en cours')
        if not (self.walking and self.cfg.pause_while_walking):
            return self.run_detection()
        if self.detector is None:
            return self.fail('modèle non chargé (voir le journal au démarrage)')

        self.busy = True
        self.resume_after = self.cfg.resume_after_detection and self.walk_command not in REMOTE
        self.send_command('stand')
        self.walking = False
        self.settled_at = time.monotonic() + self.cfg.settle_time
        self.pause_timer = self.create_timer(self.cfg.pause_poll_s, self.poll_pause)
        message = (f'robot arrêté pour la détection ; image prise après {self.cfg.settle_time:.1f} s, '
                   'résultat sur /camera/detections')
        self.get_logger().info(f'Détection : {message}.')
        return True, message

    def poll_pause(self):
        """Attendre l'immobilité puis une image prise après l'arrêt."""
        now = time.monotonic()
        if now < self.settled_at:
            return
        if self.last_image_time > self.settled_at:
            self.finish_pause()
            self.run_detection()
            self.resume_walking()
        elif now > self.settled_at + self.cfg.fresh_frame_timeout_s:
            self.finish_pause()
            self.fail('aucune image reçue après l\'arrêt du robot')
            self.resume_walking()

    def finish_pause(self):
        self.destroy_timer(self.pause_timer)
        self.pause_timer = None
        self.busy = False

    def resume_walking(self):
        if self.resume_after:
            self.resume_after = False
            self.send_command(self.walk_command)
            self.walking = True
            self.get_logger().info('Détection terminée : marche relancée.')

    def send_command(self, command):
        self.own_commands.append(command)
        self.command_publisher.publish(String(data=command))

    def run_detection(self):
        """Analyser la dernière image ; renvoyer (succès, message)."""
        if self.detector is None:
            return self.fail('modèle non chargé (voir le journal au démarrage)')
        if self.last_image is None:
            return self.fail('aucune image reçue sur camera/image_raw')
        age = time.monotonic() - self.last_image_time
        if age > self.cfg.max_frame_age_s:
            return self.fail(f'dernière image vieille de {age:.1f} s : caméra arrêtée ?')

        msg = self.last_image
        try:
            bgr = image_to_bgr(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        except ValueError as error:
            return self.fail(str(error))

        start = time.monotonic()
        detections = self.detector.detect(bgr, self.cfg.confidence_threshold, self.cfg.nms_threshold)
        elapsed = time.monotonic() - start
        summary = ', '.join(
            f"{d['label']} ({d['confidence']:.2f})" for d in detections) or 'aucun objet reconnu'
        message = f'{len(detections)} objet(s) en {elapsed:.2f} s : {summary}'
        self.get_logger().info(f'Détection : {message}')

        self.result_publisher.publish(String(data=json.dumps(
            {'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
             'objects': detections}, ensure_ascii=False)))
        annotated = draw_detections(bgr, detections)
        self.last_annotated = self.to_image_msg(annotated, msg.header)
        self.image_publisher.publish(self.last_annotated)
        self.save(annotated)
        return True, message

    def fail(self, reason):
        self.get_logger().warning(f'Détection impossible : {reason}.')
        return False, reason

    def save(self, annotated):
        if not self.save_dir:
            return
        os.makedirs(self.save_dir, exist_ok=True)
        path = os.path.join(self.save_dir, time.strftime('detection_%Y%m%d_%H%M%S.jpg'))
        if cv2.imwrite(path, annotated):
            self.get_logger().info(f'Image annotée enregistrée : {path}')

    @staticmethod
    def to_image_msg(bgr, header):
        out = Image()
        out.header = header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = bgr.tobytes()
        return out

    def republish_annotated(self):
        if self.last_annotated is not None:
            self.image_publisher.publish(self.last_annotated)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ObjectDetector()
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
