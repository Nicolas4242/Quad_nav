"""Reconnaître les objets vus par la caméra quand on le demande.

Déclencheurs : taper 'detect' dans command_emit (topic /command) ou appeler le
service /detect_objects.

Si le robot marche, le nœud l'arrête d'abord ('stand'), attend qu'il soit
immobile, analyse une image prise après cet arrêt, puis relance la marche
('start'). Si le robot est déjà arrêté, l'analyse est immédiate.

Résultats : journal, /camera/detections (JSON dans std_msgs/String),
/camera/detections/image (image annotée, visible avec web_video_server) et
une copie JPEG dans SAVE_DIR.
"""

import json
import os
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from quadruped_behaviors.vision_utils import (
    SsdMobilenetDetector, draw_detections, image_to_bgr)

# ===================== Réglages =====================
TRIGGER_WORD = 'detect'          # Mot à taper dans command_emit.
CONFIDENCE_THRESHOLD = 0.5       # Score minimal d'un objet (0 à 1).
NMS_THRESHOLD = 0.4              # Fusion des cadres qui se recouvrent.
INPUT_SIZE = 320                 # Taille d'entrée du réseau (pixels).
MAX_FRAME_AGE_S = 2.0            # Image plus ancienne : refusée (caméra arrêtée ?).
PAUSE_WHILE_WALKING = True       # Arrêter la marche pendant la détection.
SETTLE_TIME_S = 1.0              # Attente après 'stand' avant de prendre l'image.
FRESH_FRAME_TIMEOUT_S = 2.0      # Attente maximale d'une image prise après l'arrêt.
MODEL_DIR = '~/models/ssd_mobilenet_v3'
WEIGHTS_FILE = 'frozen_inference_graph.pb'
CONFIG_FILE = 'ssd_mobilenet_v3_large_coco_2020_01_14.pbtxt'
SAVE_DIR = '~/detections'        # '' pour ne pas enregistrer les images.
# ====================================================

WALK_COMMANDS = {'start'}
HALT_COMMANDS = {'stand', 'stop', 'quit'}


class ObjectDetector(Node):
    """Lancer la détection sur une image nette, à la demande."""

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('trigger_word', TRIGGER_WORD)
        self.declare_parameter('confidence_threshold', CONFIDENCE_THRESHOLD)
        self.declare_parameter('nms_threshold', NMS_THRESHOLD)
        self.declare_parameter('input_size', INPUT_SIZE)
        self.declare_parameter('pause_while_walking', PAUSE_WHILE_WALKING)
        self.declare_parameter('settle_time', SETTLE_TIME_S)
        self.declare_parameter('model_dir', MODEL_DIR)
        self.declare_parameter('save_dir', SAVE_DIR)
        self.trigger_word = self.get_parameter('trigger_word').value.strip().lower()
        self.confidence = self.get_parameter('confidence_threshold').value
        self.nms = self.get_parameter('nms_threshold').value
        self.pause_while_walking = self.get_parameter('pause_while_walking').value
        self.settle_time = self.get_parameter('settle_time').value
        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').value)

        self.last_image = None
        self.last_image_time = 0.0
        self.last_annotated = None
        # État de marche, déduit de /command comme dans les autres nœuds.
        self.walking = False
        # Pause en cours : moment à partir duquel l'image est considérée nette.
        self.busy = False
        self.resume_after = False
        self.settled_at = 0.0
        self.pause_timer = None
        # Nos propres commandes reviennent par /command : les reconnaître.
        self.own_commands = []
        self.detector = self.load_model()

        self.result_publisher = self.create_publisher(String, 'camera/detections', 10)
        self.image_publisher = self.create_publisher(Image, 'camera/detections/image', 1)
        self.command_publisher = self.create_publisher(String, 'command', 10)
        self.create_subscription(
            Image, 'camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.create_subscription(String, 'command', self.command_callback, 10)
        self.create_service(Trigger, 'detect_objects', self.service_callback)
        # Republier la dernière image annotée pour qu'elle reste visible dans le navigateur.
        self.create_timer(1.0, self.republish_annotated)
        self.get_logger().info(
            f'Détection prête : taper "{self.trigger_word}" dans command_emit '
            'ou appeler le service /detect_objects.')

    def load_model(self):
        model_dir = os.path.expanduser(self.get_parameter('model_dir').value)
        weights = os.path.join(model_dir, WEIGHTS_FILE)
        config = os.path.join(model_dir, CONFIG_FILE)
        missing = [path for path in (weights, config) if not os.path.isfile(path)]
        if missing:
            self.get_logger().error(
                'Modèle introuvable : ' + ', '.join(missing) +
                '. Voir la section "Modèle" du README de quadruped_behaviors.')
            return None
        try:
            detector = SsdMobilenetDetector(
                weights, config, self.get_parameter('input_size').value)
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
        if not (self.walking and self.pause_while_walking):
            return self.run_detection()
        if self.detector is None:
            return self.fail('modèle non chargé (voir le journal au démarrage)')

        self.busy = True
        self.resume_after = True
        self.send_command('stand')
        self.walking = False
        self.settled_at = time.monotonic() + self.settle_time
        self.pause_timer = self.create_timer(0.1, self.poll_pause)
        message = (f'robot arrêté pour la détection ; image prise après {self.settle_time:.1f} s, '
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
        elif now > self.settled_at + FRESH_FRAME_TIMEOUT_S:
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
            self.send_command('start')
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
        if age > MAX_FRAME_AGE_S:
            return self.fail(f'dernière image vieille de {age:.1f} s : caméra arrêtée ?')

        msg = self.last_image
        try:
            bgr = image_to_bgr(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        except ValueError as error:
            return self.fail(str(error))

        start = time.monotonic()
        detections = self.detector.detect(bgr, self.confidence, self.nms)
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
