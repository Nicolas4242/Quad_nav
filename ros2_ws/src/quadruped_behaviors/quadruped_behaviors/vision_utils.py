"""Conversion des images ROS et détection d'objets OpenCV, sans dépendance à ROS."""

import cv2
import numpy as np

# Identifiants COCO des modèles SSD TensorFlow (1 à 90 ; certains numéros inutilisés).
COCO_LABELS = {
    1: 'person', 2: 'bicycle', 3: 'car', 4: 'motorcycle', 5: 'airplane', 6: 'bus',
    7: 'train', 8: 'truck', 9: 'boat', 10: 'traffic light', 11: 'fire hydrant',
    13: 'stop sign', 14: 'parking meter', 15: 'bench', 16: 'bird', 17: 'cat',
    18: 'dog', 19: 'horse', 20: 'sheep', 21: 'cow', 22: 'elephant', 23: 'bear',
    24: 'zebra', 25: 'giraffe', 27: 'backpack', 28: 'umbrella', 31: 'handbag',
    32: 'tie', 33: 'suitcase', 34: 'frisbee', 35: 'skis', 36: 'snowboard',
    37: 'sports ball', 38: 'kite', 39: 'baseball bat', 40: 'baseball glove',
    41: 'skateboard', 42: 'surfboard', 43: 'tennis racket', 44: 'bottle',
    46: 'wine glass', 47: 'cup', 48: 'fork', 49: 'knife', 50: 'spoon', 51: 'bowl',
    52: 'banana', 53: 'apple', 54: 'sandwich', 55: 'orange', 56: 'broccoli',
    57: 'carrot', 58: 'hot dog', 59: 'pizza', 60: 'donut', 61: 'cake', 62: 'chair',
    63: 'couch', 64: 'potted plant', 65: 'bed', 67: 'dining table', 70: 'toilet',
    72: 'tv', 73: 'laptop', 74: 'mouse', 75: 'remote', 76: 'keyboard',
    77: 'cell phone', 78: 'microwave', 79: 'oven', 80: 'toaster', 81: 'sink',
    82: 'refrigerator', 84: 'book', 85: 'clock', 86: 'vase', 87: 'scissors',
    88: 'teddy bear', 89: 'hair drier', 90: 'toothbrush',
}

# Encodage ROS -> (canaux, conversion OpenCV vers BGR).
_ENCODINGS = {
    'bgr8': (3, None),
    'rgb8': (3, cv2.COLOR_RGB2BGR),
    'bgra8': (4, cv2.COLOR_BGRA2BGR),
    'rgba8': (4, cv2.COLOR_RGBA2BGR),
    'mono8': (1, cv2.COLOR_GRAY2BGR),
    'yuv422_yuy2': (2, cv2.COLOR_YUV2BGR_YUY2),
    'yuyv': (2, cv2.COLOR_YUV2BGR_YUY2),
    'yuv422': (2, cv2.COLOR_YUV2BGR_UYVY),
    'uyvy': (2, cv2.COLOR_YUV2BGR_UYVY),
}


def coco_label(class_id):
    return COCO_LABELS.get(class_id, f'classe_{class_id}')


def image_to_bgr(encoding, height, width, step, data):
    """Convertir les champs d'un sensor_msgs/Image en image BGR OpenCV."""
    key = encoding.lower()
    if key not in _ENCODINGS:
        raise ValueError(f'Encodage d\'image non géré : {encoding}')
    channels, conversion = _ENCODINGS[key]
    buffer = np.frombuffer(bytes(data), dtype=np.uint8)
    rows = buffer[:height * step].reshape(height, step)[:, :width * channels]
    image = rows.reshape(height, width, channels) if channels > 1 else rows
    if conversion is not None:
        image = cv2.cvtColor(np.ascontiguousarray(image), conversion)
    return np.ascontiguousarray(image)


class SsdMobilenetDetector:
    """Réseau SSD MobileNet v3 (COCO, 80 classes) exécuté par OpenCV DNN sur le CPU."""

    def __init__(self, weights_path, config_path, input_size, mean, divisor, swap_rb):
        self.model = cv2.dnn_DetectionModel(weights_path, config_path)
        self.model.setInputSize(input_size, input_size)
        self.model.setInputScale(1.0 / divisor)
        self.model.setInputMean((mean, mean, mean))
        self.model.setInputSwapRB(swap_rb)

    def detect(self, bgr, confidence_threshold, nms_threshold):
        """Renvoyer une liste de dicts {label, confidence, box=[x, y, w, h]}."""
        class_ids, scores, boxes = self.model.detect(
            bgr, confThreshold=confidence_threshold, nmsThreshold=nms_threshold)
        detections = []
        for class_id, score, box in zip(np.array(class_ids).flatten(),
                                        np.array(scores).flatten(), boxes):
            detections.append({
                'label': coco_label(int(class_id)),
                'confidence': round(float(score), 2),
                'box': [int(v) for v in box],
            })
        detections.sort(key=lambda d: d['confidence'], reverse=True)
        return detections


def draw_detections(bgr, detections):
    """Dessiner les cadres et étiquettes sur une copie de l'image."""
    annotated = bgr.copy()
    for detection in detections:
        x, y, w, h = detection['box']
        cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(annotated, f"{detection['label']} {detection['confidence']:.2f}",
                    (x, max(y - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0), 1, cv2.LINE_AA)
    return annotated
