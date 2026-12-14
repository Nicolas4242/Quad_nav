"""Lecture de robot.yaml commune aux launchers et aux exécutables ros2 run."""
import math
import os
import re
from pathlib import Path
from types import SimpleNamespace

import yaml

from quadruped_control.remote import REMOTE


def default_file():
    override = os.getenv('QUAD_NAV_CONFIG')
    if override:
        return Path(override).expanduser().resolve()
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError:  # Tests sur une copie des sources sans ROS.
        return Path(__file__).resolve().parents[1] / 'config' / 'robot.yaml'
    return Path(get_package_share_directory('quadruped_control')) / 'config' / 'robot.yaml'


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError(f'Clé YAML répétée dans le bloc ligne {node.start_mark.line + 1}')
        return result


# Contrat de types, sans dupliquer les valeurs du YAML.
SCHEMA = {
    'bench': {int: 'seconds warmup repeat', str: 'network_interface',
              bool: 'trace', list: 'camera_hz', float: 'gap_factor'},
    'interfaces': {str: 'command imu scan image events distance detections annotated detect_service'},
    'startup': {
        bool: 'use_serial use_camera use_web_video use_lidar use_imu_web use_lidar_web use_behaviors use_imu use_lidar_guard use_detection',
    },
    'telecommande': {int: 'command_depth max_level', float: 'repeat_gap_s heartbeat_s idle_s'},
    'command_publisher': {
        int: 'command_depth',
        float: 'quit_ack_timeout_s',
    },
    'serial_bridge': {
        bool: 'gyro_in_degrees',
        int: 'baud_rate max_line_bytes imu_depth command_depth',
        float: 'read_timeout_s write_timeout_s startup_delay_s spin_timeout_s',
        str: 'serial_port imu_frame_id',
    },
    'camera': {
        int: 'camera width height orientation',
        str: 'sensor_mode',
    },
    'sllidar_node': {
        bool: 'inverted angle_compensate',
        int: 'serial_baudrate',
        str: 'channel_type serial_port frame_id scan_mode',
    },
    'imu_monitor': {
        bool: 'stop_on_fall stand_on_impact stand_on_stuck impact_ignore_vertical',
        int: 'imu_depth command_depth event_depth',
        float: 'gravity_time_constant min_gravity max_gap_s still_gyro_rad_s gyro_bias_time_constant fall_tilt_deg fall_duration recover_tilt_deg recover_duration impact_threshold impact_cooldown drift_threshold_deg drift_reset_ratio stuck_rms_threshold stuck_window stuck_grace stuck_min_coverage stuck_reset_ratio',
        str: 'up_axis forward_axis',
    },
    'obstacle_stop': {
        int: 'consecutive_scans scan_depth command_depth distance_depth',
        float: 'stop_distance min_valid_range forward_angle_deg front_half_angle_deg',
    },
    'object_detector': {
        bool: 'pause_while_walking resume_after_detection swap_rb',
        int: 'input_size image_depth annotated_depth command_depth result_depth',
        float: 'settle_time max_frame_age_s fresh_frame_timeout_s pause_poll_s annotated_period_s confidence_threshold nms_threshold input_mean input_divisor',
        str: 'trigger_word model_dir weights_file config_file save_dir',
    },
    'web_video_server': {
        int: 'port',
        str: 'default_qos_profile',
    },
    'lidar_subscriber': {
        int: 'port refresh_ms point_size scan_depth',
        float: 'view_range_m',
        str: 'bind_address',
    },
    'imu_subscriber': {
        int: 'port refresh_ms request_timeout_ms imu_depth',
        float: 'stale_s window_s plot_gap_s',
        str: 'bind_address',
    },
}

# Les pilotes externes peuvent exposer des contrôles supplémentaires.
EXTERNAL = {'camera', 'web_video_server', 'sllidar_node'}


def validate(name, values):
    expected = {key: kind for kind, keys in SCHEMA[name].items() for key in keys.split()}
    unknown = values.keys() - expected.keys()
    if name not in EXTERNAL and unknown:
        raise ValueError(f'{name} : réglages inconnus {sorted(unknown)}')
    for key, kind in expected.items():
        value = values.get(key)
        if type(value) is not kind:
            raise ValueError(f'{name}.{key} : {kind.__name__} attendu, reçu {value!r}')
        if kind is str and key != 'save_dir' and not value.strip():
            raise ValueError(f'{name}.{key} vide')
        if kind in (float, int):
            zero_ok = key in ('camera', 'min_valid_range', 'settle_time', 'startup_delay_s',
                              'confidence_threshold', 'nms_threshold', 'impact_cooldown',
                              'stuck_grace', 'recover_tilt_deg')
            signed = key in ('forward_angle_deg', 'input_mean', 'orientation')
            if not math.isfinite(value) or (not signed and (value < 0 or (not value and not zero_ok))):
                raise ValueError(f'{name}.{key} hors limites')
            if key in ('confidence_threshold', 'nms_threshold', 'drift_reset_ratio',
                       'stuck_min_coverage') and value > 1:
                raise ValueError(f'{name}.{key} doit être ≤ 1')
            if key == 'port' and value > 65535:
                raise ValueError(f'{name}.port invalide')
    if name == 'camera' and 'FrameDurationLimits' in values:
        limits = values['FrameDurationLimits']
        if (not isinstance(limits, list) or len(limits) != 2 or
                not all(type(v) is int and v > 0 for v in limits) or limits[0] > limits[1]):
            raise ValueError('FrameDurationLimits : deux durées entières positives min/max en µs')
    if name == 'bench':
        if (not values['camera_hz'] or values['gap_factor'] <= 1 or any(
                type(hz) is not int or not 0 < hz <= 1000000 for hz in values['camera_hz'])):
            raise ValueError('bench : fréquences entières positives et gap_factor > 1 attendus')
    if name == 'interfaces':
        if len(set(values.values())) != len(values) or any(
                not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*', v)
                for v in values.values()):
            raise ValueError('Interfaces ROS : utiliser des noms relatifs distincts')
    p = SimpleNamespace(**values)
    if name == 'obstacle_stop' and (p.min_valid_range >= p.stop_distance
                                    or p.front_half_angle_deg > 180):
        raise ValueError('obstacle_stop : vérifier distances et demi-angle')
    if name == 'imu_monitor':
        axes = [a.lower().strip() for a in (p.forward_axis, p.up_axis)]
        if (any(a not in ('x', 'y', 'z', '+x', '+y', '+z', '-x', '-y', '-z') for a in axes)
                or axes[0][-1] == axes[1][-1] or not p.recover_tilt_deg < p.fall_tilt_deg <= 180):
            raise ValueError('imu_monitor : vérifier les axes et les inclinaisons')
    if name == 'telecommande' and (p.max_level > 7 or not 0.1 <= p.heartbeat_s <= 0.25
                                    or not 0.3 <= p.repeat_gap_s < p.idle_s):
        raise ValueError('telecommande : vérifier les délais du clavier et du maintien')
    if name == 'object_detector' and p.trigger_word.strip().lower() in (
            'start', 'back', 'stand', 'stop', 'status', 'quit', 'keep', *REMOTE):
        raise ValueError('trigger_word réservé au bridge')
    return p


def read_config(path=None):
    with open(path or default_file(), encoding='utf-8') as stream:
        raw = yaml.load(stream, Loader=UniqueLoader)
    if not isinstance(raw, dict) or set(raw) != set(SCHEMA):
        raise ValueError(f'Blocs attendus dans robot.yaml : {list(SCHEMA)}')
    config = {}
    for name, block in raw.items():
        if not isinstance(block, dict) or set(block) != {'ros__parameters'}:
            raise ValueError(f'{name} : bloc ros__parameters attendu')
        values = block['ros__parameters']
        if not isinstance(values, dict):
            raise ValueError(f'{name} : paramètres invalides')
        validate(name, values)
        config[name] = values
    return config


def settings(node, name):
    """Les options ROS explicites restent prioritaires sur le fichier installé."""
    config = read_config()
    params = config[name]
    try:
        from rcl_interfaces.msg import ParameterDescriptor
    except ImportError:  # Tests unitaires sans ROS.
        ParameterDescriptor = None
    for key, default in params.items():
        if ParameterDescriptor is None:
            node.declare_parameter(key, default)
        else:
            node.declare_parameter(key, default, descriptor=ParameterDescriptor(read_only=True))
        params[key] = node.get_parameter(key).value
    result = validate(name, params)
    result.topics = SimpleNamespace(**config['interfaces'])
    return result
