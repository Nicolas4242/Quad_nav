"""Plan de démarrage commun. Le mode aperçu ne crée aucun processus ROS."""
from pathlib import Path

from quadruped_control.robot_config import default_file, read_config

# Clé du YAML, paquet, exécutable, nom du nœud.
BASE = [
    ('use_serial', 'quadruped_control', 'serial_bridge', 'serial_bridge'),
    ('use_camera', 'camera_ros', 'camera_node', 'camera'),
    ('use_web_video', 'web_video_server', 'web_video_server', 'web_video_server'),
    ('use_lidar', 'sllidar_ros2', 'sllidar_node', 'sllidar_node'),
    ('use_imu_web', 'quadruped_control', 'reception_gyroscope', 'imu_subscriber'),
    ('use_lidar_web', 'quadruped_control', 'reception_lidar', 'lidar_subscriber'),
]
BEHAVIORS = [('use_' + key, 'quadruped_behaviors', name, name) for key, name in (
    ('imu', 'imu_monitor'), ('lidar_guard', 'obstacle_stop'), ('detection', 'object_detector'))]


def plan(config, only_behaviors=False, overrides=None):
    flags = dict(config['startup'])
    flags.update(overrides or {})
    nodes = [] if only_behaviors else BASE.copy()
    if only_behaviors or flags['use_behaviors']:
        nodes.extend(BEHAVIORS)
    active = [item for item in nodes if flags[item[0]]]
    names = {item[3] for item in active}
    ports = [config[n]['port'] for n in names if 'port' in config[n]]
    if len(ports) != len(set(ports)):
        raise ValueError('Deux serveurs actifs ont le même port TCP')
    devices = [Path(config[n]['serial_port']).resolve() for n in names
               if 'serial_port' in config[n]]
    if len(devices) != len(set(devices)):
        raise ValueError('Le LiDAR et le bridge utilisent le même port série')
    return active


def describe(config, active):
    names = {row[3] for row in active}
    lines = ['Démarrage demandé : ' + (', '.join(row[3] for row in active) or 'aucun nœud')]
    for _, _, _, name in active:
        fields = ', '.join(f'{k}={v!r}' for k, v in config[name].items())
        lines.append(f'{name} : {fields}')
    lines.append('Interfaces : ' + ', '.join(f'{k}=/{v}' for k, v in config['interfaces'].items()))
    if 'imu_monitor' in names and config['imu_monitor']['stop_on_fall']:
        lines.append('ATTENTION : une chute détectée demande stop (coupure du couple).')
    if 'object_detector' in names:
        v = config['object_detector']
        if v['pause_while_walking'] and v['resume_after_detection']:
            lines.append('Vision : reprise automatique possible même après échec.')
    for consumer, driver in [('obstacle_stop', 'sllidar_node'), ('imu_monitor', 'serial_bridge'),
                             ('object_detector', 'camera'), ('imu_subscriber', 'serial_bridge'),
                             ('lidar_subscriber', 'sllidar_node'), ('web_video_server', 'camera')]:
        if consumer in names and driver not in names:
            lines.append(f'{consumer} attend une source externe ({driver}).')
    return '\n'.join(lines)


def launch_description(only_behaviors=False):
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    options = ({'use_imu': 'use_imu', 'use_lidar': 'use_lidar_guard',
                'use_detection': 'use_detection'} if only_behaviors else
               {row[0]: row[0] for row in BASE + BEHAVIORS} | {'use_behaviors': 'use_behaviors'})

    def prepare(context):
        def arg(key):
            return LaunchConfiguration(key).perform(context)

        path = str(Path(arg('params_file')).expanduser().resolve())
        config = read_config(path)
        overrides = {key: arg(opt) == 'true' for opt, key in options.items()
                     if arg(opt) != 'yaml'}
        active = plan(config, only_behaviors, overrides)
        actions = [LogInfo(msg=path + '\n' + describe(config, active))]
        if arg('preview') == 'false':
            for _, package, executable, name in active:
                topics = config['interfaces']
                external = {'camera': ('/camera/image_raw', '/' + topics['image']),
                            'sllidar_node': ('/scan', '/' + topics['scan'])}
                remaps = [external[name]] if name in external and len(set(external[name])) > 1 else []
                actions.append(Node(package=package, executable=executable, name=name,
                                    output='screen', parameters=[path], remappings=remaps,
                                    additional_env={'QUAD_NAV_CONFIG': path}))
        return actions

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(default_file())),
        DeclareLaunchArgument('preview', default_value='false', choices=['true', 'false']),
        *[DeclareLaunchArgument(opt, default_value='yaml', choices=['yaml', 'true', 'false'],
                                description=f'Surcharge de startup.{key}')
          for opt, key in options.items()],
        OpaqueFunction(function=prepare),
    ])


if __name__ == '__main__':
    data = read_config()
    print(default_file())
    print(describe(data, plan(data)))
