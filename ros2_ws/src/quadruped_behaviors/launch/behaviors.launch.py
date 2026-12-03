"""Démarrer les comportements basés sur les capteurs, au choix."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Lancer imu_monitor, obstacle_stop et object_detector."""
    nodes = [
        ('imu_monitor', 'use_imu', 'Surveiller chute, choc, déviation et blocage.'),
        ('obstacle_stop', 'use_lidar', 'Arrêter la marche devant un obstacle.'),
        ('object_detector', 'use_detection', 'Reconnaître les objets à la demande.'),
    ]
    actions = []
    for executable, flag, description in nodes:
        actions.append(DeclareLaunchArgument(
            flag, default_value='true', choices=['true', 'false'],
            description=description))
        actions.append(Node(
            package='quadruped_behaviors', executable=executable,
            name=executable, namespace='/', output='screen',
            condition=IfCondition(LaunchConfiguration(flag))))
    return LaunchDescription(actions)
