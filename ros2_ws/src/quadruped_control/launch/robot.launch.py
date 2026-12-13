"""Démarrage depuis le fichier commun de quadruped_control."""
from quadruped_control.startup import launch_description


def generate_launch_description():
    return launch_description(only_behaviors=False)
