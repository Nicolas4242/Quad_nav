"""Pilotage incrémental depuis un terminal interactif sur le Pi."""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from quadruped_control.remote import Steps
from quadruped_control.robot_config import settings


def read_key(fd):
    if not select.select([fd], [], [], 0.025)[0]:
        return None
    key = os.read(fd, 1)
    if not key:
        return 'exit'
    if key == b'\x1b':
        for _ in range(2):
            if not select.select([fd], [], [], 0.05)[0]:
                return None
            key += os.read(fd, 1)
    if key in (b'\x1b[A', b'\x1bOA'):
        return 1
    if key in (b'\x1b[B', b'\x1bOB'):
        return -1
    if key in (b'q', b'Q', b'\x04'):
        return 'exit'
    return 'stand' if key == b' ' else None


def drive(node, fd):
    cfg = settings(node, 'telecommande')
    steps = Steps(cfg.repeat_gap_s, cfg.idle_s, cfg.max_level)
    pub = node.create_publisher(String, cfg.topics.command, cfg.command_depth)

    def observe(msg):
        cmd = msg.data.strip().lower()
        if cmd in ('stand', 'stop', 'quit', 'start', 'back') and steps.level:
            steps.halt(time.monotonic())
            print('Télécommande à zéro après', cmd, flush=True)

    node.create_subscription(String, cfg.topics.command, observe, cfg.command_depth)
    print(f'↑ +1   ↓ −1   Espace stand   Q quitter   |   Paliers ±{cfg.max_level}')
    print(f'Une pression brève par palier. Retour à stand après {cfg.idle_s:g} s sans action.')
    previous = termios.tcgetattr(fd)
    next_keep = 0.0
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            key = read_key(fd)
            now = time.monotonic()
            if key == 'exit':
                break
            command = None
            if (steps.level and now > next_keep + 0.4) or steps.expired(now) or key == 'stand':
                command = steps.halt(now)
            elif key in (-1, 1):
                command = steps.press(key, now)
            if command:
                pub.publish(String(data=command))
                print(f'Palier demandé {steps.level:+d}  ({command})  {abs(steps.level) * 0.5:g} Hz', flush=True)
                next_keep = now + cfg.heartbeat_s
            elif steps.level and now >= next_keep:
                pub.publish(String(data='keep'))
                next_keep = now + cfg.heartbeat_s
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)
        if rclpy.ok():
            pub.publish(String(data='stand'))


def main(args=None):
    if not sys.stdin.isatty():
        raise SystemExit('Terminal interactif requis.')
    rclpy.init(args=args)
    node = Node('telecommande')
    try:
        drive(node, sys.stdin.fileno())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
