#!/usr/bin/env python3
"""Shared helpers for the SO-101 class scripts."""

from datetime import datetime
from pathlib import Path
import time


JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

HOME_POS = {
    "shoulder_pan": 0.3,
    "shoulder_lift": -36.0,
    "elbow_flex": 36.2,
    "wrist_flex": -41.7,
    "wrist_roll": -0.1,
    "gripper": 2.7,
}


def pos_key(name):
    return f"{name}.pos"


def get_pos(robot):
    obs = robot.get_observation()
    return {k: v for k, v in obs.items() if k.endswith(".pos")}


def home_pose(limits=None):
    pose = {}
    for name, value in HOME_POS.items():
        if limits and name in limits:
            lo, hi = limits[name]
            value = max(lo, min(hi, value))
        pose[pos_key(name)] = value
    return pose


def move_to_pose(robot, target, duration=3.0, steps=90, stop_requested=None):
    start = get_pos(robot)
    keys = [key for key in start if key in target]
    steps = max(1, int(steps))
    for i in range(1, steps + 1):
        if stop_requested is not None and stop_requested():
            return False
        alpha = i / steps
        action = dict(start)
        for key in keys:
            action[key] = start[key] + (target[key] - start[key]) * alpha
        robot.send_action(action)
        time.sleep(duration / steps)
    return True


def timestamped_backup(path, label):
    path = Path(path)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = path.with_name(f"{path.name}.{label}.{timestamp}.bak")
    counter = 1
    while backup.exists():
        backup = path.with_name(f"{path.name}.{label}.{timestamp}.{counter}.bak")
        counter += 1
    backup.write_bytes(path.read_bytes())
    return backup


def print_config(title, items):
    print(f"[{title}]")
    for name, value in items:
        print(f"  {name}: {value}")


def connect_device(device):
    connect = getattr(device, "connect", None)
    if callable(connect):
        connect()
    else:
        device.bus.connect()
