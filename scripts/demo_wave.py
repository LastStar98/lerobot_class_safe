#!/usr/bin/env python3
"""SO-101 팔로워 웨이브 데모.

캘리브레이션 기준의 안전한 범위 내에서 부드럽게 움직이는 데모.
가동범위 50% 사용.
"""

import math
import os
import time
from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig
from common import HOME_POS, move_to_pose, print_config

PORT = os.getenv("FOLLOWER_PORT", "/dev/ttyACM0")
ROBOT_ID = os.getenv("FOLLOWER_ID", "my_follower_arm")
DURATION = 15.0     # 총 재생 시간 (초)
FPS = 30
RANGE_USE = 0.5     # 가동범위의 50%만 사용

def compute_amplitudes(robot):
    """Use HOME_POS as the repeatable base pose and keep motion inside limits."""
    MAX_RES = 4095
    amps = {}
    for name, cal in robot.bus.calibration.items():
        mid = (cal.range_min + cal.range_max) / 2
        if name == "gripper":
            lo, hi = 0.0, 100.0
        else:
            lo = (cal.range_min - mid) * 360 / MAX_RES
            hi = (cal.range_max - mid) * 360 / MAX_RES
        base = max(lo, min(hi, HOME_POS[name]))
        amp = max(0.0, min(base - lo, hi - base) * RANGE_USE)
        amps[name] = (base, amp)
    return amps

def main():
    config = SOFollowerRobotConfig(port=PORT, id=ROBOT_ID, use_degrees=True)
    robot = SOFollower(config)
    print_config("config", [
        ("FOLLOWER_PORT", PORT),
        ("FOLLOWER_ID", ROBOT_ID),
    ])
    robot.connect()

    amps = compute_amplitudes(robot)
    print("각 관절 동작:")
    for name, (c, a) in amps.items():
        print(f"  {name}: base={c:+.1f}, amplitude=±{a:.1f}")

    # Move to the same pose used at shutdown so repeated demos start cleanly.
    rest_pose = {f"{n}.pos": base for n, (base, _) in amps.items()}
    print("\n[rest pose move 3s]")
    move_to_pose(robot, rest_pose, duration=3.0, steps=90)
    time.sleep(1.0)

    # 웨이브: 각 관절마다 다른 위상으로 사인파 움직임
    phases = {
        "shoulder_pan":  0.0,
        "shoulder_lift": 1.0,
        "elbow_flex":    2.0,
        "wrist_flex":    3.0,
        "wrist_roll":    4.0,
        "gripper":       5.0,
    }
    freq = 0.3  # Hz

    print(f"\n[웨이브 {DURATION}초] Ctrl+C로 중단")
    FADE = 2.0  # 시작/끝 페이드 시간 (초)
    t0 = time.perf_counter()
    dt = 1.0 / FPS
    try:
        while True:
            t = time.perf_counter() - t0
            if t >= DURATION:
                break
            # amplitude envelope: 0 -> 1 -> 0 (fade in/out)
            if t < FADE:
                env = t / FADE
            elif t > DURATION - FADE:
                env = (DURATION - t) / FADE
            else:
                env = 1.0
            action = {}
            for name, (center, amp) in amps.items():
                val = center + env * amp * math.sin(2 * math.pi * freq * t + phases[name])
                action[f"{name}.pos"] = val
            robot.send_action(action)
            time.sleep(dt)
    finally:
        print("\n[rest pose return]")
        move_to_pose(robot, rest_pose, duration=3.0, steps=90)
        time.sleep(0.5)  # 토크 꺼지기 전 안정화
        robot.disconnect()
        print("[완료]")


if __name__ == "__main__":
    main()
