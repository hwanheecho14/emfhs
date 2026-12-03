#!/usr/bin/env python3
"""
Multi-mode 3D Intruder Spawner & Automated Defense Verification Tester.

Modes:
  1. --mode dome   (default): Launches intruders from outside the hemisphere dome
                              (random 360 deg azimuth, 10~80 deg elevation) aimed
                              straight into the protected ground base at (0, 0, 0).
                              Verifies: 100% interception, 0 friendly collisions, 0 ground breaches.
  2. --mode single : Launches intruders toward single defender hovering at (0, 0, 5).
  3. Custom exact launch: --pos X Y Z --vel VX VY VZ [--gravity]

Examples:
  ros2 run drone_intercept_sim intruder_tester.py --mode dome --count 6 --speed 5.0
  ros2 run drone_intercept_sim intruder_tester.py --mode dome --count 1 --azimuth 135 --elevation 65 --model sphere
  ros2 run drone_intercept_sim intruder_tester.py --pos 14 2 9 --vel -5.5 -0.8 -3.0 --model drone
"""

import argparse
import json
import math
import random
import sys
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class IntruderTesterNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__('intruder_tester_node')
        self.args = args
        self.spawn_pub = self.create_publisher(String, '/sim/spawn_intruder', 10)

        self.last_intercept_event: Optional[dict] = None
        self.friendly_collisions: List[dict] = []
        self.current_intruder_min_z: float = float('inf')
        self.ground_breached_current: bool = False
        self.ground_breach_count: int = 0
        self.defender_ready_for_next = True
        self.last_winner: str = ''

        self.create_subscription(String, '/defender/status', self._status_cb, 30)
        self.create_subscription(String, '/sim/friendly_collision', self._friendly_col_cb, 20)
        self.create_subscription(Odometry, '/intruder/odom', self._intruder_odom_cb, 20)

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        event = data.get('event', '')
        if event == 'INTERCEPT_SUCCESS':
            self.last_intercept_event = data
            self.last_winner = data.get('defender', '')
            self.defender_ready_for_next = False
        elif event in ('HOVERING', 'READY'):
            if not self.last_winner or data.get('defender', '') == self.last_winner:
                self.defender_ready_for_next = True
        self.last_winner: str = ''

    def _friendly_col_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            data = {'raw': msg.data}
        self.friendly_collisions.append(data)
        self.get_logger().error(f'[SAFETY VIOLATION] Friendly collision detected: {data}')

    def _intruder_odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        if p.z < self.current_intruder_min_z:
            self.current_intruder_min_z = p.z
        # In dome mode, check if intruder breached the protected ground zone (r < 4m, z < 1.0m)
        if self.args.mode == 'dome' and self.last_intercept_event is None:
            if math.hypot(p.x, p.y) < 4.0 and p.z < 1.0:
                self.ground_breached_current = True

    def _build_spawn_payload(self, wave_idx: int) -> dict:
        model_type = self.args.model
        if model_type == 'random':
            model_type = random.choice(['drone', 'sphere', 'box'])

        # Exact manual position & velocity mode
        if self.args.pos is not None and self.args.vel is not None:
            sx, sy, sz = self.args.pos
            vx, vy, vz = self.args.vel
            self.get_logger().info(
                f'[WAVE {wave_idx}/{self.args.count}] Custom spawn {model_type} at '
                f'({sx:.2f}, {sy:.2f}, {sz:.2f}) vel=({vx:.2f}, {vy:.2f}, {vz:.2f}) gravity={self.args.gravity}'
            )
            return {
                'model_type': model_type,
                'x': round(sx, 3), 'y': round(sy, 3), 'z': round(sz, 3),
                'vx': round(vx, 3), 'vy': round(vy, 3), 'vz': round(vz, 3),
                'gravity': bool(self.args.gravity),
            }

        if self.args.mode == 'dome':
            # Attack the protected ground zone (0, 0, 0) from outside the 8m hemisphere
            dist = self.args.spawn_dist if self.args.spawn_dist is not None else 15.0
            # Sweep diverse angles across waves if not explicitly fixed
            if self.args.azimuth is not None:
                az_deg = self.args.azimuth
            else:
                # Spread waves evenly around 360 deg + jitter for comprehensive dome verification
                sector = (360.0 / max(self.args.count, 1)) * (wave_idx - 1)
                az_deg = (sector + random.uniform(-25.0, 25.0)) % 360.0

            if self.args.elevation is not None:
                el_deg = self.args.elevation
            else:
                # Mix low-angle, mid-angle, and steep top-down dive attacks (12 ~ 82 deg)
                preset_els = [16.0, 35.0, 58.0, 78.0, 22.0, 48.0]
                base_el = preset_els[(wave_idx - 1) % len(preset_els)]
                el_deg = max(10.0, min(85.0, base_el + random.uniform(-5.0, 5.0)))

            az = math.radians(az_deg)
            el = math.radians(el_deg)

            sx = dist * math.cos(el) * math.cos(az)
            sy = dist * math.cos(el) * math.sin(az)
            sz = max(1.5, dist * math.sin(el))

            # Aim inside the protected ground pad (radius <= 2.5m, z = 0.5 ~ 1.5m)
            aim_r = random.uniform(0.0, min(2.5, self.args.miss_offset))
            aim_ang = random.uniform(0.0, 2.0 * math.pi)
            aim_x = aim_r * math.cos(aim_ang)
            aim_y = aim_r * math.sin(aim_ang)
            aim_z = random.uniform(0.5, 1.4)
        else:
            # Single-drone mode centered at (target_x, target_y, target_z)
            cx, cy, cz = self.args.target_x, self.args.target_y, self.args.target_z
            dist = self.args.spawn_dist if self.args.spawn_dist is not None else 10.0
            az_deg = self.args.azimuth if self.args.azimuth is not None else random.uniform(0.0, 360.0)
            el_deg = self.args.elevation if self.args.elevation is not None else random.uniform(-20.0, 40.0)
            az, el = math.radians(az_deg), math.radians(el_deg)

            sx = cx + dist * math.cos(el) * math.cos(az)
            sy = cy + dist * math.cos(el) * math.sin(az)
            sz = max(1.0, cz + dist * math.sin(el))

            aim_x = cx + random.uniform(-self.args.miss_offset, self.args.miss_offset)
            aim_y = cy + random.uniform(-self.args.miss_offset, self.args.miss_offset)
            aim_z = max(1.0, cz + random.uniform(-self.args.miss_offset, self.args.miss_offset))

        dx, dy, dz = aim_x - sx, aim_y - sy, aim_z - sz
        norm = math.sqrt(dx * dx + dy * dy + dz * dz)
        vx = dx / norm * self.args.speed
        vy = dy / norm * self.args.speed
        vz = dz / norm * self.args.speed

        self.get_logger().info(
            f'[WAVE {wave_idx}/{self.args.count}] Spawned {model_type} at '
            f'({sx:.2f}, {sy:.2f}, {sz:.2f}) | az={az_deg:.1f} deg, el={el_deg:.1f} deg | '
            f'speed={self.args.speed:.1f} m/s -> target ({aim_x:.2f}, {aim_y:.2f}, {aim_z:.2f})'
        )
        return {
            'model_type': model_type,
            'x': round(sx, 3), 'y': round(sy, 3), 'z': round(sz, 3),
            'vx': round(vx, 3), 'vy': round(vy, 3), 'vz': round(vz, 3),
            'gravity': bool(self.args.gravity),
        }

    def run_waves(self) -> int:
        deadline = time.monotonic() + 10.0
        while self.spawn_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.spawn_pub.get_subscription_count() == 0:
            self.get_logger().error(
                'No subscriber on /sim/spawn_intruder! Is Gazebo simulation running?'
            )
            return 1

        passed = 0
        for wave in range(1, self.args.count + 1):
            self.last_intercept_event = None
            self.current_intruder_min_z = float('inf')
            self.ground_breached_current = False

            payload = self._build_spawn_payload(wave)
            msg = String()
            msg.data = json.dumps(payload)
            self.spawn_pub.publish(msg)

            t_end = time.monotonic() + self.args.timeout
            while self.last_intercept_event is None and time.monotonic() < t_end:
                rclpy.spin_once(self, timeout_sec=0.05)

            if self.ground_breached_current:
                self.ground_breach_count += 1

            if self.last_intercept_event is not None and not self.ground_breached_current:
                passed += 1
                pos = self.last_intercept_event.get('position', [])
                pos_str = f'({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})' if len(pos) == 3 else ''
                self.get_logger().info(
                    f'[WAVE {wave} PASS] Intercepted by {self.last_intercept_event.get("defender", "defender")} | '
                    f'dist={self.last_intercept_event.get("distance")}m | '
                    f'elapsed={self.last_intercept_event.get("elapsed_sec")}s | pos={pos_str}'
                )
            elif self.ground_breached_current:
                self.get_logger().error(f'[WAVE {wave} FAIL] Protected ground zone was breached!')
            else:
                self.get_logger().error(f'[WAVE {wave} FAIL] Timed out waiting for interception!')

            if wave < self.args.count:
                t_ret = time.monotonic() + 8.0
                while not self.defender_ready_for_next and time.monotonic() < t_ret:
                    rclpy.spin_once(self, timeout_sec=0.1)
                t_pause = time.monotonic() + self.args.pause
                while time.monotonic() < t_pause:
                    rclpy.spin_once(self, timeout_sec=0.05)

        fc_count = len(self.friendly_collisions)
        self.get_logger().info(
            '============================================================\n'
            f'  DOME DEFENSE TEST SUMMARY\n'
            f'  - Intercepted Waves   : {passed}/{self.args.count}\n'
            f'  - Ground Breaches     : {self.ground_breach_count}\n'
            f'  - Friendly Collisions : {fc_count}\n'
            '============================================================'
        )
        return 0 if (passed == self.args.count and fc_count == 0 and self.ground_breach_count == 0) else 2


def parse_args(argv):
    parser = argparse.ArgumentParser(description='Spawn 3D intruders to test single or dome drone defense')
    parser.add_argument('--mode', choices=['dome', 'single'], default='dome', help='Attack mode (default: dome)')
    parser.add_argument('--count', type=int, default=5, help='Number of intruder waves (default: 5)')
    parser.add_argument(
        '--model',
        choices=['drone', 'sphere', 'box', 'random'],
        default='random',
        help='Intruder model type (default: random)',
    )
    parser.add_argument('--speed', type=float, default=5.0, help='Intruder speed in m/s (default: 5.0)')
    parser.add_argument('--spawn-dist', type=float, default=None, help='Spawn distance from center in m')
    parser.add_argument('--azimuth', type=float, default=None, help='Fixed azimuth angle in degrees')
    parser.add_argument('--elevation', type=float, default=None, help='Fixed elevation angle in degrees')
    parser.add_argument('--miss-offset', type=float, default=2.0, help='Target scatter radius in m (default: 2.0)')
    parser.add_argument('--pos', nargs=3, type=float, default=None, metavar=('X', 'Y', 'Z'), help='Exact start position')
    parser.add_argument('--vel', nargs=3, type=float, default=None, metavar=('VX', 'VY', 'VZ'), help='Exact velocity vector')
    parser.add_argument('--gravity', action='store_true', help='Enable Gazebo gravity (parabolic projectile)')
    parser.add_argument('--target-x', type=float, default=0.0, help='Single-mode target X')
    parser.add_argument('--target-y', type=float, default=0.0, help='Single-mode target Y')
    parser.add_argument('--target-z', type=float, default=5.0, help='Single-mode target Z')
    parser.add_argument('--timeout', type=float, default=14.0, help='Per-wave timeout in s (default: 14.0)')
    parser.add_argument('--pause', type=float, default=1.0, help='Pause between waves in s (default: 1.0)')
    known, _ = parser.parse_known_args(argv)
    return known


def main(argv=None) -> None:
    if argv is None:
        argv = sys.argv[1:]
    args = parse_args(argv)
    rclpy.init(args=None)
    node = IntruderTesterNode(args)
    rc = 0
    try:
        rc = node.run_waves()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
