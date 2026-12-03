#!/usr/bin/env python3
"""
Ballistic Parabolic Projectile & Swarm / Salvo Attack Simulator.

Computes exact initial 3D launch velocity (vx, vy, vz) under Gazebo gravity (g = 9.81 m/s^2)
so projectiles launched from 15~30m outside the hemisphere dome follow realistic parabolic
trajectories landing directly inside the protected ground base unless intercepted!

Attack Modes:
  - single : Launch 1 ballistic projectile from a random (or fixed) azimuth.
  - swarm  : Launch 3~8+ ballistic projectiles simultaneously (--interval 0) or in rapid
             staggered salvos (--interval 0.3~1.0s) from multiple azimuths.

Outputs final summary:
  [총 발사 수 / 요격 성공 수 / 지상 피격(실패) 수 / 방어 성공률 / 아군 충돌 수]
"""

import argparse
import json
import math
import random
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


G = 9.81


def solve_ballistic_velocity(
    p_start: Tuple[float, float, float],
    p_target: Tuple[float, float, float],
    flight_time: float,
) -> Tuple[float, float, float]:
    """
    Exact initial velocity (vx, vy, vz) to travel from p_start to p_target in flight_time (s)
    under uniform vertical gravity g = 9.81 m/s^2:
      x(T) = x0 + vx*T
      y(T) = y0 + vy*T
      z(T) = z0 + vz*T - 0.5*g*T^2
    """
    t = max(0.5, float(flight_time))
    vx = (p_target[0] - p_start[0]) / t
    vy = (p_target[1] - p_start[1]) / t
    vz = (p_target[2] - p_start[2] + 0.5 * G * t * t) / t
    return vx, vy, vz


class BallisticAttackNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__('ballistic_attack_node')
        self.args = args
        self.spawn_pub = self.create_publisher(String, '/sim/spawn_intruder', 50)

        self.launched_ids: List[str] = []
        self.results: Dict[str, dict] = {}
        self.friendly_collisions: List[dict] = []

        self.create_subscription(String, '/defender/status', self._status_cb, 50)
        self.create_subscription(String, '/sim/collision', self._collision_cb, 50)
        self.create_subscription(String, '/sim/ground_impact', self._ground_impact_cb, 50)
        self.create_subscription(String, '/sim/friendly_collision', self._friendly_col_cb, 30)

    def _record_intercept(self, intr_id: str, defender: str, dist: float, pos: list, reason: str) -> None:
        if intr_id not in self.launched_ids or intr_id in self.results:
            return
        self.results[intr_id] = {
            'outcome': 'INTERCEPTED',
            'defender': defender,
            'distance': round(dist, 3),
            'position': pos,
            'reason': reason,
        }
        pos_str = f'({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})' if len(pos) == 3 else ''
        self.get_logger().info(
            f'  [요격 성공] {intr_id} <- {defender} 요격! (dist={dist:.2f}m, pos={pos_str})'
        )

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get('event') == 'INTERCEPT_SUCCESS':
            self._record_intercept(
                intr_id=data.get('intruder', ''),
                defender=data.get('defender', 'defender'),
                dist=float(data.get('distance', 0.0)),
                pos=data.get('position', []),
                reason=data.get('reason', 'INTERCEPT'),
            )

    def _collision_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        pos = [float(data.get('x', 0.0)), float(data.get('y', 0.0)), float(data.get('z', 0.0))]
        self._record_intercept(
            intr_id=data.get('intruder', ''),
            defender=data.get('defender', 'defender'),
            dist=float(data.get('distance', 0.0)),
            pos=pos,
            reason='GAZEBO_PHYSICAL_COLLISION',
        )

    def _ground_impact_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        intr_id = data.get('intruder', '')
        if intr_id not in self.launched_ids or intr_id in self.results:
            return
        pos = [float(data.get('x', 0.0)), float(data.get('y', 0.0)), float(data.get('z', 0.0))]
        r_center = float(data.get('dist_from_center', 0.0))
        self.results[intr_id] = {
            'outcome': 'GROUND_IMPACT',
            'position': pos,
            'dist_from_center': round(r_center, 2),
        }
        self.get_logger().error(
            f'  [방어 실패 / 지상 피격!] {intr_id} 지면 낙하! pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}), 중심거리={r_center:.2f}m'
        )

    def _friendly_col_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            data = {'raw': msg.data}
        self.friendly_collisions.append(data)
        self.get_logger().error(f'  [아군 충돌 감지!] {data}')

    def _generate_salvo_plan(self) -> List[dict]:
        count = 1 if self.args.mode == 'single' else max(1, self.args.count)
        salvo_tag = int(time.time()) % 10000
        base_az = random.uniform(0.0, 360.0) if self.args.azimuth is None else self.args.azimuth

        plan = []
        for i in range(count):
            # Spread salvo azimuths around 360 degrees for realistic multi-axis saturation attack
            if self.args.azimuth is not None and count == 1:
                az_deg = self.args.azimuth
            else:
                sector = (360.0 / count) * i
                az_deg = (base_az + sector + random.uniform(-18.0, 18.0)) % 360.0

            launch_dist = (
                self.args.launch_dist
                if self.args.launch_dist is not None
                else random.uniform(self.args.dist_min, self.args.dist_max)
            )
            az_rad = math.radians(az_deg)
            sx = launch_dist * math.cos(az_rad)
            sy = launch_dist * math.sin(az_rad)
            sz = random.uniform(0.6, 1.4)

            # Target random coordinate inside protected ground zone (R <= target_radius)
            tr = random.uniform(0.0, self.args.target_radius)
            tang = random.uniform(0.0, 2.0 * math.pi)
            tx = tr * math.cos(tang)
            ty = tr * math.sin(tang)
            tz = 0.0

            # Flight time scaled gently with launch distance for natural high-arc mortar parabola
            if self.args.flight_time is not None:
                tof = self.args.flight_time
            else:
                tof = max(2.1, min(3.3, 1.55 + 0.055 * launch_dist + random.uniform(-0.15, 0.15)))

            vx, vy, vz = solve_ballistic_velocity((sx, sy, sz), (tx, ty, tz), tof)
            apex_z = sz + (vz * vz) / (2.0 * G)
            speed0 = math.sqrt(vx * vx + vy * vy + vz * vz)

            uid = f'intruder_b{salvo_tag}_{i + 1}'
            plan.append({
                'name': uid,
                'model_type': self.args.model,
                'x': round(sx, 3),
                'y': round(sy, 3),
                'z': round(sz, 3),
                'vx': round(vx, 3),
                'vy': round(vy, 3),
                'vz': round(vz, 3),
                'gravity': True,
                'multi': True,
                '_meta': {
                    'az_deg': az_deg,
                    'launch_dist': launch_dist,
                    'target': (tx, ty, tz),
                    'tof': tof,
                    'apex_z': apex_z,
                    'speed0': speed0,
                },
            })
        return plan

    def run_attack(self) -> int:
        # Wait for Gazebo SimSpawnerPlugin discovery
        deadline = time.monotonic() + 10.0
        while self.spawn_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.spawn_pub.get_subscription_count() == 0:
            self.get_logger().error('No subscriber on /sim/spawn_intruder! Is dome_defense.launch.py running?')
            return 1

        plan = self._generate_salvo_plan()
        total = len(plan)

        mode_desc = (
            'SINGLE (단발 탄도 공격)'
            if self.args.mode == 'single'
            else f'SWARM (군집 공격 {total}발, 간격={self.args.interval:.2f}s)'
        )
        self.get_logger().info(
            '============================================================\n'
            f'  탄도 발사체 공격 개시 | 모드: {mode_desc}\n'
            f'  모델: {self.args.model} | 중력: g={G} m/s^2 | 보호 목표 반경: {self.args.target_radius:.1f} m\n'
            '============================================================'
        )

        # Launch projectiles (simultaneously if interval == 0, else staggered)
        for idx, item in enumerate(plan, start=1):
            meta = item.pop('_meta')
            self.launched_ids.append(item['name'])

            msg = String()
            msg.data = json.dumps(item)
            self.spawn_pub.publish(msg)

            self.get_logger().info(
                f'  [발사 {idx}/{total}] {item["name"]} | '
                f'발사점=({item["x"]:.1f}, {item["y"]:.1f}, {item["z"]:.1f}) (거리 {meta["launch_dist"]:.1f}m, az={meta["az_deg"]:.0f}°) | '
                f'초기속도=({item["vx"]:.1f}, {item["vy"]:.1f}, {item["vz"]:.1f}) ({meta["speed0"]:.1f}m/s) | '
                f'정점고도={meta["apex_z"]:.1f}m | 예상비행={meta["tof"]:.2f}s'
            )

            # Spin while waiting for next launch in salvo
            if idx < total:
                wait_s = self.args.interval
                if self.args.interval_jitter > 0.0:
                    wait_s = max(0.0, wait_s + random.uniform(-self.args.interval_jitter, self.args.interval_jitter))
                if wait_s <= 0.0:
                    rclpy.spin_once(self, timeout_sec=0.01)
                else:
                    t_next = time.monotonic() + wait_s
                    while time.monotonic() < t_next:
                        rclpy.spin_once(self, timeout_sec=0.02)

        # Wait until all projectiles are either intercepted or hit the ground
        max_wait = time.monotonic() + self.args.timeout
        while len(self.results) < total and time.monotonic() < max_wait:
            rclpy.spin_once(self, timeout_sec=0.04)

        # Tally summary
        intercepted = sum(1 for r in self.results.values() if r['outcome'] == 'INTERCEPTED')
        ground_hits = sum(1 for r in self.results.values() if r['outcome'] == 'GROUND_IMPACT')
        unresolved = total - len(self.results)
        success_rate = (100.0 * intercepted / total) if total > 0 else 0.0
        friendly_cols = len(self.friendly_collisions)

        # Per-defender intercept count breakdown
        def_counts: Dict[str, int] = {}
        for r in self.results.values():
            if r['outcome'] == 'INTERCEPTED':
                d = r.get('defender', 'unknown')
                def_counts[d] = def_counts.get(d, 0) + 1
        breakdown = ', '.join(f'{k}:{v}' for k, v in sorted(def_counts.items())) or '없음'

        self.get_logger().info(
            '\n'
            '============================================================\n'
            '  [탄도 방어 시뮬레이션 최종 결과 요약]\n'
            f'  - 공격 모드            : {mode_desc}\n'
            f'  - 총 발사 수           : {total} 발\n'
            f'  - 요격 성공 수         : {intercepted} 발\n'
            f'  - 지상 피격(방어실패)  : {ground_hits} 발'
            + (f' (미판정: {unresolved} 발)' if unresolved > 0 else '') + '\n'
            f'  - 방어 성공률          : {success_rate:.1f}%\n'
            f'  - 요격 담당 드론 분포  : {breakdown}\n'
            f'  - 아군 드론 충돌 수    : {friendly_cols} 회\n'
            '============================================================'
        )

        return 0 if (intercepted == total and friendly_cols == 0) else 2


def parse_args(argv):
    parser = argparse.ArgumentParser(description='Ballistic Single & Swarm/Salvo Attack Simulator')
    parser.add_argument(
        '--mode',
        choices=['single', 'swarm'],
        default='swarm',
        help='Attack mode: single (1 projectile) or swarm (multi-projectile salvo, default: swarm)',
    )
    parser.add_argument('--count', type=int, default=6, help='Number of projectiles in swarm mode (3~8+, default: 6)')
    parser.add_argument(
        '--interval',
        type=float,
        default=0.45,
        help='Launch interval in seconds for swarm mode (0.0 = simultaneous, 0.3~1.0 = rapid salvo, default: 0.45)',
    )
    parser.add_argument('--interval-jitter', type=float, default=0.1, help='Random jitter (+/- s) on launch interval')
    parser.add_argument(
        '--model',
        choices=['mortar', 'sphere', 'box'],
        default='mortar',
        help='Ballistic projectile visual model (default: mortar)',
    )
    parser.add_argument('--dist-min', type=float, default=16.0, help='Min launch distance from center in m (default: 16.0)')
    parser.add_argument('--dist-max', type=float, default=24.0, help='Max launch distance from center in m (default: 24.0)')
    parser.add_argument('--launch-dist', type=float, default=None, help='Fixed launch distance in m')
    parser.add_argument('--azimuth', type=float, default=None, help='Fixed launch azimuth in degrees (single mode or start angle)')
    parser.add_argument('--target-radius', type=float, default=3.4, help='Protected ground target scatter radius in m (default: 3.4)')
    parser.add_argument('--flight-time', type=float, default=None, help='Fixed ballistic flight time in seconds')
    parser.add_argument('--timeout', type=float, default=12.0, help='Max seconds to wait for all projectiles to resolve')
    known, _ = parser.parse_known_args(argv)
    return known


def main(argv=None) -> None:
    if argv is None:
        argv = sys.argv[1:]
    args = parse_args(argv)
    rclpy.init(args=None)
    node = BallisticAttackNode(args)
    rc = 0
    try:
        rc = node.run_attack()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
