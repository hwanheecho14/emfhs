#!/usr/bin/env python3
"""
ROS 2 (rclpy) 3D Drone Detection & Interception Controller Node
Upgraded for:
  - Multi-threat concurrent tracking (/fleet/intruders_state)
  - Ballistic gravity-compensated 3D lead pursuit (g = -9.81 m/s^2)
  - Decentralized multi-target distribution (/fleet/claims: prefer unclaimed threats)
  - Strict Friend-or-Foe Identification (IFF: ONLY intruder_*, NEVER defender_*)
  - Real-time 3D APF Inter-Defender Collision Avoidance (/fleet/defenders_odom)
  - Instant despawn trigger on distance-threshold intercept + swift return to hemisphere home
"""

import json
import math
import re
import time
from typing import Dict, Optional, Set, Tuple

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker


GRAVITY_Z = -9.81


def _extract_numeric_id(name: str) -> int:
    m = re.search(r'(\d+)$', name)
    return int(m.group(1)) if m else 0


class DroneInterceptorNode(Node):
    STATE_HOVERING = 'HOVERING'
    STATE_INTERCEPTING = 'INTERCEPTING'
    STATE_INTERCEPTED = 'INTERCEPTED'
    STATE_RETURNING = 'RETURNING'

    def __init__(self, node_name: str = 'drone_interceptor_node', overrides: Optional[dict] = None) -> None:
        super().__init__(node_name)
        ov = overrides or {}

        # Identity & topic parameters
        self.declare_parameter('drone_name', ov.get('drone_name', 'defender_drone'))
        self.declare_parameter('cmd_vel_topic', ov.get('cmd_vel_topic', '/defender/cmd_vel'))
        self.declare_parameter('odom_topic', ov.get('odom_topic', '/defender/odom'))
        self.declare_parameter('target_prefix', ov.get('target_prefix', 'intruder_'))
        self.declare_parameter('friendly_prefix', ov.get('friendly_prefix', 'defender_'))

        # Detection & interception parameters
        self.declare_parameter('detection_radius', float(ov.get('detection_radius', 5.0)))
        self.declare_parameter('intercept_threshold', float(ov.get('intercept_threshold', 0.35)))
        self.declare_parameter('max_speed', float(ov.get('max_speed', 18.0)))
        self.declare_parameter('return_speed', float(ov.get('return_speed', 7.5)))
        self.declare_parameter('hover_kp', float(ov.get('hover_kp', 2.8)))
        self.declare_parameter('home_x', float(ov.get('home_x', 0.0)))
        self.declare_parameter('home_y', float(ov.get('home_y', 0.0)))
        self.declare_parameter('home_z', float(ov.get('home_z', 5.0)))
        self.declare_parameter('use_lead_pursuit', bool(ov.get('use_lead_pursuit', True)))
        self.declare_parameter('auto_return_home', bool(ov.get('auto_return_home', True)))
        self.declare_parameter('return_delay', float(ov.get('return_delay', 0.6)))
        self.declare_parameter('clear_after_intercept', bool(ov.get('clear_after_intercept', True)))
        self.declare_parameter('control_rate', float(ov.get('control_rate', 45.0)))

        # Friendly collision avoidance & multi-target coordination
        self.declare_parameter('enable_coordination', bool(ov.get('enable_coordination', True)))
        self.declare_parameter('safety_radius', float(ov.get('safety_radius', 2.0)))
        self.declare_parameter('hard_min_sep', float(ov.get('hard_min_sep', 1.1)))
        self.declare_parameter('repulsion_gain', float(ov.get('repulsion_gain', 6.0)))
        self.declare_parameter('publish_markers', bool(ov.get('publish_markers', True)))
        self.declare_parameter('quiet_startup', bool(ov.get('quiet_startup', False)))

        self.drone_name = str(self.get_parameter('drone_name').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.target_prefix = str(self.get_parameter('target_prefix').value)
        self.friendly_prefix = str(self.get_parameter('friendly_prefix').value)
        self.drone_num_id = _extract_numeric_id(self.drone_name)

        self.detection_radius = float(self.get_parameter('detection_radius').value)
        self.intercept_threshold = float(self.get_parameter('intercept_threshold').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.return_speed = float(self.get_parameter('return_speed').value)
        self.hover_kp = float(self.get_parameter('hover_kp').value)
        self.home_pos = (
            float(self.get_parameter('home_x').value),
            float(self.get_parameter('home_y').value),
            float(self.get_parameter('home_z').value),
        )
        self.use_lead_pursuit = bool(self.get_parameter('use_lead_pursuit').value)
        self.auto_return_home = bool(self.get_parameter('auto_return_home').value)
        self.return_delay = float(self.get_parameter('return_delay').value)
        self.clear_after_intercept = bool(self.get_parameter('clear_after_intercept').value)
        control_rate = float(self.get_parameter('control_rate').value)

        self.enable_coordination = bool(self.get_parameter('enable_coordination').value)
        self.safety_radius = float(self.get_parameter('safety_radius').value)
        self.hard_min_sep = float(self.get_parameter('hard_min_sep').value)
        self.repulsion_gain = float(self.get_parameter('repulsion_gain').value)
        self.publish_markers = bool(self.get_parameter('publish_markers').value)
        quiet_startup = bool(self.get_parameter('quiet_startup').value)

        # Runtime state
        self.state = self.STATE_HOVERING
        self.defender_pos: Optional[Tuple[float, float, float]] = None
        self.friendly_positions: Dict[str, Tuple[float, float, float]] = {}

        # Multi-threat tracking: intruder_id -> {'pos': (x,y,z), 'vel': (vx,vy,vz), 'gravity': bool, 'rx': ts}
        self.active_intruders: Dict[str, dict] = {}
        self.resolved_ids: Set[str] = set()
        self.current_target_id: str = ''

        # Cooperative target claims: intruder_id -> (defender_name, dist, timestamp)
        self.fleet_claims: Dict[str, Tuple[str, float, float]] = {}
        self.last_claim_pub: float = 0.0

        self.detect_start_time: float = 0.0
        self.intercept_done_time: float = 0.0
        self.last_progress_log: float = 0.0

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.status_pub = self.create_publisher(String, '/defender/status', 30)
        self.claim_pub = self.create_publisher(String, '/fleet/claims', 30)
        self.stop_intruder_pub = self.create_publisher(Empty, '/sim/stop_intruder', 10)
        self.clear_intruder_by_name_pub = self.create_publisher(String, '/sim/clear_intruder_by_name', 30)
        self.marker_pub = self.create_publisher(Marker, '/defender/viz_markers', 20)

        # Subscribers
        self.create_subscription(Odometry, self.odom_topic, self._defender_odom_cb, 10)
        self.create_subscription(String, '/fleet/intruders_state', self._intruders_state_cb, 20)
        self.create_subscription(Odometry, '/intruder/odom', self._legacy_intruder_odom_cb, 10)
        self.create_subscription(String, '/fleet/defenders_odom', self._fleet_odom_cb, 20)
        self.create_subscription(String, '/fleet/claims', self._claim_cb, 30)
        self.create_subscription(String, '/sim/collision', self._collision_cb, 30)
        self.create_subscription(String, '/sim/ground_impact', self._ground_impact_cb, 30)
        self.create_subscription(String, '/defender/status', self._fleet_status_cb, 30)

        # Control loop timer
        self.timer = self.create_timer(1.0 / max(control_rate, 1.0), self._control_loop)
        if self.publish_markers:
            self.viz_timer = self.create_timer(0.3, self._publish_rviz_markers)

        if not quiet_startup:
            self.get_logger().info(
                '============================================================\n'
                f'  3D Ballistic & Swarm Drone Interceptor [{self.drone_name}]\n'
                f'  Home Hover Position : {self.home_pos} m\n'
                f'  Detection Radius (R): {self.detection_radius:.2f} m | Max Speed: {self.max_speed:.1f} m/s\n'
                f'  IFF Filter          : ONLY "{self.target_prefix}*" (ignore "{self.friendly_prefix}*")\n'
                f'  Friendly Avoidance  : safety={self.safety_radius:.1f}m, hard_min={self.hard_min_sep:.1f}m\n'
                '============================================================'
            )
        self._publish_status('READY', f'{self.drone_name} online', target_id='')

    def _is_valid_hostile(self, entity_id: str) -> bool:
        if not entity_id:
            return False
        if entity_id == self.drone_name or entity_id.startswith(self.friendly_prefix):
            return False
        return entity_id.startswith(self.target_prefix)

    def _defender_odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.defender_pos = (p.x, p.y, p.z)

    def _fleet_odom_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        for name, coords in data.items():
            if name != self.drone_name and isinstance(coords, list) and len(coords) == 3:
                self.friendly_positions[name] = (float(coords[0]), float(coords[1]), float(coords[2]))

    def _intruders_state_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        now = time.monotonic()
        fresh: Dict[str, dict] = {}
        for tid, info in data.items():
            if not self._is_valid_hostile(tid) or tid in self.resolved_ids:
                continue
            pos = info.get('pos')
            vel = info.get('vel')
            if isinstance(pos, list) and len(pos) == 3 and isinstance(vel, list) and len(vel) == 3:
                fresh[tid] = {
                    'pos': (float(pos[0]), float(pos[1]), float(pos[2])),
                    'vel': (float(vel[0]), float(vel[1]), float(vel[2])),
                    'gravity': bool(info.get('gravity', False)),
                    'rx': now,
                }
        self.active_intruders = fresh

    def _legacy_intruder_odom_cb(self, msg: Odometry) -> None:
        """Fallback for single-intruder worlds using /intruder/odom only."""
        cid = msg.child_frame_id or ''
        if not self._is_valid_hostile(cid) or cid in self.resolved_ids:
            return
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.active_intruders[cid] = {
            'pos': (p.x, p.y, p.z),
            'vel': (v.x, v.y, v.z),
            'gravity': self.active_intruders.get(cid, {}).get('gravity', False),
            'rx': time.monotonic(),
        }

    def _claim_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        intr_id = data.get('intruder', '')
        def_name = data.get('defender', '')
        dist = float(data.get('dist', 999.0))
        if not intr_id or not def_name or intr_id in self.resolved_ids:
            return
        now = time.monotonic()
        prev = self.fleet_claims.get(intr_id)
        if prev is None or (now - prev[2]) > 0.45 or def_name == prev[0] or self._claim_wins(def_name, dist, prev[0], prev[1]):
            self.fleet_claims[intr_id] = (def_name, dist, now)

    @staticmethod
    def _claim_wins(cand_name: str, cand_dist: float, curr_name: str, curr_dist: float) -> bool:
        if cand_name == curr_name:
            return True
        if cand_dist < curr_dist - 0.20:
            return True
        if abs(cand_dist - curr_dist) <= 0.20:
            return _extract_numeric_id(cand_name) < _extract_numeric_id(curr_name)
        return False

    def _mark_target_resolved(self, intr_id: str) -> None:
        if not intr_id:
            return
        self.resolved_ids.add(intr_id)
        self.active_intruders.pop(intr_id, None)
        self.fleet_claims.pop(intr_id, None)

    def _fleet_status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get('event') == 'INTERCEPT_SUCCESS':
            intr_id = data.get('intruder', '')
            winner = data.get('defender', '')
            if intr_id:
                self._mark_target_resolved(intr_id)
            if winner != self.drone_name and self.state == self.STATE_INTERCEPTING and self.current_target_id == intr_id:
                self.current_target_id = ''
                self.state = self.STATE_RETURNING

    def _ground_impact_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        intr_id = data.get('intruder', '')
        if not intr_id:
            return
        self._mark_target_resolved(intr_id)
        if self.state == self.STATE_INTERCEPTING and self.current_target_id == intr_id:
            self.current_target_id = ''
            self.state = self.STATE_RETURNING

    def _collision_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        intruder_name = data.get('intruder', '')
        defender_name = data.get('defender', '')
        if not self._is_valid_hostile(intruder_name) or intruder_name in self.resolved_ids:
            return

        if defender_name == self.drone_name:
            dist = float(data.get('distance', 0.0))
            self._handle_intercept_success(intruder_name, dist, reason='GAZEBO_PHYSICAL_COLLISION')
        else:
            self._mark_target_resolved(intruder_name)
            if self.state == self.STATE_INTERCEPTING and self.current_target_id == intruder_name:
                self.current_target_id = ''
                self.state = self.STATE_RETURNING

    @staticmethod
    def _dist3d(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

    def _compute_intercept_point(
        self,
        p_def: Tuple[float, float, float],
        p_int: Tuple[float, float, float],
        v_int: Tuple[float, float, float],
        v_max: float,
        is_ballistic: bool,
    ) -> Tuple[float, float, float]:
        """Compute optimal 3D intercept point (supports gravity-compensated parabolic & constant-vel)."""
        if not self.use_lead_pursuit:
            return p_int

        if is_ballistic:
            # Solve ||p_i + v_i*t + 0.5*g*t^2 - p_d|| <= v_max * t via coarse scan + bisection
            def eval_gap(t: float) -> Tuple[float, Tuple[float, float, float]]:
                px = p_int[0] + v_int[0] * t
                py = p_int[1] + v_int[1] * t
                pz = max(0.35, p_int[2] + v_int[2] * t + 0.5 * GRAVITY_Z * t * t)
                d = self._dist3d(p_def, (px, py, pz))
                return d - v_max * t, (px, py, pz)

            dt = 0.04
            t_prev = 0.0
            best_pt = p_int
            for step in range(1, 51):
                t_curr = step * dt
                gap, pt = eval_gap(t_curr)
                if gap <= 0.0:
                    lo, hi = t_prev, t_curr
                    for _ in range(7):
                        mid = 0.5 * (lo + hi)
                        g_mid, pt_mid = eval_gap(mid)
                        if g_mid <= 0.0:
                            hi = mid
                            best_pt = pt_mid
                        else:
                            lo = mid
                    return best_pt
                t_prev = t_curr
            # Fallback: aim slightly ahead along current velocity
            return (
                p_int[0] + v_int[0] * 0.2,
                p_int[1] + v_int[1] * 0.2,
                max(0.4, p_int[2] + v_int[2] * 0.2 + 0.5 * GRAVITY_Z * 0.04),
            )

        # Constant-velocity closed-form quadratic lead pursuit
        rx, ry, rz = p_int[0] - p_def[0], p_int[1] - p_def[1], p_int[2] - p_def[2]
        vx, vy, vz = v_int
        a = (vx * vx + vy * vy + vz * vz) - (v_max * v_max)
        b = 2.0 * (rx * vx + ry * vy + rz * vz)
        c = rx * rx + ry * ry + rz * rz

        t_lead = 0.0
        if abs(a) < 1e-6:
            if abs(b) > 1e-6 and (-c / b) > 0.0:
                t_lead = -c / b
        else:
            disc = b * b - 4.0 * a * c
            if disc >= 0.0:
                sq = math.sqrt(disc)
                cands = [t for t in ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)) if t > 0.0]
                if cands:
                    t_lead = min(cands)

        t_lead = max(0.0, min(t_lead, 2.0))
        return (
            p_int[0] + vx * t_lead,
            p_int[1] + vy * t_lead,
            max(0.45, p_int[2] + vz * t_lead),
        )

    def _apply_friendly_avoidance(self, vx: float, vy: float, vz: float) -> Tuple[float, float, float]:
        if self.defender_pos is None or not self.friendly_positions:
            return vx, vy, vz

        px, py, pz = self.defender_pos
        rep_x, rep_y, rep_z = 0.0, 0.0, 0.0

        for fname, fpos in self.friendly_positions.items():
            if fname == self.drone_name:
                continue
            dx, dy, dz = px - fpos[0], py - fpos[1], pz - fpos[2]
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            if dist < 1e-4 or dist >= self.safety_radius:
                continue

            nx, ny, nz = dx / dist, dy / dist, dz / dist
            mag = self.repulsion_gain * ((1.0 / max(dist, 0.35)) - (1.0 / self.safety_radius))
            rep_x += nx * mag
            rep_y += ny * mag
            rep_z += nz * mag

            if dist < self.hard_min_sep:
                inward_dot = vx * nx + vy * ny + vz * nz
                if inward_dot < 0.0:
                    vx -= inward_dot * nx
                    vy -= inward_dot * ny
                    vz -= inward_dot * nz
                push = 4.5 * (self.hard_min_sep - dist) / self.hard_min_sep
                rep_x += nx * push
                rep_y += ny * push
                rep_z += nz * push

        vx += rep_x
        vy += rep_y
        vz += rep_z

        if pz < 0.65 and vz < 0.0:
            vz = 0.5

        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        if speed > self.max_speed and speed > 1e-6:
            scale = self.max_speed / speed
            vx, vy, vz = vx * scale, vy * scale, vz * scale

        return vx, vy, vz

    def _publish_velocity(self, vx: float, vy: float, vz: float, apply_avoidance: bool = True) -> None:
        if apply_avoidance:
            vx, vy, vz = self._apply_friendly_avoidance(vx, vy, vz)
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.linear.z = float(vz)
        self.cmd_vel_pub.publish(cmd)

    def _publish_claim(self, intr_id: str, dist: float, now: float, force: bool = False) -> None:
        self.fleet_claims[intr_id] = (self.drone_name, dist, now)
        if not force and (now - self.last_claim_pub) < 0.06:
            return
        self.last_claim_pub = now
        msg = String()
        msg.data = json.dumps({
            'intruder': intr_id,
            'defender': self.drone_name,
            'dist': round(dist, 4),
        })
        self.claim_pub.publish(msg)

    def _select_best_target(self, now: float) -> Tuple[Optional[str], float]:
        """
        Decentralized Multi-Target Distribution:
          Priority 1: Nearest UNCLAIMED hostile inside detection_radius.
          Priority 2: Claimed hostile inside detection_radius ONLY if this defender is
                      significantly closer than current owner (dist + 0.5m < owner_dist).
        """
        if self.defender_pos is None:
            return None, float('inf')

        unclaimed_best_id: Optional[str] = None
        unclaimed_best_d: float = float('inf')
        takeover_best_id: Optional[str] = None
        takeover_best_d: float = float('inf')

        for tid, info in list(self.active_intruders.items()):
            if tid in self.resolved_ids or (now - info['rx']) > 0.5:
                continue
            d = self._dist3d(self.defender_pos, info['pos'])
            if d > self.detection_radius:
                continue

            if not self.enable_coordination:
                if d < unclaimed_best_d:
                    unclaimed_best_d = d
                    unclaimed_best_id = tid
                continue

            claim = self.fleet_claims.get(tid)
            is_unclaimed = (
                claim is None
                or (now - claim[2]) > 0.45
                or claim[0] == self.drone_name
            )
            if is_unclaimed:
                if d < unclaimed_best_d:
                    unclaimed_best_d = d
                    unclaimed_best_id = tid
            else:
                owner, owner_d, _ = claim
                if d + 0.50 < owner_d and d < takeover_best_d:
                    takeover_best_d = d
                    takeover_best_id = tid

        if unclaimed_best_id is not None:
            return unclaimed_best_id, unclaimed_best_d
        return takeover_best_id, takeover_best_d

    def _is_still_owner(self, tid: str, my_dist: float, now: float) -> bool:
        if not self.enable_coordination:
            return True
        claim = self.fleet_claims.get(tid)
        if claim is None or (now - claim[2]) > 0.45 or claim[0] == self.drone_name:
            return True
        owner, owner_d, _ = claim
        return self._claim_wins(self.drone_name, my_dist, owner, owner_d)

    def _publish_status(self, event: str, detail: str, target_id: str = '', extra: Optional[dict] = None) -> None:
        payload = {
            'defender': self.drone_name,
            'state': self.state,
            'event': event,
            'detail': detail,
            'intruder': target_id,
        }
        if extra:
            payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def _handle_intercept_success(self, intruder_name: str, dist: float, reason: str) -> None:
        now = time.monotonic()
        elapsed = (now - self.detect_start_time) if self.detect_start_time > 0.0 else 0.0
        self._mark_target_resolved(intruder_name)
        self.current_target_id = ''
        self.state = self.STATE_INTERCEPTED
        self.intercept_done_time = now

        # Immediately despawn intercepted projectile for VMware FPS stability
        if self.clear_after_intercept:
            cmsg = String()
            cmsg.data = intruder_name
            self.clear_intruder_by_name_pub.publish(cmsg)

        self._publish_velocity(0.0, 0.0, 0.0, apply_avoidance=True)

        pos_str = (
            f'({self.defender_pos[0]:.2f}, {self.defender_pos[1]:.2f}, {self.defender_pos[2]:.2f})'
            if self.defender_pos else 'unknown'
        )
        self.get_logger().info(
            '\n'
            '************************************************************\n'
            f'  [INTERCEPT SUCCESS!] 요격 성공! (by {self.drone_name})\n'
            f'  - Target   : {intruder_name}\n'
            f'  - Trigger  : {reason}\n'
            f'  - Distance : {dist:.3f} m (threshold: {self.intercept_threshold:.2f} m)\n'
            f'  - Position : {pos_str} m\n'
            f'  - Elapsed  : {elapsed:.2f} s after detection\n'
            '************************************************************'
        )
        self._publish_status(
            'INTERCEPT_SUCCESS',
            f'{self.drone_name} intercepted {intruder_name} via {reason}',
            target_id=intruder_name,
            extra={
                'reason': reason,
                'distance': round(dist, 4),
                'elapsed_sec': round(elapsed, 3),
                'position': [round(c, 3) for c in self.defender_pos] if self.defender_pos else [],
            },
        )

    def _hold_home_velocity(self) -> Tuple[float, float, float]:
        ex = self.home_pos[0] - self.defender_pos[0]
        ey = self.home_pos[1] - self.defender_pos[1]
        ez = self.home_pos[2] - self.defender_pos[2]
        err = math.sqrt(ex * ex + ey * ey + ez * ez)
        if err < 0.04:
            return 0.0, 0.0, 0.0
        speed = min(self.hover_kp * err, self.return_speed)
        return ex / err * speed, ey / err * speed, ez / err * speed

    def _engage_target(self, tid: str, dist: float, now: float, tag: str = 'ALERT') -> None:
        self.current_target_id = tid
        self.state = self.STATE_INTERCEPTING
        self.detect_start_time = now
        self.last_progress_log = now
        self._publish_claim(tid, dist, now, force=True)
        self.get_logger().warn(
            f'[{tag}][{self.drone_name}] 위협 감지! ({tid}) 거리={dist:.2f}m <= R({self.detection_radius:.1f}m) -> 요격 개시!'
        )
        self._publish_status('DETECTED', f'{self.drone_name} pursuing {tid}', target_id=tid, extra={'distance': round(dist, 3)})

    def _control_loop(self) -> None:
        if self.defender_pos is None:
            return

        now = time.monotonic()

        # --- STATE 1: HOVERING ---
        if self.state == self.STATE_HOVERING:
            tid, dist = self._select_best_target(now)
            if tid is not None:
                self._engage_target(tid, dist, now, tag='ALERT')
                return
            vx, vy, vz = self._hold_home_velocity()
            self._publish_velocity(vx, vy, vz, apply_avoidance=True)
            return

        # --- STATE 2: INTERCEPTING ---
        if self.state == self.STATE_INTERCEPTING:
            info = self.active_intruders.get(self.current_target_id)
            if info is None or self.current_target_id in self.resolved_ids or (now - info['rx']) > 0.5:
                # Target despawned / resolved; check immediately for another threat in zone!
                self.current_target_id = ''
                next_tid, next_d = self._select_best_target(now)
                if next_tid is not None:
                    self._engage_target(next_tid, next_d, now, tag='RE-ENGAGE')
                else:
                    self.state = self.STATE_RETURNING
                return

            p_int = info['pos']
            v_int = info['vel']
            is_ballistic = bool(info.get('gravity', False))
            dist = self._dist3d(self.defender_pos, p_int)

            if dist <= self.intercept_threshold:
                self._handle_intercept_success(
                    self.current_target_id, dist, reason=f'DISTANCE <= {self.intercept_threshold:.2f}m'
                )
                return

            # If a closer friendly defender claimed this target, yield & check for any other unclaimed threat
            if not self._is_still_owner(self.current_target_id, dist, now):
                old_tid = self.current_target_id
                self.current_target_id = ''
                alt_tid, alt_d = self._select_best_target(now)
                if alt_tid is not None and alt_tid != old_tid:
                    self._engage_target(alt_tid, alt_d, now, tag='SWITCH')
                else:
                    self.state = self.STATE_RETURNING
                return

            self._publish_claim(self.current_target_id, dist, now)

            target_pt = self._compute_intercept_point(
                self.defender_pos, p_int, v_int, self.max_speed, is_ballistic
            )
            dx = target_pt[0] - self.defender_pos[0]
            dy = target_pt[1] - self.defender_pos[1]
            dz = target_pt[2] - self.defender_pos[2]
            norm = math.sqrt(dx * dx + dy * dy + dz * dz)

            if norm > 1e-4:
                self._publish_velocity(
                    dx / norm * self.max_speed,
                    dy / norm * self.max_speed,
                    dz / norm * self.max_speed,
                    apply_avoidance=True,
                )
            return

        # --- STATE 3: INTERCEPTED ---
        if self.state == self.STATE_INTERCEPTED:
            # During a swarm salvo, IMMEDIATELY re-engage if another unclaimed threat is already in zone!
            next_tid, next_d = self._select_best_target(now)
            if next_tid is not None:
                self._engage_target(next_tid, next_d, now, tag='SALVO-NEXT')
                return

            self._publish_velocity(0.0, 0.0, 0.0, apply_avoidance=True)
            if self.auto_return_home and (now - self.intercept_done_time) >= self.return_delay:
                self.state = self.STATE_RETURNING
                self._publish_status('RETURNING', f'{self.drone_name} returning to dome slot')
            return

        # --- STATE 4: RETURNING ---
        if self.state == self.STATE_RETURNING:
            next_tid, next_d = self._select_best_target(now)
            if next_tid is not None:
                self._engage_target(next_tid, next_d, now, tag='ALERT')
                return

            ex = self.home_pos[0] - self.defender_pos[0]
            ey = self.home_pos[1] - self.defender_pos[1]
            ez = self.home_pos[2] - self.defender_pos[2]
            err = math.sqrt(ex * ex + ey * ey + ez * ez)
            if err < 0.12:
                self._publish_velocity(0.0, 0.0, 0.0, apply_avoidance=True)
                self.state = self.STATE_HOVERING
                self._publish_status('HOVERING', f'{self.drone_name} returned to dome slot')
            else:
                speed = min(self.hover_kp * err, self.return_speed)
                self._publish_velocity(ex / err * speed, ey / err * speed, ez / err * speed, apply_avoidance=True)

    def _publish_rviz_markers(self) -> None:
        if self.defender_pos is None:
            return
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'detection_zone'
        m.id = self.drone_num_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = self.defender_pos[0]
        m.pose.position.y = self.defender_pos[1]
        m.pose.position.z = self.defender_pos[2]
        m.pose.orientation.w = 1.0
        d = self.detection_radius * 2.0
        m.scale.x = d
        m.scale.y = d
        m.scale.z = d
        if self.state == self.STATE_INTERCEPTING:
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.1, 0.22
        elif self.state == self.STATE_INTERCEPTED:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.3, 0.22
        else:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.75, 1.0, 0.10
        self.marker_pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DroneInterceptorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_velocity(0.0, 0.0, 0.0, apply_avoidance=False)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
