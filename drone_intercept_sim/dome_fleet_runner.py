#!/usr/bin/env python3
"""
Loop-based Multi-Drone Hemisphere Dome Spawner & Fleet Controller Runner.

1. Computes optimal 3D hemisphere formation via formation.py (default: 11 drones, 1+4+6).
2. Dynamically spawns defender_1 .. defender_N in Gazebo via /sim/spawn_defender
   (with show_zones ON/OFF toggle for VMware performance).
3. Instantiates N independent DroneInterceptorNode instances in a loop and spins
   them on a single MultiThreadedExecutor (VMware RAM-efficient) unless --spawn-only is set.
"""

import argparse
import json
import sys
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from drone_intercept_sim.formation import (
    compute_min_pairwise_spacing,
    generate_hemisphere_formation,
)
from drone_intercept_sim.interceptor_node import DroneInterceptorNode


def parse_args(argv):
    parser = argparse.ArgumentParser(description='Spawn and run Multi-Drone Hemisphere Dome Defense')
    parser.add_argument('--num-drones', type=int, default=11, help='Number of defender drones (5-15, default: 11)')
    parser.add_argument('--dome-radius', type=float, default=8.0, help='Hemisphere dome radius in m (default: 8.0)')
    parser.add_argument('--detection-radius', type=float, default=5.0, help='Per-drone detection radius in m (default: 5.0)')
    parser.add_argument('--intercept-threshold', type=float, default=0.35, help='Intercept distance threshold in m (default: 0.35)')
    parser.add_argument('--max-speed', type=float, default=18.0, help='Defender max intercept speed in m/s (default: 18.0)')
    parser.add_argument('--return-delay', type=float, default=0.6, help='Delay before returning home after intercept (s)')
    parser.add_argument('--show-zones', type=str, default='true', help='Show semi-transparent detection spheres (true/false)')
    parser.add_argument('--zone-transparency', type=float, default=0.91, help='Sphere transparency 0..1 (default: 0.91)')
    parser.add_argument('--spawn-only', action='store_true', help='Only spawn Gazebo defender models and exit')
    known, _ = parser.parse_known_args(argv)
    return known


def main(argv=None) -> None:
    if argv is None:
        argv = sys.argv[1:]
    args = parse_args(argv)
    show_zones = args.show_zones.lower() in ('true', '1', 'yes', 'on')

    rclpy.init(args=[])

    spawner_node = Node('dome_fleet_spawner')
    spawn_pub = spawner_node.create_publisher(String, '/sim/spawn_defender', 50)

    deadline = time.monotonic() + 15.0
    while spawn_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(spawner_node, timeout_sec=0.1)

    if spawn_pub.get_subscription_count() == 0:
        spawner_node.get_logger().error('Timed out waiting for Gazebo /sim/spawn_defender plugin!')
        spawner_node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    slots = generate_hemisphere_formation(
        num_drones=args.num_drones,
        dome_radius=args.dome_radius,
    )
    min_sep = compute_min_pairwise_spacing(slots)

    spawner_node.get_logger().info(
        '============================================================\n'
        f'  Hemisphere Dome Defense Fleet Spawning ({len(slots)} Drones)\n'
        f'  Dome Radius (D)      : {args.dome_radius:.1f} m\n'
        f'  Detection Radius (R) : {args.detection_radius:.1f} m | Max Speed: {args.max_speed:.1f} m/s\n'
        f'  Min Friendly Spacing : {min_sep:.2f} m\n'
        f'  Visual Spheres       : {"ON (transparency=" + str(args.zone_transparency) + ")" if show_zones else "OFF (lightweight mode)"}\n'
        '============================================================'
    )

    for slot in slots:
        payload = {
            'name': slot.name,
            'x': slot.x,
            'y': slot.y,
            'z': slot.z,
            'yaw': slot.yaw,
            'detection_radius': args.detection_radius,
            'show_zone': show_zones,
            'zone_transparency': args.zone_transparency,
            'max_speed': args.max_speed + 4.0,
        }
        msg = String()
        msg.data = json.dumps(payload)
        spawn_pub.publish(msg)
        spawner_node.get_logger().info(
            f'  -> [{slot.name:>11s}] ({slot.tier:5s}) pos=({slot.x:6.2f}, {slot.y:6.2f}, {slot.z:5.2f}) '
            f'az={slot.az_deg:5.1f} deg el={slot.el_deg:4.1f} deg'
        )
        time.sleep(0.06)

    for _ in range(5):
        rclpy.spin_once(spawner_node, timeout_sec=0.05)

    if args.spawn_only:
        spawner_node.get_logger().info(f'All {len(slots)} defenders spawned. Exiting (--spawn-only).')
        spawner_node.destroy_node()
        rclpy.shutdown()
        return

    executor = MultiThreadedExecutor(num_threads=4)
    nodes = []
    for slot in slots:
        node = DroneInterceptorNode(
            node_name=f'{slot.name}_interceptor',
            overrides={
                'drone_name': slot.name,
                'cmd_vel_topic': f'/{slot.name}/cmd_vel',
                'odom_topic': f'/{slot.name}/odom',
                'target_prefix': 'intruder_',
                'friendly_prefix': 'defender_',
                'home_x': slot.x,
                'home_y': slot.y,
                'home_z': slot.z,
                'detection_radius': args.detection_radius,
                'intercept_threshold': args.intercept_threshold,
                'max_speed': args.max_speed,
                'return_delay': args.return_delay,
                'enable_coordination': True,
                'safety_radius': 2.0,
                'hard_min_sep': 1.1,
                'control_rate': 45.0,
                'quiet_startup': True,
            },
        )
        nodes.append(node)
        executor.add_node(node)

    spawner_node.get_logger().info(
        f'All {len(nodes)} independent ROS 2 interceptor nodes active! Ballistic & Swarm Dome Defense ONLINE.'
    )

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for n in nodes:
            n._publish_velocity(0.0, 0.0, 0.0, apply_avoidance=False)
            executor.remove_node(n)
            n.destroy_node()
        spawner_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
