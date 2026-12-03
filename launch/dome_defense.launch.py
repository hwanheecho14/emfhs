"""
Launch Multi-Drone Hemispherical Dome Defense Simulation (Gazebo 11 + ROS 2 Humble).

Supports:
  - Loop-based dynamic spawning & ROS 2 controller instantiation (zero hardcoding).
  - Optimal 11-drone 3-tier hemisphere default (supports num_drones:=5..15).
  - Ballistic Single & Swarm / Salvo auto-attack modes (attack_mode:=none|single|swarm).
  - Detection sphere visualization toggle (show_zones:=true|false) for VMware performance.
  - VMware RAM-friendly single-process MultiThreadedExecutor mode (default: true).
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_intercept_sim.formation import generate_hemisphere_formation


def _launch_fleet_setup(context, *args, **kwargs):
    num_drones = int(LaunchConfiguration('num_drones').perform(context))
    dome_radius = float(LaunchConfiguration('dome_radius').perform(context))
    detection_radius = float(LaunchConfiguration('detection_radius').perform(context))
    intercept_threshold = float(LaunchConfiguration('intercept_threshold').perform(context))
    max_speed = float(LaunchConfiguration('max_speed').perform(context))
    show_zones = LaunchConfiguration('show_zones').perform(context)
    zone_transparency = float(LaunchConfiguration('zone_transparency').perform(context))
    single_process = LaunchConfiguration('single_process').perform(context).lower() in ('true', '1', 'yes')
    auto_test = LaunchConfiguration('auto_test').perform(context).lower() in ('true', '1', 'yes')
    attack_mode = LaunchConfiguration('attack_mode').perform(context).lower()
    salvo_count = int(LaunchConfiguration('salvo_count').perform(context))
    salvo_interval = float(LaunchConfiguration('salvo_interval').perform(context))

    actions = []

    if single_process:
        fleet_node = TimerAction(
            period=2.5,
            actions=[
                Node(
                    package='drone_intercept_sim',
                    executable='dome_fleet_runner.py',
                    output='screen',
                    arguments=[
                        '--num-drones', str(num_drones),
                        '--dome-radius', str(dome_radius),
                        '--detection-radius', str(detection_radius),
                        '--intercept-threshold', str(intercept_threshold),
                        '--max-speed', str(max_speed),
                        '--show-zones', show_zones,
                        '--zone-transparency', str(zone_transparency),
                    ],
                )
            ],
        )
        actions.append(fleet_node)
    else:
        spawner = TimerAction(
            period=2.5,
            actions=[
                Node(
                    package='drone_intercept_sim',
                    executable='dome_fleet_runner.py',
                    output='screen',
                    arguments=[
                        '--num-drones', str(num_drones),
                        '--dome-radius', str(dome_radius),
                        '--detection-radius', str(detection_radius),
                        '--max-speed', str(max_speed),
                        '--show-zones', show_zones,
                        '--zone-transparency', str(zone_transparency),
                        '--spawn-only',
                    ],
                )
            ],
        )
        actions.append(spawner)

        slots = generate_hemisphere_formation(num_drones=num_drones, dome_radius=dome_radius)
        controller_nodes = []
        for slot in slots:
            controller_nodes.append(
                Node(
                    package='drone_intercept_sim',
                    executable='interceptor_node.py',
                    name=f'{slot.name}_interceptor',
                    output='screen',
                    parameters=[{
                        'drone_name': slot.name,
                        'cmd_vel_topic': f'/{slot.name}/cmd_vel',
                        'odom_topic': f'/{slot.name}/odom',
                        'target_prefix': 'intruder_',
                        'friendly_prefix': 'defender_',
                        'home_x': slot.x,
                        'home_y': slot.y,
                        'home_z': slot.z,
                        'detection_radius': detection_radius,
                        'intercept_threshold': intercept_threshold,
                        'max_speed': max_speed,
                        'return_delay': 0.6,
                        'enable_coordination': True,
                        'safety_radius': 2.0,
                        'hard_min_sep': 1.1,
                        'control_rate': 45.0,
                        'quiet_startup': True,
                    }],
                )
            )
        actions.append(TimerAction(period=4.0, actions=controller_nodes))

    if attack_mode in ('single', 'swarm'):
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    Node(
                        package='drone_intercept_sim',
                        executable='ballistic_attack.py',
                        name='ballistic_attack_node',
                        output='screen',
                        arguments=[
                            '--mode', attack_mode,
                            '--count', str(salvo_count),
                            '--interval', str(salvo_interval),
                        ],
                    )
                ],
            )
        )
    elif auto_test:
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    Node(
                        package='drone_intercept_sim',
                        executable='intruder_tester.py',
                        name='dome_intruder_tester',
                        output='screen',
                        arguments=['--mode', 'dome', '--count', '6', '--model', 'random', '--speed', '5.0'],
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('drone_intercept_sim')
    pkg_prefix = get_package_prefix('drone_intercept_sim')

    world_file = os.path.join(pkg_share, 'worlds', 'dome_defense.world')
    models_dir = os.path.join(pkg_share, 'models')
    plugins_dir = os.path.join(pkg_prefix, 'lib')

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    existing_ld_path = os.environ.get('LD_LIBRARY_PATH', '')

    new_model_path = f'{models_dir}:{existing_model_path}' if existing_model_path else models_dir
    new_plugin_path = f'{plugins_dir}:{existing_plugin_path}' if existing_plugin_path else plugins_dir
    new_ld_path = f'{plugins_dir}:{existing_ld_path}' if existing_ld_path else plugins_dir

    args = [
        DeclareLaunchArgument('num_drones', default_value='11', description='Number of hemisphere defenders (5-15, optimal: 11)'),
        DeclareLaunchArgument('dome_radius', default_value='8.0', description='Hemisphere dome radius (m)'),
        DeclareLaunchArgument('detection_radius', default_value='5.0', description='Per-drone spherical detection radius (m)'),
        DeclareLaunchArgument('intercept_threshold', default_value='0.35', description='Intercept distance threshold (m)'),
        DeclareLaunchArgument('max_speed', default_value='18.0', description='Defender max intercept speed (m/s)'),
        DeclareLaunchArgument('show_zones', default_value='true', description='Toggle semi-transparent detection spheres (true/false)'),
        DeclareLaunchArgument('zone_transparency', default_value='0.91', description='Sphere transparency 0..1'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch gzclient GUI'),
        DeclareLaunchArgument('software_rendering', default_value='false', description='Force Mesa software OpenGL (LIBGL_ALWAYS_SOFTWARE=1)'),
        DeclareLaunchArgument('single_process', default_value='true', description='Run all N nodes in 1 MultiThreadedExecutor'),
        DeclareLaunchArgument('auto_test', default_value='false', description='Run legacy straight-line dome attack test'),
        DeclareLaunchArgument('attack_mode', default_value='none', description='Auto-run ballistic attack (none|single|swarm)'),
        DeclareLaunchArgument('salvo_count', default_value='6', description='Number of projectiles in swarm mode'),
        DeclareLaunchArgument('salvo_interval', default_value='0.45', description='Launch interval in seconds for swarm mode (0=simultaneous)'),
    ]

    env_actions = [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', new_model_path),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', new_plugin_path),
        SetEnvironmentVariable('LD_LIBRARY_PATH', new_ld_path),
        SetEnvironmentVariable('DRONE_INTERCEPT_MODELS_DIR', models_dir),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable(
            'LIBGL_ALWAYS_SOFTWARE', '1',
            condition=IfCondition(LaunchConfiguration('software_rendering')),
        ),
    ]

    gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_file],
        output='screen',
    )

    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    return LaunchDescription([
        *args,
        *env_actions,
        gzserver,
        gzclient,
        OpaqueFunction(function=_launch_fleet_setup),
    ])
