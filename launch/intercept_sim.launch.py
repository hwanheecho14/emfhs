"""Launch Gazebo 11 + 3D Drone Interceptor Node (VMware-optimized)."""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('drone_intercept_sim')
    pkg_prefix = get_package_prefix('drone_intercept_sim')

    world_file = os.path.join(pkg_share, 'worlds', 'intercept_arena.world')
    models_dir = os.path.join(pkg_share, 'models')
    plugins_dir = os.path.join(pkg_prefix, 'lib')

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    existing_ld_path = os.environ.get('LD_LIBRARY_PATH', '')

    new_model_path = f'{models_dir}:{existing_model_path}' if existing_model_path else models_dir
    new_plugin_path = f'{plugins_dir}:{existing_plugin_path}' if existing_plugin_path else plugins_dir
    new_ld_path = f'{plugins_dir}:{existing_ld_path}' if existing_ld_path else plugins_dir

    # Launch arguments
    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Launch gzclient GUI')
    sw_render_arg = DeclareLaunchArgument(
        'software_rendering',
        default_value='false',
        description='Force Mesa software OpenGL (LIBGL_ALWAYS_SOFTWARE=1) for VMware fallback',
    )
    radius_arg = DeclareLaunchArgument('detection_radius', default_value='5.0', description='Detection sphere radius (m)')
    threshold_arg = DeclareLaunchArgument('intercept_threshold', default_value='0.3', description='Intercept distance threshold (m)')
    max_speed_arg = DeclareLaunchArgument('max_speed', default_value='12.0', description='Defender max intercept speed (m/s)')
    lead_arg = DeclareLaunchArgument('use_lead_pursuit', default_value='true', description='Enable 3D predictive lead pursuit')
    auto_test_arg = DeclareLaunchArgument('auto_test', default_value='false', description='Auto-launch random intruder waves')

    env_actions = [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', new_model_path),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', new_plugin_path),
        SetEnvironmentVariable('LD_LIBRARY_PATH', new_ld_path),
        SetEnvironmentVariable('DRONE_INTERCEPT_MODELS_DIR', models_dir),
        # Prevent Gazebo 11 from stalling on remote model database lookup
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

    interceptor_node = Node(
        package='drone_intercept_sim',
        executable='interceptor_node.py',
        name='drone_interceptor_node',
        output='screen',
        parameters=[{
            'detection_radius': ParameterValue(LaunchConfiguration('detection_radius'), value_type=float),
            'intercept_threshold': ParameterValue(LaunchConfiguration('intercept_threshold'), value_type=float),
            'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float),
            'use_lead_pursuit': ParameterValue(LaunchConfiguration('use_lead_pursuit'), value_type=bool),
            'home_x': 0.0,
            'home_y': 0.0,
            'home_z': 5.0,
        }],
    )

    auto_tester = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='drone_intercept_sim',
                executable='intruder_tester.py',
                name='intruder_tester_node',
                output='screen',
                arguments=['--mode', 'single', '--count', '5', '--model', 'random', '--speed', '4.0'],
                condition=IfCondition(LaunchConfiguration('auto_test')),
            )
        ],
    )

    return LaunchDescription([
        gui_arg,
        sw_render_arg,
        radius_arg,
        threshold_arg,
        max_speed_arg,
        lead_arg,
        auto_test_arg,
        *env_actions,
        gzserver,
        gzclient,
        interceptor_node,
        auto_tester,
    ])
