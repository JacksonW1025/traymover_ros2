import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_yaml(file_path: str) -> dict:
    return yaml.safe_load(Path(file_path).read_text())


def shutdown_if_serial_busy(event, _context):
    if event.returncode == os.EX_TEMPFAIL:
        raise RuntimeError('STM32 serial port is already in use')


def include_base_launch(context, *args, **kwargs):
    cfg_path = LaunchConfiguration('traymover_param_yaml').perform(context)
    cfg = load_yaml(cfg_path)
    imu_mode = LaunchConfiguration('imu_mode').perform(context) or cfg['imu_mode']
    odom_source_mode = LaunchConfiguration('odom_source_mode').perform(context)
    use_imu = LaunchConfiguration('use_imu').perform(context).lower() == 'true'
    use_imu_yaw_raw = context.launch_configurations.get('use_imu_yaw', '').strip().lower()
    imu_yaw_sign_raw = context.launch_configurations.get('imu_yaw_sign', '').strip()
    imu_topic_raw = context.launch_configurations.get('imu_topic', '').strip()
    auto_estop_enabled = (
        LaunchConfiguration('auto_estop_enabled').perform(context).lower()
        in ('true', '1', 'yes', 'on')
    )
    auto_estop_timeout_sec = float(
        LaunchConfiguration('auto_estop_timeout_sec').perform(context)
    )
    robot_params = [LaunchConfiguration('robot_config')]
    if odom_source_mode:
        robot_params.append({'odom_source_mode': odom_source_mode})
    overrides = {
        'auto_estop_enabled': auto_estop_enabled,
        'auto_estop_timeout_sec': auto_estop_timeout_sec,
    }
    if use_imu_yaw_raw:
        overrides['use_imu_yaw'] = use_imu_yaw_raw in ('true', '1', 'yes', 'on')
    if imu_yaw_sign_raw:
        overrides['imu_yaw_sign'] = int(imu_yaw_sign_raw)
    if imu_topic_raw:
        overrides['imu_topic'] = imu_topic_raw
    robot_params.append(overrides)
    nodes = [
        Node(
            package='turn_on_traymover_robot',
            executable='traymover_robot_node',
            name='turn_on_traymover_robot',
            output='screen',
            parameters=robot_params,
            on_exit=shutdown_if_serial_busy,
        )
    ]

    if use_imu and imu_mode == 'N300_pro':
        launch_dir = Path(get_package_share_directory('turn_on_traymover_robot')) / 'launch'
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'traymover_imu.launch.py')),
            launch_arguments={key: LaunchConfiguration(key) for key in (
                'traymover_param_yaml', 'imu_mode', 'imu_serial_port',
                'imu_baud_rate', 'imu_frame_id', 'imu_topic',
            )}.items(),
        ))
    elif use_imu and imu_mode != 'stm32':
        raise ValueError(f'Unsupported imu_mode: {imu_mode}')

    return nodes


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('turn_on_traymover_robot'),
        'config',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'traymover_param_yaml',
            default_value=os.path.join(config_dir, 'traymover_param.yaml'),
            description='Shared Traymover bringup parameter file.',
        ),
        DeclareLaunchArgument(
            'robot_config',
            default_value=os.path.join(config_dir, 'traymover_robot.yaml'),
            description='Traymover robot driver parameter file.',
        ),
        DeclareLaunchArgument(
            'use_imu',
            default_value='true',
            description='Launch the external N300 Pro IMU driver.',
        ),
        DeclareLaunchArgument(
            'use_imu_yaw',
            default_value='',
            description='Override use_imu_yaw gyro fusion on traymover_robot_node.',
        ),
        DeclareLaunchArgument(
            'imu_yaw_sign',
            default_value='',
            description='Override imu_yaw_sign (+1 or -1) on traymover_robot_node.',
        ),
        DeclareLaunchArgument(
            'imu_mode',
            default_value='',
            description='Override imu_mode from traymover_param.yaml.',
        ),
        DeclareLaunchArgument(
            'odom_source_mode',
            default_value='',
            description='Override odom_source_mode from traymover_robot.yaml.',
        ),
        DeclareLaunchArgument(
            'auto_estop_enabled',
            default_value='false',
            description='Enable fail-safe automatic EStop input and watchdog.',
        ),
        DeclareLaunchArgument(
            'auto_estop_timeout_sec',
            default_value='0.30',
            description='Maximum automatic EStop heartbeat age before stopping.',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu/data_raw',
            description='Topic used by the external IMU driver.',
        ),
        DeclareLaunchArgument(
            'imu_serial_port',
            default_value='',
            description='Serial port used by the N300 Pro IMU.',
        ),
        DeclareLaunchArgument(
            'imu_baud_rate',
            default_value='115200',
            description='Serial baud rate used by the N300 Pro IMU.',
        ),
        DeclareLaunchArgument(
            'imu_frame_id',
            default_value='imu_link',
            description='Frame ID published in the IMU message header.',
        ),
        OpaqueFunction(function=include_base_launch),
    ])
