"""Verify startup guards run before competing bringup nodes can persist."""

import importlib.util
import os
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
import pytest


PACKAGE = Path(__file__).resolve().parents[1]


def load_launch(name):
    spec = importlib.util.spec_from_file_location(name, PACKAGE / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('use_ekf', ['true', 'false'])
def test_ekf_preflight_precedes_other_launches(monkeypatch, tmp_path, use_ekf):
    launch = load_launch('turn_on_traymover_robot')
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _: str(PACKAGE))
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))

    context = LaunchContext()
    context.launch_configurations['use_ekf'] = use_ekf
    for action in launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        else:
            break

    assert isinstance(action, OpaqueFunction)
    assert action.condition.evaluate(context) is (use_ekf == 'true')
    if use_ekf == 'true':
        with pytest.raises(RuntimeError, match='use_ekf requires robot_localization/ekf_node'):
            action.execute(context)

        marker = tmp_path / 'share/ament_index/resource_index/packages/robot_localization'
        marker.parent.mkdir(parents=True)
        marker.touch()
        executable = tmp_path / 'lib/robot_localization/ekf_node'
        executable.parent.mkdir(parents=True)
        executable.touch(mode=0o755)
        assert action.execute(context) is None


def test_base_serial_launch_stops_only_for_port_conflict(monkeypatch):
    launch = load_launch('base_serial')
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        traymover_param_yaml=str(PACKAGE / 'config/traymover_param.yaml'),
        robot_config=str(PACKAGE / 'config/traymover_robot.yaml'),
        odom_source_mode='', imu_mode='', use_imu='false',
        auto_estop_enabled='false', auto_estop_timeout_sec='0.30',
    )
    node, = launch.include_base_launch(context)
    on_exit = node['on_exit']
    assert on_exit(SimpleNamespace(returncode=0), context) is None
    assert on_exit(SimpleNamespace(returncode=1), context) is None
    with pytest.raises(RuntimeError, match='STM32 serial port is already in use'):
        on_exit(SimpleNamespace(returncode=os.EX_TEMPFAIL), context)
