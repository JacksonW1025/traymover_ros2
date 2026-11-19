"""Verify bag storage and playback without starting ROS nodes or using a disk mount."""
import os
from pathlib import Path
import shlex
import subprocess


LAUNCHER = Path(__file__).resolve().parents[3] / 'scripts' / 'traymover.sh'
DISK_BAGS = Path('Elements SE/rosbags')


def run_launcher_action(tmp_path, action, mounted=True, selection=None):
    fixture = tmp_path / 'launcher.sh'
    fixture.write_text(LAUNCHER.read_text().removesuffix('main "$@"\n'))
    script = r'''
source "$1"
FASTLIO_ROSBAG_MOUNT="$2/Elements SE"
FASTLIO_ROSBAG_DIR="${FASTLIO_ROSBAG_MOUNT}/rosbags"
FASTLIO_LEGACY_ROSBAG_DIR="$2/legacy"
mountpoint() { [ "$3" = "$FASTLIO_ROSBAG_MOUNT" ] && [ "$MOUNTED" = 1 ]; }
spawn_in_terminal() { printf 'START %s\n%s\n' "$1" "$2"; }
sleep() { :; }
date() { echo 20261119_150000; }
"$3"
'''
    return subprocess.run(['bash', '-c', script, 'launcher', str(fixture), str(tmp_path), action],
                          env=dict(os.environ, MOUNTED=str(int(mounted))), input=selection,
                          capture_output=True, text=True, timeout=5)


def test_option8_records_to_external_disk(tmp_path):
    result = run_launcher_action(tmp_path, 'action_record_fastlio_bag')
    assert result.returncode == 0, result.stderr
    destination = tmp_path / DISK_BAGS / 'traymover_20261119_150000'
    command = next(line for line in result.stdout.splitlines() if line.startswith('ros2 bag record'))
    assert shlex.split(command)[:5] == ['ros2', 'bag', 'record', '-o', str(destination)]
    assert destination.parent.is_dir()
    assert not (tmp_path / 'legacy').exists()


def test_option8_requires_mounted_external_disk(tmp_path):
    result = run_launcher_action(tmp_path, 'action_record_fastlio_bag', mounted=False)
    assert result.returncode == 1
    assert 'Mount Elements SE' in result.stderr
    assert 'START ' not in result.stdout
    assert not (tmp_path / DISK_BAGS).exists()


def test_option9_lists_external_and_legacy_bags(tmp_path):
    legacy = tmp_path / 'legacy' / 'traymover_old'
    external = tmp_path / DISK_BAGS / 'traymover_new'
    legacy.mkdir(parents=True)
    external.mkdir(parents=True)
    os.utime(legacy, (1, 1))
    result = run_launcher_action(tmp_path, 'action_replay_fastlio_bag', selection='1\n')
    assert result.returncode == 0, result.stderr
    assert '[1] traymover_new' in result.stdout
    assert '[2] traymover_old' in result.stdout
    command = next(line for line in result.stdout.splitlines() if line.startswith('ros2 bag play'))
    assert shlex.split(command)[3] == str(external)
