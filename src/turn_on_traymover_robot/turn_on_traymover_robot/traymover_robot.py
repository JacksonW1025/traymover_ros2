#!/usr/bin/env python3
# coding=utf-8
"""
Traymover Robot Serial Driver Node

This node subscribes to /cmd_vel, sends 40-byte control/query frames to the
STM32 chassis controller, parses the returned motor feedback frame, and
publishes raw wheel odometry on /odom.
"""

import errno
import math
import os
import time
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
import serial
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Bool, Int16, UInt8
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler


FRAME_SIZE = 40
FRAME_HEADER = b'\x7F\x7F'
FRAME_LENGTH = 0x28
FRAME_TAIL = b'\x0D\x0A'
ESTOP_SERVICE_NAME = '/traymover_estop/set'
ESTOP_STATE_TOPIC = '/traymover_estop/state'
MANUAL_ESTOP_STATE_TOPIC = '/traymover_estop/manual_state'
AUTO_ESTOP_STATE_TOPIC = '/traymover_estop/auto_state'
AUTO_ESTOP_REQUEST_TOPIC = '/traymover_estop/auto_request'

MSG_ID_GET_BAUD = 0x01
MSG_ID_GET_MOTOR_DATA = 0x02
MSG_ID_GET_MOTOR_STATUS = 0x03
STATUS_SUCCESS = 0x60
SERIAL_RETRY_INTERVAL_SEC = 1.0

ODOM_POSE_COVARIANCE_MOVING = (
    1e6, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 1e6,
)
ODOM_POSE_COVARIANCE_STOPPED = (
    1e6, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 1e-9,
)
ODOM_TWIST_COVARIANCE_MOVING = (
    1e-3, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 1e-6,
)
ODOM_TWIST_COVARIANCE_STOPPED = (
    1e-6, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 1e-6,
)


@dataclass(frozen=True)
class MotorFeedback:
    left_encoder_ticks: int
    right_encoder_ticks: int
    linear_velocity_mps: float
    angular_velocity_rads: float
    emergency_status: int
    init_status: int
    power: int
    charge_status: int
    left_alarm: int
    right_alarm: int
    driver_mode: int
    motor_enabled: int
    shutdown: int
    version: int


@dataclass(frozen=True)
class MotorStatus:
    power_temperature: int
    power_current: int
    driver_mode: int
    left_pwm: int
    right_pwm: int
    move_dir: int
    android_cmd: int
    left_code: int
    front_code: int
    right_code: int
    tof_switch: int
    left_scale: int
    right_scale: int
    motor_filter: int
    version: int


class ImuGyroYawEstimator:
    """Estimate body yaw rate from IMU gyro Z with stationary ZUPT bias tracking."""

    def __init__(
        self,
        yaw_sign: int = 1,
        timeout_sec: float = 0.25,
        deadband_radps: float = 0.008,
        bias_samples: int = 20,
        zupt_alpha: float = 0.02,
    ):
        if yaw_sign not in (-1, 1):
            raise ValueError('imu_yaw_sign must be +1 or -1')
        if not math.isfinite(timeout_sec) or timeout_sec <= 0.0:
            raise ValueError('imu_timeout_sec must be finite and positive')
        if not math.isfinite(deadband_radps) or deadband_radps < 0.0:
            raise ValueError('imu_gyro_deadband_radps must be finite and nonnegative')
        self.yaw_sign = int(yaw_sign)
        self.timeout_sec = float(timeout_sec)
        self.deadband_radps = float(deadband_radps)
        self.bias_samples = max(1, int(bias_samples))
        self.zupt_alpha = float(zupt_alpha)
        self.bias = 0.0
        self.bias_count = 0
        self.latest_raw_wz = None
        self.last_sample_mono = None
        self._window_sum = 0.0
        self._window_count = 0

    def add_sample(self, raw_wz: float, now_mono: float) -> bool:
        if not math.isfinite(raw_wz) or abs(raw_wz) > 10.0:
            return False
        self.latest_raw_wz = float(raw_wz)
        self.last_sample_mono = float(now_mono)
        self._window_sum += self.latest_raw_wz
        self._window_count += 1
        return True

    def consume_wz(
        self,
        now_mono: float,
        *,
        wheel_stationary: bool,
        cmd_stationary: bool,
    ) -> float | None:
        if (
            self.last_sample_mono is None
            or self.latest_raw_wz is None
            or (now_mono - self.last_sample_mono) > self.timeout_sec
        ):
            self._window_sum = 0.0
            self._window_count = 0
            return None

        if self._window_count > 0:
            mean_raw_wz = self._window_sum / self._window_count
            self._window_sum = 0.0
            self._window_count = 0
        else:
            mean_raw_wz = self.latest_raw_wz

        stationary = wheel_stationary and cmd_stationary
        if stationary and abs(mean_raw_wz) < 0.10:
            if self.bias_count < self.bias_samples:
                self.bias_count += 1
                self.bias += (mean_raw_wz - self.bias) / self.bias_count
            elif abs(mean_raw_wz - self.bias) < 0.05:
                self.bias += self.zupt_alpha * (mean_raw_wz - self.bias)

        wz = self.yaw_sign * (mean_raw_wz - self.bias)
        if stationary and abs(wz) < self.deadband_radps:
            wz = 0.0
        return wz


def clamp_int16(value: int) -> int:
    return max(-32768, min(32767, value))


def compute_checksum(frame, end_index: int = 37) -> int:
    total = sum(frame[0:end_index]) & 0xFF
    return ((~total) + 0x01) & 0xFF


def build_frame(
    vel_x_ms,
    vel_th_rads,
    wheel_diameter_m=0.17,
    wheel_track_m=0.455,
    gear_reduction=5600,
    tick_meter_ratio=10,
    left_motor_scale=1,
    right_motor_scale=1,
    alarm_led=1,
    ir_threshold=20,
):
    """Build the 40-byte control/query frame."""
    frame = bytearray(FRAME_SIZE)
    frame[0:2] = FRAME_HEADER
    frame[2] = FRAME_LENGTH
    frame[3] = MSG_ID_GET_MOTOR_DATA
    frame[4] = 0x00
    frame[5] = 0x00
    frame[6] = 0x00
    frame[7] = 0x00
    frame[8] = 0x00
    frame[9] = 0x00

    vel_x_int = clamp_int16(int(vel_x_ms * 1000))
    frame[10:12] = vel_x_int.to_bytes(2, 'big', signed=True)

    vel_th_int = clamp_int16(int(vel_th_rads * 1000))
    frame[12:14] = vel_th_int.to_bytes(2, 'big', signed=True)

    frame[14:16] = int(left_motor_scale).to_bytes(2, 'big', signed=False)
    frame[16:18] = int(right_motor_scale).to_bytes(2, 'big', signed=False)

    frame[18] = 0x00
    frame[19] = 0x00
    frame[20] = 0x00
    frame[21] = int(alarm_led) & 0xFF
    frame[22] = 0x00
    frame[23] = int(ir_threshold) & 0xFF
    frame[24] = int(ir_threshold) & 0xFF
    frame[25] = int(ir_threshold) & 0xFF

    frame[26] = int(wheel_diameter_m * 1000) & 0xFF

    gear_reduction_int = int(gear_reduction) & 0xFFFFFFFF
    gear_bytes = gear_reduction_int.to_bytes(4, 'big', signed=False)
    frame[27] = gear_bytes[2]
    frame[28] = gear_bytes[3]

    wheel_track_int = max(0, int(wheel_track_m * 1000))
    frame[29:31] = wheel_track_int.to_bytes(2, 'big', signed=False)
    frame[31] = int(tick_meter_ratio) & 0xFF
    frame[32] = 0x00
    frame[33] = 0x00
    frame[34] = gear_bytes[0]
    frame[35] = gear_bytes[1]
    frame[36] = 0x00

    frame[37] = compute_checksum(frame)
    frame[38:40] = FRAME_TAIL
    return bytes(frame)


def build_motor_status_frame(
    motor_reset: int = 0,
    get_version: int = 0,
    clear_motorcode: int = 0,
    clear_motoralarm: int = 0,
):
    """Build the 40-byte motor status query frame."""
    frame = bytearray(FRAME_SIZE)
    frame[0:2] = FRAME_HEADER
    frame[2] = FRAME_LENGTH
    frame[3] = MSG_ID_GET_MOTOR_STATUS
    frame[4] = int(motor_reset) & 0xFF
    frame[5] = int(get_version) & 0xFF
    frame[6] = int(clear_motorcode) & 0xFF
    frame[7] = int(clear_motoralarm) & 0xFF
    frame[37] = compute_checksum(frame)
    frame[38:40] = FRAME_TAIL
    return bytes(frame)


def validate_frame_basics(frame: bytes) -> None:
    if len(frame) != FRAME_SIZE:
        raise ValueError(f'frame size {len(frame)} != {FRAME_SIZE}')
    if frame[0:2] != FRAME_HEADER:
        raise ValueError('invalid frame header')
    if frame[2] != FRAME_LENGTH:
        raise ValueError(f'invalid frame length byte 0x{frame[2]:02X}')
    if frame[38:40] != FRAME_TAIL:
        raise ValueError('invalid frame tail')
    expected_checksum = compute_checksum(frame)
    if frame[37] != expected_checksum:
        raise ValueError(
            f'invalid checksum 0x{frame[37]:02X}, expected 0x{expected_checksum:02X}'
        )


def extract_next_valid_frame(buffer: bytearray) -> bytes | None:
    """
    Extract the next checksum-valid 40-byte frame from a rolling buffer.

    The buffer is modified in-place. Garbage and malformed candidates are
    discarded until a valid frame is found or more bytes are needed.
    """
    while len(buffer) >= 2:
        start_index = buffer.find(FRAME_HEADER)
        if start_index < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            return None

        if start_index > 0:
            del buffer[:start_index]

        if len(buffer) < FRAME_SIZE:
            return None

        if buffer[2] != FRAME_LENGTH:
            del buffer[0]
            continue

        candidate = bytes(buffer[:FRAME_SIZE])
        try:
            validate_frame_basics(candidate)
        except ValueError:
            del buffer[0]
            continue

        del buffer[:FRAME_SIZE]
        return candidate

    return None


def parse_motor_feedback_frame(frame: bytes) -> MotorFeedback:
    validate_frame_basics(frame)

    if frame[3] != MSG_ID_GET_MOTOR_DATA:
        raise ValueError(f'unexpected msg id 0x{frame[3]:02X}')
    if frame[4] != STATUS_SUCCESS:
        raise ValueError(f'unexpected status 0x{frame[4]:02X}')

    left_encoder_ticks = int.from_bytes(frame[11:13], 'big', signed=True)
    right_encoder_ticks = int.from_bytes(frame[13:15], 'big', signed=True)
    linear_velocity_mps = int.from_bytes(frame[29:31], 'big', signed=True) / 1000.0
    angular_velocity_rads = int.from_bytes(frame[31:33], 'big', signed=True) / 1000.0

    return MotorFeedback(
        left_encoder_ticks=left_encoder_ticks,
        right_encoder_ticks=right_encoder_ticks,
        linear_velocity_mps=linear_velocity_mps,
        angular_velocity_rads=angular_velocity_rads,
        emergency_status=frame[5],
        init_status=frame[6],
        power=frame[7],
        charge_status=frame[8],
        left_alarm=frame[9],
        right_alarm=frame[10],
        driver_mode=frame[33],
        motor_enabled=frame[27],
        shutdown=frame[28],
        version=int.from_bytes(frame[35:37], 'big', signed=False),
    )


def parse_motor_status_frame(frame: bytes) -> MotorStatus:
    validate_frame_basics(frame)

    if frame[3] != MSG_ID_GET_MOTOR_STATUS:
        raise ValueError(f'unexpected msg id 0x{frame[3]:02X}')
    if frame[4] != STATUS_SUCCESS:
        raise ValueError(f'unexpected status 0x{frame[4]:02X}')

    return MotorStatus(
        power_temperature=int.from_bytes(frame[5:7], 'big', signed=True),
        power_current=int.from_bytes(frame[7:9], 'big', signed=True),
        driver_mode=frame[9],
        left_pwm=int.from_bytes(frame[10:12], 'big', signed=True),
        right_pwm=int.from_bytes(frame[12:14], 'big', signed=True),
        move_dir=frame[14],
        android_cmd=frame[15],
        left_code=frame[16],
        front_code=frame[17],
        right_code=frame[18],
        tof_switch=frame[19],
        left_scale=int.from_bytes(frame[20:22], 'big', signed=False),
        right_scale=int.from_bytes(frame[22:24], 'big', signed=False),
        motor_filter=frame[24],
        version=int.from_bytes(frame[25:27], 'big', signed=False),
    )


def meters_per_tick(
    wheel_diameter_m: float,
    gear_reduction: float,
    tick_meter_ratio: float,
) -> float:
    denominator = float(gear_reduction) * float(tick_meter_ratio)
    if denominator <= 0.0:
        raise ValueError('gear_reduction * tick_meter_ratio must be positive')
    if wheel_diameter_m <= 0.0:
        raise ValueError('wheel_diameter must be positive')
    return math.pi * float(wheel_diameter_m) / denominator


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def integrate_velocity_step(x, y, yaw, vx, wz, dt):
    """Integrate body-frame m/s and rad/s using the exact planar arc."""
    if not all(math.isfinite(value) for value in (x, y, yaw, vx, wz, dt)) or dt < 0:
        raise ValueError('velocity integration requires finite values and dt >= 0')
    turn = wz * dt
    half_turn = turn / 2.0
    sinc = math.sin(half_turn) / half_turn if abs(half_turn) > 1e-9 else 1.0
    distance = vx * dt * sinc
    return (x + distance * math.cos(yaw + half_turn),
            y + distance * math.sin(yaw + half_turn), normalize_angle(yaw + turn))


def charge_status_to_power_supply_status(charge_status: int) -> int:
    if charge_status == 0:
        return BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
    if 0 < charge_status < 5:
        return BatteryState.POWER_SUPPLY_STATUS_CHARGING
    return BatteryState.POWER_SUPPLY_STATUS_UNKNOWN


def integrate_diff_drive_step(
    x: float,
    y: float,
    yaw: float,
    left_ticks: int,
    right_ticks: int,
    meters_per_tick_value: float,
    wheel_track_m: float,
) -> tuple[float, float, float]:
    if wheel_track_m <= 0.0:
        raise ValueError('wheel_track must be positive')

    left_distance = float(left_ticks) * meters_per_tick_value
    right_distance = float(right_ticks) * meters_per_tick_value
    delta_s = (left_distance + right_distance) * 0.5
    delta_yaw = (right_distance - left_distance) / float(wheel_track_m)
    mid_yaw = yaw + (delta_yaw * 0.5)

    x += delta_s * math.cos(mid_yaw)
    y += delta_s * math.sin(mid_yaw)
    yaw = normalize_angle(yaw + delta_yaw)
    return x, y, yaw


class SerialPortBusy(RuntimeError):
    """The chassis serial port is already in use."""


class TurnOnTraymoverRobot(Node):
    """Traymover robot serial driver node."""

    def __init__(self, **node_kwargs):
        super().__init__('turn_on_traymover_robot', **node_kwargs)

        self.declare_parameter('usart_port_name', '/dev/ttyCH341USB0')
        self.declare_parameter('serial_baud_rate', 115200)
        self.declare_parameter('wheel_diameter', 0.17)
        self.declare_parameter('wheel_track', 0.455)
        self.declare_parameter('gear_reduction', 5600)
        self.declare_parameter('tick_meter_ratio', 10)
        self.declare_parameter('left_motor_scale', 1)
        self.declare_parameter('right_motor_scale', 1)
        self.declare_parameter('alarm_led', 1)
        self.declare_parameter('ir_threshold', 20)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('max_command_angular_speed', 0.0)
        self.declare_parameter('robot_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('odom_source_mode', 'stm32_feedback')
        self.declare_parameter('publish_odom_tf', False)
        self.declare_parameter('left_encoder_sign', 1)
        self.declare_parameter('right_encoder_sign', 1)
        self.declare_parameter('angular_feedback_sign', 1)
        self.declare_parameter('poll_rate_hz', 20.0)
        self.declare_parameter('status_poll_rate_hz', 1.0)
        self.declare_parameter('feedback_max_gap_sec', 0.3)
        self.declare_parameter('auto_estop_enabled', False)
        self.declare_parameter('auto_estop_timeout_sec', 0.30)
        self.declare_parameter('use_imu_yaw', False)
        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('imu_yaw_sign', 1)
        self.declare_parameter('imu_timeout_sec', 0.25)
        self.declare_parameter('imu_gyro_deadband_radps', 0.008)

        self.port_name = self.get_parameter('usart_port_name').value
        self.baud_rate = self.get_parameter('serial_baud_rate').value
        self.wheel_diameter = self.get_parameter('wheel_diameter').value
        self.wheel_track = self.get_parameter('wheel_track').value
        self.gear_reduction = self.get_parameter('gear_reduction').value
        self.tick_meter_ratio = self.get_parameter('tick_meter_ratio').value
        self.left_motor_scale = self.get_parameter('left_motor_scale').value
        self.right_motor_scale = self.get_parameter('right_motor_scale').value
        self.alarm_led = self.get_parameter('alarm_led').value
        self.ir_threshold = self.get_parameter('ir_threshold').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.max_command_angular_speed = self.get_parameter('max_command_angular_speed').value
        if not math.isfinite(self.max_command_angular_speed) or self.max_command_angular_speed < 0:
            raise ValueError('max_command_angular_speed must be finite and nonnegative')
        self.robot_frame_id = self.get_parameter('robot_frame_id').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.odom_source_mode = self.get_parameter('odom_source_mode').value
        self.publish_odom_tf = self.get_parameter('publish_odom_tf').value
        self.left_encoder_sign = int(self.get_parameter('left_encoder_sign').value)
        self.right_encoder_sign = int(self.get_parameter('right_encoder_sign').value)
        self.angular_feedback_sign = self.get_parameter('angular_feedback_sign').value
        if self.angular_feedback_sign not in (-1, 1):
            raise ValueError('angular_feedback_sign must be +1 or -1')
        self.poll_rate_hz = float(self.get_parameter('poll_rate_hz').value)
        self.status_poll_rate_hz = float(self.get_parameter('status_poll_rate_hz').value)
        self.feedback_max_gap_sec = float(self.get_parameter('feedback_max_gap_sec').value)
        if not math.isfinite(self.feedback_max_gap_sec) or self.feedback_max_gap_sec <= 0:
            raise ValueError('feedback_max_gap_sec must be finite and positive')
        self.auto_estop_enabled = bool(self.get_parameter('auto_estop_enabled').value)
        self.auto_estop_timeout_sec = float(
            self.get_parameter('auto_estop_timeout_sec').value
        )
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.imu_yaw_sign = int(self.get_parameter('imu_yaw_sign').value)
        self.imu_timeout_sec = float(self.get_parameter('imu_timeout_sec').value)
        self.imu_gyro_deadband_radps = float(
            self.get_parameter('imu_gyro_deadband_radps').value
        )
        self.imu_yaw = (
            ImuGyroYawEstimator(
                yaw_sign=self.imu_yaw_sign,
                timeout_sec=self.imu_timeout_sec,
                deadband_radps=self.imu_gyro_deadband_radps,
            )
            if self.use_imu_yaw
            else None
        )
        self._node_start_mono = time.monotonic()
        self._imu_yaw_active_logged = False

        if self.left_encoder_sign == 0:
            self.left_encoder_sign = 1
        if self.right_encoder_sign == 0:
            self.right_encoder_sign = 1
        if self.poll_rate_hz <= 0.0:
            self.get_logger().warn('poll_rate_hz must be positive; falling back to 20.0 Hz.')
            self.poll_rate_hz = 20.0
        if self.status_poll_rate_hz < 0.0:
            self.get_logger().warn(
                'status_poll_rate_hz must be >= 0.0; falling back to 1.0 Hz.'
            )
            self.status_poll_rate_hz = 1.0
        if self.auto_estop_timeout_sec <= 0.0:
            self.get_logger().warn(
                'auto_estop_timeout_sec must be positive; falling back to 0.30 s.'
            )
            self.auto_estop_timeout_sec = 0.30

        self.odom_enabled = self.odom_source_mode in ('stm32_feedback', 'stm32_velocity')
        if self.odom_source_mode not in ('none', 'stm32_feedback', 'stm32_velocity'):
            self.get_logger().warn(
                f'Unsupported odom_source_mode={self.odom_source_mode!r}; '
                'falling back to command-only mode.'
            )
            self.odom_enabled = False

        self.vel_x = 0.0
        self.vel_th = 0.0
        self.last_cmd_vel_time = self.get_clock().now()
        self.manual_estop_active = False
        self.auto_estop_requested = False
        self.auto_estop_active = self.auto_estop_enabled
        self.auto_estop_last_update_mono = None
        self.estop_active = self.auto_estop_active

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.left_wheel_angle = 0.0
        self.right_wheel_angle = 0.0
        self.receive_buffer = bytearray()
        self.serial_read_timeout = min(0.1, max(0.02, 1.0 / self.poll_rate_hz))
        self.status_poll_period = (
            1.0 / self.status_poll_rate_hz if self.status_poll_rate_hz > 0.0 else None
        )
        self._last_warning_times = {}
        self._feedback_active_logged = False
        self._last_feedback_mono = None
        self._last_velocity_stamp_ns = None
        self._last_status_poll_mono = float('-inf')
        self._latest_motor_feedback = None
        self._latest_motor_status = None

        try:
            self.meters_per_tick = meters_per_tick(
                self.wheel_diameter,
                self.gear_reduction,
                self.tick_meter_ratio,
            )
        except ValueError as exc:
            self.get_logger().error(f'Invalid odometry parameters: {exc}')
            self.meters_per_tick = 0.0
            self.odom_enabled = False

        self.serial_port = None
        self._next_serial_open_mono = 0.0
        try:
            self.open_serial_port(fail_if_busy=True)
        except SerialPortBusy as exc:
            self.get_logger().error(str(exc))
            super().destroy_node()
            raise

        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 2
        )
        self.imu_sub = None
        if self.imu_yaw is not None and self.odom_enabled:
            self.imu_sub = self.create_subscription(
                Imu, self.imu_topic, self.imu_callback, qos_profile_sensor_data
            )
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10) if self.odom_enabled else None
        self.joint_state_pub = None
        if self.odom_enabled and self.odom_source_mode == 'stm32_velocity':
            self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.battery_state_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.power_level_pub = self.create_publisher(UInt8, 'power_level', 10)
        self.charge_status_pub = self.create_publisher(UInt8, 'charge_status', 10)
        self.power_temperature_pub = self.create_publisher(Int16, 'power_temperature', 10)
        self.power_current_pub = self.create_publisher(Int16, 'power_current', 10)
        self.emergency_status_pub = self.create_publisher(UInt8, 'motor_emergency_status', 10)
        self.init_status_pub = self.create_publisher(UInt8, 'motor_init_status', 10)
        self.left_alarm_pub = self.create_publisher(UInt8, 'left_motor_alarm', 10)
        self.right_alarm_pub = self.create_publisher(UInt8, 'right_motor_alarm', 10)
        self.motor_enabled_pub = self.create_publisher(UInt8, 'motor_enabled', 10)
        self.motor_shutdown_pub = self.create_publisher(UInt8, 'motor_shutdown', 10)
        self.motor_driver_mode_pub = self.create_publisher(UInt8, 'motor_driver_mode', 10)
        self.commanded_speed_x_pub = self.create_publisher(Int16, 'motor_status_speed_x', 10)
        self.commanded_speed_th_pub = self.create_publisher(Int16, 'motor_status_speed_th', 10)
        self.motor_move_dir_pub = self.create_publisher(UInt8, 'motor_move_dir', 10)
        self.android_cmd_pub = self.create_publisher(UInt8, 'motor_android_cmd', 10)
        estop_state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.estop_state_pub = self.create_publisher(
            Bool, ESTOP_STATE_TOPIC, estop_state_qos
        )
        self.manual_estop_state_pub = self.create_publisher(
            Bool, MANUAL_ESTOP_STATE_TOPIC, estop_state_qos
        )
        self.auto_estop_state_pub = self.create_publisher(
            Bool, AUTO_ESTOP_STATE_TOPIC, estop_state_qos
        )
        self.auto_estop_request_sub = self.create_subscription(
            Bool,
            AUTO_ESTOP_REQUEST_TOPIC,
            self.auto_estop_request_callback,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.estop_service = self.create_service(
            SetBool, ESTOP_SERVICE_NAME, self.set_estop_callback
        )
        self.odom_tf_broadcaster = TransformBroadcaster(self) if self.publish_odom_tf else None
        self.poll_timer = self.create_timer(1.0 / self.poll_rate_hz, self.send_frame_callback)

        self.publish_estop_states()
        self.log_odometry_capability()
        self.get_logger().info('Traymover robot driver initialized')

    def throttled_warn(self, key: str, message: str, interval: float = 2.0) -> None:
        now = time.monotonic()
        last_time = self._last_warning_times.get(key, float('-inf'))
        if now - last_time >= interval:
            self._last_warning_times[key] = now
            self.get_logger().warn(message)

    def open_serial_port(self, *, fail_if_busy=False):
        self._next_serial_open_mono = time.monotonic() + SERIAL_RETRY_INTERVAL_SEC
        port = None
        try:
            port = serial.Serial(
                port=self.port_name,
                baudrate=self.baud_rate,
                bytesize=serial.EIGHTBITS,
                stopbits=serial.STOPBITS_ONE,
                parity=serial.PARITY_NONE,
                timeout=0.0,
                write_timeout=0.1,
                exclusive=True,
            )
            port.reset_input_buffer()
            port.reset_output_buffer()
        except OSError as exc:
            if port is not None:
                port.close()
            if fail_if_busy and exc.errno in (errno.EAGAIN, errno.EBUSY):
                raise SerialPortBusy(
                    f'STM32 serial port is already in use: {self.port_name}. '
                    'Stop the existing chassis driver before starting another.'
                ) from exc
            retry = ' Retrying automatically.' if self.odom_source_mode == 'stm32_velocity' else ''
            self.throttled_warn('serial_open', f'Cannot open {self.port_name}: {exc}.{retry}')
            return

        self.serial_port = port
        self.get_logger().info(f'Serial port opened: {self.port_name} @ {self.baud_rate} bps')

    def handle_serial_error(self, key: str, message: str):
        self.throttled_warn(key, message)
        if self.odom_source_mode != 'stm32_velocity':
            return

        port, self.serial_port = self.serial_port, None
        if port is not None:
            try:
                port.close()
            except OSError as exc:
                self.throttled_warn('serial_close', f'Serial close failed: {exc}')
        self._next_serial_open_mono = time.monotonic() + SERIAL_RETRY_INTERVAL_SEC
        self.vel_x = self.vel_th = 0.0
        self.receive_buffer.clear()
        self._last_feedback_mono = self._last_velocity_stamp_ns = None
        self._last_status_poll_mono = float('-inf')
        self._latest_motor_feedback = self._latest_motor_status = None
        self._feedback_active_logged = False

    def log_odometry_capability(self):
        if not self.odom_enabled:
            self.get_logger().warn(
                'STM32 odometry feedback is disabled; this node will not publish /odom.'
            )
            return

        if self.odom_source_mode == 'stm32_velocity':
            imu_summary = (
                f'use_imu_yaw=True ({self.imu_topic}, sign={self.imu_yaw_sign:+d}, '
                f'timeout={self.imu_timeout_sec:.2f}s)'
                if self.imu_yaw is not None
                else 'use_imu_yaw=False'
            )
            self.get_logger().info(
                'STM32 measured velocity odometry: bytes 29:31 mm/s -> m/s, '
                '31:33 millirad/s -> rad/s; ROS-time integration, '
                f'angular_feedback_sign={self.angular_feedback_sign:+d}, '
                f'{imu_summary}, '
                f'max_gap={self.feedback_max_gap_sec:.3f}s, '
                f'publish_odom_tf={self.publish_odom_tf}.')
            return

        self.get_logger().info(
            'STM32 odometry feedback enabled: publishing /odom from wheel encoder deltas '
            f'with wheel_track={self.wheel_track:.3f} m, wheel_diameter={self.wheel_diameter:.3f} m, '
            f'publish_odom_tf={self.publish_odom_tf}.'
        )

    def imu_callback(self, msg: Imu):
        if self.imu_yaw is not None:
            self.imu_yaw.add_sample(msg.angular_velocity.z, time.monotonic())

    def cmd_vel_callback(self, twist: Twist):
        if self.estop_active or (self.odom_source_mode == 'stm32_velocity' and
                                 self._latest_motor_feedback is None):
            self.vel_x = 0.0
            self.vel_th = 0.0
            return

        self.vel_x = twist.linear.x
        self.vel_th = twist.angular.z
        limit = self.max_command_angular_speed
        if 0.0 < limit < abs(self.vel_th):
            # Reduce both velocities together to keep the requested turning radius.
            self.vel_x *= limit / abs(self.vel_th)
            self.vel_th = math.copysign(limit, self.vel_th)
        self.last_cmd_vel_time = self.get_clock().now()

    def send_frame_callback(self):
        now = self.get_clock().now()
        self.refresh_estop_state()
        if self.serial_port is None and self.odom_source_mode == 'stm32_velocity':
            if time.monotonic() >= self._next_serial_open_mono:
                self.open_serial_port()
        if self.serial_port is None or not self.serial_port.is_open:
            return

        if self.estop_active:
            self.vel_x = 0.0
            self.vel_th = 0.0
            self.last_cmd_vel_time = now
        else:
            dt = (now - self.last_cmd_vel_time).nanoseconds / 1e9
            if dt > self.cmd_vel_timeout:
                self.vel_x = 0.0
                self.vel_th = 0.0

        frame = build_frame(
            vel_x_ms=self.vel_x,
            vel_th_rads=self.vel_th,
            wheel_diameter_m=self.wheel_diameter,
            wheel_track_m=self.wheel_track,
            gear_reduction=self.gear_reduction,
            tick_meter_ratio=self.tick_meter_ratio,
            left_motor_scale=self.left_motor_scale,
            right_motor_scale=self.right_motor_scale,
            alarm_led=self.alarm_led,
            ir_threshold=self.ir_threshold,
        )

        try:
            self.serial_port.write(frame)
        except OSError as exc:
            self.handle_serial_error('serial_write', f'Serial write failed: {exc}')
            return

        feedback = self.read_motor_feedback()
        if feedback is None:
            self.throttled_warn(
                'missing_feedback',
                'No valid STM32 motor feedback frame received; status topics may be stale.',
            )
        else:
            feedback_time = (self.get_clock().now()
                             if self.odom_source_mode == 'stm32_velocity' else now)
            self.handle_motor_feedback(feedback, feedback_time.to_msg())

        if self.serial_port is not None and self.should_poll_motor_status():
            status = self.request_motor_status()
            if status is None:
                self.throttled_warn(
                    'missing_motor_status',
                    'No valid STM32 motor status frame received; power status topics may be stale.',
                )
            else:
                self.handle_motor_status(status, now.to_msg())

    def publish_bool_state(self, publisher, value: bool):
        msg = Bool()
        msg.data = bool(value)
        publisher.publish(msg)

    def publish_estop_states(self):
        self.publish_bool_state(self.estop_state_pub, self.estop_active)
        self.publish_bool_state(
            self.manual_estop_state_pub, self.manual_estop_active
        )
        self.publish_bool_state(self.auto_estop_state_pub, self.auto_estop_active)

    def auto_estop_is_stale(self, now_mono: float | None = None) -> bool:
        if not self.auto_estop_enabled:
            return False
        if self.auto_estop_last_update_mono is None:
            return True
        if now_mono is None:
            now_mono = time.monotonic()
        return (
            now_mono - self.auto_estop_last_update_mono
            > self.auto_estop_timeout_sec
        )

    def refresh_estop_state(self, force_publish: bool = False):
        previous_auto = self.auto_estop_active
        previous_estop = self.estop_active

        self.auto_estop_active = self.auto_estop_enabled and (
            self.auto_estop_requested or self.auto_estop_is_stale()
        )
        self.estop_active = self.manual_estop_active or self.auto_estop_active

        if self.estop_active != previous_estop:
            self.vel_x = 0.0
            self.vel_th = 0.0
            self.last_cmd_vel_time = self.get_clock().now()
            if self.estop_active:
                self.write_stop_frame_once()

        if (
            force_publish
            or self.auto_estop_active != previous_auto
            or self.estop_active != previous_estop
        ):
            self.publish_estop_states()

    def auto_estop_request_callback(self, msg: Bool):
        self.auto_estop_requested = bool(msg.data)
        self.auto_estop_last_update_mono = time.monotonic()
        self.refresh_estop_state(force_publish=True)

    def set_estop_callback(self, request: SetBool.Request, response: SetBool.Response):
        requested = bool(request.data)
        self.manual_estop_active = requested
        self.vel_x = 0.0
        self.vel_th = 0.0
        self.last_cmd_vel_time = self.get_clock().now()
        self.refresh_estop_state(force_publish=True)
        response.success = True
        if requested:
            response.message = 'EStop engaged'
        elif self.estop_active:
            response.message = 'Manual EStop released; automatic EStop remains active'
        else:
            response.message = 'EStop released'
        return response

    def write_stop_frame_once(self):
        if self.serial_port is None or not self.serial_port.is_open:
            return

        stop_frame = build_frame(
            vel_x_ms=0.0,
            vel_th_rads=0.0,
            wheel_diameter_m=self.wheel_diameter,
            wheel_track_m=self.wheel_track,
            gear_reduction=self.gear_reduction,
            tick_meter_ratio=self.tick_meter_ratio,
            left_motor_scale=self.left_motor_scale,
            right_motor_scale=self.right_motor_scale,
            alarm_led=self.alarm_led,
            ir_threshold=self.ir_threshold,
        )
        try:
            self.serial_port.write(stop_frame)
        except OSError as exc:
            self.handle_serial_error('serial_estop_write', f'EStop serial write failed: {exc}')

    def should_poll_motor_status(self) -> bool:
        if self.status_poll_period is None:
            return False

        now = time.monotonic()
        if now - self._last_status_poll_mono >= self.status_poll_period:
            self._last_status_poll_mono = now
            return True
        return False

    def read_frame(self, expected_msg_id: int) -> bytes | None:
        if self.serial_port is None or not self.serial_port.is_open:
            return None

        deadline = time.monotonic() + self.serial_read_timeout
        while time.monotonic() < deadline:
            try:
                chunk = self.serial_port.read(max(1, self.serial_port.in_waiting))
            except OSError as exc:
                self.handle_serial_error('serial_read', f'Serial read failed: {exc}')
                return None

            if chunk:
                self.receive_buffer.extend(chunk)
            else:
                time.sleep(0.001)

            while True:
                frame = extract_next_valid_frame(self.receive_buffer)
                if frame is None:
                    break
                if frame[3] != expected_msg_id:
                    self.throttled_warn(
                        f'unexpected_frame_{expected_msg_id:02X}',
                        'Discarding STM32 frame with unexpected '
                        f'msg id 0x{frame[3]:02X} while waiting for 0x{expected_msg_id:02X}.',
                        interval=5.0,
                    )
                    continue
                return frame

        return None

    def read_motor_feedback(self) -> MotorFeedback | None:
        frame = self.read_frame(MSG_ID_GET_MOTOR_DATA)
        if frame is None:
            return None

        try:
            return parse_motor_feedback_frame(frame)
        except ValueError as exc:
            self.throttled_warn('feedback_parse', f'Discarding STM32 frame: {exc}')
            return None

    def request_motor_status(self) -> MotorStatus | None:
        if self.serial_port is None or not self.serial_port.is_open:
            return None

        try:
            self.serial_port.write(build_motor_status_frame())
        except OSError as exc:
            self.handle_serial_error('serial_write_status', f'Serial write failed: {exc}')
            return None

        frame = self.read_frame(MSG_ID_GET_MOTOR_STATUS)
        if frame is None:
            return None

        try:
            return parse_motor_status_frame(frame)
        except ValueError as exc:
            self.throttled_warn('status_parse', f'Discarding STM32 motor status frame: {exc}')
            return None

    def handle_motor_feedback(self, feedback: MotorFeedback, stamp):
        self._latest_motor_feedback = feedback
        self.publish_motor_feedback_diagnostics(feedback)
        self.publish_power_feedback(feedback, stamp)

        if not self.odom_enabled:
            return

        now_mono = time.monotonic()
        if self._last_feedback_mono is None:
            dt = 1.0 / self.poll_rate_hz if self.poll_rate_hz > 0 else 0.05
        else:
            dt = now_mono - self._last_feedback_mono
        # Express the raw STM32 body velocity in ROS axes before using it
        # for odometry, TF, or wheel joint states.
        vx = feedback.linear_velocity_mps
        stm32_wz = self.angular_feedback_sign * feedback.angular_velocity_rads
        wz = stm32_wz
        if self.imu_yaw is not None and self.odom_source_mode == 'stm32_velocity':
            wheel_stationary = abs(vx) < 0.005 and abs(stm32_wz) < 0.005
            cmd_stationary = abs(self.vel_x) < 1e-4 and abs(self.vel_th) < 1e-4
            imu_wz = self.imu_yaw.consume_wz(
                now_mono,
                wheel_stationary=wheel_stationary,
                cmd_stationary=cmd_stationary,
            )
            if imu_wz is not None:
                wz = imu_wz
                if not self._imu_yaw_active_logged:
                    self._imu_yaw_active_logged = True
                    self.get_logger().info(
                        f'IMU gyro yaw fusion active on {self.imu_topic} '
                        f'(sign={self.imu_yaw_sign:+d}, bias={self.imu_yaw.bias:.5f} rad/s).'
                    )
            else:
                if self._imu_yaw_active_logged:
                    self._imu_yaw_active_logged = False
                if now_mono - self._node_start_mono >= 2.0:
                    self.throttled_warn(
                        'imu_yaw_fallback',
                        f'IMU gyro yaw unavailable/stale on {self.imu_topic}; '
                        'falling back to STM32 angular velocity.',
                        interval=5.0,
                    )
        if self.odom_source_mode == 'stm32_velocity':
            stamp_ns = stamp.sec * 1000000000 + stamp.nanosec
            previous = self._last_velocity_stamp_ns
            self._last_velocity_stamp_ns = stamp_ns
            # No invented displacement on the first frame, after reconnect,
            # or across ROS clock resets. Missing feedback never uses cmd_vel.
            dt = (stamp_ns - previous) / 1e9 if previous is not None else 0.0
            if dt < 0.0 or dt > self.feedback_max_gap_sec:
                self.throttled_warn(
                    'odom_gap', 'STM32 feedback time gap/reset: rebase without integrating.')
                dt = 0.0
            self.odom_x, self.odom_y, self.odom_yaw = integrate_velocity_step(
                self.odom_x, self.odom_y, self.odom_yaw, vx, wz, dt)
            self.publish_wheel_joint_state(stamp, vx, wz, dt)
        else:
            mid_yaw = self.odom_yaw + 0.5 * wz * dt
            self.odom_x += vx * math.cos(mid_yaw) * dt
            self.odom_y += vx * math.sin(mid_yaw) * dt
            self.odom_yaw += wz * dt

        left_ticks = self.left_encoder_sign * feedback.left_encoder_ticks
        right_ticks = self.right_encoder_sign * feedback.right_encoder_ticks

        stationary = (
            left_ticks == 0
            and right_ticks == 0
            and abs(vx) < 1e-6
            and abs(wz) < 1e-6
        )

        odom_msg = self.build_odom_message(vx, wz, stationary, stamp)
        if self.odom_pub is not None:
            self.odom_pub.publish(odom_msg)

        if self.publish_odom_tf:
            self.publish_odom_transform(stamp)

        self._last_feedback_mono = now_mono
        if not self._feedback_active_logged:
            self._feedback_active_logged = True
            self.get_logger().info('STM32 odom feedback active.')

    def publish_wheel_joint_state(self, stamp, vx: float, wz: float, dt: float) -> None:
        # Estimate drive-wheel rotation from the measured chassis twist.
        # The URDF's right wheel joint axis is -Y, opposite the left.
        radius = self.wheel_diameter / 2.0
        turn_speed = wz * self.wheel_track / 2.0
        left_rate = (vx - turn_speed) / radius
        right_rate = -(vx + turn_speed) / radius
        self.left_wheel_angle += left_rate * dt
        self.right_wheel_angle += right_rate * dt
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ['left_wheel_link_joint', 'right_wheel_link_joint']
        joints.position = [self.left_wheel_angle, self.right_wheel_angle]
        joints.velocity = [left_rate, right_rate]
        self.joint_state_pub.publish(joints)

    def handle_motor_status(self, status: MotorStatus, stamp) -> None:
        self._latest_motor_status = status
        self.publish_motor_status_diagnostics(status)

        temperature_msg = Int16()
        temperature_msg.data = status.power_temperature
        self.power_temperature_pub.publish(temperature_msg)

        current_msg = Int16()
        current_msg.data = status.power_current
        self.power_current_pub.publish(current_msg)

        self.publish_battery_state(stamp)

    def publish_motor_feedback_diagnostics(self, feedback: MotorFeedback) -> None:
        diagnostics = (
            (self.emergency_status_pub, feedback.emergency_status),
            (self.init_status_pub, feedback.init_status),
            (self.left_alarm_pub, feedback.left_alarm),
            (self.right_alarm_pub, feedback.right_alarm),
            (self.motor_enabled_pub, feedback.motor_enabled),
            (self.motor_shutdown_pub, feedback.shutdown),
            (self.motor_driver_mode_pub, feedback.driver_mode),
        )
        for publisher, value in diagnostics:
            msg = UInt8()
            msg.data = int(value) & 0xFF
            publisher.publish(msg)

    def publish_motor_status_diagnostics(self, status: MotorStatus) -> None:
        signed_diagnostics = (
            (self.commanded_speed_x_pub, status.left_pwm),
            (self.commanded_speed_th_pub, status.right_pwm),
        )
        for publisher, value in signed_diagnostics:
            msg = Int16()
            msg.data = int(value)
            publisher.publish(msg)

        byte_diagnostics = (
            (self.motor_move_dir_pub, status.move_dir),
            (self.android_cmd_pub, status.android_cmd),
        )
        for publisher, value in byte_diagnostics:
            msg = UInt8()
            msg.data = int(value) & 0xFF
            publisher.publish(msg)

    def publish_power_feedback(self, feedback: MotorFeedback, stamp) -> None:
        power_msg = UInt8()
        power_msg.data = feedback.power
        self.power_level_pub.publish(power_msg)

        charge_msg = UInt8()
        charge_msg.data = feedback.charge_status
        self.charge_status_pub.publish(charge_msg)

        self.publish_battery_state(stamp)

    def publish_battery_state(self, stamp) -> None:
        feedback = self._latest_motor_feedback
        status = self._latest_motor_status
        if feedback is None and status is None:
            return

        battery_msg = BatteryState()
        battery_msg.header.stamp = stamp
        battery_msg.header.frame_id = self.robot_frame_id
        battery_msg.voltage = float('nan')
        battery_msg.temperature = float('nan')
        battery_msg.current = float('nan')
        battery_msg.charge = float('nan')
        battery_msg.capacity = float('nan')
        battery_msg.design_capacity = float('nan')
        battery_msg.percentage = float('nan')
        battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery_msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        battery_msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        battery_msg.present = True

        if feedback is not None:
            battery_msg.percentage = max(0.0, min(1.0, float(feedback.power) / 100.0))
            battery_msg.power_supply_status = charge_status_to_power_supply_status(
                feedback.charge_status
            )
            battery_msg.serial_number = f'0x{feedback.version:04X}'

        if status is not None:
            battery_msg.temperature = float(status.power_temperature)
            # The current field is forwarded as the raw protocol value because
            # the STM32 protocol does not document its physical unit.
            battery_msg.current = float(status.power_current)
            battery_msg.serial_number = f'0x{status.version:04X}'

        self.battery_state_pub.publish(battery_msg)

    def build_odom_message(
        self,
        vx: float,
        wz: float,
        stationary: bool,
        stamp,
    ) -> Odometry:
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame_id
        odom_msg.child_frame_id = self.robot_frame_id

        quat = quaternion_from_euler(0.0, 0.0, self.odom_yaw)
        odom_msg.pose.pose.position.x = self.odom_x
        odom_msg.pose.pose.position.y = self.odom_y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = quat[0]
        odom_msg.pose.pose.orientation.y = quat[1]
        odom_msg.pose.pose.orientation.z = quat[2]
        odom_msg.pose.pose.orientation.w = quat[3]

        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = wz

        if stationary:
            odom_msg.pose.covariance = list(ODOM_POSE_COVARIANCE_STOPPED)
            odom_msg.twist.covariance = list(ODOM_TWIST_COVARIANCE_STOPPED)
        else:
            odom_msg.pose.covariance = list(ODOM_POSE_COVARIANCE_MOVING)
            odom_msg.twist.covariance = list(ODOM_TWIST_COVARIANCE_MOVING)

        return odom_msg

    def publish_odom_transform(self, stamp) -> None:
        if self.odom_tf_broadcaster is None:
            return

        quat = quaternion_from_euler(0.0, 0.0, self.odom_yaw)
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame_id
        transform.child_frame_id = self.robot_frame_id
        transform.transform.translation.x = self.odom_x
        transform.transform.translation.y = self.odom_y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.x = quat[0]
        transform.transform.rotation.y = quat[1]
        transform.transform.rotation.z = quat[2]
        transform.transform.rotation.w = quat[3]
        self.odom_tf_broadcaster.sendTransform(transform)

    def destroy_node(self):
        if self.serial_port is not None and self.serial_port.is_open:
            stop_frame = build_frame(
                vel_x_ms=0.0,
                vel_th_rads=0.0,
                wheel_diameter_m=self.wheel_diameter,
                wheel_track_m=self.wheel_track,
                gear_reduction=self.gear_reduction,
                tick_meter_ratio=self.tick_meter_ratio,
                left_motor_scale=self.left_motor_scale,
                right_motor_scale=self.right_motor_scale,
                alarm_led=self.alarm_led,
                ir_threshold=self.ir_threshold,
            )
            try:
                self.serial_port.write(stop_frame)
            except serial.SerialException:
                pass

            self.serial_port.close()
            self.get_logger().info('Serial port closed')

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TurnOnTraymoverRobot()
        rclpy.spin(node)
    except SerialPortBusy:
        raise SystemExit(os.EX_TEMPFAIL) from None
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
