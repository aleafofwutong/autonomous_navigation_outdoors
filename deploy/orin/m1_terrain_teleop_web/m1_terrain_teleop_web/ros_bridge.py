"""M1 navigation monitor, guarded autonomy control, and one-way estop."""

import copy
import math
import os
import threading
import time
from datetime import datetime, timezone

import cv2
from cv_bridge import CvBridge, CvBridgeError
from action_msgs.srv import CancelGoal
from m1_terrain_strategy_switcher.msg import StrategyState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from .monitor_protocol import validate_message


MOTION_NAMES = {
    0: 'UNKNOWN', 1: 'STAND_UP', 2: 'WALK', 3: 'BALANCE_STAND',
    4: 'LIE_DOWN', 5: 'CRAWL', 6: 'CRAWL_WALK', 7: 'LOCKED',
    8: 'CLIMB', 9: 'STAIR', 10: 'SLIM', 11: 'GAIT', 12: 'DSB',
    13: 'POS_CONTROL', 14: 'SK_WALK', 15: 'SAND',
}
TERRAIN_NAMES = {0: 'UNKNOWN', 1: 'FLAT', 2: 'COBBLESTONE', 3: 'STAIR'}
TRANSITION_FSM = {
    'STOPPING', 'SETTING_SPEED', 'REQUESTING_POSTURE',
    'WAITING_POSTURE_ACK', 'WAITING_MOTION_STATUS',
}


def _finite(value):
    return value if isinstance(value, (int, float)) and math.isfinite(value) else None


def serialize_odometry_pose(msg):
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    qx = float(orientation.x)
    qy = float(orientation.y)
    qz = float(orientation.z)
    qw = float(orientation.w)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid odometry quaternion')
    qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
    sin_roll = 2.0 * (qw * qx + qy * qz)
    cos_roll = 1.0 - 2.0 * (qx * qx + qy * qy)
    sin_pitch = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    sin_yaw = 2.0 * (qw * qz + qx * qy)
    cos_yaw = 1.0 - 2.0 * (qy * qy + qz * qz)
    values = {
        'x': float(position.x),
        'y': float(position.y),
        'z': float(position.z),
        'qx': qx,
        'qy': qy,
        'qz': qz,
        'qw': qw,
        'roll_rad': math.atan2(sin_roll, cos_roll),
        'pitch_rad': math.asin(sin_pitch),
        'yaw_rad': math.atan2(sin_yaw, cos_yaw),
    }
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError('non-finite odometry pose')
    return {
        'frame_id': msg.header.frame_id,
        'child_frame_id': msg.child_frame_id,
        **values,
    }


def validate_simulation_environment(config, environment):
    if config.get('runtime.target', 'robot') != 'simulation':
        return
    if (environment.get('ROS_DOMAIN_ID') != '92' or
            environment.get('ROS_LOCALHOST_ONLY') != '1' or
            config.get('web.host') not in ('127.0.0.1', '::1')):
        raise ValueError(
            'simulation requires ROS_DOMAIN_ID=92, '
            'ROS_LOCALHOST_ONLY=1, and a loopback web host')


def serialize_strategy(msg):
    fsm = getattr(msg, 'fsm_state', None)
    return {
        'connected': bool(getattr(msg, 'connected', False)),
        'control_source': int(getattr(msg, 'control_source', 0) or 0),
        'machine_status': int(getattr(msg, 'machine_status', 0) or 0),
        'current_motion_status': MOTION_NAMES.get(
            getattr(msg, 'current_motion_status', None), 'INVALID'),
        'speed_level': int(getattr(msg, 'speed_level', 0) or 0),
        'speed_line_mps': _finite(getattr(msg, 'speed_line_mps', None)),
        'speed_translation_mps': _finite(
            getattr(msg, 'speed_translation_mps', None)),
        'speed_angle_radps': _finite(getattr(msg, 'speed_angle_radps', None)),
        'desired_primitive': getattr(msg, 'desired_primitive', None),
        'fsm_state': fsm,
        'transition_active': fsm in TRANSITION_FSM,
        'strategy_armed': bool(getattr(msg, 'armed', False)),
        'dry_run': bool(getattr(msg, 'dry_run', False)),
        'validated_terrain': TERRAIN_NAMES.get(
            getattr(msg, 'validated_terrain', None), 'INVALID'),
        'terrain_confidence': _finite(getattr(msg, 'terrain_confidence', None)),
        'stair_distance_m': _finite(getattr(msg, 'stair_distance_m', None)),
        'block_reason': getattr(msg, 'block_reason', None) or None,
        'status': getattr(msg, 'status', None) or None,
        'software_estop_ok': bool(getattr(msg, 'software_estop_ok', False)),
        'hardware_estop_ok': bool(getattr(msg, 'hardware_estop_ok', False)),
        'robot_state_fresh': bool(getattr(msg, 'robot_state_fresh', False)),
        'terrain_state_fresh': bool(getattr(msg, 'terrain_state_fresh', False)),
        'control_ok': bool(getattr(msg, 'control_ok', False)),
        'fault_latched': bool(getattr(msg, 'fault_latched', False)),
        'move_reason': getattr(msg, 'move_reason', None) or None,
        'move_dispatch_requested': bool(
            getattr(msg, 'move_dispatch_requested', False)),
        'move_forward_back': _finite(getattr(msg, 'move_forward_back', None)),
        'move_left_right': _finite(getattr(msg, 'move_left_right', None)),
        'move_yaw': _finite(getattr(msg, 'move_yaw', None)),
        'current_move_scale': _finite(getattr(msg, 'current_move_scale', None)),
    }


class MonitorBridge(Node):
    """Collect status and coordinate guarded real-robot navigation control."""

    def __init__(self, defaults):
        super().__init__(
            'm1_navigation_monitor_web',
            enable_rosout=False,
            start_parameter_services=False,
        )
        self.config = {
            key: self.declare_parameter(key, value).value
            for key, value in defaults.items()
        }
        c = self.config
        self.target = c.get('runtime.target', 'robot')
        if self.target not in ('robot', 'simulation'):
            raise ValueError('Invalid runtime.target')
        validate_simulation_environment(c, os.environ)
        if not 1 <= c['web.port'] <= 65535:
            raise ValueError('Invalid web.port')
        if not c['web.host']:
            raise ValueError('Empty web.host')
        for key in ('status.strategy_stale_timeout_s',
                    'status.exploration_stale_timeout_s',
                    'status.map_stale_timeout_s',
                    'status.pose_stale_timeout_s',
                    'status.camera_stale_timeout_s'):
            if not math.isfinite(c[key]) or c[key] <= 0:
                raise ValueError('Invalid ' + key)

        # Velocity never originates here. A separate fail-closed command gate
        # is the only adapter between Nav2 and the strategy switcher.
        for publisher in list(self.publishers):
            self.destroy_publisher(publisher)

        self.lock = threading.RLock()
        self.web_clients = set()
        self.strategy_state = None
        self.strategy_received = None
        self.exploration_status = None
        self.exploration_received = None
        self.exploration_complete = False
        self.map_state = None
        self.map_received = None
        self.estop_requested = False
        self.estop_requested_at = None
        self.strategy_disarm_result = None
        self.navigation_requested = False
        self.navigation_mode = 'manual_mapping'
        self.navigation_state = 'STOPPED'
        self.navigation_result = 'ready'
        self.navigation_generation = 0
        self.navigation_deadline = None
        self.navigation_errors = []
        self.command_gate_enabled = False
        self.command_gate_received = None
        self.sim_odometry_received = None
        self.sim_twist = None
        self.latest_clouds = {}
        self.latest_elevation = None
        self.robot_pose = None
        self.robot_pose_received = None
        self.latest_camera = None
        self.cv_bridge = CvBridge()

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.estop_pub = self.create_publisher(
            Bool, c['ros.soft_estop_topic'], status_qos)
        self.arm_client = self.create_client(
            SetBool, c['ros.strategy_arm_service'])
        self.take_control_client = self.create_client(
            Trigger, c['ros.strategy_take_control_service'])
        self.release_control_client = self.create_client(
            Trigger, c['ros.strategy_release_control_service'])
        self.explorer_enable_client = self.create_client(
            SetBool, c['ros.exploration_enable_service'])
        self.command_gate_client = self.create_client(
            SetBool, c['ros.command_gate_enable_service'])
        self.navigation_cancel_client = self.create_client(
            CancelGoal, c['ros.navigation_cancel_service'])
        self.strategy_sub = self.create_subscription(
            StrategyState,
            c['ros.strategy_state_topic'],
            self._receive_strategy,
            10,
        )
        self.exploration_status_sub = self.create_subscription(
            String,
            c['ros.exploration_status_topic'],
            self._receive_exploration_status,
            status_qos,
        )
        self.exploration_complete_sub = self.create_subscription(
            Bool,
            c['ros.exploration_complete_topic'],
            self._receive_exploration_complete,
            status_qos,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            c['ros.costmap_topic'],
            self._receive_map,
            status_qos,
        )
        self.elevation_sub = self.create_subscription(
            PointCloud2,
            c.get('ros.elevation_topic', '/terrain_map/elevation'),
            self._receive_elevation,
            status_qos,
        )
        self.robot_pose_sub = self.create_subscription(
            Odometry,
            c.get('ros.odometry_topic', '/terrain/odometry_3d'),
            self._receive_robot_odometry,
            20,
        )
        self.camera_sub = self.create_subscription(
            Image,
            c.get('ros.camera_topic', '/red_boundary/annotated_image'),
            self._receive_camera,
            qos_profile_sensor_data,
        )
        self.command_gate_sub = self.create_subscription(
            Bool,
            c['ros.command_gate_status_topic'],
            self._receive_command_gate,
            status_qos,
        )
        for source, topic in (
                ('registered', '/terrain_map/raw_cloud'),
                ('geometry', '/terrain_map/filtered_cloud'),
                ('voxel', '/terrain_map/voxel_cloud'),
                ('denoised', c.get('ros.pointcloud_topic',
                                   '/terrain_map/downsampled_cloud'))):
            self.create_subscription(
                PointCloud2, topic,
                lambda message, name=source: self._receive_cloud(
                    name, message),
                qos_profile_sensor_data,
            )
        if self.target == 'simulation':
            self.create_subscription(
                Odometry, c.get('ros.sim_odometry_topic', '/odom'),
                self._receive_sim_odometry, 20)
        self.create_timer(0.1, self._navigation_tick)

    def _receive_sim_odometry(self, msg):
        with self.lock:
            self.sim_odometry_received = time.monotonic()
            self.sim_twist = (
                float(msg.twist.twist.linear.x),
                float(msg.twist.twist.linear.y),
                float(msg.twist.twist.angular.z),
            )

    def _receive_robot_odometry(self, msg):
        try:
            pose = serialize_odometry_pose(msg)
        except (TypeError, ValueError) as error:
            self.get_logger().warning('odometry pose rejected: %s' % error)
            return
        with self.lock:
            self.robot_pose = pose
            self.robot_pose_received = time.monotonic()

    def _receive_elevation(self, msg):
        with self.lock:
            self.latest_elevation = (msg, time.monotonic())

    def _receive_camera(self, msg):
        with self.lock:
            self.latest_camera = (msg, time.monotonic())

    def camera_snapshot(self):
        with self.lock:
            record = self.latest_camera
        if record is None:
            return None
        msg, received = record
        age = max(0.0, time.monotonic() - received)
        if age > float(self.config['status.camera_stale_timeout_s']):
            return None
        try:
            frame = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            encoded, jpeg = cv2.imencode(
                '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 82]
            )
        except (CvBridgeError, TypeError, ValueError):
            return None
        if not encoded:
            return None
        return {
            'jpeg': jpeg.tobytes(),
            'frame_id': msg.header.frame_id,
            'age_s': round(age, 2),
            'width': int(frame.shape[1]),
            'height': int(frame.shape[0]),
        }

    def _receive_cloud(self, source, msg):
        with self.lock:
            self.latest_clouds[source] = (msg, time.monotonic())

    def pointcloud_snapshot(self, source):
        source = {
            'raw': 'registered',
            'downsampled': 'denoised',
        }.get(source, source)
        if source not in ('registered', 'geometry', 'voxel', 'denoised'):
            raise ValueError('invalid pointcloud source')
        with self.lock:
            record = self.latest_clouds.get(source)
        if record is None or time.monotonic() - record[1] > 5.0:
            return None
        msg, received = record
        # ROS traffic remains local to the host. Only this bounded single
        # frame is serialized to HTTP when an operator explicitly requests it.
        samples = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        stride = max(1, math.ceil(len(samples) / 6000))
        points = [
            [round(float(value), 3) for value in row]
            for row in samples[::stride]
            if all(math.isfinite(float(value)) for value in row)
        ]
        return {
            'source': source,
            'frame_id': msg.header.frame_id,
            'stamp': {'sec': msg.header.stamp.sec,
                      'nanosec': msg.header.stamp.nanosec},
            'age_s': round(max(0.0, time.monotonic() - received), 2),
            'total_points': len(samples),
            'points': points,
        }

    def elevation_map_snapshot(self):
        with self.lock:
            record = self.latest_elevation
            map_state = copy.deepcopy(self.map_state)
            pose = copy.deepcopy(self.robot_pose)
            pose_received = self.robot_pose_received
        if record is None:
            return None
        msg, received = record
        max_age = max(5.0, float(self.config['status.map_stale_timeout_s']))
        if time.monotonic() - received > max_age:
            return None
        samples = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        stride = max(1, math.ceil(len(samples) / 30000))
        points = [
            [round(float(value), 3) for value in row]
            for row in samples[::stride]
            if all(math.isfinite(float(value)) for value in row)
        ]
        if not points:
            return None
        z_values = [point[2] for point in points]
        pose_age = (max(0.0, time.monotonic() - pose_received)
                    if pose_received is not None else None)
        pose_fresh = (
            pose is not None and pose_age is not None and
            pose_age <= float(self.config['status.pose_stale_timeout_s'])
        )
        return {
            'frame_id': msg.header.frame_id,
            'stamp': {'sec': msg.header.stamp.sec,
                      'nanosec': msg.header.stamp.nanosec},
            'age_s': round(max(0.0, time.monotonic() - received), 2),
            'total_points': len(samples),
            'sampled_points': len(points),
            'points': points,
            'elevation_min_m': min(z_values),
            'elevation_max_m': max(z_values),
            'map': map_state,
            'robot_pose': pose if pose_fresh else None,
        }

    def _sim_strategy(self):
        fresh = (
            self.sim_odometry_received is not None and
            time.monotonic() - self.sim_odometry_received <=
            float(self.config['status.strategy_stale_timeout_s'])
        )
        velocity = self.sim_twist or (0.0, 0.0, 0.0)
        return {
            'available': fresh,
            'age_s': (time.monotonic() - self.sim_odometry_received
                      if self.sim_odometry_received is not None else None),
            'reason': '' if fresh else 'SIMULATION_ODOMETRY_STALE',
            'state': {
                'connected': fresh, 'control_source': 0,
                'current_motion_status': 'WALK' if self.command_gate_enabled
                else 'BALANCE_STAND',
                'fsm_state': 'SIMULATION', 'machine_status': 0,
                'speed_level': 0, 'speed_line_mps': velocity[0],
                'speed_translation_mps': velocity[1],
                'speed_angle_radps': velocity[2],
                'current_move_scale': None, 'strategy_armed': False,
                'validated_terrain': 'UNKNOWN', 'robot_state_fresh': fresh,
                'terrain_state_fresh': self.map_received is not None,
                'software_estop_ok': not self.estop_requested,
                'hardware_estop_ok': True,
                'fault_latched': self.estop_requested,
                'block_reason': 'SIMULATION_ESTOP_LATCHED'
                if self.estop_requested else None,
                'move_reason': 'GAZEBO_CMD_VEL',
            },
        }

    def _receive_strategy(self, msg):
        try:
            state = serialize_strategy(msg)
        except Exception as error:
            self.get_logger().warning('strategy serialize failed: %r' % error)
            return
        with self.lock:
            self.strategy_state = state
            self.strategy_received = time.monotonic()

    def _receive_exploration_status(self, msg):
        with self.lock:
            self.exploration_status = str(msg.data)
            self.exploration_received = time.monotonic()

    def _receive_exploration_complete(self, msg):
        stop_completed_exploration = False
        with self.lock:
            self.exploration_complete = bool(msg.data)
            self.exploration_received = time.monotonic()
            stop_completed_exploration = (
                self.exploration_complete
                and self.navigation_requested
                and self.navigation_mode == 'exploration'
            )
        if stop_completed_exploration:
            self.request_navigation(
                False, stop_reason='exploration complete')

    def _receive_map(self, msg):
        known = sum(1 for value in msg.data if value >= 0)
        lethal = sum(1 for value in msg.data if value >= 100)
        total = len(msg.data)
        with self.lock:
            self.map_state = {
                'frame_id': msg.header.frame_id,
                'width': int(msg.info.width),
                'height': int(msg.info.height),
                'resolution_m': float(msg.info.resolution),
                'origin_x_m': float(msg.info.origin.position.x),
                'origin_y_m': float(msg.info.origin.position.y),
                'total_cells': total,
                'known_cells': known,
                'unknown_cells': max(0, total - known),
                'lethal_cells': lethal,
                'known_percent': (100.0 * known / total) if total else 0.0,
            }
            self.map_received = time.monotonic()

    def _receive_command_gate(self, msg):
        with self.lock:
            self.command_gate_enabled = bool(msg.data)
            self.command_gate_received = time.monotonic()

    @staticmethod
    def _fresh_snapshot(value, received, timeout_s, reason):
        if value is None or received is None:
            return {'available': False, 'age_s': None, 'state': value,
                    'reason': reason + '_NEVER_RECEIVED'}
        age = max(0.0, time.monotonic() - received)
        return {
            'available': age <= timeout_s,
            'age_s': age,
            'state': copy.deepcopy(value),
            'reason': '' if age <= timeout_s else reason + '_STALE',
        }

    def snapshot(self, _client_id):
        with self.lock:
            strategy = self._fresh_snapshot(
                self.strategy_state,
                self.strategy_received,
                float(self.config['status.strategy_stale_timeout_s']),
                'STRATEGY_STATE',
            )
            if self.target == 'simulation':
                strategy = self._sim_strategy()
            exploration_value = {
                'status': self.exploration_status,
                'complete': self.exploration_complete,
            } if self.exploration_status is not None else None
            exploration = self._fresh_snapshot(
                exploration_value,
                self.exploration_received,
                float(self.config['status.exploration_stale_timeout_s']),
                'EXPLORATION_STATE',
            )
            terrain_map = self._fresh_snapshot(
                self.map_state,
                self.map_received,
                float(self.config['status.map_stale_timeout_s']),
                'TERRAIN_MAP',
            )
            robot_pose = self._fresh_snapshot(
                self.robot_pose,
                self.robot_pose_received,
                float(self.config['status.pose_stale_timeout_s']),
                'ROBOT_POSE',
            )
            return {
                'monitor': {
                    'server_time': time.monotonic(),
                    'client_count': len(self.web_clients),
                    'mode': 'DISPLAY_NAVIGATION_ESTOP',
                    'target': self.target,
                    'simulation_url': self.config.get(
                        'frontend.simulation_url', 'http://127.0.0.1:8082/'),
                    'robot_url': self.config.get(
                        'frontend.robot_url', 'http://100.68.24.27:8081/'),
                },
                'strategy': strategy,
                'exploration': exploration,
                'terrain_map': terrain_map,
                'robot_pose': robot_pose,
                'safety': {
                    'emergency_stop_requested': self.estop_requested,
                    'emergency_stop_requested_at': self.estop_requested_at,
                    'publisher_subscribers': self.estop_pub.get_subscription_count(),
                    'strategy_disarm_result': self.strategy_disarm_result,
                    'remote_recovery_allowed': False,
                },
                'navigation_control': {
                    'requested': self.navigation_requested,
                    'mode': self.navigation_mode,
                    'state': self.navigation_state,
                    'result': self.navigation_result,
                    'command_gate_enabled': self.command_gate_enabled,
                    'services_ready': self._navigation_services_ready(),
                },
                'ros': {
                    'soft_estop_topic': self.config['ros.soft_estop_topic'],
                    'strategy_state_topic': self.config['ros.strategy_state_topic'],
                    'exploration_status_topic': self.config[
                        'ros.exploration_status_topic'],
                    'costmap_topic': self.config['ros.costmap_topic'],
                    'elevation_topic': self.config.get(
                        'ros.elevation_topic', '/terrain_map/elevation'),
                    'odometry_topic': self.config.get(
                        'ros.odometry_topic', '/terrain/odometry_3d'),
                    'command_gate_status_topic': self.config[
                        'ros.command_gate_status_topic'],
                    'command_output_topic': self.config[
                        'ros.command_output_topic'],
                },
            }

    def _navigation_services_ready(self):
        if self.target == 'simulation':
            return all(client.service_is_ready() for client in (
                self.explorer_enable_client, self.command_gate_client,
                self.navigation_cancel_client,
            ))
        return all(client.service_is_ready() for client in (
            self.take_control_client,
            self.release_control_client,
            self.arm_client,
            self.explorer_enable_client,
            self.command_gate_client,
            self.navigation_cancel_client,
        ))

    def _start_block_reason(self):
        now = time.monotonic()
        if self.estop_requested:
            return 'SOFTWARE_ESTOP_LATCHED'
        if self.target == 'simulation':
            if (self.sim_odometry_received is None or now -
                    self.sim_odometry_received > float(
                        self.config['status.strategy_stale_timeout_s'])):
                return 'SIMULATION_ODOMETRY_UNAVAILABLE'
            if (self.map_state is None or self.map_received is None or
                    now - self.map_received > float(
                        self.config['status.map_stale_timeout_s']) or
                    self.map_state['known_cells'] <= 0):
                return 'TERRAIN_MAP_UNAVAILABLE'
            if not self._navigation_services_ready():
                return 'NAVIGATION_SERVICE_UNAVAILABLE'
            return ''
        if (
            self.strategy_state is None
            or self.strategy_received is None
            or now - self.strategy_received
            > float(self.config['status.strategy_stale_timeout_s'])
        ):
            return 'STRATEGY_STATE_UNAVAILABLE'
        strategy = self.strategy_state
        if not strategy['connected']:
            return 'ROBOT_NOT_CONNECTED'
        if not strategy['software_estop_ok']:
            return 'SOFTWARE_ESTOP_ACTIVE'
        if not strategy['hardware_estop_ok']:
            return 'HARDWARE_ESTOP_ACTIVE'
        if strategy['fault_latched']:
            return 'ROBOT_FAULT_LATCHED'
        if not strategy['robot_state_fresh']:
            return 'ROBOT_STATE_STALE'
        if not strategy['terrain_state_fresh']:
            return 'TERRAIN_STATE_STALE'
        if (
            self.map_state is None
            or self.map_received is None
            or now - self.map_received
            > float(self.config['status.map_stale_timeout_s'])
            or self.map_state['known_cells'] <= 0
        ):
            return 'TERRAIN_MAP_UNAVAILABLE'
        if not self._navigation_services_ready():
            return 'NAVIGATION_SERVICE_UNAVAILABLE'
        return ''

    def _set_navigation_state(self, state, result=None):
        with self.lock:
            self.navigation_state = state
            if result is not None:
                self.navigation_result = result

    @staticmethod
    def _service_response(future):
        try:
            response = future.result()
        except Exception as error:
            return False, str(error)
        return bool(response.success), str(response.message)

    def _call_set_bool(self, client, value, generation, next_step, label):
        if not client.service_is_ready():
            next_step(generation, False, label + '_SERVICE_UNAVAILABLE')
            return
        future = client.call_async(SetBool.Request(data=value))
        future.add_done_callback(lambda done: next_step(
            generation, *self._service_response(done)))

    def _call_trigger(self, client, generation, next_step, label):
        if not client.service_is_ready():
            next_step(generation, False, label + '_SERVICE_UNAVAILABLE')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda done: next_step(
            generation, *self._service_response(done)))

    def request_navigation(
            self, enabled, mode='exploration', stop_reason=None):
        if enabled:
            if mode not in ('exploration', 'point_to_point'):
                return False, 'INVALID_NAVIGATION_MODE'
            with self.lock:
                reason = self._start_block_reason()
                if reason:
                    self.navigation_result = reason
                    return False, reason
                if self.navigation_requested and self.navigation_state in (
                        'RUNNING', 'STARTING_TAKE_CONTROL',
                        'WAITING_FOR_SDK_CONTROL', 'STARTING_EXPLORER',
                        'PREPARING_POINT_TO_POINT',
                        'STARTING_ARM', 'STARTING_COMMAND_GATE'):
                    if self.navigation_mode == mode:
                        return True, ''
                    return False, 'NAVIGATION_MODE_ALREADY_ACTIVE'
                self.navigation_generation += 1
                generation = self.navigation_generation
                self.navigation_requested = True
                self.navigation_mode = mode
                self.navigation_errors = []
                self.navigation_state = (
                    'STARTING_EXPLORER' if self.target == 'simulation'
                    else 'STARTING_TAKE_CONTROL')
                self.navigation_result = (
                    'configuring simulator exploration'
                    if self.target == 'simulation' else 'requesting SDK control')
            if self.target == 'simulation':
                self._call_set_bool(
                    self.explorer_enable_client, mode == 'exploration',
                    generation, self._start_explorer_done, 'EXPLORER')
                return True, ''
            self._call_trigger(
                self.take_control_client, generation,
                self._take_control_done, 'TAKE_CONTROL')
            return True, ''

        with self.lock:
            self.navigation_generation += 1
            generation = self.navigation_generation
            self.navigation_requested = False
            self.navigation_errors = []
            self.navigation_state = 'STOPPING_COMMAND_GATE'
            self.navigation_result = stop_reason or 'stopping navigation'
        self._call_set_bool(
            self.command_gate_client, False, generation,
            self._stop_gate_done, 'COMMAND_GATE')
        return True, ''

    def _operation_current(self, generation, requested):
        with self.lock:
            return (
                generation == self.navigation_generation
                and self.navigation_requested is requested
            )

    def _take_control_done(self, generation, success, message):
        if not self._operation_current(generation, True):
            return
        if not success:
            self._start_failed(generation, 'TAKE_CONTROL_FAILED: ' + message)
            return
        with self.lock:
            self.navigation_state = 'WAITING_FOR_SDK_CONTROL'
            self.navigation_result = message or 'waiting for SDK control'
            self.navigation_deadline = time.monotonic() + 8.0

    def _navigation_tick(self):
        with self.lock:
            if self.navigation_state != 'WAITING_FOR_SDK_CONTROL':
                return
            generation = self.navigation_generation
            control_ready = (
                self.strategy_state is not None
                and self.strategy_state['control_source'] == 2
            )
            timed_out = (
                self.navigation_deadline is not None
                and time.monotonic() >= self.navigation_deadline
            )
        if control_ready:
            with self.lock:
                exploration_enabled = (
                    self.navigation_mode == 'exploration'
                )
            self._set_navigation_state(
                'STARTING_EXPLORER' if exploration_enabled
                else 'PREPARING_POINT_TO_POINT',
                'enabling frontier exploration' if exploration_enabled
                else 'disabling frontier exploration',
            )
            self._call_set_bool(
                self.explorer_enable_client, exploration_enabled, generation,
                self._start_explorer_done, 'EXPLORER')
        elif timed_out:
            self._start_failed(generation, 'SDK_CONTROL_TIMEOUT')

    def _start_explorer_done(self, generation, success, message):
        if not self._operation_current(generation, True):
            return
        if not success:
            self._start_failed(generation, 'EXPLORER_ENABLE_FAILED: ' + message)
            return
        if self.target == 'simulation':
            self._set_navigation_state('STARTING_COMMAND_GATE',
                                       'connecting Gazebo command output')
            self._call_set_bool(
                self.command_gate_client, True, generation,
                self._start_gate_done, 'COMMAND_GATE')
            return
        self._set_navigation_state('STARTING_ARM', 'arming strategy')
        self._call_set_bool(
            self.arm_client, True, generation,
            self._start_arm_done, 'STRATEGY_ARM')

    def _start_arm_done(self, generation, success, message):
        if not self._operation_current(generation, True):
            return
        if not success:
            self._start_failed(generation, 'STRATEGY_ARM_FAILED: ' + message)
            return
        self._set_navigation_state(
            'STARTING_COMMAND_GATE', 'connecting Nav2 command output')
        self._call_set_bool(
            self.command_gate_client, True, generation,
            self._start_gate_done, 'COMMAND_GATE')

    def _start_gate_done(self, generation, success, message):
        if not self._operation_current(generation, True):
            return
        if not success:
            self._start_failed(generation, 'COMMAND_GATE_FAILED: ' + message)
            return
        with self.lock:
            mode = self.navigation_mode
        default_message = (
            'point-to-point ready; waiting for NavigateToPose goal'
            if mode == 'point_to_point'
            else 'frontier exploration running'
        )
        self._set_navigation_state('RUNNING', message or default_message)

    def _start_failed(self, generation, reason):
        if not self._operation_current(generation, True):
            return
        with self.lock:
            self.navigation_result = reason
        self.request_navigation(False, stop_reason=reason)

    def _record_stop_error(self, success, message):
        if not success:
            with self.lock:
                self.navigation_errors.append(message)

    def _stop_gate_done(self, generation, success, message):
        if not self._operation_current(generation, False):
            return
        self._record_stop_error(success, 'COMMAND_GATE: ' + message)
        self._set_navigation_state('STOPPING_NAV2_GOALS')
        self._call_cancel_navigation(generation)

    def _call_cancel_navigation(self, generation):
        if not self.navigation_cancel_client.service_is_ready():
            self._stop_navigation_cancel_done(
                generation, False, 'SERVICE_UNAVAILABLE')
            return
        future = self.navigation_cancel_client.call_async(CancelGoal.Request())

        def finished(done):
            try:
                response = done.result()
                success = (
                    response.return_code == CancelGoal.Response.ERROR_NONE
                )
                message = 'return_code=%d goals_canceling=%d' % (
                    response.return_code,
                    len(response.goals_canceling),
                )
            except Exception as error:
                success = False
                message = str(error)
            self._stop_navigation_cancel_done(
                generation, success, message)

        future.add_done_callback(finished)

    def _stop_navigation_cancel_done(self, generation, success, message):
        if not self._operation_current(generation, False):
            return
        self._record_stop_error(success, 'NAV2_CANCEL: ' + message)
        self._set_navigation_state('STOPPING_EXPLORER')
        self._call_set_bool(
            self.explorer_enable_client, False, generation,
            self._stop_explorer_done, 'EXPLORER')

    def _stop_explorer_done(self, generation, success, message):
        if not self._operation_current(generation, False):
            return
        self._record_stop_error(success, 'EXPLORER: ' + message)
        if self.target == 'simulation':
            self._stop_release_done(generation, True, 'simulation stopped')
            return
        self._set_navigation_state('STOPPING_DISARM')
        self._call_set_bool(
            self.arm_client, False, generation,
            self._stop_disarm_done, 'STRATEGY_ARM')

    def _stop_disarm_done(self, generation, success, message):
        if not self._operation_current(generation, False):
            return
        self._record_stop_error(success, 'DISARM: ' + message)
        self._set_navigation_state('STOPPING_RELEASE_CONTROL')
        self._call_trigger(
            self.release_control_client, generation,
            self._stop_release_done, 'RELEASE_CONTROL')

    def _stop_release_done(self, generation, success, message):
        if not self._operation_current(generation, False):
            return
        self._record_stop_error(success, 'RELEASE_CONTROL: ' + message)
        with self.lock:
            self.navigation_mode = 'manual_mapping'
            if self.navigation_errors:
                self.navigation_state = 'STOPPED_WITH_ERRORS'
                self.navigation_result = '; '.join(self.navigation_errors)
            else:
                self.navigation_state = 'STOPPED'
                if self.navigation_result == 'stopping navigation':
                    self.navigation_result = message or 'navigation stopped'

    def trigger_emergency_stop(self):
        self.estop_pub.publish(Bool(data=True))
        self.request_navigation(False, stop_reason='emergency stop requested')
        requested_at = datetime.now(timezone.utc).isoformat()
        with self.lock:
            self.estop_requested = True
            self.estop_requested_at = requested_at
            self.strategy_disarm_result = (
                'NOT_APPLICABLE' if self.target == 'simulation'
                else 'REQUESTED')

        if self.target == 'simulation':
            return

        if not self.arm_client.service_is_ready():
            with self.lock:
                self.strategy_disarm_result = 'SERVICE_UNAVAILABLE'
            return
        future = self.arm_client.call_async(SetBool.Request(data=False))

        def record_result(done):
            try:
                response = done.result()
                result = 'DISARMED' if response.success else (
                    'FAILED: ' + response.message)
            except Exception as error:
                result = 'FAILED: ' + str(error)
            with self.lock:
                self.strategy_disarm_result = result

        future.add_done_callback(record_result)

    def handle_message(self, _client_id, message):
        accepted, error, action = validate_message(message)
        if not accepted:
            return False, error
        if action == 'emergency_stop':
            self.trigger_emergency_stop()
        elif action == 'start_navigation_exploration':
            return self.request_navigation(True, mode='exploration')
        elif action == 'start_navigation_point_to_point':
            return self.request_navigation(True, mode='point_to_point')
        elif action == 'stop_navigation':
            return self.request_navigation(False)
        return True, ''

    def client_connected(self, client_id):
        with self.lock:
            self.web_clients.add(client_id)

    def client_disconnected(self, client_id):
        with self.lock:
            self.web_clients.discard(client_id)
