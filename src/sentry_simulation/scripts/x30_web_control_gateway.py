#!/usr/bin/python3

"""Local-only WebSocket gateway for the X30 Gazebo control panel."""

import base64
import hashlib
import json
import math
import queue
import socket
import struct
import threading
import time
from datetime import datetime, timezone

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


PROTOCOL = 'x30-control.v1'
WEBSOCKET_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
MAX_MESSAGE_BYTES = 16 * 1024
VALID_POSTURES = {'stand', 'crouch', 'crawl'}


def _utc_timestamp():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def _recv_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise ConnectionError('connection closed')
        data.extend(chunk)
    return bytes(data)


def _read_frame(connection):
    first, second = _recv_exact(connection, 2)
    if first & 0x70 or not first & 0x80:
        raise ValueError('fragmented or reserved WebSocket frame')
    opcode = first & 0x0f
    masked = bool(second & 0x80)
    length = second & 0x7f
    if length == 126:
        length = struct.unpack('!H', _recv_exact(connection, 2))[0]
    elif length == 127:
        length = struct.unpack('!Q', _recv_exact(connection, 8))[0]
    if not masked or length > MAX_MESSAGE_BYTES:
        raise ValueError('invalid WebSocket client frame')
    mask = _recv_exact(connection, 4)
    payload = bytearray(_recv_exact(connection, length))
    for index in range(length):
        payload[index] ^= mask[index % 4]
    return opcode, bytes(payload)


def _encode_frame(payload, opcode=0x1):
    payload = payload if isinstance(payload, bytes) else payload.encode('utf-8')
    header = bytearray([0x80 | opcode])
    length = len(payload)
    if length < 126:
        header.append(length)
    elif length <= 0xffff:
        header.append(126)
        header.extend(struct.pack('!H', length))
    else:
        header.append(127)
        header.extend(struct.pack('!Q', length))
    return bytes(header) + payload


class WebSocketClient:
    def __init__(self, connection):
        self.connection = connection
        self.send_lock = threading.Lock()

    def send_json(self, message):
        data = json.dumps(message, ensure_ascii=False, separators=(',', ':'))
        with self.send_lock:
            self.connection.sendall(_encode_frame(data))

    def send_control(self, payload, opcode):
        with self.send_lock:
            self.connection.sendall(_encode_frame(payload, opcode))

    def close(self):
        try:
            self.connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.connection.close()


class LocalWebSocketServer:
    def __init__(self, host, port, on_message, on_connect):
        self.host = host
        self.port = port
        self.on_message = on_message
        self.on_connect = on_connect
        self.clients = set()
        self.clients_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.server_socket = None
        self.thread = None

    def start(self):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((self.host, self.port))
        self.server_socket.listen(4)
        self.server_socket.settimeout(0.2)
        self.thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        if self.server_socket:
            self.server_socket.close()
        with self.clients_lock:
            clients = list(self.clients)
            self.clients.clear()
        for client in clients:
            client.close()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)

    def broadcast(self, message):
        with self.clients_lock:
            clients = list(self.clients)
        for client in clients:
            try:
                client.send_json(message)
            except OSError:
                self._remove_client(client)

    def _accept_loop(self):
        while not self.stop_event.is_set():
            try:
                connection, address = self.server_socket.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(
                target=self._serve_client,
                args=(connection, address),
                daemon=True,
            ).start()

    def _serve_client(self, connection, address):
        client = None
        try:
            connection.settimeout(2.0)
            request = bytearray()
            while b'\r\n\r\n' not in request:
                if len(request) >= MAX_MESSAGE_BYTES:
                    raise ValueError('oversized WebSocket handshake')
                request.extend(connection.recv(2048))
            lines = request.decode('latin-1').split('\r\n')
            method, path, _ = lines[0].split(' ', 2)
            headers = {}
            for line in lines[1:]:
                if ':' in line:
                    name, value = line.split(':', 1)
                    headers[name.lower()] = value.strip()
            origin = headers.get('origin', '')
            if method != 'GET' or path != '/control':
                raise ValueError('invalid WebSocket endpoint')
            if origin and not (
                origin.startswith('http://127.0.0.1:') or
                origin.startswith('http://localhost:')
            ):
                raise ValueError('non-local WebSocket origin')
            key = headers.get('sec-websocket-key')
            if headers.get('upgrade', '').lower() != 'websocket' or not key:
                raise ValueError('invalid WebSocket upgrade')
            accept = base64.b64encode(
                hashlib.sha1((key + WEBSOCKET_GUID).encode('ascii')).digest()
            ).decode('ascii')
            response = (
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\n'
                'Connection: Upgrade\r\n'
                f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
            )
            connection.sendall(response.encode('ascii'))
            connection.settimeout(None)
            client = WebSocketClient(connection)
            with self.clients_lock:
                self.clients.add(client)
            self.on_connect(client, address)
            while not self.stop_event.is_set():
                opcode, payload = _read_frame(connection)
                if opcode == 0x8:
                    break
                if opcode == 0x9:
                    client.send_control(payload, 0xA)
                    continue
                if opcode != 0x1:
                    raise ValueError('only text WebSocket messages are supported')
                self.on_message(client, payload.decode('utf-8'))
        except (ConnectionError, OSError, UnicodeError, ValueError):
            pass
        finally:
            if client:
                self._remove_client(client)
            else:
                connection.close()

    def _remove_client(self, client):
        with self.clients_lock:
            self.clients.discard(client)
        client.close()


class X30WebControlGateway(Node):
    def __init__(self):
        super().__init__('x30_web_control_gateway')
        self.declare_parameter('bind_host', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('command_timeout_s', 0.35)
        host = str(self.get_parameter('bind_host').value)
        port = int(self.get_parameter('port').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout_s').value
        )
        if host not in {'127.0.0.1', 'localhost'}:
            raise ValueError('simulation gateway must bind to a loopback address')
        if self.command_timeout <= 0.0:
            raise ValueError('command_timeout_s must be positive')

        self.velocity_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.posture_publisher = self.create_publisher(
            String, '/x30/posture_command', 10
        )
        status_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            String,
            '/quadruped_controller/status',
            self._on_controller_status,
            status_qos,
        )
        self.create_subscription(Odometry, '/odom', self._on_odometry, 10)

        self.incoming = queue.Queue(maxsize=128)
        self.linear = 0.0
        self.angular = 0.0
        self.last_velocity_time = 0.0
        self.estop = False
        self.posture = 'stand'
        self.target_posture = 'stand'
        self.controller_status = 'waiting_for_simulator'
        self.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.server = LocalWebSocketServer(
            host, port, self._enqueue_message, self._on_client_connected
        )
        self.server.start()
        self.timer = self.create_timer(0.05, self._control_step)
        self.get_logger().info(
            f'X30 simulation gateway listening on ws://{host}:{port}/control'
        )

    def destroy_node(self):
        if rclpy.ok():
            self._publish_velocity(0.0, 0.0)
        self.server.stop()
        super().destroy_node()

    def _enqueue_message(self, client, raw_message):
        try:
            self.incoming.put_nowait((client, raw_message))
        except queue.Full:
            self._send_error(client, '命令队列已满')

    def _on_client_connected(self, client, _address):
        client.send_json(self._state_message())

    def _on_controller_status(self, message):
        self.controller_status = message.data
        ready_postures = {
            'standing_ready': 'stand',
            'crouch_ready': 'crouch',
            'crawl_ready': 'crawl',
        }
        confirmed_posture = ready_postures.get(message.data)
        if confirmed_posture == self.target_posture:
            self.posture = confirmed_posture
        self.server.broadcast(self._state_message())

    def _on_odometry(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        self.pose = {'x': position.x, 'y': position.y, 'yaw': yaw}

    def _control_step(self):
        while True:
            try:
                client, raw_message = self.incoming.get_nowait()
            except queue.Empty:
                break
            self._handle_message(client, raw_message)

        command_is_fresh = (
            time.monotonic() - self.last_velocity_time <= self.command_timeout
        )
        if (
            self.estop or self.posture != 'stand' or
            self.target_posture != 'stand' or not command_is_fresh
        ):
            self._publish_velocity(0.0, 0.0)
        else:
            self._publish_velocity(self.linear, self.angular)

    def _handle_message(self, client, raw_message):
        try:
            message = json.loads(raw_message)
        except json.JSONDecodeError:
            self._send_error(client, '消息不是有效 JSON')
            return
        if not isinstance(message, dict) or message.get('protocol') != PROTOCOL:
            self._send_error(client, '协议版本不匹配')
            return

        message_type = message.get('type')
        if message_type == 'session.hello':
            client.send_json(self._state_message())
            return
        if message_type == 'velocity.command':
            if self.estop:
                self._send_error(client, '急停已锁定')
                return
            if self.posture != 'stand' or self.target_posture != 'stand':
                self._send_error(client, '非站立姿态禁止运动')
                return
            if message.get('deadman') is not True:
                self._send_error(client, '速度命令缺少保持控制标志')
                return
            try:
                linear = float(message.get('linear_mps', 0.0))
                angular = float(message.get('angular_radps', 0.0))
            except (TypeError, ValueError):
                self._send_error(client, '速度值无效')
                return
            if not math.isfinite(linear) or not math.isfinite(angular):
                self._send_error(client, '速度值必须为有限数')
                return
            self.linear = max(-0.3, min(0.3, linear))
            self.angular = max(-1.2, min(1.2, angular))
            self.last_velocity_time = time.monotonic()
            return
        if message_type == 'velocity.stop':
            self._clear_velocity()
            return
        if message_type == 'posture.command':
            posture = message.get('posture')
            if posture not in VALID_POSTURES:
                self._send_error(client, '姿态命令无效')
                return
            if self.estop:
                self._send_error(client, '急停锁定时不能切换姿态')
                return
            self._clear_velocity()
            self.target_posture = posture
            self.posture_publisher.publish(String(data=posture))
            self.server.broadcast(self._state_message())
            return
        if message_type == 'emergency.stop':
            self.estop = bool(message.get('latched', True))
            self._clear_velocity()
            self.server.broadcast(self._state_message())
            return
        self._send_error(client, '不支持的命令类型')

    def _clear_velocity(self):
        self.linear = 0.0
        self.angular = 0.0
        self.last_velocity_time = 0.0
        self._publish_velocity(0.0, 0.0)

    def _publish_velocity(self, linear, angular):
        message = Twist()
        message.linear.x = linear
        message.angular.z = angular
        self.velocity_publisher.publish(message)

    def _state_message(self):
        return {
            'type': 'robot.state',
            'protocol': PROTOCOL,
            'timestamp': _utc_timestamp(),
            'posture': self.posture,
            'target_posture': self.target_posture,
            'estop': self.estop,
            'controller_status': self.controller_status,
            'pose': self.pose,
        }

    @staticmethod
    def _send_error(client, message):
        client.send_json({
            'type': 'session.error',
            'protocol': PROTOCOL,
            'timestamp': _utc_timestamp(),
            'message': message,
        })


def main(args=None):
    rclpy.init(args=args)
    node = X30WebControlGateway()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
