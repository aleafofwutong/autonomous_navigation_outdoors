#!/usr/bin/env python3
"""Reset the terrain map and perform one guarded Nav2 spin on the M1."""

import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger


class SpinRemap(Node):
    def __init__(self):
        super().__init__('m1_spin_remap')
        self.reset_map = self.create_client(Trigger, '/terrain_mapper/reset')
        self.take_control = self.create_client(
            Trigger, '/terrain_strategy/take_control'
        )
        self.arm = self.create_client(SetBool, '/terrain_strategy/arm')
        self.release = self.create_client(
            Trigger, '/terrain_strategy/release_control'
        )
        self.command_gate = self.create_client(
            SetBool, '/navigation/command_gate/set_enabled'
        )
        self.spin_action = ActionClient(self, Spin, '/m1_nav/spin')

    def call(self, client, request, name, timeout=8.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(name + ' service unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(name + ' service timeout')
        response = future.result()
        if hasattr(response, 'success') and not response.success:
            raise RuntimeError(name + ' rejected: ' + response.message)
        print(name + ': ' + getattr(response, 'message', 'ok'), flush=True)
        return response

    def wait_with_spin(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(0.2, deadline - time.monotonic()))

    def execute(self, angle, settle_seconds, timeout):
        goal_handle = None
        gate_open = False
        armed = False
        control_taken = False
        try:
            self.call(self.reset_map, Trigger.Request(), 'map reset')
            print(
                f'waiting {settle_seconds:.1f}s for front-lidar map seed',
                flush=True,
            )
            self.wait_with_spin(settle_seconds)
            self.call(
                self.take_control, Trigger.Request(), 'take control'
            )
            control_taken = True
            self.call(self.arm, SetBool.Request(data=True), 'arm strategy')
            armed = True
            self.call(
                self.command_gate,
                SetBool.Request(data=True),
                'open command gate',
            )
            gate_open = True
            if not self.spin_action.wait_for_server(timeout_sec=8.0):
                raise RuntimeError('Nav2 spin action unavailable')

            goal = Spin.Goal()
            goal.target_yaw = float(angle)
            goal.time_allowance.sec = int(math.ceil(timeout))
            send_future = self.spin_action.send_goal_async(
                goal,
                feedback_callback=lambda feedback: print(
                    'spin feedback: %.2f rad remaining'
                    % feedback.feedback.angular_distance_traveled,
                    flush=True,
                ),
            )
            rclpy.spin_until_future_complete(
                self, send_future, timeout_sec=8.0
            )
            if not send_future.done() or send_future.result() is None:
                raise RuntimeError('spin goal request timeout')
            goal_handle = send_future.result()
            if not goal_handle.accepted:
                raise RuntimeError('spin goal rejected')
            print('spin goal accepted', flush=True)

            result_future = goal_handle.get_result_async()
            deadline = time.monotonic() + timeout
            while (
                rclpy.ok() and not result_future.done()
                and time.monotonic() < deadline
            ):
                rclpy.spin_once(self, timeout_sec=0.2)
            if not result_future.done():
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(
                    self, cancel_future, timeout_sec=3.0
                )
                raise RuntimeError('spin timed out and was cancelled')
            wrapped = result_future.result()
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(
                    'spin ended with action status %d' % wrapped.status
                )
            print('spin completed successfully', flush=True)
            return True
        finally:
            if gate_open:
                try:
                    self.call(
                        self.command_gate,
                        SetBool.Request(data=False),
                        'close command gate',
                    )
                except RuntimeError as error:
                    print('WARNING: ' + str(error), flush=True)
            if armed:
                try:
                    self.call(
                        self.arm,
                        SetBool.Request(data=False),
                        'disarm strategy',
                    )
                except RuntimeError as error:
                    print('WARNING: ' + str(error), flush=True)
            if control_taken:
                try:
                    self.call(
                        self.release,
                        Trigger.Request(),
                        'release control',
                    )
                except RuntimeError as error:
                    print('WARNING: ' + str(error), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--angle', type=float, default=2.0 * math.pi)
    parser.add_argument('--settle-seconds', type=float, default=6.0)
    parser.add_argument('--timeout', type=float, default=45.0)
    args = parser.parse_args()
    if abs(args.angle) < 0.1 or args.timeout <= 0.0:
        parser.error('angle and timeout must be positive enough to execute')

    rclpy.init()
    node = SpinRemap()
    try:
        node.execute(args.angle, max(args.settle_seconds, 0.0), args.timeout)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
