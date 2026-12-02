#!/usr/bin/env python3
"""Small rclpy client for the lab_arm_task_3d ROS 2 framework.

This script intentionally stays lightweight: it only talks to the C++ node
through standard ROS 2 services and a status topic.
"""
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


START_SERVICE = '/lab_arm_task/start_task'
STOP_SERVICE = '/lab_arm_task/stop_task'
REPLAN_SERVICE = '/lab_arm_task/replan_task'
STATUS_SERVICE = '/lab_arm_task/get_status'
REPEAT_SERVICE = '/lab_arm_task/set_repeat'
STATUS_TOPIC = '/lab_arm_task/status'


@dataclass
class ServiceResult:
    success: bool
    message: str


class TaskClient(Node):
    def __init__(self) -> None:
        super().__init__('lab_arm_task_py_client')
        self._status_cache: Optional[str] = None
        self._status_sub = self.create_subscription(String, STATUS_TOPIC, self._on_status, 10)
        self._trigger_clients = {
            'start': self.create_client(Trigger, START_SERVICE),
            'stop': self.create_client(Trigger, STOP_SERVICE),
            'replan': self.create_client(Trigger, REPLAN_SERVICE),
            'status': self.create_client(Trigger, STATUS_SERVICE),
        }
        self._repeat_client = self.create_client(SetBool, REPEAT_SERVICE)

    def _on_status(self, msg: String) -> None:
        self._status_cache = msg.data

    def wait_for_services(self, timeout_sec: float = 10.0) -> bool:
        all_ready = True
        for name, client in self._trigger_clients.items():
            ready = client.wait_for_service(timeout_sec=timeout_sec)
            if not ready:
                self.get_logger().error(f'service not available: {name}')
            all_ready = all_ready and ready
        ready = self._repeat_client.wait_for_service(timeout_sec=timeout_sec)
        if not ready:
            self.get_logger().error('service not available: repeat')
        return all_ready and ready

    def call_trigger(self, name: str) -> ServiceResult:
        future = self._trigger_clients[name].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None:
            return ServiceResult(False, 'no response')
        return ServiceResult(bool(response.success), response.message)

    def set_repeat(self, value: bool) -> ServiceResult:
        req = SetBool.Request()
        req.data = bool(value)
        future = self._repeat_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None:
            return ServiceResult(False, 'no response')
        return ServiceResult(bool(response.success), response.message)

    def cached_status(self) -> str:
        return self._status_cache or '(no status received yet)'


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='Client for lab_arm_task_3d services.')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('start')
    sub.add_parser('stop')
    sub.add_parser('replan')
    sub.add_parser('status')
    repeat = sub.add_parser('repeat')
    repeat.add_argument('value', choices=['true', 'false'])
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    rclpy.init(args=None)
    node = TaskClient()
    try:
        if not node.wait_for_services():
            node.get_logger().error('one or more services are unavailable')
            return 2

        if args.command == 'start':
            result = node.call_trigger('start')
        elif args.command == 'stop':
            result = node.call_trigger('stop')
        elif args.command == 'replan':
            result = node.call_trigger('replan')
        elif args.command == 'status':
            result = node.call_trigger('status')
            print(result.message)
            print(node.cached_status())
            return 0 if result.success else 1
        elif args.command == 'repeat':
            result = node.set_repeat(args.value == 'true')
        else:
            parser.error(f'unknown command: {args.command}')
            return 2

        print(result.message)
        return 0 if result.success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
