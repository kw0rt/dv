import threading
import time
from typing import Set

import rclpy
from rclpy.executors import MultiThreadedExecutor


class RosRuntime:
    """Process-wide ROS2 runtime with one shared executor thread."""

    def __init__(self):
        self._lock = threading.RLock()
        self._executor = None
        self._spin_thread = None
        self._running = False
        self._nodes: Set[object] = set()

    def start(self):
        self.ensure_started()

    def ensure_started(self):
        with self._lock:
            if not rclpy.ok():
                rclpy.init()

            if self._running and self._executor is not None:
                return

            self._executor = MultiThreadedExecutor()
            self._running = True
            self._spin_thread = threading.Thread(
                target=self._spin_loop,
                daemon=True,
                name="ros-runtime-spin",
            )
            self._spin_thread.start()

    def _spin_loop(self):
        while True:
            with self._lock:
                executor = self._executor
                running = self._running

            if not running or executor is None or not rclpy.ok():
                break

            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception:
                time.sleep(0.01)

    def add_node(self, node):
        if node is None:
            return

        self.ensure_started()

        with self._lock:
            if not self._executor:
                return

            try:
                self._executor.add_node(node)
            except Exception:
                return

            self._nodes.add(node)

    def remove_node(self, node, destroy=False):
        if node is None:
            return

        with self._lock:
            executor = self._executor
            self._nodes.discard(node)

        if executor:
            try:
                executor.remove_node(node)
            except Exception:
                pass

        if destroy:
            try:
                node.destroy_node()
            except Exception:
                pass

    def shutdown(self):
        with self._lock:
            self._running = False
            executor = self._executor
            spin_thread = self._spin_thread
            nodes = list(self._nodes)
            self._nodes.clear()
            self._executor = None
            self._spin_thread = None

        if spin_thread and spin_thread.is_alive():
            spin_thread.join(timeout=1.0)

        for node in nodes:
            if executor:
                try:
                    executor.remove_node(node)
                except Exception:
                    pass

            try:
                node.destroy_node()
            except Exception:
                pass

        if executor:
            try:
                executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass

        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


ros_runtime = RosRuntime()
