# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# SPDX-FileContributor: Vamsi Kalagaturu <vamsikalagaturu@gmail.com>
"""Subscribe to a ROS RGB image topic, for the dashboard's live view of a real camera."""

from __future__ import annotations

import threading


def rgb_rows(message) -> bytes:
    """The image as tightly packed rows, without the padding a row step may carry."""
    row_size = message.width * 3
    data = bytes(message.data)
    if not message.step or message.step == row_size:
        return data
    return b"".join(
        data[row * message.step : row * message.step + row_size] for row in range(message.height)
    )


class RosImageSubscription:
    """A ROS image topic spun on a thread of its own, each message handed to `absorb`.

    rclpy is imported inside the thread, so a process without a ROS environment still runs and
    reports the missing environment as its error.
    """

    def __init__(self, topic: str, node_name: str):
        self.topic = topic
        self.node_name = node_name
        self.error: str | None = None
        self.stop = threading.Event()
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self.spin, name=node_name, daemon=True)

    def spin(self) -> None:
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
        except ImportError as exc:
            self.error = f"no ROS environment: {exc}"
            return self._ready.set()
        # own context: leaves any other rclpy in this process alone
        context = Context()
        node = executor = None
        try:
            rclpy.init(context=context)
            node = rclpy.create_node(self.node_name, context=context)
            # best-effort matches reliable publishers too
            node.create_subscription(Image, self.topic, self.absorb, qos_profile_sensor_data)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            self._ready.set()
            while not self.stop.is_set():
                executor.spin_once(timeout_sec=0.1)
        except Exception as exc:  # noqa: BLE001 - ROS middleware exceptions are implementation-defined.
            self.error = str(exc)
        finally:
            self._ready.set()
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context.ok():
                rclpy.shutdown(context=context)

    def absorb(self, message) -> None:
        """Take one image the topic delivered, on the spinning thread."""
        raise NotImplementedError
