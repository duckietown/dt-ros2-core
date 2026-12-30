"""Publish the simulator's clock on /clock for a virtual Duckiedrone.

PX4 on a virtual Duckiedrone runs on the simulator's clock, and its
ATTITUDE messages carry that time (time_boot_ms). MAVROS forwards every
MAVLink message raw on ~/mavlink; this node republishes the time as
/clock, so nodes with use_sim_time follow the simulator at any speed.

A clock that jumps back (simulator restarted) is published as it is.

On Ctrl+C the node goes on until the PID controller is gone, because the
controller lands before it exits and needs the clock for that.
"""

import signal
from threading import Event

import rclpy
from mavros_msgs.msg import Mavlink
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock

ATTITUDE = 30  # MAVLink message id; time_boot_ms is its first field


class SimClockNode(Node):
    """Turn PX4's boot time into /clock."""

    def __init__(self) -> None:
        """Subscribe to the raw MAVLink stream."""
        super().__init__("sim_clock_node")
        self.last_ms = None
        self.pub = self.create_publisher(Clock, "/clock", 10)
        self.create_subscription(
            Mavlink,
            "~/mavlink",
            self.on_mavlink,
            qos_profile_sensor_data,
        )

    def on_mavlink(self, m: Mavlink) -> None:
        """Publish the time of each new ATTITUDE message."""
        if m.msgid != ATTITUDE or not m.payload64:
            return
        ms = m.payload64[0] & 0xFFFFFFFF
        if self.last_ms is not None and ms <= self.last_ms:
            if ms > self.last_ms - 1000:
                return
            self.get_logger().warn(
                f"PX4 clock went back from {self.last_ms} to {ms} ms",
            )
        if self.last_ms is None:
            self.get_logger().info(f"PX4 clock at {ms / 1000:.1f} s")
        self.last_ms = ms
        c = Clock()
        c.clock.sec, rest = divmod(ms, 1000)
        c.clock.nanosec = rest * 1_000_000
        self.pub.publish(c)

    def controller_runs(self) -> bool:
        """Whether the PID controller of this robot is still there."""
        controller = ("pid_controller_node", self.get_namespace())
        return controller in self.get_node_names_and_namespaces()


def main(args: list[str] | None = None) -> None:
    """Run the node; on Ctrl+C wait for the controller to exit first."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SimClockNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop = Event()

    def on_sigint(*_: object) -> None:
        # only a flag: an interrupt inside a callback can block the node
        stop.set()
        signal.signal(signal.SIGINT, signal.default_int_handler)

    signal.signal(signal.SIGINT, on_sigint)
    try:
        while not stop.is_set() or node.controller_runs():
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass  # second Ctrl+C: do not wait for the controller
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
