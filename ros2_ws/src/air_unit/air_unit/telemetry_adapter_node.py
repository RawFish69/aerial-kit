import math

import rclpy
from air_unit.control_logic import battery_percent_remaining, elapsed_sec_safe, linear_speed
from uav_msgs.msg import Telemetry
from nav_msgs.msg import Odometry
from rclpy.node import Node


class TelemetryAdapterNode(Node):
    """Convert backend odometry into the V2 telemetry message (raw/base form)."""

    def __init__(self) -> None:
        super().__init__('telemetry_adapter_node')
        self.declare_parameter('backend_odom_topic', '/uav/backend/odom')
        self.declare_parameter('backend_telemetry_raw_topic', '/uav/backend/telemetry_raw')
        self.declare_parameter('battery_drain_per_sec', 0.02)

        self.backend_odom_topic = self.get_parameter('backend_odom_topic').value
        self.backend_telemetry_raw_topic = self.get_parameter('backend_telemetry_raw_topic').value
        self.battery_drain_per_sec = float(self.get_parameter('battery_drain_per_sec').value)
        if not (math.isfinite(self.battery_drain_per_sec) and self.battery_drain_per_sec >= 0.0):
            raise ValueError(
                f'battery_drain_per_sec must be finite and non-negative, got {self.battery_drain_per_sec!r}'
            )

        self.pub_raw = self.create_publisher(Telemetry, self.backend_telemetry_raw_topic, 20)
        self.sub_odom = self.create_subscription(
            Odometry,
            self.backend_odom_topic,
            self._on_odom,
            20,
        )

        self.start_time = self.get_clock().now()
        self.get_logger().info(
            f'Telemetry adapter listening on {self.backend_odom_topic}, publishing {self.backend_telemetry_raw_topic}'
        )

    def _on_odom(self, msg: Odometry) -> None:
        out = Telemetry()
        out.header = msg.header
        out.pose = msg.pose.pose
        out.twist = msg.twist.twist

        elapsed = elapsed_sec_safe(self.get_clock().now().nanoseconds, self.start_time.nanoseconds)
        out.battery_percent = battery_percent_remaining(elapsed, self.battery_drain_per_sec)
        out.current_mode = 0
        out.planning_mode = 0
        out.armed = False
        out.manual_override_active = False

        speed = linear_speed(out.twist.linear.x, out.twist.linear.y, out.twist.linear.z)
        out.status_text = (
            'backend odom warning: non-finite velocity'
            if speed is None
            else f'backend odom ok; speed={speed:.2f} m/s'
        )
        self.pub_raw.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TelemetryAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
