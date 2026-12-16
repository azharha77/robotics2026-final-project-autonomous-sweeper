"""Sensor processor: converts raw LiDAR scans into obstacle distances and free travel."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class SensorProcessor(Node):
    """Subscribe to /scan and publish obstacle information for the motion controller.

    Output: /obstacle_distances (Float32MultiArray) = [front, left, right, free_travel] in
    metres. front/left/right: closest obstacle per region. free_travel: how far the robot
    can drive straight before touching something. math.inf means "nothing detected".
    """

    def __init__(self):
        super().__init__('sensor_processor')

        # Region boundaries in degrees (0 = straight ahead, positive = left)
        self.declare_parameter('front_half_angle', 30.0)
        self.declare_parameter('side_max_angle', 100.0)
        self.declare_parameter('robot_radius', 0.17)
        self.declare_parameter('body_margin', 0.02)
        self.front_half = math.radians(self.get_parameter('front_half_angle').value)
        self.side_max = math.radians(self.get_parameter('side_max_angle').value)
        self.body_r = (self.get_parameter('robot_radius').value
                       + self.get_parameter('body_margin').value)

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.dist_pub = self.create_publisher(Float32MultiArray, '/obstacle_distances', 10)

        self.get_logger().info(
            f'sensor_processor started (front ±{math.degrees(self.front_half):.0f}°, '
            f'sides up to ±{math.degrees(self.side_max):.0f}°)')

    def scan_callback(self, msg):
        front, left, right, free_travel = math.inf, math.inf, math.inf, math.inf

        for i, r in enumerate(msg.ranges):
            # Skip invalid readings: inf, nan, or outside the sensor's limits
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue

            # θ_i = angle_min + i * angle_increment, normalised to [-π, π]
            theta = msg.angle_min + i * msg.angle_increment
            theta = math.atan2(math.sin(theta), math.cos(theta))

            if abs(theta) <= self.front_half:
                front = min(front, r)
            elif self.front_half < theta <= self.side_max:
                left = min(left, r)
            elif -self.side_max <= theta < -self.front_half:
                right = min(right, r)

            # Free travel: how far the robot can drive straight ahead before its
            # (slightly inflated) round body touches this point. Points beside/behind are ignored.
            ahead, lateral = r * math.cos(theta), r * math.sin(theta)
            if ahead > 0.0 and abs(lateral) < self.body_r:
                free_travel = min(free_travel,
                                  ahead - math.sqrt(self.body_r ** 2 - lateral ** 2))

        out = Float32MultiArray()
        out.data = [float(front), float(left), float(right), float(free_travel)]
        self.dist_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SensorProcessor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
