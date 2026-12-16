"""Motion controller: reactive wandering, coverage following with obstacle bypass."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

FORWARD = 'FORWARD'
TURNING = 'TURNING'


def wrap_angle(a):
    """Normalise an angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MotionController(Node):
    """Publishes /cmd_vel. Mode 'wander' = reactive avoidance, 'coverage' = follow /coverage_path."""

    def __init__(self):
        super().__init__('motion_controller')

        self.declare_parameter('mode', 'coverage')
        self.declare_parameter('global_frame', 'map')     # 'map' (AMCL) or 'odom' (no localization)
        # Shared
        self.declare_parameter('linear_speed', 0.5)       # m/s
        self.declare_parameter('angular_speed', 1.5)      # rad/s (max)
        self.declare_parameter('data_timeout', 1.0)       # s without sensor data -> stop
        # Wander mode
        self.declare_parameter('safe_distance', 0.45)
        self.declare_parameter('clear_margin', 0.15)
        self.declare_parameter('side_distance', 0.25)
        # Coverage mode
        self.declare_parameter('goal_tolerance', 0.05)    # waypoint reached within (m)
        self.declare_parameter('heading_tolerance', 0.35)  # turn in place above this (rad)
        self.declare_parameter('k_linear', 0.8)
        self.declare_parameter('k_angular', 1.5)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('slow_distance', 0.35)     # free-travel slow zone (m)
        self.declare_parameter('slow_speed', 0.12)
        self.declare_parameter('stop_distance', 0.05)     # free-travel stop zone (m)
        self.declare_parameter('drift_tolerance', 0.15)   # accept waypoint if blocked this close
        self.declare_parameter('blocked_wait', 2.0)       # s to wait before asking for a detour
        self.declare_parameter('stop_hysteresis', 0.03)   # extra room needed to clear a block (m)
        self.declare_parameter('wait_for_start', True)    # coverage: wait for the Clean action

        p = self.get_parameter
        self.mode = p('mode').value
        self.global_frame = p('global_frame').value
        self.speed = p('linear_speed').value
        self.turn_speed = p('angular_speed').value
        self.timeout = p('data_timeout').value
        self.safe = p('safe_distance').value
        self.margin = p('clear_margin').value
        self.side = p('side_distance').value
        self.goal_tol = p('goal_tolerance').value
        self.heading_tol = p('heading_tolerance').value
        self.k_lin = p('k_linear').value
        self.k_ang = p('k_angular').value
        self.min_speed = p('min_speed').value
        self.slow_dist = p('slow_distance').value
        self.slow_speed = p('slow_speed').value
        self.stop_dist = p('stop_distance').value
        self.drift_tol = p('drift_tolerance').value
        self.blocked_wait = p('blocked_wait').value
        self.stop_hyst = p('stop_hysteresis').value
        self.enabled = not p('wait_for_start').value

        # Sensor state
        self.front = self.left = self.right = self.free_travel = math.inf
        self.last_data_time = None
        # Wander state
        self.state = FORWARD
        self.turn_dir = 1.0
        # Coverage state
        self.pose = None          # (x, y, yaw) in global_frame, from TF
        self.path = []            # [(x, y), ...]
        self.index = 0            # current target waypoint
        self.done = False
        self.start_time = None
        # Obstacle handling
        self.blocked_since = None
        self.detour_pending = False
        self.detour_end = None    # index of the waypoint where the current detour rejoins the path
        self.status = 'IDLE'

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Float32MultiArray, '/obstacle_distances', self.distances_callback, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, '/coverage_path', self.path_callback, latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/sweeper_status', 10)
        self.detour_client = self.create_client(GetPlan, '/plan_detour')
        self.create_service(SetBool, '/cleaning_enable', self.enable_callback)
        self.timer = self.create_timer(0.1, self.control_loop)  # 10 Hz

        self.get_logger().info(
            f'motion_controller started: mode={self.mode}, speed={self.speed} m/s')

    # ------------------------------------------------------------------ callbacks
    def distances_callback(self, msg):
        self.front, self.left, self.right, self.free_travel = msg.data[:4]
        self.last_data_time = self.get_clock().now()

    def update_pose(self):
        """Read the robot pose (global_frame -> base_link) from TF. Returns False if unavailable."""
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, 'base_link', Time())
        except TransformException as e:
            self.get_logger().warn(
                f'No pose {self.global_frame} -> base_link yet: {e}', throttle_duration_sec=2.0)
            return False
        tr = t.transform
        self.pose = (tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation))
        return True

    def path_callback(self, msg):
        self.path = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.index = 1 if len(self.path) > 1 else 0   # waypoint 0 is the start pose
        self.done = False
        self.get_logger().info(f'Received coverage path: {len(self.path)} waypoints')
        if msg.header.frame_id != self.global_frame:
            self.get_logger().warn(
                f'Path is in frame "{msg.header.frame_id}" but controller uses '
                f'"{self.global_frame}"')

    # ------------------------------------------------------------------ main loop
    def sensor_ok(self):
        """Never move without recent sensor data."""
        if self.last_data_time is None:
            return False  # still waiting for the first sensor message
        age = (self.get_clock().now() - self.last_data_time).nanoseconds * 1e-9
        if age > self.timeout:
            self.get_logger().warn(
                f'Sensor data lost ({age:.1f} s old): stopping', throttle_duration_sec=2.0)
            return False
        return True

    def control_loop(self):
        if self.mode == 'coverage' and not self.enabled:
            return  # IDLE: wait for the Clean action (stand still, publish nothing)
        if not self.sensor_ok():
            self.cmd_pub.publish(Twist())
            if self.mode == 'coverage':
                self.set_status('ERROR')
            return
        if self.mode == 'wander':
            cmd = self.wander_step()
        elif self.update_pose():
            cmd = self.coverage_step()
        else:
            cmd = Twist()  # no pose yet: stay still
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------------ wander
    def choose_direction(self):
        """Decision table for a blocked front. Returns +1 (left) or -1 (right)."""
        left_clear = self.left > self.safe
        right_clear = self.right > self.safe
        if left_clear and not right_clear:
            return 1.0
        if right_clear and not left_clear:
            return -1.0
        return 1.0 if self.left >= self.right else -1.0

    def wander_step(self):
        cmd = Twist()
        if self.state == FORWARD:
            if self.front < self.safe:
                self.turn_dir = self.choose_direction()
                self.state = TURNING
                self.get_logger().info(
                    f'Obstacle ahead ({self.front:.2f} m) -> turning '
                    f'{"LEFT" if self.turn_dir > 0 else "RIGHT"} '
                    f'(left={self.left:.2f}, right={self.right:.2f})')
            else:
                cmd.linear.x = self.speed
                if self.left < self.side:
                    cmd.angular.z = -0.3 * self.turn_speed
                elif self.right < self.side:
                    cmd.angular.z = 0.3 * self.turn_speed
        if self.state == TURNING:
            if self.front > self.safe + self.margin:
                self.state = FORWARD
                self.get_logger().info(f'Path clear ({self.front:.2f} m) -> FORWARD')
            else:
                cmd.angular.z = self.turn_dir * self.turn_speed
        return cmd

    # ------------------------------------------------------------------ coverage
    def coverage_step(self):
        cmd = Twist()
        if self.pose is None or not self.path or self.done:
            return cmd
        if self.detour_pending:
            return cmd  # waiting for the planner's answer: stand still
        x, y, yaw = self.pose

        # Advance past every waypoint we are already close to
        while self.index < len(self.path) and \
                math.dist((x, y), self.path[self.index]) < self.goal_tol:
            self.get_logger().info(f'Waypoint {self.index}/{len(self.path) - 1} reached')
            self.index += 1

        if self.detour_end is not None and self.index > self.detour_end:
            self.detour_end = None
            self.get_logger().info('Obstacle passed: back on the coverage path')

        if self.index >= len(self.path):
            self.done = True
            elapsed = 0.0
            if self.start_time is not None:
                elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
            self.get_logger().info(f'Coverage path COMPLETE in {elapsed:.0f} s (sim time)')
            self.set_status('COMPLETED')
            return cmd

        if self.start_time is None:
            self.start_time = self.get_clock().now()
        moving_status = 'AVOIDING' if self.detour_end is not None else 'CLEANING'

        tx, ty = self.path[self.index]
        dist = math.dist((x, y), (tx, ty))
        error = wrap_angle(math.atan2(ty - y, tx - x) - yaw)

        if abs(error) > self.heading_tol:
            # Turn in place first (safe: round robot with wheels at the centre)
            self.blocked_since = None
            cmd.angular.z = clamp(self.k_ang * error, self.turn_speed)
            self.set_status(moving_status)
            return cmd

        # Drive towards the waypoint, slowing down as it gets close
        cmd.linear.x = max(self.min_speed, min(self.speed, self.k_lin * dist))
        cmd.angular.z = clamp(self.k_ang * error, self.turn_speed)

        # Safety: only react to something between the robot and its waypoint.
        # Obstacles beyond the waypoint (e.g. the wall at a lane end) are expected.
        blocked = False
        if self.free_travel < dist:
            # Once blocked, need a bit more room before moving again (LiDAR noise is ±1 cm)
            stop = self.stop_dist + (self.stop_hyst if self.blocked_since is not None else 0.0)
            if self.free_travel < stop:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0   # stand still: turning would change what "ahead" means
                if dist < self.drift_tol:
                    # The LiDAR says we are as close as the plan allows: the remaining gap
                    # is localization error, so accept this waypoint and move on.
                    self.get_logger().info(
                        f'Waypoint {self.index}/{len(self.path) - 1} accepted at obstacle '
                        f'(gap {dist:.2f} m)')
                    self.index += 1
                else:
                    blocked = True
            elif self.free_travel < self.slow_dist:
                cmd.linear.x = min(cmd.linear.x, self.slow_speed)
        self.handle_blocked(blocked, dist)
        self.set_status('BLOCKED' if blocked else moving_status)
        return cmd

    # ------------------------------------------------------------------ obstacle bypass
    def handle_blocked(self, blocked, dist):
        """Wait briefly (the obstacle may move away), then ask the planner for a detour."""
        if not blocked:
            self.blocked_since = None
            return
        now = self.get_clock().now()
        if self.blocked_since is None:
            self.blocked_since = now
            self.get_logger().warn(
                f'Path blocked (free travel {self.free_travel:.2f} m, waypoint {dist:.2f} m)')
            return
        if (now - self.blocked_since).nanoseconds * 1e-9 >= self.blocked_wait:
            self.request_detour()

    def make_pose(self, x, y):
        ps = PoseStamped()
        ps.header.frame_id = self.global_frame
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.w = 1.0
        return ps

    def request_detour(self):
        if not self.detour_client.service_is_ready():
            self.get_logger().warn('Detour service /plan_detour not available',
                                   throttle_duration_sec=2.0)
            return
        request = GetPlan.Request()
        request.start = self.make_pose(self.pose[0], self.pose[1])
        request.goal = self.make_pose(*self.path[self.index])
        self.detour_pending = True
        self.blocked_since = None
        self.get_logger().info(f'Requesting detour to waypoint {self.index}')
        self.detour_client.call_async(request).add_done_callback(self.detour_done)

    def detour_done(self, future):
        self.detour_pending = False
        try:
            plan = future.result().plan
        except Exception as e:
            self.get_logger().error(f'Detour request failed: {e}')
            return
        points = [(ps.pose.position.x, ps.pose.position.y) for ps in plan.poses]
        if len(points) < 2:
            self.get_logger().warn(
                f'No detour possible: skipping waypoint {self.index} (covered by obstacle)')
            self.index += 1
            return
        detour = points[1:-1]  # drop our own start; the last point is the current target
        self.path[self.index:self.index] = detour
        self.detour_end = self.index + len(detour)
        self.get_logger().info(f'Detour accepted: {len(detour)} extra waypoints')

    # ------------------------------------------------------------------ start / stop
    def enable_callback(self, request, response):
        """/cleaning_enable: True = start or resume cleaning, False = stop (cleaning_manager)."""
        if request.data and self.done:
            response.success = False
            response.message = 'coverage path already completed'
            return response
        self.enabled = request.data
        self.blocked_since = None
        if not self.enabled:
            self.cmd_pub.publish(Twist())
            if not self.done:
                self.set_status('IDLE')
        response.success = True
        response.message = 'cleaning started' if self.enabled else 'cleaning stopped'
        self.get_logger().info(f'/cleaning_enable: {response.message}')
        return response

    def set_status(self, status):
        if status != self.status:
            self.get_logger().info(f'Status: {self.status} -> {status}')
            self.status = status
        self.status_pub.publish(String(data=status))

    # ------------------------------------------------------------------ shutdown
    def stop(self):
        """Send zero velocity a few times: DiffDrive keeps executing the last command."""
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)
        self.get_logger().info('Stopped: zero velocity sent')


def main(args=None):
    # Handle Ctrl-C ourselves, so the ROS context is still alive when the stop command is sent
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MotionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()
        except Exception as e:  # context already gone (e.g. external shutdown)
            print(f'motion_controller: could not send stop command: {e}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
