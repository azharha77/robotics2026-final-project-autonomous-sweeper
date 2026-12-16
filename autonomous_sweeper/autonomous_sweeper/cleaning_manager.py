"""Cleaning manager: cleaned-area map, coverage %, and the Clean action server."""
import math
import time

import rclpy
from autonomous_sweeper_interfaces.action import Clean
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

FREE = 0          # /coverage_map value: floor the robot centre may reach
OBSTACLE = 100    # /coverage_map value: occupied


class CleaningManager(Node):
    """Marks the floor under the cleaning width as cleaned and runs the 'clean' action."""

    def __init__(self):
        super().__init__('cleaning_manager')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('cleaning_width', 0.30)   # m, same as coverage_planner
        self.declare_parameter('default_target', 95.0)   # % used when the goal asks for 0
        self.declare_parameter('report_period', 5.0)     # s between status boxes

        self.global_frame = self.get_parameter('global_frame').value
        self.brush_r = self.get_parameter('cleaning_width').value / 2.0
        self.default_target = self.get_parameter('default_target').value
        report_period = self.get_parameter('report_period').value

        # Grid state (filled in when /coverage_map arrives)
        self.info = None          # OccupancyGrid.info of /coverage_map
        self.brush = []           # (d_row, d_col) offsets of the cells under the cleaning width
        self.cleanable = []       # [row][col] -> True if the cleaning width can reach the cell
        self.cleaned = []         # [row][col] -> True once cleaned
        self.n_cleanable = 0
        self.n_cleaned = 0
        # Task state
        self.robot_status = 'IDLE'   # last /sweeper_status from motion_controller
        self.task_status = 'IDLE'    # what the status box shows
        self.goal_active = False

        # Reentrant group: the action and the service client must run in parallel
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/coverage_map', self.map_callback, latched)
        self.create_subscription(String, '/sweeper_status', self.status_callback, 10)
        self.cleaned_pub = self.create_publisher(OccupancyGrid, '/cleaned_map', 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.enable_client = self.create_client(SetBool, '/cleaning_enable', callback_group=group)
        self.action_server = ActionServer(
            self, Clean, 'clean', execute_callback=self.execute_callback,
            goal_callback=self.goal_callback, cancel_callback=self.cancel_callback,
            callback_group=group)
        self.create_timer(0.1, self.mark_cleaned)          # 10 Hz
        self.create_timer(1.0, self.publish_cleaned_map)
        self.create_timer(report_period, self.report)
        self.get_logger().info('cleaning_manager started, waiting for /coverage_map...')

    # ------------------------------------------------------------------ coverage bookkeeping
    def area(self, n_cells):
        return n_cells * self.info.resolution ** 2 if self.info else 0.0

    def coverage(self):
        """Coverage (%) = A_cleaned / A_cleanable x 100."""
        return 100.0 * self.n_cleaned / self.n_cleanable if self.n_cleanable else 0.0

    def map_callback(self, msg):
        """A cell is cleanable if the cleaning width reaches it from some free (reachable) cell."""
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        reach = int(math.ceil(self.brush_r / res))
        self.brush = [(dr, dc) for dr in range(-reach, reach + 1)
                      for dc in range(-reach, reach + 1)
                      if math.hypot(dr, dc) * res <= self.brush_r + 1e-6]  # 1e-6: 3*0.05 > 0.15 in floats
        cleanable = [[False] * w for _ in range(h)]
        for r in range(h):
            for c in range(w):
                if msg.data[r * w + c] != FREE:
                    continue
                for dr, dc in self.brush:
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and msg.data[rr * w + cc] != OBSTACLE:
                        cleanable[rr][cc] = True
        self.cleanable = cleanable
        self.cleaned = [[False] * w for _ in range(h)]
        self.n_cleanable = sum(map(sum, cleanable))
        self.n_cleaned = 0
        self.info = msg.info
        self.get_logger().info(
            f'Cleanable area {self.area(self.n_cleanable):.2f} m^2 '
            f'({self.n_cleanable} of {w * h} cells)')

    def status_callback(self, msg):
        self.robot_status = msg.data
        if self.goal_active:
            self.task_status = msg.data

    def mark_cleaned(self):
        """While a goal runs, every cleanable cell under the cleaning width becomes cleaned."""
        if not self.goal_active or self.info is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, 'base_link', Time())
        except TransformException:
            return
        info = self.info
        col = int(math.floor((t.transform.translation.x - info.origin.position.x) / info.resolution))
        row = int(math.floor((t.transform.translation.y - info.origin.position.y) / info.resolution))
        for dr, dc in self.brush:
            r, c = row + dr, col + dc
            if (0 <= r < info.height and 0 <= c < info.width
                    and self.cleanable[r][c] and not self.cleaned[r][c]):
                self.cleaned[r][c] = True
                self.n_cleaned += 1

    def publish_cleaned_map(self):
        """Cleaned cells = 100, rest = 0 (shown as an overlay in RViz)."""
        if self.info is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.global_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = self.info
        msg.data = [100 if cell else 0 for row in self.cleaned for cell in row]
        self.cleaned_pub.publish(msg)

    def status_box(self):
        total, cleaned = self.area(self.n_cleanable), self.area(self.n_cleaned)
        lines = [f'Status: {self.task_status}',
                 f'Coverage: {self.coverage():.1f} %',
                 f'Cleaned Area: {cleaned:.2f} m^2',
                 f'Total Area: {total:.2f} m^2',
                 f'Remaining Area: {total - cleaned:.2f} m^2']
        bar = '+' + '-' * 32 + '+'
        body = '\n'.join(f'| {line:<30} |' for line in lines)
        return f'\n{bar}\n|{"AUTONOMOUS SWEEPER":^32}|\n{bar}\n{body}\n{bar}'

    def report(self):
        if self.goal_active:
            self.get_logger().info(self.status_box())

    # ------------------------------------------------------------------ Clean action
    def goal_callback(self, goal_request):
        if self.goal_active or self.info is None:
            reason = 'already cleaning' if self.goal_active else 'no /coverage_map yet'
            self.get_logger().warn(f'Clean goal rejected: {reason}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel requested')
        return CancelResponse.ACCEPT

    def set_cleaning(self, enable):
        """Ask motion_controller to start (True) or stop (False). Returns True on success."""
        if not self.enable_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/cleaning_enable not available: is motion_controller running?')
            return False
        future = self.enable_client.call_async(SetBool.Request(data=enable))
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            self.get_logger().error('/cleaning_enable did not answer')
            return False
        if not future.result().success:
            self.get_logger().error(f'motion_controller refused: {future.result().message}')
        return future.result().success

    def finish(self, success, message, start):
        result = Clean.Result()
        result.success = success
        result.coverage = self.coverage()
        result.cleaned_area = self.area(self.n_cleaned)
        result.elapsed_time = (self.get_clock().now() - start).nanoseconds * 1e-9
        result.message = message
        # Two separate calls: rclpy fixes the severity of each logging line on first use
        if success:
            self.get_logger().info(f'{message}{self.status_box()}')
        else:
            self.get_logger().warn(f'{message}{self.status_box()}')
        return result

    def execute_callback(self, goal_handle):
        target = goal_handle.request.target_coverage or self.default_target
        start = self.get_clock().now()
        self.get_logger().info(f'Clean goal accepted: target coverage {target:.1f} %')
        if not self.set_cleaning(True):
            self.task_status = 'ERROR'
            goal_handle.abort()
            return self.finish(False, 'motion_controller did not start cleaning', start)
        self.goal_active = True
        self.task_status = 'CLEANING'
        feedback = Clean.Feedback()
        try:
            while rclpy.ok():
                coverage = self.coverage()
                if goal_handle.is_cancel_requested:
                    self.set_cleaning(False)
                    self.task_status = 'IDLE'
                    goal_handle.canceled()
                    return self.finish(False, f'Cancelled at {coverage:.1f} %', start)
                if coverage >= target:
                    self.set_cleaning(False)
                    self.task_status = 'COMPLETED'
                    goal_handle.succeed()
                    return self.finish(True, f'Target {target:.1f} % reached', start)
                if self.robot_status == 'COMPLETED':
                    self.task_status = 'COMPLETED'
                    goal_handle.abort()
                    return self.finish(
                        False, f'Path finished at {coverage:.1f} % (target {target:.1f} %)', start)
                total, cleaned = self.area(self.n_cleanable), self.area(self.n_cleaned)
                feedback.status = self.task_status
                feedback.coverage = coverage
                feedback.cleaned_area = cleaned
                feedback.total_area = total
                feedback.remaining_area = total - cleaned
                goal_handle.publish_feedback(feedback)
                time.sleep(1.0)
        finally:
            self.goal_active = False
        return self.finish(False, 'Shutting down', start)


def main(args=None):
    rclpy.init(args=args)
    node = CleaningManager()
    executor = MultiThreadedExecutor()   # the action loop runs while timers keep marking cells
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
