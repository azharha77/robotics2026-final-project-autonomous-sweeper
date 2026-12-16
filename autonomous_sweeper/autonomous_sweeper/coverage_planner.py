"""Coverage planner: grid map of the room + perimeter pass + boustrophedon (zigzag) path."""
import heapq
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

# Grid cell codes
FREE = 0        # floor the robot centre may reach (cleaned cells are tracked by cleaning_manager)
OBSTACLE = 1    # physically occupied
KEEP_OUT = 2    # free floor, but too close to an obstacle for the robot centre

# 8-connected neighbourhood for A*
NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


class CoveragePlanner(Node):
    """Plan a coverage path once the robot's start pose is known, and publish it."""

    def __init__(self):
        super().__init__('coverage_planner')

        # Room and obstacles must come from the YAML file (no hidden defaults)
        self.declare_parameter('room', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('obstacles_rect', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('obstacles_circle', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('robot_radius', 0.17)
        self.declare_parameter('safety_margin', 0.08)
        self.declare_parameter('cleaning_width', 0.30)
        self.declare_parameter('overlap', 0.05)
        self.declare_parameter('min_segment', 0.15)
        self.declare_parameter('perimeter_pass', True)
        self.declare_parameter('nominal_speed', 0.5)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('wall_thickness', 0.1)
        self.declare_parameter('known_obstacle_margin', 0.1)

        gp = self.get_parameter
        self.x_min, self.y_min, self.x_max, self.y_max = gp('room').value
        rect_list = list(gp('obstacles_rect').value)
        circle_list = list(gp('obstacles_circle').value)
        self.rects = [rect_list[i:i + 4] for i in range(0, len(rect_list), 4)]
        self.circles = [circle_list[i:i + 3] for i in range(0, len(circle_list), 3)]
        self.res = gp('resolution').value
        self.clearance = gp('robot_radius').value + gp('safety_margin').value
        self.spacing = gp('cleaning_width').value - gp('overlap').value   # d = W - O
        self.min_segment = gp('min_segment').value
        self.perimeter = gp('perimeter_pass').value
        self.speed = gp('nominal_speed').value
        self.frame_id = gp('frame_id').value
        self.wall_thickness = gp('wall_thickness').value
        self.known_margin = gp('known_obstacle_margin').value

        self.width = int(round((self.x_max - self.x_min) / self.res))
        self.height = int(round((self.y_max - self.y_min) / self.res))
        self.grid = self.build_grid()

        # "Latched" topics: late subscribers (RViz, motion_controller) still get the last message
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/coverage_map', latched)
        self.path_pub = self.create_publisher(Path, '/coverage_path', latched)
        self.loc_map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.detour_pub = self.create_publisher(Path, '/detour_path', latched)
        self.latest_scan = None
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_service(GetPlan, '/plan_detour', self.plan_detour_callback)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.planned = False

        self.publish_map()
        self.publish_localization_map()
        self.get_logger().info(
            f'Grid {self.width}x{self.height} @ {self.res} m, clearance {self.clearance:.2f} m, '
            f'lane spacing {self.spacing:.2f} m. Waiting for /odom...')

    # ------------------------------------------------------------------ grid helpers
    def cell_to_world(self, row, col):
        return (self.x_min + (col + 0.5) * self.res, self.y_min + (row + 0.5) * self.res)

    def world_to_cell(self, x, y):
        col = min(max(int(math.floor((x - self.x_min) / self.res)), 0), self.width - 1)
        row = min(max(int(math.floor((y - self.y_min) / self.res)), 0), self.height - 1)
        return row, col

    def cell_free(self, row, col):
        return (0 <= row < self.height and 0 <= col < self.width
                and self.grid[row][col] == FREE)

    def distance_to_obstacles(self, x, y):
        """Distance from (x, y) to the nearest obstacle surface (0 if inside one)."""
        d = math.inf
        for x0, y0, x1, y1 in self.rects:
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            d = min(d, math.hypot(dx, dy))
        for cx, cy, r in self.circles:
            d = min(d, max(math.hypot(x - cx, y - cy) - r, 0.0))
        return d

    def build_grid(self):
        grid = [[FREE] * self.width for _ in range(self.height)]
        for row in range(self.height):
            for col in range(self.width):
                x, y = self.cell_to_world(row, col)
                d_obs = self.distance_to_obstacles(x, y)
                d_wall = min(x - self.x_min, self.x_max - x, y - self.y_min, self.y_max - y)
                if d_obs <= 0.0:
                    grid[row][col] = OBSTACLE
                elif min(d_obs, d_wall) < self.clearance:
                    grid[row][col] = KEEP_OUT
        return grid

    def nearest_free(self, cell):
        """Closest free cell to `cell` (searching outwards in square rings)."""
        if self.cell_free(*cell):
            return cell
        r0, c0 = cell
        for radius in range(1, max(self.width, self.height)):
            best = None
            for r in range(r0 - radius, r0 + radius + 1):
                for c in range(c0 - radius, c0 + radius + 1):
                    if max(abs(r - r0), abs(c - c0)) == radius and self.cell_free(r, c):
                        d = math.hypot(r - r0, c - c0)
                        if best is None or d < best[0]:
                            best = (d, (r, c))
            if best:
                return best[1]
        return None

    # ------------------------------------------------------------------ path search
    def line_free(self, a, b):
        """True if the straight line a->b stays in free cells (sampled every half cell)."""
        steps = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)))
        for i in range(steps + 1):
            t = i / steps
            if not self.cell_free(*self.world_to_cell(a[0] + t * (b[0] - a[0]),
                                                      a[1] + t * (b[1] - a[1]))):
                return False
        return True

    def astar(self, start, goal):
        """A* on the grid (8-connected). Returns a list of cells or None."""
        open_heap = [(0.0, start)]
        g_cost = {start: 0.0}
        parent = {start: None}
        while open_heap:
            _, cur = heapq.heappop(open_heap)
            if cur == goal:
                cells = []
                while cur is not None:
                    cells.append(cur)
                    cur = parent[cur]
                return cells[::-1]
            for dr, dc in NEIGHBOURS:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not self.cell_free(*nxt):
                    continue
                new_g = g_cost[cur] + math.hypot(dr, dc)
                if new_g < g_cost.get(nxt, math.inf):
                    g_cost[nxt] = new_g
                    parent[nxt] = cur
                    h = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(open_heap, (new_g + h, nxt))
        return None

    def shortcut(self, points):
        """Remove unnecessary A* zig-zags: jump to the farthest point still in line of sight."""
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self.line_free(points[i], points[j]):
                j -= 1
            out.append(points[j])
            i = j
        return out

    def connect(self, a, b):
        """Points to drive from a to b (excluding a). Straight if possible, else A*."""
        if self.line_free(a, b):
            return [b]
        start = self.nearest_free(self.world_to_cell(*a))
        goal = self.nearest_free(self.world_to_cell(*b))
        cells = self.astar(start, goal) if start and goal else None
        if cells is None:
            return None
        points = [a] + [self.cell_to_world(r, c) for r, c in cells] + [b]
        return self.shortcut(points)[1:]

    # ------------------------------------------------------------------ coverage
    def perimeter_corners(self):
        """Corners of the reachable area along the walls (snapped to the nearest free cell)."""
        lo_x, hi_x = self.x_min + self.clearance, self.x_max - self.clearance
        lo_y, hi_y = self.y_min + self.clearance, self.y_max - self.clearance
        corners = []
        for x, y in [(lo_x, lo_y), (hi_x, lo_y), (hi_x, hi_y), (lo_x, hi_y), (lo_x, lo_y)]:
            cell = self.nearest_free(self.world_to_cell(x, y))
            if cell:
                corners.append(self.cell_to_world(*cell))
        return corners

    def lane_segments(self):
        """Boustrophedon lanes along x, at most d = W - O apart, split around obstacles.

        Lanes sit on grid rows: the first and last lanes on the outermost free rows
        (so the cleaning width reaches both walls), the others spread evenly between them.
        """
        row_lo = int(math.ceil(self.clearance / self.res - 0.5))
        row_hi = int(math.floor((self.y_max - self.y_min - self.clearance) / self.res - 0.5))
        n_lanes = int(math.ceil((row_hi - row_lo) * self.res / self.spacing - 1e-6)) + 1
        step = (row_hi - row_lo) / max(n_lanes - 1, 1)   # in rows, <= spacing / res
        lanes = []
        for i in range(n_lanes):
            row = int(round(row_lo + i * step))
            segments, run_start = [], None
            for col in range(self.width + 1):
                free = col < self.width and self.cell_free(row, col)
                if free and run_start is None:
                    run_start = col
                elif not free and run_start is not None:
                    x0 = self.cell_to_world(row, run_start)[0]
                    x1 = self.cell_to_world(row, col - 1)[0]
                    if x1 - x0 >= self.min_segment:
                        segments.append((x0, x1, self.cell_to_world(row, 0)[1]))
                    run_start = None
            # Alternate direction: even lanes left->right, odd lanes right->left
            if len(lanes) % 2 == 1:
                segments = [(x1, x0, yy) for x0, x1, yy in reversed(segments)]
            lanes.append(segments)
        return lanes

    def plan(self, start):
        waypoints = [start]

        def go_to(p):
            pts = self.connect(waypoints[-1], p)
            if pts is None:
                self.get_logger().warn(f'No route to ({p[0]:.2f}, {p[1]:.2f}), skipped')
                return False
            waypoints.extend(pts)
            return True

        if self.perimeter:
            for corner in self.perimeter_corners():
                go_to(corner)
        perimeter_end = len(waypoints)

        lanes = self.lane_segments()
        for segments in lanes:
            for xa, xb, y in segments:
                if go_to((xa, y)):
                    go_to((xb, y))

        length = sum(math.dist(waypoints[i], waypoints[i + 1])
                     for i in range(len(waypoints) - 1))
        n_segments = sum(len(s) for s in lanes)
        self.get_logger().info(
            f'Planned: perimeter {perimeter_end - 1} waypoints, {len(lanes)} lanes / '
            f'{n_segments} segments, {len(waypoints)} waypoints total, length {length:.1f} m '
            f'(~{length / self.speed:.0f} s sim time at {self.speed} m/s)')
        return waypoints

    # ------------------------------------------------------------------ ROS I/O
    def odom_callback(self, msg):
        if self.planned:
            return
        self.planned = True
        start = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.get_logger().info(f'Start pose ({start[0]:.2f}, {start[1]:.2f}), planning...')
        self.publish_path(self.plan(start))

    def make_grid_msg(self, width, height, origin_x, origin_y, data):
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.res
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.position.x = origin_x
        msg.info.origin.position.y = origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = data
        return msg

    def publish_map(self):
        """Coverage map for RViz: obstacles black, keep-out grey, free white."""
        values = {FREE: 0, OBSTACLE: 100, KEEP_OUT: 60}
        data = [values[self.grid[r][c]] for r in range(self.height) for c in range(self.width)]
        self.map_pub.publish(
            self.make_grid_msg(self.width, self.height, self.x_min, self.y_min, data))

    def make_path_msg(self, waypoints):
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(waypoints):
            nx, ny = waypoints[min(i + 1, len(waypoints) - 1)]
            yaw = math.atan2(ny - y, nx - x)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            msg.poses.append(pose)
        return msg

    def publish_path(self, waypoints):
        self.path_pub.publish(self.make_path_msg(waypoints))

    # ------------------------------------------------------------------ detours
    def scan_callback(self, msg):
        self.latest_scan = msg

    def scan_points_in_map(self):
        """Latest LiDAR hits as (x, y) in the map frame."""
        scan = self.latest_scan
        if scan is None:
            return []
        try:
            t = self.tf_buffer.lookup_transform(self.frame_id, scan.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f'Cannot place scan in {self.frame_id}: {e}')
            return []
        tx, ty = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        points = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue
            a = yaw + scan.angle_min + i * scan.angle_increment
            points.append((tx + r * math.cos(a), ty + r * math.sin(a)))
        return points

    def grid_with_new_obstacles(self):
        """Copy of the map grid plus (inflated) obstacles the LiDAR sees but the map doesn't know."""
        grid = [row[:] for row in self.grid]
        reach = int(math.ceil(self.clearance / self.res))
        new_hits = 0
        for x, y in self.scan_points_in_map():
            d_wall = min(x - self.x_min, self.x_max - x, y - self.y_min, self.y_max - y)
            if d_wall < self.known_margin or self.distance_to_obstacles(x, y) < self.known_margin:
                continue  # a wall or known furniture: already in the map
            new_hits += 1
            r0, c0 = self.world_to_cell(x, y)
            for r in range(r0 - reach, r0 + reach + 1):
                for c in range(c0 - reach, c0 + reach + 1):
                    if (0 <= r < self.height and 0 <= c < self.width and grid[r][c] != OBSTACLE
                            and math.hypot(r - r0, c - c0) * self.res <= self.clearance + 1e-6):
                        grid[r][c] = KEEP_OUT
            grid[r0][c0] = OBSTACLE
        return grid, new_hits

    def plan_detour_callback(self, request, response):
        """GetPlan service: A* from start to goal around known AND newly seen obstacles."""
        start = (request.start.pose.position.x, request.start.pose.position.y)
        goal = (request.goal.pose.position.x, request.goal.pose.position.y)
        response.plan.header.frame_id = self.frame_id

        grid, new_hits = self.grid_with_new_obstacles()
        static_grid, self.grid = self.grid, grid  # plan on the grid that includes new obstacles
        try:
            if not self.cell_free(*self.world_to_cell(*goal)):
                self.get_logger().warn(
                    f'Detour goal ({goal[0]:.2f}, {goal[1]:.2f}) is covered by an obstacle')
                points = None
            else:
                points = self.connect(start, goal)
        finally:
            self.grid = static_grid  # always restore the original map

        if points is None:
            return response  # empty plan = no detour possible
        response.plan = self.make_path_msg([start] + points)
        self.detour_pub.publish(response.plan)
        self.get_logger().info(
            f'Detour planned: {len(points) + 1} waypoints around {new_hits} new obstacle points')
        return response

    def publish_localization_map(self):
        """Map for AMCL: walls (a border of wall_thickness) and obstacles occupied, rest free."""
        border = int(round(self.wall_thickness / self.res))
        width, height = self.width + 2 * border, self.height + 2 * border
        data = []
        for row in range(height):
            for col in range(width):
                r, c = row - border, col - border
                inside = 0 <= r < self.height and 0 <= c < self.width
                occupied = not inside or self.grid[r][c] == OBSTACLE
                data.append(100 if occupied else 0)
        self.loc_map_pub.publish(self.make_grid_msg(
            width, height, self.x_min - border * self.res, self.y_min - border * self.res, data))


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
