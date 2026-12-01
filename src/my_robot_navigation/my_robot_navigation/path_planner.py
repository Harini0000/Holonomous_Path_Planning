import math
import heapq
import random
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path


class PathPlannerNode(Node):
    def __init__(self):
        super().__init__('path_planner_node')

        # 1. Runtime parameters
        self.declare_parameter('algorithm', 'astar')
        self.declare_parameter('auto_patrol', True)
        self.algorithm = self.get_parameter('algorithm').get_parameter_value().string_value
        self.auto_patrol = self.get_parameter('auto_patrol').get_parameter_value().bool_value
        self.get_logger().info(f'Algorithm: {self.algorithm} | Auto-Patrol: {self.auto_patrol}')

        # 2. Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # 3. Robot state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

        # 4. Virtual Grid Setup (matches slalom keep_face.world)
        self.res = 0.2
        self.origin_x = -1.0
        self.origin_y = -3.0
        self.width = 30
        self.height = 30
        self.grid = self.build_grid()

        # 5. Path tracking state
        self.waypoints = []
        self.current_wp_idx = 0
        self.wait_ticks = 0  # Pause counter between dynamic goals

        # 6. Control Loop (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)

    def build_grid(self):
        grid = [[0 for _ in range(self.height)] for _ in range(self.width)]
        obstacles = [
            (1.2,  0.0, 0.2, 2.2),  # wall_1
            (2.4,  1.6, 0.2, 1.8),  # wall_2
            (2.4, -1.6, 0.2, 1.8),  # wall_3
            (3.6,  0.6, 1.2, 0.2),  # wall_4
            (3.5, -1.5, 0.4, 0.4),  # pillar_1
        ]
        pad = 0.35

        for gx in range(self.width):
            for gy in range(self.height):
                wx, wy = self.grid_to_world(gx, gy)
                for cx, cy, sx, sy in obstacles:
                    if (cx - sx / 2 - pad <= wx <= cx + sx / 2 + pad) and \
                       (cy - sy / 2 - pad <= wy <= cy + sy / 2 + pad):
                        grid[gx][gy] = 1
                        break
        return grid

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.res)
        gy = int((wy - self.origin_y) / self.res)
        return (max(0, min(self.width - 1, gx)), max(0, min(self.height - 1, gy)))

    def grid_to_world(self, gx, gy):
        wx = self.origin_x + (gx + 0.5) * self.res
        wy = self.origin_y + (gy + 0.5) * self.res
        return (wx, wy)

    def sample_valid_goal(self):
        for _ in range(500):
            wx = random.uniform(-0.6, 4.6)
            wy = random.uniform(-2.6, 2.6)
            gx, gy = self.world_to_grid(wx, wy)
            if self.grid[gx][gy] == 0 and math.hypot(wx - self.x, wy - self.y) > 1.5:
                return (wx, wy)
        return (4.2, 1.8)  # Fallback

    def goal_callback(self, msg):
        goal_w = (msg.pose.position.x, msg.pose.position.y)
        gx, gy = self.world_to_grid(*goal_w)
        if self.grid[gx][gy] == 1:
            self.get_logger().warn(f'Goal {goal_w} is inside an obstacle! Ignoring.')
            return
        self.get_logger().info(f'Received external goal: ({goal_w[0]:.2f}, {goal_w[1]:.2f})')
        self.plan_to_goal(goal_w)

    def plan_to_goal(self, goal_w):
        start_w = (self.x, self.y)
        t0 = time.perf_counter()

        if self.algorithm in ['astar', 'dijkstra']:
            start_g = self.world_to_grid(*start_w)
            goal_g = self.world_to_grid(*goal_w)
            grid_path = self.plan_grid(start_g, goal_g, self.algorithm)
            wps = [self.grid_to_world(gx, gy) for gx, gy in grid_path]
        elif self.algorithm == 'rrt':
            wps = self.plan_rrt(start_w, goal_w, star=False)
        elif self.algorithm == 'rrt_star':
            wps = self.plan_rrt(start_w, goal_w, star=True)
        else:
            self.get_logger().error(f'Unknown algorithm: {self.algorithm}')
            wps = []

        dt_ms = (time.perf_counter() - t0) * 1000.0
        if wps:
            length = sum(
                math.hypot(wps[i+1][0] - wps[i][0], wps[i+1][1] - wps[i][1])
                for i in range(len(wps) - 1)
            )
            self.get_logger().info(
                f'[{self.algorithm}] Goal ({goal_w[0]:.2f}, {goal_w[1]:.2f}) | '
                f'Time: {dt_ms:.2f} ms | Length: {length:.2f} m'
            )
            self.waypoints = wps
            self.current_wp_idx = 0
        else:
            self.get_logger().warn(f'[{self.algorithm}] Failed to find path to ({goal_w[0]:.2f}, {goal_w[1]:.2f})')
            self.waypoints = []

    def plan_grid(self, start, goal, algo='astar'):
        open_set = []
        heapq.heappush(open_set, (0.0, start))
        came_from = {}
        g_score = {start: 0.0}
        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)
        ]

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]

            for dx, dy, cost in neighbors:
                nx, ny = current[0] + dx, current[1] + dy
                if 0 <= nx < self.width and 0 <= ny < self.height and self.grid[nx][ny] == 0:
                    tentative_g = g_score[current] + cost
                    if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                        came_from[(nx, ny)] = current
                        g_score[(nx, ny)] = tentative_g
                        h = 0.0 if algo == 'dijkstra' else math.hypot(goal[0] - nx, goal[1] - ny)
                        heapq.heappush(open_set, (tentative_g + h, (nx, ny)))
        return []

    def is_collision_free(self, p1, p2):
        dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        steps = max(1, int(dist / 0.05))
        for i in range(steps + 1):
            t = i / steps
            wx = p1[0] + t * (p2[0] - p1[0])
            wy = p1[1] + t * (p2[1] - p1[1])
            gx, gy = self.world_to_grid(wx, wy)
            if self.grid[gx][gy] == 1:
                return False
        return True

    def plan_rrt(self, start, goal, star=False, max_iter=1000):
        step_size = 0.3
        search_radius = 0.8
        nodes = [{'pos': start, 'parent': None, 'cost': 0.0}]
        goal_idx = None

        for _ in range(max_iter):
            rand_pt = goal if random.random() < 0.1 else (random.uniform(-1.0, 5.0), random.uniform(-3.0, 3.0))
            nearest_idx = min(
                range(len(nodes)),
                key=lambda i: math.hypot(nodes[i]['pos'][0] - rand_pt[0], nodes[i]['pos'][1] - rand_pt[1])
            )
            nearest_pos = nodes[nearest_idx]['pos']

            angle = math.atan2(rand_pt[1] - nearest_pos[1], rand_pt[0] - nearest_pos[0])
            dist = math.hypot(rand_pt[0] - nearest_pos[0], rand_pt[1] - nearest_pos[1])
            new_pos = (
                nearest_pos[0] + min(step_size, dist) * math.cos(angle),
                nearest_pos[1] + min(step_size, dist) * math.sin(angle)
            )

            if not self.is_collision_free(nearest_pos, new_pos):
                continue

            best_parent = nearest_idx
            min_cost = nodes[nearest_idx]['cost'] + math.hypot(new_pos[0] - nearest_pos[0], new_pos[1] - nearest_pos[1])

            near_indices = []
            if star:
                for i, n in enumerate(nodes):
                    d = math.hypot(n['pos'][0] - new_pos[0], n['pos'][1] - new_pos[1])
                    if d <= search_radius:
                        near_indices.append(i)
                        if n['cost'] + d < min_cost and self.is_collision_free(n['pos'], new_pos):
                            best_parent = i
                            min_cost = n['cost'] + d

            new_idx = len(nodes)
            nodes.append({'pos': new_pos, 'parent': best_parent, 'cost': min_cost})

            if star:
                for i in near_indices:
                    d = math.hypot(nodes[i]['pos'][0] - new_pos[0], nodes[i]['pos'][1] - new_pos[1])
                    if min_cost + d < nodes[i]['cost'] and self.is_collision_free(new_pos, nodes[i]['pos']):
                        nodes[i]['parent'] = new_idx
                        nodes[i]['cost'] = min_cost + d

            if math.hypot(new_pos[0] - goal[0], new_pos[1] - goal[1]) < 0.3:
                if goal_idx is None or min_cost < nodes[goal_idx]['cost']:
                    goal_idx = new_idx
                if not star:
                    break

        if goal_idx is None:
            return []

        path = [goal]
        curr = goal_idx
        while curr is not None:
            path.append(nodes[curr]['pos'])
            curr = nodes[curr]['parent']
        return path[::-1]

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def publish_path_msg(self):
        path_msg = Path()
        path_msg.header.frame_id = 'odom'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in self.waypoints:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            path_msg.poses.append(pose)
        self.path_pub.publish(path_msg)

    def control_loop(self):
        if not self.odom_received:
            return

        self.publish_path_msg()
        cmd = Twist()

        # Reached goal or no active path
        if not self.waypoints or self.current_wp_idx >= len(self.waypoints):
            self.cmd_pub.publish(cmd)
            if self.auto_patrol:
                if self.wait_ticks > 0:
                    self.wait_ticks -= 1
                else:
                    next_goal = self.sample_valid_goal()
                    self.plan_to_goal(next_goal)
            return

        tx, ty = self.waypoints[self.current_wp_idx]
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)

        if dist < 0.15:
            self.current_wp_idx += 1
            if self.current_wp_idx >= len(self.waypoints):
                self.wait_ticks = 10  # Pause 1 second before picking next goal
            return

        speed = 0.5
        vx_world = (dx / dist) * speed
        vy_world = (dy / dist) * speed

        cmd.linear.x = vx_world * math.cos(self.yaw) + vy_world * math.sin(self.yaw)
        cmd.linear.y = -vx_world * math.sin(self.yaw) + vy_world * math.cos(self.yaw)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()