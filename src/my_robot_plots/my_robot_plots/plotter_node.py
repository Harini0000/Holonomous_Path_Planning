import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
import matplotlib.pyplot as plt


class PlotterNode(Node):
    def __init__(self):
        super().__init__('plotter_node')
        self.declare_parameter('label', 'run_1')
        self.label = self.get_parameter('label').get_parameter_value().string_value

        self.planned_pts = []
        self.odom_pts = []

        self.create_subscription(Path, '/planned_path', self.path_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.get_logger().info(f'Recording [{self.label}]... Press Ctrl+C when done to view plot.')

    def path_cb(self, msg):
        if not self.planned_pts and msg.poses:
            self.planned_pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            length = self.calc_length(self.planned_pts)
            self.get_logger().info(f'Captured planned path ({len(self.planned_pts)} pts, {length:.3f} m)')

    def odom_cb(self, msg):
        pt = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if not self.odom_pts or math.hypot(pt[0] - self.odom_pts[-1][0], pt[1] - self.odom_pts[-1][1]) > 0.02:
            self.odom_pts.append(pt)

    def calc_length(self, pts):
        return sum(math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]) for i in range(len(pts) - 1))

    def show_plot(self):
        fig, ax = plt.subplots(figsize=(7, 7))

        # Obstacles matching keep_face.world: (center_x, center_y, size_x, size_y)
        obstacles = [
            (1.2,  0.0, 0.2, 2.2),  # wall_1
            (2.4,  1.6, 0.2, 1.8),  # wall_2
            (2.4, -1.6, 0.2, 1.8),  # wall_3
            (3.6,  0.6, 1.2, 0.2),  # wall_4
            (3.5, -1.5, 0.4, 0.4),  # pillar_1
        ]
        for i, (cx, cy, sx, sy) in enumerate(obstacles):
            rect = plt.Rectangle(
                (cx - sx / 2, cy - sy / 2), sx, sy,
                color='gray',
                label='Obstacles' if i == 0 else None
            )
            ax.add_patch(rect)

        # Red Target Sphere at (4.2, 1.8), radius 0.2
        target = plt.Circle((4.2, 1.8), 0.2, color='red', alpha=0.6, label='Target')
        ax.add_patch(target)

        if self.planned_pts:
            px, py = zip(*self.planned_pts)
            p_len = self.calc_length(self.planned_pts)
            ax.plot(px, py, 'b--', linewidth=2, label=f'Planned ({self.label}): {p_len:.2f}m')

        if self.odom_pts:
            ox, oy = zip(*self.odom_pts)
            o_len = self.calc_length(self.odom_pts)
            ax.plot(ox, oy, 'r-', linewidth=2, label=f'Actual Odom: {o_len:.2f}m')

        ax.set_xlim(-1, 5)
        ax.set_ylim(-3, 3)
        ax.set_aspect('equal')
        ax.grid(True)
        ax.legend()
        ax.set_title(f'Trajectory Analysis: {self.label}')
        plt.show()


def main(args=None):
    rclpy.init(args=args)
    node = PlotterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.show_plot()
        node.destroy_node()
        rclpy.shutdown()