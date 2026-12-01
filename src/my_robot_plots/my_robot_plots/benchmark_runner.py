import csv
import heapq
import math
import os
import random
import statistics
import time
import matplotlib.pyplot as plt


class SlalomBenchmark:
    def __init__(self, num_trials=100, seed=42):
        self.num_trials = num_trials
        random.seed(seed)

        # Exact same map setup as path_planner.py
        self.res = 0.2
        self.origin_x = -1.0
        self.origin_y = -3.0
        self.width = 30
        self.height = 30
        self.obstacles = [
            (1.2,  0.0, 0.2, 2.2),  # wall_1
            (2.4,  1.6, 0.2, 1.8),  # wall_2
            (2.4, -1.6, 0.2, 1.8),  # wall_3
            (3.6,  0.6, 1.2, 0.2),  # wall_4
            (3.5, -1.5, 0.4, 0.4),  # pillar_1
        ]
        self.pad = 0.35
        self.grid = self.build_grid()

    def build_grid(self):
        grid = [[0 for _ in range(self.height)] for _ in range(self.width)]
        for gx in range(self.width):
            for gy in range(self.height):
                wx, wy = self.grid_to_world(gx, gy)
                for cx, cy, sx, sy in self.obstacles:
                    if (cx - sx / 2 - self.pad <= wx <= cx + sx / 2 + self.pad) and \
                       (cy - sy / 2 - self.pad <= wy <= cy + sy / 2 + self.pad):
                        grid[gx][gy] = 1
                        break
        return grid

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.res)
        gy = int((wy - self.origin_y) / self.res)
        return (max(0, min(self.width - 1, gx)), max(0, min(self.height - 1, gy)))

    def grid_to_world(self, gx, gy):
        return (self.origin_x + (gx + 0.5) * self.res, self.origin_y + (gy + 0.5) * self.res)

    def sample_free_point(self):
        while True:
            wx = random.uniform(-0.6, 4.6)
            wy = random.uniform(-2.6, 2.6)
            gx, gy = self.world_to_grid(wx, wy)
            if self.grid[gx][gy] == 0:
                return (wx, wy)

    def generate_pairs(self):
        pairs = []
        while len(pairs) < self.num_trials:
            p1 = self.sample_free_point()
            p2 = self.sample_free_point()
            if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) >= 2.0:
                pairs.append((p1, p2))
        return pairs

    def path_length(self, pts):
        return sum(math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]) for i in range(len(pts) - 1))

    def plan_grid(self, start_w, goal_w, algo='astar'):
        start = self.world_to_grid(*start_w)
        goal = self.world_to_grid(*goal_w)
        open_set = [(0.0, start)]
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
                return [self.grid_to_world(gx, gy) for gx, gy in path[::-1]]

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
            gx, gy = self.world_to_grid(p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))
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

    def run(self):
        algos = ['dijkstra', 'astar', 'rrt', 'rrt_star']
        pairs = self.generate_pairs()
        rows = []
        stats = {a: {'success': 0, 'times': [], 'lengths': [], 'ratios': []} for a in algos}

        print(f'Running {self.num_trials} dynamic trials across {len(algos)} algorithms...')
        for trial_idx, (start_w, goal_w) in enumerate(pairs, 1):
            straight = math.hypot(goal_w[0] - start_w[0], goal_w[1] - start_w[1])
            for algo in algos:
                t0 = time.perf_counter()
                if algo in ['dijkstra', 'astar']:
                    wps = self.plan_grid(start_w, goal_w, algo)
                else:
                    wps = self.plan_rrt(start_w, goal_w, star=(algo == 'rrt_star'))
                dt_ms = (time.perf_counter() - t0) * 1000.0

                success = len(wps) > 0
                length = self.path_length(wps) if success else None
                ratio = (length / straight) if success else None

                stats[algo]['times'].append(dt_ms)
                if success:
                    stats[algo]['success'] += 1
                    stats[algo]['lengths'].append(length)
                    stats[algo]['ratios'].append(ratio)

                rows.append({
                    'trial': trial_idx,
                    'algorithm': algo,
                    'success': int(success),
                    'time_ms': round(dt_ms, 3),
                    'path_length_m': round(length, 3) if length else '',
                    'straight_dist_m': round(straight, 3),
                    'efficiency_ratio': round(ratio, 3) if ratio else '',
                })

        out_dir = os.path.abspath('benchmark_outputs')
        os.makedirs(out_dir, exist_ok=True)

        # Save CSV
        csv_path = os.path.join(out_dir, 'benchmark_results.csv')
        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)

        # Print Summary Table
        print('\n' + '='*82)
        print(f"{'Algorithm':<10} | {'Feasibility':<12} | {'Time (ms)':<18} | {'Length (m)':<16} | {'Eff. Ratio':<10}")
        print('-'*82)
        for a in algos:
            s = stats[a]
            feas = (s['success'] / self.num_trials) * 100.0
            t_mean, t_std = statistics.mean(s['times']), statistics.stdev(s['times'])
            l_mean = statistics.mean(s['lengths']) if s['lengths'] else 0.0
            l_std = statistics.stdev(s['lengths']) if len(s['lengths']) > 1 else 0.0
            r_mean = statistics.mean(s['ratios']) if s['ratios'] else 0.0
            print(f"{a:<10} | {feas:>10.1f}%  | {t_mean:>7.2f} +/- {t_std:<6.2f} | {l_mean:>5.2f} +/- {l_std:<5.2f}  | {r_mean:>8.3f}")
        print('='*82)

        self.generate_plots(stats, algos, out_dir)
        print(f'\nSaved CSV and 4 charts to: {out_dir}')

    def generate_plots(self, stats, algos, out_dir):
        colors = ['#1f77b4', '#17becf', '#ff7f0e', '#2ca02c']

        # 1. Feasibility Bar Chart
        plt.figure(figsize=(6, 4))
        feas = [(stats[a]['success'] / self.num_trials) * 100.0 for a in algos]
        bars = plt.bar(algos, feas, color=colors)
        plt.ylim(0, 112)
        plt.ylabel('Success Rate (%)')
        plt.title(f'Planning Feasibility ({self.num_trials} Dynamic Trials)')
        for bar, val in zip(bars, feas):
            plt.text(bar.get_x() + bar.get_width()/2, val + 2, f'{val:.1f}%', ha='center', fontweight='bold')
        plt.grid(axis='y', linestyle='--', alpha=0.5)
        plt.tight_layout()
        plt.savefig(os.path.join(out_dir, '1_feasibility.png'), dpi=200)
        plt.close()

        # 2. Computation Time Box Plot (log scale so Dijkstra/A* and RRT* are all legible)
        plt.figure(figsize=(6, 4))
        plt.boxplot([stats[a]['times'] for a in algos], labels=algos, showfliers=False)
        plt.yscale('log')
        plt.ylabel('Computation Time (ms, log scale)')
        plt.title('Computation Time Distribution')
        plt.grid(axis='y', linestyle='--', alpha=0.5)
        plt.tight_layout()
        plt.savefig(os.path.join(out_dir, '2_computation_time.png'), dpi=200)
        plt.close()

        # 3. Path Efficiency Ratio Box Plot
        plt.figure(figsize=(6, 4))
        plt.boxplot([stats[a]['ratios'] for a in algos], labels=algos, showfliers=False)
        plt.ylabel('Path Length / Straight-Line Distance')
        plt.title('Path Efficiency Ratio (Lower is Better)')
        plt.grid(axis='y', linestyle='--', alpha=0.5)
        plt.tight_layout()
        plt.savefig(os.path.join(out_dir, '3_efficiency_ratio.png'), dpi=200)
        plt.close()

        # 4. 2D Map Overlay on a Fixed Challenging Cross-Map Route
        start_demo, goal_demo = (0.0, 0.0), (4.2, 1.8)
        fig, ax = plt.subplots(figsize=(7, 7))
        for i, (cx, cy, sx, sy) in enumerate(self.obstacles):
            ax.add_patch(plt.Rectangle((cx - sx/2, cy - sy/2), sx, sy, color='gray', label='Obstacles' if i == 0 else None))

        styles = {
            'dijkstra': ('#1f77b4', '--', 2.5),
            'astar': ('#17becf', '-', 2.0),
            'rrt': ('#ff7f0e', ':', 2.0),
            'rrt_star': ('#2ca02c', '-', 2.5),
        }
        for algo in algos:
            wps = self.plan_grid(start_demo, goal_demo, algo) if algo in ['dijkstra', 'astar'] else self.plan_rrt(start_demo, goal_demo, star=(algo == 'rrt_star'))
            if wps:
                xs, ys = zip(*wps)
                c, ls, lw = styles[algo]
                ax.plot(xs, ys, color=c, linestyle=ls, linewidth=lw, label=f'{algo} ({self.path_length(wps):.2f}m)')

        ax.scatter(*start_demo, c='black', s=100, zorder=5, label='Start')
        ax.scatter(*goal_demo, c='red', s=100, zorder=5, label='Goal')
        ax.set_xlim(-1, 5)
        ax.set_ylim(-3, 3)
        ax.set_aspect('equal')
        ax.grid(True)
        ax.legend(loc='lower right')
        ax.set_title('Path Overlay: Slalom Course')
        plt.tight_layout()
        plt.savefig(os.path.join(out_dir, '4_map_overlay.png'), dpi=200)
        plt.close()


def main():
    bench = SlalomBenchmark(num_trials=100, seed=42)
    bench.run()


if __name__ == '__main__':
    main()