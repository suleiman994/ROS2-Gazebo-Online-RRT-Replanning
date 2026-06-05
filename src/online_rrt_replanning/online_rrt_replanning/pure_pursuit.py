import numpy as np


def wrap_angle(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


class PurePursuitFollower:
    def __init__(
        self,
        lookahead_distance=0.30,
        max_linear_velocity=0.16,
        max_angular_velocity=1.2,
        goal_tolerance=0.12,
        slow_down_distance=0.60,
    ):
        self.lookahead_distance = float(lookahead_distance)
        self.max_v = float(max_linear_velocity)
        self.max_w = float(max_angular_velocity)
        self.goal_tolerance = float(goal_tolerance)
        self.slow_down_distance = float(slow_down_distance)

        self.path = None
        self.last_closest_idx = 0

    def set_path(self, path_xy):
        self.path = np.array(path_xy, dtype=float)
        self.last_closest_idx = 0

    def has_path(self):
        return self.path is not None and len(self.path) >= 2

    def distance_to_goal(self, pose):
        if not self.has_path():
            return float("inf")

        return float(np.linalg.norm(self.path[-1] - pose[:2]))

    def is_goal_reached(self, pose):
        return self.distance_to_goal(pose) < self.goal_tolerance

    def find_lookahead_point(self, pose):
        position = pose[:2]

        start_idx = min(self.last_closest_idx, len(self.path) - 1)

        dists = np.linalg.norm(self.path[start_idx:] - position, axis=1)
        closest_local = int(np.argmin(dists))
        closest_idx = start_idx + closest_local

        self.last_closest_idx = closest_idx

        for i in range(closest_idx, len(self.path)):
            if np.linalg.norm(self.path[i] - position) >= self.lookahead_distance:
                return self.path[i], i

        return self.path[-1], len(self.path) - 1

    def compute_cmd(self, pose):
        if not self.has_path():
            return 0.0, 0.0, False

        if self.is_goal_reached(pose):
            return 0.0, 0.0, True

        x, y, yaw = pose
        target, _ = self.find_lookahead_point(pose)

        dx = target[0] - x
        dy = target[1] - y

        target_angle = np.arctan2(dy, dx)
        alpha = wrap_angle(target_angle - yaw)

        dist_goal = self.distance_to_goal(pose)

        v_scale = min(1.0, dist_goal / self.slow_down_distance)
        heading_scale = max(0.15, np.cos(alpha))

        v = self.max_v * v_scale * heading_scale
        omega = 2.0 * v * np.sin(alpha) / max(self.lookahead_distance, 1e-6)

        v = float(np.clip(v, 0.0, self.max_v))
        omega = float(np.clip(omega, -self.max_w, self.max_w))

        return v, omega, False
