import numpy as np


class DynamicPlanningWorld:
    """
    Static occupancy map + user-added circular obstacles.
    """

    def __init__(self, occ_map):
        self.occ_map = occ_map
        self.dynamic_obstacles = []

    def add_circle_obstacle(self, x, y, radius):
        self.dynamic_obstacles.append({
            "center": np.array([x, y], dtype=float),
            "radius": float(radius),
        })

    def clear_dynamic_obstacles(self):
        self.dynamic_obstacles.clear()

    def point_inside_dynamic_obstacle(self, q):
        q = np.array(q, dtype=float)

        for obs in self.dynamic_obstacles:
            if np.linalg.norm(q - obs["center"]) <= obs["radius"]:
                return True

        return False

    def is_free(self, q):
        if not self.occ_map.is_free_world_static(q):
            return False

        if self.point_inside_dynamic_obstacle(q):
            return False

        return True

    def segment_is_free(self, q1, q2, step=0.025):
        q1 = np.array(q1, dtype=float)
        q2 = np.array(q2, dtype=float)

        dist = np.linalg.norm(q2 - q1)
        n = max(2, int(dist / step))

        for i in range(n + 1):
            a = i / n
            q = (1.0 - a) * q1 + a * q2

            if not self.is_free(q):
                return False

        return True

    def sample_free(self, rng):
        xmin, xmax, ymin, ymax = self.occ_map.bounds

        for _ in range(20000):
            q = np.array([
                rng.uniform(xmin, xmax),
                rng.uniform(ymin, ymax),
            ], dtype=float)

            if self.is_free(q):
                return q

        raise RuntimeError("Could not sample free point.")
