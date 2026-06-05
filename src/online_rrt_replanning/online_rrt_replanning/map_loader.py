from pathlib import Path
from collections import deque

import yaml
import numpy as np
from PIL import Image


class OccupancyGridMap:
    def __init__(self, grid, resolution, origin):
        self.grid = grid.astype(np.uint8)
        self.resolution = float(resolution)
        self.origin = origin
        self.height, self.width = self.grid.shape

        ox, oy, _ = self.origin

        self.x_min = ox
        self.x_max = ox + self.width * self.resolution
        self.y_min = oy
        self.y_max = oy + self.height * self.resolution

        self.bounds = [self.x_min, self.x_max, self.y_min, self.y_max]

    @classmethod
    def from_yaml(cls, yaml_path, inflation_radius_m=0.20, unknown_as_obstacle=True):
        yaml_path = Path(yaml_path).expanduser().resolve()

        with open(yaml_path, "r") as f:
            data = yaml.safe_load(f)

        image_path = Path(data["image"])

        if not image_path.is_absolute():
            image_path = yaml_path.parent / image_path

        resolution = float(data["resolution"])
        origin = data["origin"]
        negate = int(data.get("negate", 0))
        occupied_thresh = float(data.get("occupied_thresh", 0.65))
        free_thresh = float(data.get("free_thresh", 0.25))

        image = Image.open(image_path).convert("L")
        img = np.array(image, dtype=np.float32)

        if negate:
            occupancy_prob = img / 255.0
        else:
            occupancy_prob = (255.0 - img) / 255.0

        grid = np.zeros_like(occupancy_prob, dtype=np.uint8)
        grid[occupancy_prob > occupied_thresh] = 1

        unknown_mask = (occupancy_prob >= free_thresh) & (occupancy_prob <= occupied_thresh)

        if unknown_as_obstacle:
            grid[unknown_mask] = 1

        occ_map = cls(grid, resolution, origin)

        if inflation_radius_m > 0.0:
            cells = max(1, int(round(inflation_radius_m / resolution)))
            occ_map.grid = inflate_obstacles(occ_map.grid, cells)

        return occ_map

    def world_to_grid(self, x, y):
        ox, oy, _ = self.origin

        col = int(np.floor((x - ox) / self.resolution))
        row_from_bottom = int(np.floor((y - oy) / self.resolution))
        row = self.height - 1 - row_from_bottom

        return (row, col)

    def grid_to_world(self, node):
        row, col = node
        ox, oy, _ = self.origin

        x = ox + (col + 0.5) * self.resolution
        y = oy + (self.height - 1 - row + 0.5) * self.resolution

        return np.array([x, y], dtype=float)

    def in_bounds_grid(self, node):
        row, col = node
        return 0 <= row < self.height and 0 <= col < self.width

    def in_bounds_world(self, q):
        x, y = q
        return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max

    def is_free_grid(self, node):
        if not self.in_bounds_grid(node):
            return False

        row, col = node
        return self.grid[row, col] == 0

    def is_free_world_static(self, q):
        if not self.in_bounds_world(q):
            return False

        node = self.world_to_grid(q[0], q[1])
        return self.is_free_grid(node)

    def nearest_free_world(self, q, max_radius_cells=100):
        node = self.world_to_grid(q[0], q[1])

        if self.is_free_grid(node):
            return self.grid_to_world(node)

        queue = deque([node])
        visited = {node}

        while queue:
            current = queue.popleft()
            cr, cc = current

            if abs(cr - node[0]) > max_radius_cells or abs(cc - node[1]) > max_radius_cells:
                continue

            if self.is_free_grid(current):
                return self.grid_to_world(current)

            for dr in [-1, 0, 1]:
                for dc in [-1, 0, 1]:
                    if dr == 0 and dc == 0:
                        continue

                    nxt = (cr + dr, cc + dc)

                    if nxt in visited:
                        continue

                    if self.in_bounds_grid(nxt):
                        visited.add(nxt)
                        queue.append(nxt)

        return None


def inflate_obstacles(grid, inflation_cells):
    inflated = grid.copy()
    obstacles = np.argwhere(grid == 1)
    radius = int(inflation_cells)

    for row, col in obstacles:
        r0 = max(0, row - radius)
        r1 = min(grid.shape[0], row + radius + 1)
        c0 = max(0, col - radius)
        c1 = min(grid.shape[1], col + radius + 1)

        for rr in range(r0, r1):
            for cc in range(c0, c1):
                if np.hypot(rr - row, cc - col) <= radius:
                    inflated[rr, cc] = 1

    return inflated
