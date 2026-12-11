"""Incremental occupancy grid from robot pose and five range readings only.
No scenario obstacle list is accepted. Mapping uses ground-truth simulated pose;
pose estimation/SLAM is outside this phase.
"""
import heapq
import math
import numpy as np
from .core import W, H, MAX_RANGE, SENSOR_ANGLES

class SensorMap:
    def __init__(self, resolution=2.0, clearance=3.2):
        self.resolution = float(resolution)
        self.nx = int(W / resolution) + 1
        self.ny = int(H / resolution) + 1
        self.occupancy = np.zeros((self.nx, self.ny), dtype=np.int8)  # -1 free, 0 unknown, 1 occupied
        self.visits = np.zeros_like(self.occupancy, dtype=np.int32)
        self.clearance = clearance

    def cell(self, x, y):
        return (int(np.clip(round(x / self.resolution), 0, self.nx-1)),
                int(np.clip(round(y / self.resolution), 0, self.ny-1)))

    def update(self, x, y, heading, distances):
        self.visits[self.cell(x, y)] += 1
        for relative_angle, distance in zip(SENSOR_ANGLES, distances):
            angle = heading + float(relative_angle)
            d = float(np.clip(distance, 0, MAX_RANGE))
            # Ray tracing at subcell resolution; don't overwrite previously confirmed occupied cells.
            for r in np.arange(0, max(0, d - self.resolution * 0.55), self.resolution * 0.4):
                c = self.cell(x + r * math.cos(angle), y + r * math.sin(angle))
                if self.occupancy[c] != 1:
                    self.occupancy[c] = -1
            if d < MAX_RANGE - 0.3:
                ex, ey = x + d * math.cos(angle), y + d * math.sin(angle)
                if 0 < ex < W and 0 < ey < H:
                    self.occupancy[self.cell(ex, ey)] = 1

    def inflated(self):
        forbidden = self.occupancy == 1
        pad = int(math.ceil(self.clearance / self.resolution))
        result = forbidden.copy()
        for dx in range(-pad, pad + 1):
            for dy in range(-pad, pad + 1):
                if math.hypot(dx, dy) * self.resolution > self.clearance:
                    continue
                srcx = slice(max(0, -dx), min(self.nx, self.nx-dx))
                srcy = slice(max(0, -dy), min(self.ny, self.ny-dy))
                dstx = slice(max(0, dx), min(self.nx, self.nx+dx))
                dsty = slice(max(0, dy), min(self.ny, self.ny+dy))
                result[dstx, dsty] |= forbidden[srcx, srcy]
        result[0, :] = result[-1, :] = True
        result[:, 0] = result[:, -1] = True
        return result

    def path(self, start_xy, goal_xy, unknown_penalty=2.5):
        start = self.cell(*start_xy)
        goal = self.cell(*goal_xy)
        forbidden = self.inflated()
        forbidden[start] = False
        # Unknown cells are traversable but expensive: this is exploration, not a known-map guarantee.
        def heuristic(c): return math.hypot(c[0]-goal[0], c[1]-goal[1])
        q = [(heuristic(start), 0.0, start)]
        cost = {start: 0.0}
        parent = {}
        visited = set()
        while q:
            _, g, u = heapq.heappop(q)
            if u in visited: continue
            visited.add(u)
            if heuristic(u) <= 1.5:
                result = [u]
                while result[-1] in parent: result.append(parent[result[-1]])
                result.reverse()
                return [(cx*self.resolution, cy*self.resolution) for cx, cy in result[1:]]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if not dx and not dy: continue
                    v = (u[0]+dx, u[1]+dy)
                    if not (1 <= v[0] < self.nx-1 and 1 <= v[1] < self.ny-1): continue
                    if forbidden[v]: continue
                    if dx and dy and (forbidden[u[0]+dx, u[1]] or forbidden[u[0], u[1]+dy]): continue
                    step = math.hypot(dx, dy)
                    ng = g + step * (unknown_penalty if self.occupancy[v] == 0 else 1.0)
                    ng += min(self.visits[v], 10) * 0.12
                    if ng < cost.get(v, float('inf')):
                        cost[v] = ng
                        parent[v] = u
                        heapq.heappush(q, (ng + heuristic(v), ng, v))
        return []
