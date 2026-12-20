"""Patrol with a safe distance from three obstacles.

The robot visits checkpoints in turn. It keeps at least SAFE_DIST between its
centre and every block. Lidar hits are accumulated into an occupancy grid; A*
plans through the free space with that clearance, relaxed in steps when the
arena leaves no room. Keeps moving: if no route exists, it stops and reports it.

No ROS imports here, so the same code runs in the ROS node and in the offline
check script.
"""
import heapq
import math

import numpy as np

LIDAR_X = 0.015            # lidar offset from base_link along x, m
ROBOT_RADIUS = 0.23        # outline of the wheels around base_link, m

# Start pose in the world frame; the odom frame origin is the start pose.
START_WORLD = (-2.25, 0.0)
# Checkpoints in the world frame: one on the far side of each block.
CHECKPOINTS_WORLD = [(-0.95, -0.95),   # south of the blue block
                     (0.20, 1.20),     # north of the orange block
                     (2.25, -0.75)]    # east of the purple block
CHECKPOINTS = [(x - START_WORLD[0], y - START_WORLD[1]) for x, y in CHECKPOINTS_WORLD]
CHECKPOINT_RADIUS = 0.25   # reached when the robot is this close, m

SAFE_DIST = 0.50           # wanted distance from robot centre to a block surface, m
CLEARANCE_TIERS = (0.60, 0.50, 0.40, 0.30)   # relaxed one step at a time if needed, m

RES = 0.05                 # occupancy grid cell, m
X0, Y0 = -3.0, -2.5
NX, NY = 180, 100          # covers odom x in [-3, 6), y in [-2.5, 2.5)

V_MAX = 0.15               # m/s
W_MAX = 0.9                # rad/s
ANG_ACCEL = 0.8            # rad/s^2 used for turning; the drive allows 1.2
LOOKAHEAD = 0.25           # path-following look-ahead, m
REPLAN_TICKS = 10          # replan at least every 1 s (ticks are 0.1 s)
SKIP_TICKS = 50            # skip a checkpoint after 5 s without any route
STOP_DIST = 0.22           # stop if an obstacle is this close in front, m

NEIGHBOURS = [(1, 0), (-1, 0), (0, 1), (0, -1),
              (1, 1), (1, -1), (-1, 1), (-1, -1)]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _cell(x, y):
    ix = min(max(int(math.floor((x - X0) / RES)), 0), NX - 1)
    iy = min(max(int(math.floor((y - Y0) / RES)), 0), NY - 1)
    return ix, iy


def _centre(cell):
    return X0 + (cell[0] + 0.5) * RES, Y0 + (cell[1] + 0.5) * RES


def _shift_or(out, occ, dx, dy):
    """out[i + dx, j + dy] |= occ[i, j] for every valid i, j."""
    nx, ny = occ.shape
    out[max(dx, 0):nx + min(dx, 0), max(dy, 0):ny + min(dy, 0)] |= \
        occ[max(-dx, 0):nx + min(-dx, 0), max(-dy, 0):ny + min(-dy, 0)]


def _inflate(occ, radius_cells):
    """Cells whose centre lies within radius_cells of an occupied cell."""
    out = np.zeros_like(occ)
    r2 = radius_cells * radius_cells
    for dx in range(-radius_cells, radius_cells + 1):
        for dy in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy <= r2:
                _shift_or(out, occ, dx, dy)
    return out


def _astar(blocked, start, goal):
    """Cell path from start to goal (8-connected), or None."""
    def heur(c):
        return math.hypot(c[0] - goal[0], c[1] - goal[1])

    best = {start: 0.0}
    came = {start: None}
    heap = [(heur(start), 0.0, start)]
    while heap:
        _, g, cur = heapq.heappop(heap)
        if cur == goal:
            break
        if g > best[cur]:
            continue
        for dx, dy in NEIGHBOURS:
            nxt = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nxt[0] < NX and 0 <= nxt[1] < NY) or blocked[nxt]:
                continue
            ng = g + math.hypot(dx, dy)
            if ng < best.get(nxt, math.inf):
                best[nxt] = ng
                came[nxt] = cur
                heapq.heappush(heap, (ng + heur(nxt), ng, nxt))
    if goal not in came:
        return None
    path, c = [], goal
    while c is not None:
        path.append(c)
        c = came[c]
    return path[::-1]


def _turn_rate(err):
    """Angular velocity that turns by err without overshooting."""
    limit = min(W_MAX, math.sqrt(2.0 * ANG_ACCEL * abs(err)))
    return max(-limit, min(limit, 2.0 * err))


def _obstacle_ahead(points):
    if points.size == 0:
        return False
    return bool(np.any((points[:, 0] > 0) & (points[:, 0] < STOP_DIST)
                       & (np.abs(points[:, 1]) < ROBOT_RADIUS)))


class Navigator:
    def __init__(self):
        self.occ = np.zeros((NX, NY), dtype=bool)
        self.index = 0             # current checkpoint
        self.laps = 0
        self.path = []
        self.tier = None           # clearance of the current route, m
        self.ticks = 0
        self.plan_tick = -REPLAN_TICKS
        self.no_route_ticks = 0
        self.events = []           # messages for the ROS log

    def step(self, pose, points):
        """Return (linear, angular) velocity for one control cycle."""
        self.ticks += 1
        x, y, _ = pose
        self._map_scan(pose, points)

        tx, ty = CHECKPOINTS[self.index]
        if math.hypot(tx - x, ty - y) < CHECKPOINT_RADIUS:
            self._next_checkpoint('reached')
        elif self.no_route_ticks >= SKIP_TICKS:
            self._next_checkpoint('no route, skipped')

        tx, ty = CHECKPOINTS[self.index]
        if self.ticks - self.plan_tick >= REPLAN_TICKS:
            self._replan(pose, (tx, ty))
        if not self.path:
            self.no_route_ticks += 1
            return 0.0, 0.0
        self.no_route_ticks = 0
        return self._follow(pose, points)

    def _next_checkpoint(self, reason):
        self.events.append(f'checkpoint {self.index} {reason}')
        self.index = (self.index + 1) % len(CHECKPOINTS)
        if self.index == 0:
            self.laps += 1
        self.no_route_ticks = 0
        self.plan_tick = -REPLAN_TICKS

    def _map_scan(self, pose, points):
        if points.size == 0:
            return
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * points[:, 0] - s * points[:, 1]
        wy = y + s * points[:, 0] + c * points[:, 1]
        ix = np.floor((wx - X0) / RES).astype(int)
        iy = np.floor((wy - Y0) / RES).astype(int)
        ok = (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
        self.occ[ix[ok], iy[ok]] = True

    def _replan(self, pose, goal):
        self.plan_tick = self.ticks
        start = _cell(pose[0], pose[1])
        goal_cell = _cell(goal[0], goal[1])
        old_tier = self.tier
        self.path, self.tier = [], None
        for clearance in CLEARANCE_TIERS:
            blocked = _inflate(self.occ, round(clearance / RES))
            blocked[start] = False
            blocked[goal_cell] = False
            cells = _astar(blocked, start, goal_cell)
            if cells:
                self.path = [_centre(c) for c in cells]
                self.tier = clearance
                break
        if self.tier != old_tier:
            if self.tier is None:
                self.events.append('no route: stopped')
            else:
                self.events.append(f'route with clearance {self.tier:.2f} m')

    def _follow(self, pose, points):
        x, y, yaw = pose
        while len(self.path) > 1 and math.hypot(
                self.path[0][0] - x, self.path[0][1] - y) < LOOKAHEAD:
            self.path.pop(0)
        tx, ty = self.path[-1]
        for px, py in self.path:
            if math.hypot(px - x, py - y) >= LOOKAHEAD:
                tx, ty = px, py
                break
        heading = wrap(math.atan2(ty - y, tx - x) - yaw)
        v = V_MAX * max(0.0, 1.0 - abs(heading) / 0.6)
        if _obstacle_ahead(points):
            v = 0.0
        return v, _turn_rate(heading)
