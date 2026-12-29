#!/usr/bin/env python3
"""
Wavefront Frontier Detection (WFD)

Topics:
  Sub: /map                     (nav_msgs/OccupancyGrid, transient_local)
  Sub: /global_costmap/costmap  (nav_msgs/OccupancyGrid, optional clearance check)
  Sub: /explore/resume          (std_msgs/Bool) — False pauses, True resumes
  Pub: /explore/status          (std_msgs/String)
  Pub: /explore/frontiers       (visualization_msgs/MarkerArray)

Actions:
  Action: navigate_to_pose      (nav2_msgs/action/NavigateToPose)
  Action: spin                  (nav2_msgs/action/Spin, optional initial 360 deg sweep)
  Client: /explore/save         (std_srvs/Trigger, optional save on completion)
"""

import math
from collections import deque
from enum import Enum
from typing import List, Optional, Tuple

import numpy as np
import rclpy
import rclpy.time
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class ExploreState(Enum):
    WAITING_FOR_READY = "WAITING_FOR_READY"
    INITIAL_SPIN = "INITIAL_SPIN"
    EXPLORING = "EXPLORING"
    PAUSED = "PAUSED"
    RETURNING_HOME = "RETURNING_HOME"
    DONE = "DONE"


# 8-connected neighbor offsets (dx, dy)
_NEIGHBORS_8 = (
    (-1, -1), (0, -1), (1, -1),
    (-1, 0),           (1, 0),
    (-1, 1),  (0, 1),  (1, 1),
)


class Frontier:
    __slots__ = (
        "cells",
        "size_m",
        "centroid_xy",
        "goal_xy",
        "goal_yaw",
        "cost",
        "distance",
    )

    def __init__(
        self,
        cells: List[Tuple[int, int]],
        size_m: float,
        centroid_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        goal_yaw: float,
        distance: float,
        cost: float,
    ):
        self.cells = cells
        self.size_m = size_m
        self.centroid_xy = centroid_xy
        self.goal_xy = goal_xy
        self.goal_yaw = goal_yaw
        self.distance = distance
        self.cost = cost


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("frontier_explorer")

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("costmap_topic", "/global_costmap/costmap")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("robot_base_frame", "base_footprint")
        self.declare_parameter("planner_frequency", 1.0)

        self.declare_parameter("min_frontier_size", 0.50)
        self.declare_parameter("min_goal_distance", 0.35)
        self.declare_parameter("potential_scale", 1.0)
        self.declare_parameter("orientation_scale", 0.25)
        self.declare_parameter("gain_scale", 0.50)
        self.declare_parameter("current_goal_bonus", 1.25)
        self.declare_parameter("goal_switch_margin", 0.75)

        self.declare_parameter("free_value_max", 25)
        self.declare_parameter("occupied_value_min", 65)
        self.declare_parameter("costmap_clearance_threshold", 90)
        self.declare_parameter("safe_snap_radius_m", 1.0)

        self.declare_parameter("progress_timeout_sec", 20.0)
        self.declare_parameter("min_progress_dist", 0.25)
        self.declare_parameter("blacklist_radius", 0.60)
        self.declare_parameter("no_frontier_retries", 5)

        self.declare_parameter("initial_spin", True)
        self.declare_parameter("initial_spin_timeout_sec", 25.0)
        self.declare_parameter("return_home_on_done", True)
        self.declare_parameter("save_map_on_done", True)
        self.declare_parameter("visualize", True)

        self._map_topic = str(self.get_parameter("map_topic").value)
        self._costmap_topic = str(self.get_parameter("costmap_topic").value)
        self._global_frame = str(self.get_parameter("global_frame").value)
        self._base_frame = str(self.get_parameter("robot_base_frame").value)
        self._planner_freq = max(0.2, float(self.get_parameter("planner_frequency").value))

        self._min_frontier_size = float(self.get_parameter("min_frontier_size").value)
        self._min_goal_distance = float(self.get_parameter("min_goal_distance").value)
        self._potential_scale = float(self.get_parameter("potential_scale").value)
        self._orientation_scale = float(self.get_parameter("orientation_scale").value)
        self._gain_scale = float(self.get_parameter("gain_scale").value)
        self._current_goal_bonus = float(self.get_parameter("current_goal_bonus").value)
        self._goal_switch_margin = float(self.get_parameter("goal_switch_margin").value)

        self._free_max = int(self.get_parameter("free_value_max").value)
        self._occ_min = int(self.get_parameter("occupied_value_min").value)
        self._costmap_thresh = int(self.get_parameter("costmap_clearance_threshold").value)
        self._safe_snap_radius_m = float(self.get_parameter("safe_snap_radius_m").value)

        self._progress_timeout_sec = float(self.get_parameter("progress_timeout_sec").value)
        self._min_progress_dist = float(self.get_parameter("min_progress_dist").value)
        self._blacklist_radius = float(self.get_parameter("blacklist_radius").value)
        self._no_frontier_retries = max(1, int(self.get_parameter("no_frontier_retries").value))

        self._initial_spin = bool(self.get_parameter("initial_spin").value)
        self._initial_spin_timeout = float(self.get_parameter("initial_spin_timeout_sec").value)
        self._return_home_on_done = bool(self.get_parameter("return_home_on_done").value)
        self._save_map_on_done = bool(self.get_parameter("save_map_on_done").value)
        self._visualize = bool(self.get_parameter("visualize").value)

        # ── Map & Costmap Buffers ───────────────────────────────────────────
        self._map_msg: Optional[OccupancyGrid] = None
        self._map_grid: Optional[np.ndarray] = None
        self._costmap_msg: Optional[OccupancyGrid] = None
        self._costmap_grid: Optional[np.ndarray] = None

        # ── Exploration State ───────────────────────────────────────────────
        self._state = ExploreState.WAITING_FOR_READY
        self._home_pose: Optional[Tuple[float, float, float]] = None
        self._active_goal_xy: Optional[Tuple[float, float]] = None
        self._active_goal_handle = None
        self._active_spin_handle = None
        self._goal_seq = 0
        self._goal_in_flight = False
        self._spin_started_sec: Optional[float] = None
        self._spin_done = not self._initial_spin

        self._progress_ref_xy: Optional[Tuple[float, float]] = None
        self._progress_ref_sec: float = 0.0
        self._blacklist: List[Tuple[float, float]] = []
        self._no_frontier_count = 0
        self._last_frontiers: List[Frontier] = []

        # ── TF2 ─────────────────────────────────────────────────────────────
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ── Action / Service Clients ────────────────────────────────────────
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._spin_client = ActionClient(self, Spin, "spin")
        self._save_client = self.create_client(Trigger, "/explore/save")

        # ── Subscriptions ───────────────────────────────────────────────────
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        costmap_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, self._map_topic, self._on_map, map_qos)
        self.create_subscription(
            OccupancyGrid, self._costmap_topic, self._on_costmap, costmap_qos
        )
        self.create_subscription(Bool, "/explore/resume", self._on_resume, 10)

        # ── Publishers ──────────────────────────────────────────────────────
        self._status_pub = self.create_publisher(String, "/explore/status", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/explore/frontiers", 10)

        # ── Main Loop Timer ─────────────────────────────────────────────────
        self.create_timer(1.0 / self._planner_freq, self._tick)

        self.get_logger().info(
            "FrontierExplorer (WFD) initialized | "
            f"map={self._map_topic}, costmap={self._costmap_topic}, "
            f"min_frontier={self._min_frontier_size:.2f}m, "
            f"initial_spin={self._initial_spin}, "
            f"return_home={self._return_home_on_done}, "
            f"save_on_done={self._save_map_on_done}"
        )

    # ════════════════════════════════════════════════════════════════════════
    #  SUBSCRIPTION CALLBACKS
    # ════════════════════════════════════════════════════════════════════════

    def _on_map(self, msg: OccupancyGrid):
        self._map_msg = msg
        self._map_grid = np.asarray(msg.data, dtype=np.int16).reshape(
            (msg.info.height, msg.info.width)
        )

    def _on_costmap(self, msg: OccupancyGrid):
        self._costmap_msg = msg
        self._costmap_grid = np.asarray(msg.data, dtype=np.int16).reshape(
            (msg.info.height, msg.info.width)
        )

    def _on_resume(self, msg: Bool):
        if not msg.data:
            if self._state in (
                ExploreState.EXPLORING,
                ExploreState.INITIAL_SPIN,
                ExploreState.RETURNING_HOME,
            ):
                self.get_logger().info("[CMD] Pausing exploration.")
                self._cancel_active_actions()
                self._state = ExploreState.PAUSED
                self._publish_status("PAUSED")
        else:
            if self._state == ExploreState.PAUSED:
                self.get_logger().info("[CMD] Resuming exploration.")
                self._no_frontier_count = 0
                self._state = ExploreState.EXPLORING
                self._publish_status("EXPLORING")
            elif self._state == ExploreState.DONE:
                self.get_logger().info("[CMD] Restarting exploration (clearing blacklist).")
                self._blacklist.clear()
                self._no_frontier_count = 0
                self._state = ExploreState.EXPLORING
                self._publish_status("EXPLORING")

    # ════════════════════════════════════════════════════════════════════════
    #  TIME & TF HELPERS
    # ════════════════════════════════════════════════════════════════════════

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._global_frame,
                self._base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        return (t.x, t.y, yaw)

    @staticmethod
    def _world_to_grid(
        info, wx: float, wy: float
    ) -> Optional[Tuple[int, int]]:
        gx = int(math.floor((wx - info.origin.position.x) / info.resolution))
        gy = int(math.floor((wy - info.origin.position.y) / info.resolution))
        if 0 <= gx < info.width and 0 <= gy < info.height:
            return (gx, gy)
        return None

    @staticmethod
    def _grid_to_world(info, gx: int, gy: int) -> Tuple[float, float]:
        wx = info.origin.position.x + (gx + 0.5) * info.resolution
        wy = info.origin.position.y + (gy + 0.5) * info.resolution
        return (wx, wy)

    def _is_blacklisted(self, wx: float, wy: float) -> bool:
        r2 = self._blacklist_radius * self._blacklist_radius
        for bx, by in self._blacklist:
            dx = wx - bx
            dy = wy - by
            if dx * dx + dy * dy <= r2:
                return True
        return False

    def _add_blacklist(self, xy: Tuple[float, float], reason: str):
        if not self._is_blacklisted(xy[0], xy[1]):
            self._blacklist.append(xy)
            self.get_logger().warn(
                f"[BLACKLIST] Added ({xy[0]:.2f}, {xy[1]:.2f}) due to {reason} "
                f"(total={len(self._blacklist)})."
            )

    def _publish_status(self, text: str):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    # ════════════════════════════════════════════════════════════════════════
    #  MAIN STATE MACHINE TICK
    # ════════════════════════════════════════════════════════════════════════

    def _tick(self):
        if self._state == ExploreState.PAUSED:
            self._publish_status("PAUSED")
            return

        if self._state == ExploreState.DONE:
            self._publish_status("DONE")
            return

        if self._state == ExploreState.WAITING_FOR_READY:
            if self._map_msg is None or self._map_grid is None:
                self._publish_status("WAITING_FOR_READY: no /map yet")
                return
            pose = self._get_robot_pose()
            if pose is None:
                self._publish_status("WAITING_FOR_READY: TF map->base_footprint unavailable")
                return
            if not self._nav_client.server_is_ready():
                self._publish_status("WAITING_FOR_READY: waiting for navigate_to_pose server")
                return

            if self._home_pose is None:
                self._home_pose = pose
                self.get_logger().info(
                    f"[READY] Home pose recorded: ({pose[0]:.2f}, {pose[1]:.2f}, "
                    f"{math.degrees(pose[2]):.1f} deg)."
                )

            if not self._spin_done and self._spin_client.server_is_ready():
                self._start_initial_spin()
            else:
                if not self._spin_done:
                    self.get_logger().info(
                        "[READY] Spin server not ready; skipping initial spin."
                    )
                    self._spin_done = True
                self._state = ExploreState.EXPLORING
                self._publish_status("EXPLORING")
            return

        if self._state == ExploreState.INITIAL_SPIN:
            now = self._now_sec()
            if (
                self._spin_started_sec is not None
                and now - self._spin_started_sec > self._initial_spin_timeout
            ):
                self.get_logger().warn("[SPIN] Initial spin timed out; starting exploration.")
                self._cancel_spin()
                self._spin_done = True
                self._state = ExploreState.EXPLORING
            self._publish_status("INITIAL_SPIN")
            return

        if self._state == ExploreState.RETURNING_HOME:
            self._publish_status("RETURNING_HOME")
            return

        # ── EXPLORING ───────────────────────────────────────────────────────
        pose = self._get_robot_pose()
        if pose is None or self._map_msg is None or self._map_grid is None:
            return

        # Check progress timeout on active goal
        if self._active_goal_xy is not None:
            now = self._now_sec()
            if self._progress_ref_xy is None:
                self._progress_ref_xy = (pose[0], pose[1])
                self._progress_ref_sec = now
            else:
                moved = math.hypot(
                    pose[0] - self._progress_ref_xy[0],
                    pose[1] - self._progress_ref_xy[1],
                )
                if moved >= self._min_progress_dist:
                    self._progress_ref_xy = (pose[0], pose[1])
                    self._progress_ref_sec = now
                elif now - self._progress_ref_sec > self._progress_timeout_sec:
                    self.get_logger().warn(
                        f"[PROGRESS] Stalled for {self._progress_timeout_sec:.0f}s toward "
                        f"({self._active_goal_xy[0]:.2f}, {self._active_goal_xy[1]:.2f}). "
                        "Blacklisting and replanning."
                    )
                    self._add_blacklist(self._active_goal_xy, "progress_timeout")
                    self._cancel_nav_goal()

        # Detect frontiers via WFD
        frontiers = self._detect_frontiers_wfd(pose)
        self._last_frontiers = frontiers

        if not frontiers:
            if self._active_goal_xy is not None:
                # Let the current goal finish before counting down
                self._publish_markers(frontiers, None)
                self._publish_status("EXPLORING: finishing active goal")
                return

            self._no_frontier_count += 1
            self.get_logger().info(
                f"[EXPLORE] No valid frontiers ({self._no_frontier_count}/"
                f"{self._no_frontier_retries})."
            )
            self._publish_markers([], None)
            if self._no_frontier_count >= self._no_frontier_retries:
                self._finish_exploration()
            return

        self._no_frontier_count = 0
        best = frontiers[0]
        self._publish_markers(frontiers, best)

        # Avoid resending practically the same goal if it's already active
        if self._active_goal_xy is not None and self._goal_in_flight:
            diff = math.hypot(
                best.goal_xy[0] - self._active_goal_xy[0],
                best.goal_xy[1] - self._active_goal_xy[1],
            )
            if diff <= self._goal_switch_margin:
                self._publish_status(
                    f"EXPLORING: {len(frontiers)} frontiers | "
                    f"target=({self._active_goal_xy[0]:.2f}, {self._active_goal_xy[1]:.2f})"
                )
                return

        self._send_nav_goal(best.goal_xy[0], best.goal_xy[1], best.goal_yaw, is_home=False)
        self._publish_status(
            f"EXPLORING: {len(frontiers)} frontiers | "
            f"target=({best.goal_xy[0]:.2f}, {best.goal_xy[1]:.2f}) "
            f"size={best.size_m:.2f}m dist={best.distance:.2f}m"
        )

    # ════════════════════════════════════════════════════════════════════════
    #  WAVEFRONT FRONTIER DETECTION (WFD)
    # ════════════════════════════════════════════════════════════════════════

    def _is_free(self, grid: np.ndarray, x: int, y: int) -> bool:
        val = int(grid[y, x])
        return 0 <= val <= self._free_max

    def _is_occupied(self, grid: np.ndarray, x: int, y: int) -> bool:
        return int(grid[y, x]) >= self._occ_min

    def _is_unknown(self, grid: np.ndarray, x: int, y: int) -> bool:
        return int(grid[y, x]) == -1

    def _has_occupied_neighbor(
        self, grid: np.ndarray, w: int, h: int, x: int, y: int
    ) -> bool:
        for dx, dy in _NEIGHBORS_8:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and self._is_occupied(grid, nx, ny):
                return True
        return False

    def _is_frontier_cell(
        self, grid: np.ndarray, w: int, h: int, x: int, y: int
    ) -> bool:
        if not self._is_free(grid, x, y):
            return False
        has_unknown = False
        for dx, dy in _NEIGHBORS_8:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h:
                if self._is_occupied(grid, nx, ny):
                    return False
                if self._is_unknown(grid, nx, ny):
                    has_unknown = True
        return has_unknown

    def _find_seed_free_cell(
        self, grid: np.ndarray, info, start_x: int, start_y: int
    ) -> Optional[Tuple[int, int]]:
        w, h = info.width, info.height
        if self._is_free(grid, start_x, start_y):
            return (start_x, start_y)

        max_r = max(1, int(math.ceil(0.6 / info.resolution)))
        best = None
        best_d2 = max_r * max_r + 1
        for dy in range(-max_r, max_r + 1):
            ny = start_y + dy
            if not (0 <= ny < h):
                continue
            for dx in range(-max_r, max_r + 1):
                nx = start_x + dx
                if not (0 <= nx < w):
                    continue
                d2 = dx * dx + dy * dy
                if d2 < best_d2 and self._is_free(grid, nx, ny):
                    best_d2 = d2
                    best = (nx, ny)
        return best

    def _is_costmap_safe(self, wx: float, wy: float) -> bool:
        if self._costmap_msg is None or self._costmap_grid is None:
            return True
        cell = self._world_to_grid(self._costmap_msg.info, wx, wy)
        if cell is None:
            return True
        cost = int(self._costmap_grid[cell[1], cell[0]])
        return 0 <= cost < self._costmap_thresh

    def _snap_to_safe_goal(
        self,
        grid: np.ndarray,
        info,
        start_cell: Tuple[int, int],
        robot_xy: Tuple[float, float],
    ) -> Optional[Tuple[float, float]]:
        w, h = info.width, info.height
        max_r = max(1, int(math.ceil(self._safe_snap_radius_m / info.resolution)))
        sx, sy = start_cell

        queue = deque([(sx, sy)])
        visited = {(sx, sy)}
        while queue:
            cx, cy = queue.popleft()
            wx, wy = self._grid_to_world(info, cx, cy)
            if (
                self._is_free(grid, cx, cy)
                and not self._has_occupied_neighbor(grid, w, h, cx, cy)
                and self._is_costmap_safe(wx, wy)
                and not self._is_blacklisted(wx, wy)
                and math.hypot(wx - robot_xy[0], wy - robot_xy[1]) >= self._min_goal_distance
            ):
                return (wx, wy)

            for dx, dy in _NEIGHBORS_8:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if (nx, ny) in visited:
                    continue
                if abs(nx - sx) > max_r or abs(ny - sy) > max_r:
                    continue
                if (nx - sx) ** 2 + (ny - sy) ** 2 > max_r * max_r:
                    continue
                if not self._is_occupied(grid, nx, ny):
                    visited.add((nx, ny))
                    queue.append((nx, ny))
        return None

    def _compute_unknown_facing_yaw(
        self, grid: np.ndarray, w: int, h: int, cells: List[Tuple[int, int]], fallback_yaw: float
    ) -> float:
        vx = 0.0
        vy = 0.0
        for cx, cy in cells:
            for dx, dy in _NEIGHBORS_8:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < w and 0 <= ny < h and self._is_unknown(grid, nx, ny):
                    vx += dx
                    vy += dy
        if abs(vx) < 1e-6 and abs(vy) < 1e-6:
            return fallback_yaw
        return math.atan2(vy, vx)

    def _detect_frontiers_wfd(
        self, robot_pose: Tuple[float, float, float]
    ) -> List[Frontier]:
        msg = self._map_msg
        grid = self._map_grid
        info = msg.info
        w, h = info.width, info.height
        res = info.resolution
        rx, ry, ryaw = robot_pose

        robot_cell = self._world_to_grid(info, rx, ry)
        if robot_cell is None:
            return []
        seed = self._find_seed_free_cell(grid, info, robot_cell[0], robot_cell[1])
        if seed is None:
            return []

        # State flags per cell (uint8 bitmask for fast NumPy allocation)
        MAP_OPEN = 1
        MAP_CLOSE = 2
        FRONTIER_OPEN = 4
        FRONTIER_CLOSE = 8
        state = np.zeros((h, w), dtype=np.uint8)

        # Precompute boolean masks once per tick for speed
        min_cells = max(2, int(math.ceil(self._min_frontier_size / res)))

        map_q = deque([seed])
        state[seed[1], seed[0]] |= MAP_OPEN

        raw_clusters: List[List[Tuple[int, int]]] = []

        while map_q:
            px, py = map_q.popleft()
            if state[py, px] & MAP_CLOSE:
                continue

            if self._is_frontier_cell(grid, w, h, px, py) and not (
                state[py, px] & FRONTIER_CLOSE
            ):
                # Inner BFS to group this connected frontier component
                f_q = deque([(px, py)])
                state[py, px] |= FRONTIER_OPEN
                cluster: List[Tuple[int, int]] = []

                while f_q:
                    qx, qy = f_q.popleft()
                    if state[qy, qx] & (MAP_CLOSE | FRONTIER_CLOSE):
                        continue
                    if self._is_frontier_cell(grid, w, h, qx, qy):
                        cluster.append((qx, qy))
                        for dx, dy in _NEIGHBORS_8:
                            nx, ny = qx + dx, qy + dy
                            if not (0 <= nx < w and 0 <= ny < h):
                                continue
                            if state[ny, nx] & (FRONTIER_OPEN | FRONTIER_CLOSE | MAP_CLOSE):
                                continue
                            if self._is_frontier_cell(grid, w, h, nx, ny):
                                state[ny, nx] |= FRONTIER_OPEN
                                f_q.append((nx, ny))
                    state[qy, qx] |= FRONTIER_CLOSE

                if len(cluster) >= min_cells:
                    raw_clusters.append(cluster)

                for cx, cy in cluster:
                    state[cy, cx] |= MAP_CLOSE

            for dx, dy in _NEIGHBORS_8:
                nx, ny = px + dx, py + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if state[ny, nx] & (MAP_OPEN | MAP_CLOSE):
                    continue
                if self._is_free(grid, nx, ny):
                    state[ny, nx] |= MAP_OPEN
                    map_q.append((nx, ny))

            state[py, px] |= MAP_CLOSE

        # Evaluate and filter clusters
        frontiers: List[Frontier] = []
        for cells in raw_clusters:
            size_m = len(cells) * res
            arr = np.asarray(cells, dtype=np.float64)
            cx_grid = float(np.mean(arr[:, 0]))
            cy_grid = float(np.mean(arr[:, 1]))
            centroid_xy = self._grid_to_world(info, int(round(cx_grid)), int(round(cy_grid)))

            # Representative cell closest to centroid (handles curved/L-shaped frontiers)
            d2 = (arr[:, 0] - cx_grid) ** 2 + (arr[:, 1] - cy_grid) ** 2
            rep_idx = int(np.argmin(d2))
            rep_cell = cells[rep_idx]

            goal_xy = self._snap_to_safe_goal(grid, info, rep_cell, (rx, ry))
            if goal_xy is None:
                continue

            dx = goal_xy[0] - rx
            dy = goal_xy[1] - ry
            dist = math.hypot(dx, dy)
            travel_yaw = math.atan2(dy, dx)
            yaw_err = abs(_normalize_angle(travel_yaw - ryaw))
            goal_yaw = self._compute_unknown_facing_yaw(grid, w, h, cells, travel_yaw)

            cost = (
                self._potential_scale * dist
                + self._orientation_scale * yaw_err
                - self._gain_scale * size_m
            )

            # Hysteresis bonus for continuing toward the currently active target
            if self._active_goal_xy is not None:
                if (
                    math.hypot(
                        goal_xy[0] - self._active_goal_xy[0],
                        goal_xy[1] - self._active_goal_xy[1],
                    )
                    <= 1.0
                ):
                    cost -= self._current_goal_bonus

            frontiers.append(
                Frontier(
                    cells=cells,
                    size_m=size_m,
                    centroid_xy=centroid_xy,
                    goal_xy=goal_xy,
                    goal_yaw=goal_yaw,
                    distance=dist,
                    cost=cost,
                )
            )

        frontiers.sort(key=lambda f: f.cost)
        return frontiers

    # ════════════════════════════════════════════════════════════════════════
    #  NAV2 ACTIONS (INITIAL SPIN & NAVIGATE TO POSE)
    # ════════════════════════════════════════════════════════════════════════

    def _start_initial_spin(self):
        self._state = ExploreState.INITIAL_SPIN
        self._spin_started_sec = self._now_sec()
        goal = Spin.Goal()
        goal.target_yaw = 6.283185
        self.get_logger().info("[SPIN] Performing initial 360 deg scan to seed 2D/3D maps...")
        future = self._spin_client.send_goal_async(goal)
        future.add_done_callback(self._on_spin_response)

    def _on_spin_response(self, future):
        try:
            handle = future.result()
        except Exception as ex:
            self.get_logger().warn(f"[SPIN] Failed to send spin goal: {ex}")
            self._finish_spin()
            return

        if not handle.accepted:
            self.get_logger().warn("[SPIN] Spin goal rejected; proceeding to exploration.")
            self._finish_spin()
            return

        self._active_spin_handle = handle
        handle.get_result_async().add_done_callback(self._on_spin_result)

    def _on_spin_result(self, future):
        self._active_spin_handle = None
        if self._state == ExploreState.INITIAL_SPIN:
            self.get_logger().info("[SPIN] Initial sweep complete; starting frontier exploration.")
            self._finish_spin()

    def _finish_spin(self):
        self._spin_done = True
        self._spin_started_sec = None
        if self._state == ExploreState.INITIAL_SPIN:
            self._state = ExploreState.EXPLORING

    def _cancel_spin(self):
        if self._active_spin_handle is not None:
            self._active_spin_handle.cancel_goal_async()
            self._active_spin_handle = None

    def _send_nav_goal(self, wx: float, wy: float, yaw: float, is_home: bool):
        self._goal_seq += 1
        seq = self._goal_seq

        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self._global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wx
        pose.pose.position.y = wy
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose

        self._active_goal_xy = (wx, wy)
        self._goal_in_flight = True
        self._progress_ref_xy = None
        self._progress_ref_sec = self._now_sec()

        tag = "HOME" if is_home else "NAV"
        self.get_logger().info(
            f"[{tag}] Sending goal ({wx:.2f}, {wy:.2f}, yaw={math.degrees(yaw):.0f} deg) "
            f"[seq={seq}]"
        )
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda fut, s=seq, h=is_home, xy=(wx, wy): self._on_nav_response(fut, s, h, xy))

    def _on_nav_response(self, future, seq: int, is_home: bool, xy: Tuple[float, float]):
        if seq != self._goal_seq:
            return
        try:
            handle = future.result()
        except Exception as ex:
            self.get_logger().error(f"[NAV] Goal send error: {ex}")
            self._goal_in_flight = False
            self._active_goal_xy = None
            if not is_home:
                self._add_blacklist(xy, "send_exception")
            else:
                self._enter_done()
            return

        if not handle.accepted:
            self.get_logger().warn(f"[NAV] Goal ({xy[0]:.2f}, {xy[1]:.2f}) rejected by Nav2.")
            self._goal_in_flight = False
            self._active_goal_xy = None
            if not is_home:
                self._add_blacklist(xy, "goal_rejected")
            else:
                self._enter_done()
            return

        self._active_goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda fut, s=seq, h=is_home, gxy=xy: self._on_nav_result(fut, s, h, gxy)
        )

    def _on_nav_result(self, future, seq: int, is_home: bool, xy: Tuple[float, float]):
        if seq != self._goal_seq:
            return

        self._active_goal_handle = None
        self._active_goal_xy = None
        self._goal_in_flight = False

        try:
            status = future.result().status
        except Exception as ex:
            self.get_logger().error(f"[NAV] Result error: {ex}")
            status = GoalStatus.STATUS_ABORTED

        if is_home:
            self.get_logger().info(f"[HOME] Return-home finished with status={status}.")
            self._enter_done()
            return

        if self._state != ExploreState.EXPLORING:
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f"[NAV] Reached frontier ({xy[0]:.2f}, {xy[1]:.2f})."
            )
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(
                f"[NAV] Goal ({xy[0]:.2f}, {xy[1]:.2f}) canceled."
            )
        else:
            self.get_logger().warn(
                f"[NAV] Goal ({xy[0]:.2f}, {xy[1]:.2f}) failed (status={status})."
            )
            self._add_blacklist(xy, f"status_{status}")

    def _cancel_nav_goal(self):
        self._goal_seq += 1
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None
        self._active_goal_xy = None
        self._goal_in_flight = False
        self._progress_ref_xy = None

    def _cancel_active_actions(self):
        self._cancel_spin()
        self._cancel_nav_goal()

    # ════════════════════════════════════════════════════════════════════════
    #  COMPLETION (SAVE MAP & OPTIONAL RETURN HOME)
    # ════════════════════════════════════════════════════════════════════════

    def _finish_exploration(self):
        self.get_logger().info("[DONE] No remaining reachable frontiers. Exploration complete!")
        if self._save_map_on_done:
            self._call_map_saver()

        if self._return_home_on_done and self._home_pose is not None:
            self._state = ExploreState.RETURNING_HOME
            hx, hy, hyaw = self._home_pose
            self._send_nav_goal(hx, hy, hyaw, is_home=True)
        else:
            self._enter_done()

    def _enter_done(self):
        self._state = ExploreState.DONE
        self._publish_status("DONE")
        self.get_logger().info(
            "[DONE] Exploration finished. Publish True to /explore/resume to restart."
        )

    def _call_map_saver(self):
        if not self._save_client.service_is_ready():
            self.get_logger().warn("[SAVE] /explore/save service not available; skipping auto-save.")
            return
        future = self._save_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_save_done)

    def _on_save_done(self, future):
        try:
            res = future.result()
            if res.success:
                self.get_logger().info(f"[SAVE] {res.message}")
            else:
                self.get_logger().warn(f"[SAVE] Failed: {res.message}")
        except Exception as ex:
            self.get_logger().warn(f"[SAVE] Service call error: {ex}")

    # ════════════════════════════════════════════════════════════════════════
    #  RVIZ VISUALIZATION
    # ════════════════════════════════════════════════════════════════════════

    def _publish_markers(
        self, frontiers: List[Frontier], best: Optional[Frontier]
    ):
        if not self._visualize or self._map_msg is None:
            return

        now = self.get_clock().now().to_msg()
        info = self._map_msg.info
        arr = MarkerArray()

        # Clear previous markers cleanly
        clear = Marker()
        clear.header.frame_id = self._global_frame
        clear.header.stamp = now
        clear.ns = "frontiers"
        clear.id = 0
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        # Frontier cluster cells (cyan)
        cells_marker = Marker()
        cells_marker.header.frame_id = self._global_frame
        cells_marker.header.stamp = now
        cells_marker.ns = "frontiers"
        cells_marker.id = 1
        cells_marker.type = Marker.CUBE_LIST
        cells_marker.action = Marker.ADD
        cells_marker.scale.x = info.resolution
        cells_marker.scale.y = info.resolution
        cells_marker.scale.z = 0.05
        cells_marker.color = ColorRGBA(r=0.0, g=0.85, b=1.0, a=0.7)
        for f in frontiers:
            for gx, gy in f.cells:
                wx, wy = self._grid_to_world(info, gx, gy)
                cells_marker.points.append(Point(x=wx, y=wy, z=0.05))
        if cells_marker.points:
            arr.markers.append(cells_marker)

        # Candidate goal points (yellow spheres)
        goals_marker = Marker()
        goals_marker.header.frame_id = self._global_frame
        goals_marker.header.stamp = now
        goals_marker.ns = "frontiers"
        goals_marker.id = 2
        goals_marker.type = Marker.SPHERE_LIST
        goals_marker.action = Marker.ADD
        goals_marker.scale.x = 0.16
        goals_marker.scale.y = 0.16
        goals_marker.scale.z = 0.16
        goals_marker.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.9)
        for f in frontiers:
            goals_marker.points.append(Point(x=f.goal_xy[0], y=f.goal_xy[1], z=0.12))
        if goals_marker.points:
            arr.markers.append(goals_marker)

        # Selected best target (red arrow)
        if best is not None:
            arrow = Marker()
            arrow.header.frame_id = self._global_frame
            arrow.header.stamp = now
            arrow.ns = "frontiers"
            arrow.id = 3
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = best.goal_xy[0]
            arrow.pose.position.y = best.goal_xy[1]
            arrow.pose.position.z = 0.20
            qx, qy, qz, qw = _yaw_to_quat(best.goal_yaw)
            arrow.pose.orientation.x = qx
            arrow.pose.orientation.y = qy
            arrow.pose.orientation.z = qz
            arrow.pose.orientation.w = qw
            arrow.scale.x = 0.45
            arrow.scale.y = 0.08
            arrow.scale.z = 0.08
            arrow.color = ColorRGBA(r=1.0, g=0.15, b=0.15, a=1.0)
            arr.markers.append(arrow)

        # Blacklisted points (gray spheres)
        if self._blacklist:
            bl = Marker()
            bl.header.frame_id = self._global_frame
            bl.header.stamp = now
            bl.ns = "frontiers"
            bl.id = 4
            bl.type = Marker.SPHERE_LIST
            bl.action = Marker.ADD
            bl.scale.x = 0.18
            bl.scale.y = 0.18
            bl.scale.z = 0.18
            bl.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.7)
            for bx, by in self._blacklist:
                bl.points.append(Point(x=bx, y=by, z=0.10))
            arr.markers.append(bl)

        self._marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_active_actions()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
