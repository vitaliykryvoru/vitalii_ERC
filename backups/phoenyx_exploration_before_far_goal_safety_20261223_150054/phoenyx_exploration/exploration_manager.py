import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from action_msgs.msg import GoalStatus

from tf2_ros import Buffer, TransformListener, TransformException

from .decision_logger import DecisionLogger


class ExplorationManager(Node):
    """Frontier exploration manager for Phoenyx-I.

    The node periodically evaluates frontiers even while NavigateToPose is
    active. It only preempts the active goal when a clearly better candidate
    is found. All waits for action results are asynchronous and bounded by
    wall-clock timeouts.
    """

    def __init__(self):
        super().__init__("exploration_manager")

        # ROS 2 declares use_sim_time automatically. Do not declare it again.
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("odom_topic", "/osr/odom")
        self.declare_parameter("imu_topic", "/imu_plugin/out")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("checkpoint_distance", 1.5)
        self.declare_parameter("candidate_spacing", 0.5)
        self.declare_parameter("max_candidates", 50)
        self.declare_parameter("visited_radius", 0.7)
        self.declare_parameter("goal_tolerance", 0.35)
        self.declare_parameter("recheck_interval", 1.0)
        self.declare_parameter("decision_log_path", "/home/student/ir_ws/logs/phoenyx_decisions.jsonl")
        self.declare_parameter("path_timeout_sec", 5.0)
        self.declare_parameter("planning_cycle_timeout_sec", 12.0)
        self.declare_parameter("wall_clearance", 0.10)
        self.declare_parameter("footprint_length", 0.76)
        self.declare_parameter("footprint_width", 0.66)
        self.declare_parameter("occupancy_threshold", 50)
        self.declare_parameter("goal_standoff_extra", 0.05)
        self.declare_parameter("old_point_route_clearance", 0.40)
        self.declare_parameter("old_point_route_skip_start", 0.75)
        self.declare_parameter("replan_while_navigating", True)
        self.declare_parameter("minimum_replan_interval", 3.0)
        self.declare_parameter("minimum_goal_improvement", 1.0)
        self.declare_parameter("minimum_goal_change_distance", 0.75)
        self.declare_parameter("dead_end_confirmations", 2)
        self.declare_parameter("frontier_width_weight", 0.10)
        self.declare_parameter("max_visited_goals", 500)
        self.declare_parameter("failed_goal_retry_period", 30.0)
        self.declare_parameter("imu_spin_rate_threshold", 0.35)
        self.declare_parameter("odom_spin_linear_speed_threshold", 0.03)
        self.declare_parameter("initial_old_point_distance", 2.0)
        self.declare_parameter("old_point_goal_separation", 0.8)
        self.declare_parameter("center_search_lateral_range", 0.6)
        self.declare_parameter("center_search_backward_range", 0.5)
        self.declare_parameter("center_search_step", 0.1)

        get = lambda name: self.get_parameter(name).value
        self.robot_frame = get("robot_frame")
        self.global_frame = get("global_frame")
        self.checkpoint_distance = float(get("checkpoint_distance"))
        self.candidate_spacing = float(get("candidate_spacing"))
        self.max_candidates = int(get("max_candidates"))
        self.visited_radius = float(get("visited_radius"))
        self.goal_tolerance = float(get("goal_tolerance"))
        self.recheck_interval = max(0.25, float(get("recheck_interval")))
        self.path_timeout_sec = max(0.5, float(get("path_timeout_sec")))
        self.planning_cycle_timeout_sec = max(2.0, float(get("planning_cycle_timeout_sec")))
        self.wall_clearance = max(0.0, float(get("wall_clearance")))
        self.footprint_length = float(get("footprint_length"))
        self.footprint_width = float(get("footprint_width"))
        self.occupancy_threshold = int(get("occupancy_threshold"))
        self.goal_standoff_extra = float(get("goal_standoff_extra"))
        self.old_point_route_clearance = float(get("old_point_route_clearance"))
        self.old_point_route_skip_start = float(get("old_point_route_skip_start"))
        self.replan_while_navigating = bool(get("replan_while_navigating"))
        self.minimum_replan_interval = max(0.5, float(get("minimum_replan_interval")))
        self.minimum_goal_improvement = float(get("minimum_goal_improvement"))
        self.minimum_goal_change_distance = float(get("minimum_goal_change_distance"))
        self.dead_end_confirmations = max(1, int(get("dead_end_confirmations")))
        self.frontier_width_weight = float(get("frontier_width_weight"))
        self.max_visited_goals = max(10, int(get("max_visited_goals")))
        self.failed_goal_retry_period = max(1.0, float(get("failed_goal_retry_period")))
        self.imu_spin_rate_threshold = max(0.05, float(get("imu_spin_rate_threshold")))
        self.odom_spin_linear_speed_threshold = max(0.005, float(get("odom_spin_linear_speed_threshold")))
        self.initial_old_point_distance = max(0.5, float(get("initial_old_point_distance")))
        self.old_point_goal_separation = max(0.0, float(get("old_point_goal_separation")))
        self.center_search_lateral_range = max(0.0, float(get("center_search_lateral_range")))
        self.center_search_backward_range = max(0.0, float(get("center_search_backward_range")))
        self.center_search_step = max(0.05, float(get("center_search_step")))

        if self.footprint_length <= 0.0 or self.footprint_width <= 0.0:
            raise ValueError("Footprint dimensions must be positive.")

        self.map_msg = None
        self.map_revision = 0
        self._last_map_signature = None

        self.checkpoints = []
        self.old_point = None
        self._pending_old_point_candidate = None
        # Checkpoints are created from translational odometry, not TF pose
        # changes. IMU yaw rate is used to reject small spin-induced drift.
        self._last_odom_xy = None
        self._last_odom_stamp = None
        self._imu_angular_z = 0.0
        self._last_spin_ignore_log_wall = 0.0
        self._translation_since_checkpoint = 0.0
        self._initial_old_point_pending = False
        self._initial_old_point_last_map_revision = -1
        self.visited_goals = deque(maxlen=self.max_visited_goals)
        self.failed_goals = deque(maxlen=100)

        self.frontier_candidates = []
        self.evaluating_candidate = None
        self.active_goal = None
        self.active_goal_score = None
        self.active_goal_returning = False
        self.old_point_path = []

        self.navigation_goal_handle = None
        self.navigation_in_progress = False
        self.navigation_request_pending = False
        self.navigation_sequence = 0
        self.pending_replacement = None

        self.planning_active = False
        self.planning_candidates = []
        self.best_candidate = None
        self.best_candidate_score = float("-inf")
        self.best_path_length = 0.0
        self._path_mode = None
        self._path_candidate = None
        self._path_goal_handle = None
        self._path_request_id = 0
        self._path_deadline_wall = None
        self._plan_started_wall = 0.0
        self._planning_deadline_wall = None
        self._last_plan_wall = 0.0
        self._last_goal_change_wall = 0.0
        self._no_candidate_cycles = 0
        self._last_empty_map_revision = None
        self._last_snapshot_wall = None
        self._last_snapshot_ros = None
        self.returning_to_checkpoint = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.odom_sub = self.create_subscription(
            Odometry, get("odom_topic"), self.odom_callback, 20
        )
        self.imu_sub = self.create_subscription(
            Imu, get("imu_topic"), self.imu_callback, 50
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            get("map_topic"),
            self.map_callback,
            map_qos,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/exploration/markers", 10
        )

        self.path_client = ActionClient(
            self, ComputePathToPose, "/compute_path_to_pose"
        )
        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose"
        )

        self.decision_logger = DecisionLogger(self, get("decision_log_path"))

        # Steady-clock timers continue at real-time intervals even if /clock
        # runs slower or pauses. Message stamps still use ROS simulation time.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.control_timer = self.create_timer(
            self.recheck_interval, self.control_loop, clock=steady
        )
        self.timeout_timer = self.create_timer(
            0.10, self.check_action_timeout, clock=steady
        )
        self.snapshot_timer = self.create_timer(
            1.0, self.log_snapshot, clock=steady
        )

        self.get_logger().info("Exploration Manager started.")
        self.decision_logger.write(
            "manager_started",
            recheck_interval=self.recheck_interval,
            wall_clearance=self.wall_clearance,
            footprint=[self.footprint_length, self.footprint_width],
            odom_topic=get("odom_topic"),
            imu_topic=get("imu_topic"),
        )

    # ------------------------------------------------------------------
    # Time, map, TF and geometry
    # ------------------------------------------------------------------

    def map_callback(self, msg):
        self.map_msg = msg
        signature = hash(bytes(int(v) + 1 for v in msg.data))
        if signature != self._last_map_signature:
            self._last_map_signature = signature
            self.map_revision += 1
            self._no_candidate_cycles = 0

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_frame,
                rclpy.time.Time(),
            )
            t = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            return float(t.x), float(t.y), yaw
        except TransformException as exc:
            self.decision_logger.write("tf_unavailable", error=str(exc))
            return None

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    @staticmethod
    def distance(a, b):
        return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))

    def imu_callback(self, msg):
        self._imu_angular_z = float(msg.angular_velocity.z)

    def odom_callback(self, msg):
        """Accumulate estimated chassis translation from wheel odometry.

        Prefer the planar wheel-odometry twist integrated over message time.
        During a spin, a nonzero IMU yaw rate plus near-zero planar velocity is
        treated as rotation, not travelled distance. Translation while turning
        remains counted because planar linear velocity is still integrated.
        Pose displacement is a fallback when a usable message interval is not
        available and the robot is not spinning.
        """
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        current = (x, y)
        now_wall = time.monotonic()
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

        if self._last_odom_xy is None:
            self._last_odom_xy = current
            self._last_odom_stamp = stamp if stamp > 0.0 else None
            self._last_odom_wall = now_wall
            return

        pose_delta = self.distance(current, self._last_odom_xy)
        self._last_odom_xy = current
        if stamp > 0.0 and self._last_odom_stamp is not None:
            dt = stamp - self._last_odom_stamp
        else:
            dt = now_wall - getattr(self, "_last_odom_wall", now_wall)
        self._last_odom_stamp = stamp if stamp > 0.0 else None
        self._last_odom_wall = now_wall

        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        planar_speed = math.hypot(vx, vy)
        spinning = abs(self._imu_angular_z) >= self.imu_spin_rate_threshold

        if dt > 0.0 and dt <= 0.5:
            if spinning and planar_speed < self.odom_spin_linear_speed_threshold:
                if now_wall - self._last_spin_ignore_log_wall >= 1.0:
                    self.decision_logger.write(
                        "odom_spin_translation_ignored",
                        planar_speed=round(planar_speed, 4),
                        imu_angular_z=round(self._imu_angular_z, 4),
                        pose_delta=round(pose_delta, 4),
                    )
                    self._last_spin_ignore_log_wall = now_wall
                return
            travelled = planar_speed * dt if planar_speed > 0.001 else pose_delta
        elif spinning:
            # Without a reliable time interval, do not interpret small pose
            # drift during a spin as wheel travel.
            if now_wall - self._last_spin_ignore_log_wall >= 1.0:
                self.decision_logger.write(
                    "odom_spin_pose_delta_ignored",
                    pose_delta=round(pose_delta, 4),
                    imu_angular_z=round(self._imu_angular_z, 4),
                )
                self._last_spin_ignore_log_wall = now_wall
            return
        else:
            travelled = pose_delta

        if travelled > 0.0005:
            self._translation_since_checkpoint += travelled

    def ensure_initial_old_point(self, robot):
        """Create the initial Old Point 2 m behind only after map and Nav2 checks."""
        if self.old_point is not None or self._initial_old_point_pending or self.navigation_in_progress:
            return
        if self._initial_old_point_last_map_revision == self.map_revision:
            return

        rx, ry, yaw = robot
        target_x = rx - self.initial_old_point_distance * math.cos(yaw)
        target_y = ry - self.initial_old_point_distance * math.sin(yaw)
        lateral_x, lateral_y = -math.sin(yaw), math.cos(yaw)
        offsets = [0.0, -0.15, 0.15, -0.30, 0.30]
        candidate = None
        for offset in offsets:
            x = target_x + lateral_x * offset
            y = target_y + lateral_y * offset
            if self.footprint_is_clear(x, y, yaw):
                candidate = (x, y)
                break

        if candidate is None:
            self._initial_old_point_last_map_revision = self.map_revision
            self.decision_logger.write(
                "initial_old_point_not_safe_yet",
                target=[target_x, target_y],
                map_revision=self.map_revision,
            )
            return

        if not self.path_client.server_is_ready():
            return
        self._initial_old_point_last_map_revision = self.map_revision
        self._initial_old_point_pending = True
        self.decision_logger.write(
            "initial_old_point_route_check",
            candidate=list(candidate),
            requested_distance=self.initial_old_point_distance,
        )
        self.send_path_request(
            self.make_pose(candidate[0], candidate[1], yaw),
            mode="initial_old_point",
            candidate={"x": candidate[0], "y": candidate[1], "yaw": yaw},
        )

    def update_checkpoints(self, x, y, yaw):
        """Record route history independently from the Old Point reference."""
        point = (float(x), float(y))
        if not self.checkpoints:
            if not self.footprint_is_clear(x, y, yaw):
                return
            self.checkpoints.append(point)
            self._translation_since_checkpoint = 0.0
            self.decision_logger.write(
                "checkpoint_created", point=list(point), initial=True
            )
            return

        if self._translation_since_checkpoint < self.checkpoint_distance:
            return
        if not self.footprint_is_clear(x, y, yaw):
            return

        self.checkpoints.append(point)
        self._translation_since_checkpoint = max(
            0.0, self._translation_since_checkpoint - self.checkpoint_distance
        )
        self.decision_logger.write(
            "checkpoint_created",
            point=list(point),
            translation_since_previous=self.checkpoint_distance,
            remaining_translation=round(self._translation_since_checkpoint, 3),
        )
        self.get_logger().info(
            f"New route checkpoint after {self.checkpoint_distance:.1f} m translation: "
            f"({x:.2f}, {y:.2f})"
        )

        # The Old Point is a separate safe reference approximately 2 m behind
        # the rover. Queue a Nav2 path check before replacing the previous one.
        target_x = x - self.initial_old_point_distance * math.cos(yaw)
        target_y = y - self.initial_old_point_distance * math.sin(yaw)
        lateral_x, lateral_y = -math.sin(yaw), math.cos(yaw)
        for offset in (0.0, -0.15, 0.15, -0.30, 0.30):
            ox = target_x + lateral_x * offset
            oy = target_y + lateral_y * offset
            if self.footprint_is_clear(ox, oy, yaw):
                self._pending_old_point_candidate = {
                    "x": float(ox), "y": float(oy), "yaw": float(yaw)
                }
                self.decision_logger.write(
                    "old_point_update_queued", candidate=[ox, oy]
                )
                break

    def _map_origin_yaw(self):
        q = self.map_msg.info.origin.orientation
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def world_to_grid(self, wx, wy):
        info = self.map_msg.info
        dx = wx - info.origin.position.x
        dy = wy - info.origin.position.y
        yaw = self._map_origin_yaw()
        gx_m = math.cos(yaw) * dx + math.sin(yaw) * dy
        gy_m = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return int(math.floor(gx_m / info.resolution)), int(math.floor(gy_m / info.resolution))

    def grid_cell_value(self, gx, gy):
        info = self.map_msg.info
        if gx < 0 or gy < 0 or gx >= info.width or gy >= info.height:
            return None
        return int(self.map_msg.data[gy * info.width + gx])

    def is_visited(self, x, y):
        return any(
            self.distance((x, y), point) < self.visited_radius
            for point in self.visited_goals
        )

    def is_recently_failed(self, x, y):
        now = time.monotonic()
        return any(
            now - failed_at < self.failed_goal_retry_period
            and self.distance((x, y), point) < self.visited_radius
            for point, failed_at in self.failed_goals
        )

    # ------------------------------------------------------------------
    # Footprint clearance and frontier extraction
    # ------------------------------------------------------------------

    def footprint_is_clear(self, x, y, yaw):
        """Conservative full-rectangle check with extra wall clearance.

        Every sampled map cell under the enlarged rotated footprint must be
        known and below occupancy_threshold. Unknown space is not accepted as
        a safe final-pose area.
        """
        if self.map_msg is None:
            return False

        resolution = self.map_msg.info.resolution
        step = max(0.025, resolution * 0.5)
        half_l = self.footprint_length / 2.0 + self.wall_clearance
        half_w = self.footprint_width / 2.0 + self.wall_clearance
        c = math.cos(yaw)
        s = math.sin(yaw)

        nx = max(1, int(math.ceil((2.0 * half_l) / step)))
        ny = max(1, int(math.ceil((2.0 * half_w) / step)))

        for ix in range(nx + 1):
            lx = -half_l + (2.0 * half_l) * ix / nx
            for iy in range(ny + 1):
                ly = -half_w + (2.0 * half_w) * iy / ny
                wx = x + c * lx - s * ly
                wy = y + s * lx + c * ly
                gx, gy = self.world_to_grid(wx, wy)
                value = self.grid_cell_value(gx, gy)
                if value is None or value < 0 or value >= self.occupancy_threshold:
                    return False
        return True

    def lateral_clearance(self, x, y, yaw, sign):
        """Distance from a pose to the first side boundary in the map."""
        resolution = self.map_msg.info.resolution
        direction_x = -math.sin(yaw) * sign
        direction_y = math.cos(yaw) * sign
        maximum = 1.2
        distance = 0.0
        while distance <= maximum:
            wx = x + direction_x * distance
            wy = y + direction_y * distance
            gx, gy = self.world_to_grid(wx, wy)
            value = self.grid_cell_value(gx, gy)
            if value is None or value < 0 or value >= self.occupancy_threshold:
                return max(0.0, distance - resolution * 0.5)
            distance += max(0.025, resolution * 0.5)
        return maximum

    def center_goal_pose(self, x, y, yaw):
        """Shift a frontier target toward the centre of its known safe corridor."""
        best = None
        best_score = float("-inf")
        lateral_x, lateral_y = -math.sin(yaw), math.cos(yaw)
        backward_x, backward_y = -math.cos(yaw), -math.sin(yaw)
        lateral_steps = int(round(self.center_search_lateral_range / self.center_search_step))
        backward_steps = int(round(self.center_search_backward_range / self.center_search_step))

        for bi in range(backward_steps + 1):
            back = bi * self.center_search_step
            for li in range(-lateral_steps, lateral_steps + 1):
                lateral = li * self.center_search_step
                cx = x + backward_x * back + lateral_x * lateral
                cy = y + backward_y * back + lateral_y * lateral
                if not self.footprint_is_clear(cx, cy, yaw):
                    continue

                left = self.lateral_clearance(cx, cy, yaw, 1.0)
                right = self.lateral_clearance(cx, cy, yaw, -1.0)
                balanced_clearance = min(left, right)
                imbalance_penalty = 0.15 * abs(left - right)
                movement_penalty = 0.08 * (back + abs(lateral))
                score = balanced_clearance - imbalance_penalty - movement_penalty
                if score > best_score:
                    best_score = score
                    best = (cx, cy)

        return best if best is not None else (x, y)

    def get_frontier_candidates(self, robot_x, robot_y):
        grid = self.map_msg
        width = grid.info.width
        height = grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        origin_yaw = self._map_origin_yaw()
        data = grid.data
        spacing_cells = max(1, int(self.candidate_spacing / resolution))
        bins = {}
        filter_counts = {
            "frontier_cells": 0,
            "rejected_visited": 0,
            "rejected_recent_failure": 0,
            "rejected_wall_clearance": 0,
        }

        # First group frontier cells. The comparatively expensive full-footprint
        # clearance test is performed once per spatial group, not once per cell.
        for gy in range(1, height - 1):
            row = gy * width
            for gx in range(1, width - 1):
                index = row + gx
                if int(data[index]) != 0:
                    continue

                neighbours = (
                    (int(data[index - 1]), -1, 0),
                    (int(data[index + 1]), 1, 0),
                    (int(data[index - width]), 0, -1),
                    (int(data[index + width]), 0, 1),
                )
                unknown = [(dx, dy) for value, dx, dy in neighbours if value == -1]
                if not unknown:
                    continue

                filter_counts["frontier_cells"] += 1
                nx = sum(v[0] for v in unknown)
                ny = sum(v[1] for v in unknown)
                if nx == 0 and ny == 0:
                    continue

                local_x = (gx + 0.5) * resolution
                local_y = (gy + 0.5) * resolution
                wx = origin_x + math.cos(origin_yaw) * local_x - math.sin(origin_yaw) * local_y
                wy = origin_y + math.sin(origin_yaw) * local_x + math.cos(origin_yaw) * local_y

                key = (gx // spacing_cells, gy // spacing_cells)
                if key not in bins:
                    bins[key] = {
                        "sum_x": wx,
                        "sum_y": wy,
                        "normal_x": nx,
                        "normal_y": ny,
                        "frontier_width": 1,
                        "unknown_neighbors": len(unknown),
                    }
                else:
                    item = bins[key]
                    item["sum_x"] += wx
                    item["sum_y"] += wy
                    item["normal_x"] += nx
                    item["normal_y"] += ny
                    item["frontier_width"] += 1
                    item["unknown_neighbors"] = max(
                        item["unknown_neighbors"], len(unknown)
                    )

        candidates = []
        standoff = (
            self.footprint_length / 2.0
            + self.wall_clearance
            + self.goal_standoff_extra
        )

        for item in bins.values():
            count = item["frontier_width"]
            frontier_x = item["sum_x"] / count
            frontier_y = item["sum_y"] / count
            if item["normal_x"] == 0 and item["normal_y"] == 0:
                continue

            yaw = math.atan2(item["normal_y"], item["normal_x"]) + origin_yaw
            goal_x = frontier_x - math.cos(yaw) * standoff
            goal_y = frontier_y - math.sin(yaw) * standoff
            goal_x, goal_y = self.center_goal_pose(goal_x, goal_y, yaw)

            if self.old_point is not None and self.distance(
                (goal_x, goal_y), self.old_point
            ) < self.old_point_goal_separation:
                filter_counts["rejected_wall_clearance"] += 1
                continue

            if self.is_visited(goal_x, goal_y):
                filter_counts["rejected_visited"] += 1
                continue
            if self.is_recently_failed(goal_x, goal_y):
                filter_counts["rejected_recent_failure"] += 1
                continue
            if not self.footprint_is_clear(goal_x, goal_y, yaw):
                filter_counts["rejected_wall_clearance"] += 1
                continue

            candidates.append({
                "x": goal_x,
                "y": goal_y,
                "yaw": yaw,
                "frontier_x": frontier_x,
                "frontier_y": frontier_y,
                "frontier_width": count,
                "unknown_neighbors": item["unknown_neighbors"],
            })

        self.decision_logger.write(
            "frontier_extraction_summary",
            **filter_counts,
            grouped_frontier_regions=len(bins),
            safe_candidates=len(candidates),
        )
        candidates.sort(
            key=lambda p: (
                p["frontier_width"],
                self.distance((robot_x, robot_y), (p["x"], p["y"])),
            ),
            reverse=True,
        )
        return candidates[:self.max_candidates]

    def filter_backward_candidates(self, candidates, robot_x, robot_y, yaw):
        if len(self.checkpoints) >= 2:
            old_x, old_y = self.checkpoints[-2]
            direction_x = robot_x - old_x
            direction_y = robot_y - old_y
        else:
            direction_x = math.cos(yaw)
            direction_y = math.sin(yaw)

        length = math.hypot(direction_x, direction_y)
        if length < 0.2:
            return candidates

        filtered = []
        rejected = []
        for candidate in candidates:
            dx = candidate["x"] - robot_x
            dy = candidate["y"] - robot_y
            dot = dx * direction_x + dy * direction_y
            if dot > 0.0:
                filtered.append(candidate)
            else:
                rejected.append(candidate)

        self.decision_logger.write(
            "backward_filter",
            accepted_count=len(filtered),
            rejected_count=len(rejected),
            rejected=[ [p["x"], p["y"]] for p in rejected ],
            direction=[direction_x, direction_y],
        )
        return filtered

    # ------------------------------------------------------------------
    # Old Point return route and candidate evaluation
    # ------------------------------------------------------------------

    def begin_planning_cycle(self, robot):
        if self.planning_active or self.returning_to_checkpoint:
            return
        if self.navigation_in_progress and not self.replan_while_navigating:
            return
        if self.navigation_request_pending:
            return

        now = time.monotonic()
        if now - self._last_plan_wall < self.minimum_replan_interval:
            return
        self._last_plan_wall = now
        self._plan_started_wall = now
        self._planning_deadline_wall = now + self.planning_cycle_timeout_sec

        rx, ry, yaw = robot
        candidates = self.get_frontier_candidates(rx, ry)
        candidates = self.filter_backward_candidates(candidates, rx, ry, yaw)
        self.frontier_candidates = candidates
        self.evaluating_candidate = None
        self.publish_visualization()

        self.decision_logger.write(
            "frontier_scan",
            map_revision=self.map_revision,
            candidate_count=len(candidates),
            candidates=[
                {"x": p["x"], "y": p["y"], "yaw": p["yaw"],
                 "frontier_width": p["frontier_width"]}
                for p in candidates
            ],
        )

        if not candidates:
            self.handle_no_candidates("no_safe_forward_frontier")
            return

        self._no_candidate_cycles = 0
        self.planning_active = True
        self.planning_candidates = candidates
        self.best_candidate = None
        self.best_candidate_score = float("-inf")
        self.best_path_length = 0.0
        self.old_point_path = []

        # Obtain the actual Nav2 route to Old Point first. Candidates close to
        # that return corridor are then excluded from ordinary exploration.
        if self.old_point is not None:
            if self.distance((rx, ry), self.old_point) > self.goal_tolerance:
                self.send_path_request(
                    self.make_pose(self.old_point[0], self.old_point[1], yaw),
                    mode="old_point",
                    candidate=None,
                )
                return

        self.start_candidate_checks()

    def handle_no_candidates(self, reason):
        if self.navigation_in_progress:
            self.decision_logger.write(
                "no_new_candidates_while_navigating",
                reason=reason,
                active_goal=self.active_goal,
            )
            return

        if self._last_empty_map_revision != self.map_revision:
            self._last_empty_map_revision = self.map_revision
            self._no_candidate_cycles = 0
        self._no_candidate_cycles += 1

        self.decision_logger.write(
            "no_frontier_cycle",
            reason=reason,
            confirmations=self._no_candidate_cycles,
            required=self.dead_end_confirmations,
            map_revision=self.map_revision,
        )

        if self._no_candidate_cycles >= self.dead_end_confirmations:
            robot = self.get_robot_pose()
            if robot is not None:
                self.return_to_checkpoint(*robot)

    def filter_candidates_on_old_point_route(self, candidates, path_poses):
        if len(path_poses) < 2:
            return candidates

        points = [(p.pose.position.x, p.pose.position.y) for p in path_poses]
        segments = []
        cumulative = 0.0
        for a, b in zip(points[:-1], points[1:]):
            length = self.distance(a, b)
            segments.append((a, b, cumulative, cumulative + length))
            cumulative += length

        filtered = []
        rejected = []
        for candidate in candidates:
            point = (candidate["x"], candidate["y"])
            min_distance = float("inf")
            for a, b, start_s, end_s in segments:
                if end_s < self.old_point_route_skip_start:
                    continue
                vx = b[0] - a[0]
                vy = b[1] - a[1]
                seg_len_sq = vx * vx + vy * vy
                if seg_len_sq <= 1e-12:
                    projection = a
                else:
                    t = ((point[0] - a[0]) * vx + (point[1] - a[1]) * vy) / seg_len_sq
                    t = max(0.0, min(1.0, t))
                    projection = (a[0] + t * vx, a[1] + t * vy)
                min_distance = min(min_distance, self.distance(point, projection))

            if min_distance < self.old_point_route_clearance:
                rejected.append(candidate)
            else:
                filtered.append(candidate)

        self.decision_logger.write(
            "old_point_route_filter",
            accepted_count=len(filtered),
            rejected_count=len(rejected),
            clearance=self.old_point_route_clearance,
            rejected=[ [p["x"], p["y"]] for p in rejected ],
        )
        return filtered

    def start_candidate_checks(self):
        if not self.planning_candidates:
            self.finish_planning_cycle()
            return
        candidate = self.planning_candidates.pop(0)
        self.evaluating_candidate = candidate
        self.publish_visualization()
        self.decision_logger.write(
            "candidate_check_started",
            candidate=[candidate["x"], candidate["y"]],
            candidates_remaining=len(self.planning_candidates),
        )
        self.send_path_request(
            self.make_pose(candidate["x"], candidate["y"], candidate["yaw"]),
            mode="candidate",
            candidate=candidate,
        )

    def send_path_request(self, pose, mode, candidate):
        if not self.path_client.server_is_ready():
            self.decision_logger.write("path_server_unavailable", mode=mode)
            self.path_request_failed(mode, candidate, "action_server_unavailable")
            return

        self._path_request_id += 1
        request_id = self._path_request_id
        self._path_mode = mode
        self._path_candidate = candidate
        self._path_goal_handle = None
        self._path_deadline_wall = time.monotonic() + self.path_timeout_sec

        goal = ComputePathToPose.Goal()
        goal.goal = pose
        goal.planner_id = "GridBased"
        goal.use_start = False
        future = self.path_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, rid=request_id, m=mode, c=candidate:
                self.path_goal_response(f, rid, m, c)
        )

    def path_goal_response(self, future, request_id, mode, candidate):
        try:
            goal_handle = future.result()
        except Exception as exc:
            if request_id != self._path_request_id:
                return
            self.decision_logger.write(
                "path_goal_response_error", mode=mode, error=str(exc)
            )
            self.path_request_failed(mode, candidate, str(exc))
            return

        if request_id != self._path_request_id:
            if goal_handle.accepted:
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
            return

        if not goal_handle.accepted:
            self.decision_logger.write(
                "path_goal_rejected", mode=mode,
                candidate=(
                    [candidate["x"], candidate["y"]]
                    if candidate else None
                ),
            )
            self.path_request_failed(mode, candidate, "goal_rejected")
            return

        self._path_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, rid=request_id, m=mode, c=candidate:
                self.path_result(f, rid, m, c)
        )

    def path_request_failed(self, mode, candidate, reason):
        self._path_deadline_wall = None
        self._path_goal_handle = None
        self.evaluating_candidate = None
        if mode == "initial_old_point":
            self._initial_old_point_pending = False
            self.decision_logger.write(
                "initial_old_point_rejected",
                reason=reason,
                candidate=([candidate["x"], candidate["y"]] if candidate else None),
            )
        elif mode == "update_old_point":
            self._pending_old_point_candidate = None
            self.decision_logger.write(
                "old_point_update_rejected",
                reason=reason,
                candidate=([candidate["x"], candidate["y"]] if candidate else None),
            )
        elif mode == "old_point":
            self.old_point_path = []
            self.decision_logger.write(
                "old_point_route_unavailable",
                reason=reason,
                fallback="backward_direction_filter_only",
            )
            self.start_candidate_checks()
        elif mode == "candidate":
            if candidate is not None:
                self.failed_goals.append(
                    ((candidate["x"], candidate["y"]), time.monotonic())
                )
                self.decision_logger.write(
                    "candidate_rejected", candidate=[candidate["x"], candidate["y"]],
                    reason=reason,
                )
            self.start_candidate_checks()

    def path_result(self, future, request_id, mode, candidate):
        if request_id != self._path_request_id:
            return
        self._path_deadline_wall = None
        self._path_goal_handle = None
        try:
            response = future.result()
        except Exception as exc:
            self.path_request_failed(mode, candidate, f"result_error: {exc}")
            return

        if response.status != GoalStatus.STATUS_SUCCEEDED:
            self.path_request_failed(mode, candidate, f"status_{response.status}")
            return

        poses = response.result.path.poses
        if mode == "initial_old_point" and candidate is not None:
            if len(poses) < 2:
                self.path_request_failed(mode, candidate, "initial_old_point_path_too_short")
                return
            self._initial_old_point_pending = False
            point = (float(candidate["x"]), float(candidate["y"]))
            self.old_point = point
            self.old_point_path = poses
            self._translation_since_checkpoint = 0.0
            self.decision_logger.write(
                "initial_old_point_created",
                point=list(point),
                path_pose_count=len(poses),
            )
            self.get_logger().info(
                f"Initial Old Point verified 2 m behind: ({point[0]:.2f}, {point[1]:.2f})"
            )
            self.publish_visualization()
            return

        if mode == "update_old_point" and candidate is not None:
            if len(poses) < 2 or not self.footprint_is_clear(
                candidate["x"], candidate["y"], candidate["yaw"]
            ):
                self.path_request_failed(mode, candidate, "updated_old_point_not_safe")
                return
            self.old_point = (float(candidate["x"]), float(candidate["y"]))
            self.old_point_path = poses
            self._pending_old_point_candidate = None
            self.decision_logger.write(
                "old_point_updated",
                point=list(self.old_point),
                path_pose_count=len(poses),
            )
            self.publish_visualization()
            return

        if mode == "old_point":
            self.old_point_path = poses
            self.planning_candidates = self.filter_candidates_on_old_point_route(
                self.planning_candidates, poses
            )
            self.frontier_candidates = list(self.planning_candidates)
            self.publish_visualization()
            self.decision_logger.write(
                "old_point_route_ready", pose_count=len(poses)
            )
            self.start_candidate_checks()
            return

        if mode == "candidate" and candidate is not None:
            if len(poses) < 2:
                self.path_request_failed(mode, candidate, "path_too_short")
                return
            length = 0.0
            for a_pose, b_pose in zip(poses[:-1], poses[1:]):
                a = a_pose.pose.position
                b = b_pose.pose.position
                length += math.hypot(b.x - a.x, b.y - a.y)

            # Route length remains the main criterion. A small tie-breaker
            # prefers broader frontier groups over isolated single-cell tips.
            width_bonus = min(candidate["frontier_width"], 10) * self.frontier_width_weight
            score = length + width_bonus
            self.decision_logger.write(
                "candidate_path_result",
                candidate=[candidate["x"], candidate["y"]],
                reachable=True,
                path_length=round(length, 3),
                frontier_width=candidate["frontier_width"],
                score=round(score, 3),
            )
            if score > self.best_candidate_score:
                self.best_candidate_score = score
                self.best_path_length = length
                self.best_candidate = candidate

            # During navigation, do not wait for the remaining frontier batch
            # once a safe, reachable candidate clearly beats the active goal.
            if (
                self.navigation_in_progress
                and self.active_goal is not None
                and not self.active_goal_returning
            ):
                goal_distance = self.distance(
                    (candidate["x"], candidate["y"]),
                    (self.active_goal["x"], self.active_goal["y"]),
                )
                improvement = score - float(self.active_goal_score or 0.0)
                if (
                    goal_distance >= self.minimum_goal_change_distance
                    and improvement >= self.minimum_goal_improvement
                ):
                    self.best_candidate = candidate
                    self.best_candidate_score = score
                    self.best_path_length = length
                    self.planning_candidates = []
                    self.evaluating_candidate = None
                    self.decision_logger.write(
                        "early_replan_candidate_confirmed",
                        candidate=[candidate["x"], candidate["y"]],
                        score_improvement=round(improvement, 3),
                        goal_distance=round(goal_distance, 3),
                    )
                    self.finish_planning_cycle()
                    return

            self.evaluating_candidate = None
            self.publish_visualization()
            self.start_candidate_checks()

    def check_action_timeout(self):
        now = time.monotonic()

        # Bound the whole candidate-evaluation batch as well as each action.
        # This prevents 50 sequential slow planner requests from delaying a
        # fresh exploration scan for several minutes.
        if (
            self.planning_active
            and self._planning_deadline_wall is not None
            and now >= self._planning_deadline_wall
        ):
            mode = self._path_mode
            candidate = self._path_candidate
            handle = self._path_goal_handle
            self._path_request_id += 1
            self._path_deadline_wall = None
            self._path_goal_handle = None
            self._path_mode = None
            self._path_candidate = None
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            self.decision_logger.write(
                "planning_cycle_timeout",
                timeout_sec=self.planning_cycle_timeout_sec,
                interrupted_mode=mode,
                candidate=(
                    [candidate["x"], candidate["y"]]
                    if candidate else None
                ),
                candidates_remaining=len(self.planning_candidates),
            )
            if mode == "old_point":
                self.old_point_path = []
                self.start_candidate_checks()
            else:
                if candidate is not None:
                    self.failed_goals.append(
                        ((candidate["x"], candidate["y"]), time.monotonic())
                    )
                self.planning_candidates = []
                self.evaluating_candidate = None
                self.finish_planning_cycle()
            return

        if self._path_deadline_wall is None:
            return
        if now < self._path_deadline_wall:
            return

        mode = self._path_mode
        candidate = self._path_candidate
        handle = self._path_goal_handle
        self._path_request_id += 1  # invalidate late callbacks
        self._path_deadline_wall = None
        self._path_goal_handle = None
        self.decision_logger.write(
            "path_request_timeout",
            mode=mode,
            candidate=(
                [candidate["x"], candidate["y"]]
                if candidate else None
            ),
            timeout_sec=self.path_timeout_sec,
        )
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self.path_request_failed(mode, candidate, "timeout")

    def finish_planning_cycle(self):
        self.planning_active = False
        self._planning_deadline_wall = None
        self.evaluating_candidate = None
        self.publish_visualization()

        if self.best_candidate is None:
            self.decision_logger.write(
                "planning_cycle_no_reachable_candidate",
                candidate_count=len(self.frontier_candidates),
            )
            self.handle_no_candidates("no_reachable_safe_candidate")
            return

        candidate = self.best_candidate
        selected = {
            "x": candidate["x"],
            "y": candidate["y"],
            "yaw": candidate["yaw"],
            "frontier_width": candidate["frontier_width"],
        }
        self.decision_logger.write(
            "goal_selected",
            goal=[selected["x"], selected["y"]],
            yaw=selected["yaw"],
            path_length=round(self.best_path_length, 3),
            score=round(self.best_candidate_score, 3),
            rule="longest_reachable_path_with_frontier_width_tiebreaker",
        )

        if self.navigation_in_progress:
            if self.active_goal is None or self.active_goal_returning:
                return
            distance = self.distance(
                (selected["x"], selected["y"]),
                (self.active_goal["x"], self.active_goal["y"]),
            )
            improvement = self.best_candidate_score - float(
                self.active_goal_score if self.active_goal_score is not None else 0.0
            )
            if (
                distance < self.minimum_goal_change_distance
                or improvement < self.minimum_goal_improvement
            ):
                self.decision_logger.write(
                    "keep_current_navigation_goal",
                    active_goal=[self.active_goal["x"], self.active_goal["y"]],
                    candidate=[selected["x"], selected["y"]],
                    improvement=round(improvement, 3),
                    distance=round(distance, 3),
                )
                return
            self.decision_logger.write(
                "preempt_navigation_goal",
                old_goal=[self.active_goal["x"], self.active_goal["y"]],
                new_goal=[selected["x"], selected["y"]],
                score_improvement=round(improvement, 3),
            )
            self.cancel_navigation_for_replacement(selected, self.best_candidate_score)
        else:
            self.start_navigation(selected, self.best_candidate_score, returning=False)

    # ------------------------------------------------------------------
    # Navigation and Old Point return
    # ------------------------------------------------------------------

    def start_navigation(self, candidate, score=None, returning=False):
        if not self.nav_client.server_is_ready():
            self.decision_logger.write("navigate_server_unavailable")
            self.get_logger().warning("NavigateToPose server is not available.")
            return

        self.navigation_sequence += 1
        sequence = self.navigation_sequence
        self.navigation_request_pending = True
        self.navigation_in_progress = False
        self.returning_to_checkpoint = returning
        self.active_goal = {
            "x": float(candidate["x"]),
            "y": float(candidate["y"]),
            "yaw": float(candidate["yaw"]),
        }
        self.active_goal_score = score
        self.active_goal_returning = returning
        self._last_goal_change_wall = time.monotonic()
        self.publish_visualization()

        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(
            self.active_goal["x"],
            self.active_goal["y"],
            self.active_goal["yaw"],
        )
        self.decision_logger.write(
            "navigation_goal_sent",
            goal=[self.active_goal["x"], self.active_goal["y"]],
            target_yaw=self.active_goal["yaw"],
            returning_to_checkpoint=returning,
            score=score,
        )
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, seq=sequence, ret=returning:
                self.navigation_goal_response(f, seq, ret)
        )

    def navigation_goal_response(self, future, sequence, returning):
        try:
            handle = future.result()
        except Exception as exc:
            if sequence != self.navigation_sequence:
                return
            self.navigation_request_pending = False
            self.navigation_in_progress = False
            self.active_goal = None
            self.returning_to_checkpoint = False
            self.decision_logger.write("navigation_goal_response_error", error=str(exc))
            self.publish_visualization()
            return

        if sequence != self.navigation_sequence:
            if handle.accepted:
                handle.cancel_goal_async()
            return

        self.navigation_request_pending = False
        self.decision_logger.write(
            "navigation_goal_response", accepted=bool(handle.accepted),
            returning_to_checkpoint=returning,
        )
        if not handle.accepted:
            self.navigation_in_progress = False
            self.active_goal = None
            self.returning_to_checkpoint = False
            self.publish_visualization()
            return

        self.navigation_goal_handle = handle
        self.navigation_in_progress = True
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda f, seq=sequence, ret=returning:
                self.navigation_result(f, seq, ret)
        )

    def navigation_result(self, future, sequence, returning):
        if sequence != self.navigation_sequence:
            return
        try:
            response = future.result()
            status = int(response.status)
        except Exception as exc:
            status = -1
            self.decision_logger.write("navigation_result_error", error=str(exc))

        succeeded = status == GoalStatus.STATUS_SUCCEEDED
        old_goal = self.active_goal.copy() if self.active_goal else None
        self.decision_logger.write(
            "navigation_result",
            status=status,
            succeeded=succeeded,
            returning_to_checkpoint=returning,
            goal=old_goal,
        )

        if succeeded:
            if returning:
                self.decision_logger.write(
                    "old_point_reached", point=list(self.old_point) if self.old_point else None
                )
            elif old_goal is not None:
                self.visited_goals.append((old_goal["x"], old_goal["y"]))
                self.decision_logger.write(
                    "goal_marked_visited", goal=[old_goal["x"], old_goal["y"]]
                )
        elif (
            old_goal is not None
            and not returning
            and not (
                status == GoalStatus.STATUS_CANCELED
                and self.pending_replacement is not None
            )
        ):
            self.failed_goals.append(
                ((old_goal["x"], old_goal["y"]), time.monotonic())
            )

        self.navigation_goal_handle = None
        self.navigation_in_progress = False
        self.navigation_request_pending = False
        self.returning_to_checkpoint = False
        self.active_goal_returning = False
        self.active_goal = None
        self.active_goal_score = None
        self.publish_visualization()
        self._last_plan_wall = 0.0

    def cancel_navigation_for_replacement(self, candidate, score):
        if not self.navigation_goal_handle:
            return
        self.pending_replacement = (candidate, score)
        handle = self.navigation_goal_handle
        future = handle.cancel_goal_async()
        future.add_done_callback(self.navigation_cancelled_for_replacement)

    def navigation_cancelled_for_replacement(self, future):
        cancel_confirmed = False
        try:
            response = future.result()
            goals_canceling = len(getattr(response, "goals_canceling", []))
            cancel_confirmed = goals_canceling > 0
            self.decision_logger.write(
                "navigation_cancel_requested_for_replan",
                goals_canceling=goals_canceling,
            )
        except Exception as exc:
            self.decision_logger.write(
                "navigation_cancel_error", error=str(exc)
            )

        # Do not send a second goal while the old one may still be executing.
        # If its result callback already completed, it is safe to continue.
        if not cancel_confirmed and self.navigation_in_progress:
            self.decision_logger.write(
                "navigation_preemption_not_confirmed",
                action="keep_current_goal",
            )
            self.pending_replacement = None
            return

        replacement = self.pending_replacement
        self.pending_replacement = None
        self.navigation_sequence += 1  # invalidate old result callback
        self.navigation_goal_handle = None
        self.navigation_in_progress = False
        self.navigation_request_pending = False
        self.active_goal = None
        self.active_goal_score = None
        self.active_goal_returning = False
        self.returning_to_checkpoint = False
        self.publish_visualization()
        if replacement is not None:
            self.start_navigation(replacement[0], replacement[1], returning=False)

    def return_to_checkpoint(self, robot_x, robot_y, yaw):
        if self.navigation_in_progress or self.navigation_request_pending:
            return
        if self.old_point is None:
            self.decision_logger.write(
                "no_old_point_available", checkpoint_count=len(self.checkpoints)
            )
            return

        distance = self.distance((robot_x, robot_y), self.old_point)
        if distance <= self.goal_tolerance:
            self.decision_logger.write(
                "old_point_already_reached", point=list(self.old_point)
            )
            return

        target_yaw = math.atan2(
            self.old_point[1] - robot_y, self.old_point[0] - robot_x
        )
        self.decision_logger.write(
            "old_point_return_decision",
            old_point=list(self.old_point),
            robot_position=[robot_x, robot_y],
            distance=round(distance, 3),
            reason="no_safe_reachable_forward_frontier_after_confirmations",
        )
        self.start_navigation(
            {"x": self.old_point[0], "y": self.old_point[1], "yaw": target_yaw},
            score=None,
            returning=True,
        )

    # ------------------------------------------------------------------
    # Main control, snapshots and visualization
    # ------------------------------------------------------------------

    def control_loop(self):
        if self.map_msg is None:
            return
        robot = self.get_robot_pose()
        if robot is None:
            return

        rx, ry, yaw = robot
        if self.old_point is None:
            self.ensure_initial_old_point(robot)
            if self._initial_old_point_pending:
                self.publish_visualization()
                return
        if not self.returning_to_checkpoint:
            self.update_checkpoints(rx, ry, yaw)

        self.publish_visualization()

        if self.returning_to_checkpoint:
            return
        if self.planning_active:
            return
        if self.navigation_request_pending:
            return
        if self.navigation_in_progress and not self.replan_while_navigating:
            return

        if (
            self._pending_old_point_candidate is not None
            and self._path_deadline_wall is None
            and not self.planning_active
            and not self.navigation_in_progress
        ):
            candidate = self._pending_old_point_candidate
            self.send_path_request(
                self.make_pose(candidate["x"], candidate["y"], candidate["yaw"]),
                mode="update_old_point",
                candidate=candidate,
            )
            return

        if self._path_deadline_wall is not None:
            return

        self.begin_planning_cycle(robot)

    def log_snapshot(self):
        wall_now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds / 1e9
        real_time_factor = None
        if self._last_snapshot_wall is not None and self._last_snapshot_ros is not None:
            wall_delta = wall_now - self._last_snapshot_wall
            ros_delta = ros_now - self._last_snapshot_ros
            if wall_delta > 0.0:
                real_time_factor = ros_delta / wall_delta
        self._last_snapshot_wall = wall_now
        self._last_snapshot_ros = ros_now

        robot = self.get_robot_pose()
        robot_state = None
        if robot is not None:
            robot_state = {"x": robot[0], "y": robot[1], "yaw": robot[2]}

        map_state = None
        if self.map_msg is not None:
            data = self.map_msg.data
            map_state = {
                "revision": self.map_revision,
                "width": self.map_msg.info.width,
                "height": self.map_msg.info.height,
                "resolution": self.map_msg.info.resolution,
                "unknown_cells": sum(v == -1 for v in data),
                "free_cells": sum(v == 0 for v in data),
                "occupied_cells": sum(v >= self.occupancy_threshold for v in data),
            }

        self.decision_logger.write(
            "state_snapshot",
            real_time_factor=(round(real_time_factor, 4) if real_time_factor is not None else None),
            robot=robot_state,
            map=map_state,
            old_point=list(self.old_point) if self.old_point is not None else None,
            latest_checkpoint=list(self.checkpoints[-1]) if self.checkpoints else None,
            previous_checkpoint=list(self.checkpoints[-2]) if len(self.checkpoints) > 1 else None,
            frontier_count=len(self.frontier_candidates),
            candidate_under_test=(
                [self.evaluating_candidate["x"], self.evaluating_candidate["y"]]
                if self.evaluating_candidate else None
            ),
            active_goal=self.active_goal,
            active_goal_score=self.active_goal_score,
            planning_active=self.planning_active,
            navigation_in_progress=self.navigation_in_progress,
            returning_to_checkpoint=self.returning_to_checkpoint,
            candidates_remaining=len(self.planning_candidates),
            translation_since_checkpoint=round(self._translation_since_checkpoint, 3),
            imu_angular_z=round(self._imu_angular_z, 4),
        )

    def make_marker(self, namespace, marker_id, marker_type):
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def make_label(self, namespace, text, x, y, z=0.45):
        marker = self.make_marker(namespace, 0, Marker.TEXT_VIEW_FACING)
        marker.text = text
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z)
        marker.scale.z = 0.16
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        return marker

    def publish_visualization(self):
        marker_array = MarkerArray()
        markers = []

        # Yellow frontier goal candidates.
        frontier = self.make_marker("frontier_candidates", 0, Marker.SPHERE_LIST)
        if self.frontier_candidates:
            frontier.scale.x = 0.12
            frontier.scale.y = 0.12
            frontier.scale.z = 0.12
            frontier.color.r = 1.0
            frontier.color.g = 0.75
            frontier.color.b = 0.0
            frontier.color.a = 1.0
            for candidate in self.frontier_candidates:
                point = Point()
                point.x = float(candidate["x"])
                point.y = float(candidate["y"])
                point.z = 0.10
                frontier.points.append(point)
        else:
            frontier.action = Marker.DELETE
        markers.append(frontier)

        # Purple route-history checkpoints, separate from the cyan Old Point.
        checkpoint_history = self.make_marker(
            "checkpoint_history", 0, Marker.SPHERE_LIST
        )
        if self.checkpoints:
            checkpoint_history.scale.x = 0.10
            checkpoint_history.scale.y = 0.10
            checkpoint_history.scale.z = 0.10
            checkpoint_history.color.r = 0.75
            checkpoint_history.color.g = 0.35
            checkpoint_history.color.b = 1.0
            checkpoint_history.color.a = 0.9
            for checkpoint_x, checkpoint_y in self.checkpoints:
                point = Point()
                point.x = float(checkpoint_x)
                point.y = float(checkpoint_y)
                point.z = 0.08
                checkpoint_history.points.append(point)
        else:
            checkpoint_history.action = Marker.DELETE
        markers.append(checkpoint_history)

        # Orange candidate currently being evaluated by ComputePathToPose.
        checking = self.make_marker("candidate_under_test", 0, Marker.SPHERE)
        if self.evaluating_candidate is not None:
            checking.pose.position.x = float(self.evaluating_candidate["x"])
            checking.pose.position.y = float(self.evaluating_candidate["y"])
            checking.pose.position.z = 0.25
            checking.scale.x = checking.scale.y = checking.scale.z = 0.18
            checking.color.r = 1.0
            checking.color.g = 0.25
            checking.color.b = 0.0
            checking.color.a = 1.0
        else:
            checking.action = Marker.DELETE
        markers.append(checking)

        # Green selected target and arrow showing final orientation.
        goal = self.make_marker("selected_goal", 0, Marker.SPHERE)
        goal_arrow = self.make_marker("selected_goal_orientation", 0, Marker.ARROW)
        goal_label = self.make_marker("selected_goal_label", 0, Marker.TEXT_VIEW_FACING)
        if self.active_goal is not None:
            x, y, yaw = self.active_goal["x"], self.active_goal["y"], self.active_goal["yaw"]
            goal.pose.position.x = x
            goal.pose.position.y = y
            goal.pose.position.z = 0.18
            goal.scale.x = goal.scale.y = goal.scale.z = 0.24
            goal.color.r, goal.color.g, goal.color.b, goal.color.a = 0.1, 1.0, 0.1, 1.0

            goal_arrow.pose.position.x = x
            goal_arrow.pose.position.y = y
            goal_arrow.pose.position.z = 0.20
            goal_arrow.pose.orientation.z = math.sin(yaw / 2.0)
            goal_arrow.pose.orientation.w = math.cos(yaw / 2.0)
            goal_arrow.scale.x = 0.55
            goal_arrow.scale.y = 0.07
            goal_arrow.scale.z = 0.10
            goal_arrow.color.r, goal_arrow.color.g, goal_arrow.color.b, goal_arrow.color.a = 0.1, 1.0, 0.1, 1.0

            goal_label = self.make_label("selected_goal_label", "SELECTED GOAL", x, y)
        else:
            goal.action = Marker.DELETE
            goal_arrow.action = Marker.DELETE
            goal_label.action = Marker.DELETE
        markers.extend([goal, goal_arrow, goal_label])

        # Cyan Old Point and the actual route to it, when available.
        old = self.make_marker("old_point", 0, Marker.CYLINDER)
        old_label = self.make_marker("old_point_label", 0, Marker.TEXT_VIEW_FACING)
        old_route = self.make_marker("old_point_route", 0, Marker.LINE_STRIP)
        if self.old_point is not None:
            x, y = self.old_point
            old.pose.position.x = x
            old.pose.position.y = y
            old.pose.position.z = 0.025
            old.scale.x = old.scale.y = 0.34
            old.scale.z = 0.05
            old.color.r, old.color.g, old.color.b, old.color.a = 0.0, 0.75, 1.0, 1.0
            old_label = self.make_label("old_point_label", "OLD POINT", x, y)
        else:
            old.action = Marker.DELETE
            old_label.action = Marker.DELETE

        if len(self.old_point_path) >= 2:
            old_route.scale.x = 0.035
            old_route.color.r, old_route.color.g, old_route.color.b, old_route.color.a = 0.0, 0.75, 1.0, 0.8
            for pose in self.old_point_path:
                p = Point()
                p.x = pose.pose.position.x
                p.y = pose.pose.position.y
                p.z = 0.03
                old_route.points.append(p)
        else:
            old_route.action = Marker.DELETE
        markers.extend([old, old_label, old_route])

        marker_array.markers = markers
        self.marker_pub.publish(marker_array)

    def destroy_node(self):
        try:
            self.decision_logger.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
