import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from action_msgs.msg import GoalStatus

from tf2_ros import Buffer, TransformListener, TransformException


class ExplorationManager(Node):

    def __init__(self):
        super().__init__('exploration_manager')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('checkpoint_distance', 1.5)
        self.declare_parameter('candidate_spacing', 0.5)
        self.declare_parameter('max_candidates', 50)
        self.declare_parameter('visited_radius', 0.7)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('recheck_interval', 2.0)

        self.robot_frame = self.get_parameter('robot_frame').value
        self.global_frame = self.get_parameter('global_frame').value
        self.checkpoint_distance = self.get_parameter(
            'checkpoint_distance').value
        self.candidate_spacing = self.get_parameter(
            'candidate_spacing').value
        self.max_candidates = self.get_parameter('max_candidates').value
        self.visited_radius = self.get_parameter('visited_radius').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        self.map_msg = None
        self.busy = False
        self.returning_to_checkpoint = False

        self.checkpoints = []
        self.visited_goals = []

        self.candidates_to_check = []
        self.best_candidate = None
        self.best_path_length = -1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.get_parameter('map_topic').value,
            self.map_callback,
            map_qos
        )

        self.path_client = ActionClient(
            self, ComputePathToPose, '/compute_path_to_pose'
        )

        self.nav_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        self.timer = self.create_timer(
            self.get_parameter('recheck_interval').value,
            self.control_loop
        )

        self.get_logger().info('Exploration Manager started.')

    def map_callback(self, msg):
        self.map_msg = msg

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_frame,
                rclpy.time.Time()
            )
            return (
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.rotation
            )
        except TransformException:
            return None

    def make_pose(self, x, y, orientation=None):
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)

        if orientation is not None:
            pose.pose.orientation = orientation
        else:
            pose.pose.orientation.w = 1.0

        return pose

    @staticmethod
    def distance(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def update_checkpoints(self, x, y):
        if not self.checkpoints:
            self.checkpoints.append((x, y))
            return

        last = self.checkpoints[-1]

        if self.distance((x, y), last) >= self.checkpoint_distance:
            self.checkpoints.append((x, y))
            self.get_logger().info(
                f'New Old Point checkpoint: ({x:.2f}, {y:.2f})'
            )

    def is_visited(self, x, y):
        return any(
            self.distance((x, y), point) < self.visited_radius
            for point in self.visited_goals
        )

    def get_frontier_candidates(self, robot_x, robot_y):
        grid = self.map_msg
        width = grid.info.width
        height = grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        data = grid.data

        bins = {}
        spacing_cells = max(
            1, int(self.candidate_spacing / resolution)
        )

        # A frontier is a known-free cell adjacent to an unknown cell.
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                index = y * width + x

                if data[index] != 0:
                    continue

                neighbours = (
                    data[index - 1],
                    data[index + 1],
                    data[index - width],
                    data[index + width]
                )

                if -1 not in neighbours:
                    continue

                world_x = origin_x + (x + 0.5) * resolution
                world_y = origin_y + (y + 0.5) * resolution

                if self.is_visited(world_x, world_y):
                    continue

                key = (
                    x // spacing_cells,
                    y // spacing_cells
                )

                if key not in bins:
                    bins[key] = (world_x, world_y)

        candidates = list(bins.values())

        # Keep the candidate list bounded. Prefer spatially farther points.
        candidates.sort(
            key=lambda p: self.distance(
                (robot_x, robot_y), p
            ),
            reverse=True
        )

        return candidates[:self.max_candidates]

    def filter_backward_candidates(self, candidates, robot_x, robot_y):
        if len(self.checkpoints) < 2:
            return candidates

        # Use the previous checkpoint to estimate the recent travel direction.
        old_x, old_y = self.checkpoints[-2]
        direction_x = robot_x - old_x
        direction_y = robot_y - old_y

        direction_length = math.hypot(direction_x, direction_y)

        if direction_length < 0.2:
            return candidates

        filtered = []

        for x, y in candidates:
            to_x = x - robot_x
            to_y = y - robot_y

            dot = to_x * direction_x + to_y * direction_y

            # Exclude candidates in the rear half-plane.
            if dot > 0.0:
                filtered.append((x, y))

        return filtered

    def control_loop(self):
        if self.map_msg is None:
            return

        robot = self.get_robot_pose()

        if robot is None:
            return

        robot_x, robot_y, orientation = robot
        self.update_checkpoints(robot_x, robot_y)

        # Keep recording checkpoints while the robot is navigating.
        if self.busy:
            return

        candidates = self.get_frontier_candidates(robot_x, robot_y)
        candidates = self.filter_backward_candidates(
            candidates, robot_x, robot_y
        )

        if not candidates:
            self.return_to_checkpoint(robot_x, robot_y, orientation)
            return

        self.get_logger().info(
            f'Checking {len(candidates)} frontier candidates.'
        )

        self.busy = True
        self.returning_to_checkpoint = False
        self.candidates_to_check = candidates
        self.best_candidate = None
        self.best_path_length = -1.0
        self.current_orientation = orientation

        if not self.path_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warning(
                'ComputePathToPose action server is not available.'
            )
            self.busy = False
            return

        self.check_next_candidate()

    def check_next_candidate(self):
        if not self.candidates_to_check:
            self.navigate_to_best_candidate()
            return

        x, y = self.candidates_to_check.pop(0)

        goal = ComputePathToPose.Goal()
        goal.goal = self.make_pose(x, y, self.current_orientation)
        goal.planner_id = 'GridBased'
        goal.use_start = False

        future = self.path_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, point=(x, y): self.path_goal_response(f, point)
        )

    def path_goal_response(self, future, point):
        try:
            goal_handle = future.result()
        except Exception as error:
            self.get_logger().warning(f'Path request failed: {error}')
            self.check_next_candidate()
            return

        if not goal_handle.accepted:
            self.check_next_candidate()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, candidate=point: self.path_result(f, candidate)
        )

    def path_result(self, future, candidate):
        try:
            response = future.result()

            if response.status == GoalStatus.STATUS_SUCCEEDED:
                poses = response.result.path.poses

                if len(poses) >= 2:
                    length = 0.0

                    for i in range(1, len(poses)):
                        a = poses[i - 1].pose.position
                        b = poses[i].pose.position
                        length += math.hypot(
                            b.x - a.x, b.y - a.y
                        )

                    if length > self.best_path_length:
                        self.best_path_length = length
                        self.best_candidate = candidate

        except Exception as error:
            self.get_logger().warning(f'Path result error: {error}')

        self.check_next_candidate()

    def navigate_to_best_candidate(self):
        if self.best_candidate is None:
            self.get_logger().info(
                'No reachable forward frontier. Trying Old Point.'
            )
            robot = self.get_robot_pose()

            if robot is not None:
                self.return_to_checkpoint(
                    robot[0], robot[1], robot[2]
                )
            else:
                self.busy = False
            return

        x, y = self.best_candidate

        self.get_logger().info(
            f'Chosen frontier: ({x:.2f}, {y:.2f}), '
            f'path length: {self.best_path_length:.2f} m'
        )

        self.visited_goals.append((x, y))
        self.send_navigation_goal(
            x, y, self.current_orientation, returning=False
        )

    def return_to_checkpoint(self, robot_x, robot_y, orientation):
        if len(self.checkpoints) <= 1:
            self.get_logger().info(
                'No previous checkpoint available. Waiting for new frontiers.'
            )
            self.busy = False
            return

        checkpoint = self.checkpoints[-1]

        if self.distance((robot_x, robot_y), checkpoint) <= self.goal_tolerance:
            self.checkpoints.pop()
            self.busy = False
            return

        self.get_logger().info(
            f'Returning to Old Point: '
            f'({checkpoint[0]:.2f}, {checkpoint[1]:.2f})'
        )

        self.busy = True
        self.returning_to_checkpoint = True

        self.send_navigation_goal(
            checkpoint[0], checkpoint[1], orientation, returning=True
        )

    def send_navigation_goal(self, x, y, orientation, returning):
        if not self.nav_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warning(
                'NavigateToPose action server is not available.'
            )
            self.busy = False
            return

        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(x, y, orientation)

        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, is_return=returning:
            self.navigation_goal_response(f, is_return)
        )

    def navigation_goal_response(self, future, returning):
        try:
            goal_handle = future.result()
        except Exception as error:
            self.get_logger().error(f'Navigation request failed: {error}')
            self.busy = False
            return

        if not goal_handle.accepted:
            self.get_logger().warning('Navigation goal rejected.')
            self.busy = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, is_return=returning:
            self.navigation_result(f, is_return)
        )

    def navigation_result(self, future, returning):
        try:
            response = future.result()

            if response.status == GoalStatus.STATUS_SUCCEEDED:
                if returning and len(self.checkpoints) > 1:
                    self.checkpoints.pop()

                self.get_logger().info(
                    'Navigation goal reached successfully.'
                )
            else:
                self.get_logger().warning(
                    f'Navigation ended with status {response.status}.'
                )

        except Exception as error:
            self.get_logger().error(f'Navigation result error: {error}')

        self.busy = False
        self.returning_to_checkpoint = False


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


if __name__ == '__main__':
    main()
