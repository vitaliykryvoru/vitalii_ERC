#!/usr/bin/env python3

import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import LaserScan

class ExplorationManager(Node):

    def __init__(self):
        super().__init__('exploration_manager')

        # Параметри джерела карти та систем координат.
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('global_frame', 'map')

        # Геометричні розміри корпусу робота.
        self.declare_parameter('footprint_length', 0.76)
        self.declare_parameter('footprint_width', 0.66)

        # Додатковий діаметр безпечного кола навколо робота.
            # Використовується разом із footprint_length для розрахунку радіуса кола.
        self.declare_parameter('goal_extra_diameter', -0.20)# 0.10
            # Додаткова відстань позаду центру робота для початкового розташування забороненої межі.
        self.declare_parameter('boundary_extra_offset', 0.10)
            # Додаткова відстань до довжини робота, після проходження якої створюється нова рухома заборонена межа.
        self.declare_parameter('boundary_update_extra', 0.20)
            # Додатковий запас безпеки між корпусом робота та забороненою межею.
        self.declare_parameter('boundary_safety_margin', 0.02)
        
        self.boundary_safety_margin = float(
            self.get_parameter('boundary_safety_margin').value
        )

        # Параметри пошуку кандидатів та виключення відвіданих точок.
        self.declare_parameter('candidate_spacing', 0.25)  # Відстань між сусідніми кандидатами під час пошуку цілей.
        self.declare_parameter('visited_radius', 0.5)  # Радіус навколо відвіданої точки, у якому нові цілі відхиляються.
        self.declare_parameter('occupancy_threshold', 50)  # Поріг зайнятості клітинки карти для класифікації перешкод.
        self.declare_parameter('scan_max_age', 1.0)
        self.declare_parameter('scan_goal_clearance', 0.55)

        self.scan_max_age = max(
            0.1,
            float(self.get_parameter('scan_max_age').value)
        )

        self.scan_goal_clearance = max(
            0.05,
            float(self.get_parameter('scan_goal_clearance').value)
        )


        # Період повторної перевірки карти та ідентифікатор планувальника.
        self.declare_parameter('recheck_interval', 1.0)
        self.declare_parameter('planner_id', '')

        self.global_frame = str(
            self.get_parameter('global_frame').value
        )

        self.robot_frame = str(
            self.get_parameter('robot_frame').value
        )

        self.map_topic = str(
            self.get_parameter('map_topic').value
        )

        self.length = float(
            self.get_parameter('footprint_length').value
        )

        self.width = float(
            self.get_parameter('footprint_width').value
        )

        # Радіус кола безпеки навколо кожної потенційної цілі.
        self.safe_radius = (
            self.length +
            float(self.get_parameter('goal_extra_diameter').value)
        ) / 2.0

        # Відстань від центра робота назад до початку забороненої межі.
        self.boundary_rear_offset = (
            self.length / 2.0 +
            float(self.get_parameter('boundary_extra_offset').value)
        )

        # Відстань переміщення робота, після якої створюється нова межа.
        self.boundary_update_distance = (
            self.length +
            float(self.get_parameter('boundary_update_extra').value)
        )

        # Мінімальний запас між корпусом робота та забороненою межею.
        self.boundary_margin = max(
            0.0,
            float(self.get_parameter('boundary_safety_margin').value)
        )

        # Мінімальний крок між кандидатами у віддаленій області карти.
        self.candidate_spacing = max(
            0.05,
            float(self.get_parameter('candidate_spacing').value)
        )

        # Радіус, у межах якого нова ціль вважається вже відвіданою.
        self.visited_radius = max(
            0.0,
            float(self.get_parameter('visited_radius').value)
        )

        self.occupancy_threshold = int(
            self.get_parameter('occupancy_threshold').value
        )

        self.planner_id = str(
            self.get_parameter('planner_id').value
        )

        # Зберігає останню отриману SLAM-карту.
        self.map_data: Optional[OccupancyGrid] = None

        self.latest_scan: Optional[LaserScan] = None

        # Координати забороненої межі та її орієнтація в map.
        self.boundary_point: Optional[Tuple[float, float]] = None
        self.boundary_yaw: Optional[float] = None

        # Контрольна точка, від якої вимірюється переміщення робота.
        self.current_point: Optional[Tuple[float, float]] = None

        # Список успішно відвіданих цілей.
        self.visited_goals: List[Tuple[float, float]] = []

        # Формат кандидата: (пріоритет, x, y, відстань).
        # Пріоритет 0 означає, що коло повністю перебуває у дозволеній зоні.
        # Пріоритет 1 означає, що коло може торкатися забороненої зони,
        # але корпус робота залишається на дозволеній стороні.
        self.candidates: List[Tuple[int, float, float, float]] = []

        # Індекс кандидата, який зараз перевіряє Nav2.
        self.candidate_index = 0

        # Показує, чи триває перевірка кандидатів або побудова маршруту.
        self.planning = False

        # Показує, чи виконується поточна навігаційна ціль.
        self.navigating = False

        # Зберігає дескриптори поточних запитів Nav2.
        self.path_goal_handle = None
        self.nav_goal_handle = None

        # Зберігає координати цілі, яка зараз перевіряється або виконується.
        self.pending_goal: Optional[Tuple[float, float]] = None

        # Лічильники роботи Nav2.
        self.nav_stats = {
            'path_requests': 0,
            'path_accepted': 0,
            'path_rejected': 0,
            'path_succeeded': 0,
            'path_failed': 0,
            'path_empty': 0,
            'path_exceptions': 0,

            'navigation_requests': 0,
            'navigation_accepted': 0,
            'navigation_rejected': 0,
            'navigation_succeeded': 0,
            'navigation_failed': 0,
            'navigation_exceptions': 0,
        }

        # Буфер і слухач TF для отримання позиції робота.
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Отримання актуальної SLAM-карти.
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Публікація маркерів забороненої межі та контрольної точки.
        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/phoenyx_exploration/markers',
            10
        )

        # Клієнт перевірки досяжності цілей через Nav2.
        self.path_client = ActionClient(
            self,
            ComputePathToPose,
            'compute_path_to_pose'
        )

        # Клієнт виконання навігаційних цілей через Nav2.
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        # Запуск періодичного циклу exploration.
        interval = max(
            0.1,
            float(self.get_parameter('recheck_interval').value)
        )

        self.timer = self.create_timer(
            interval,
            self.timer_callback
        )

        self.get_logger().info(
            'Phoenyx-I exploration manager initialized.'
        )

        self.get_logger().info(
            f'Safety circle radius: {self.safe_radius:.3f} m; '
            f'boundary update distance: '
            f'{self.boundary_update_distance:.3f} m.'
        )

    # =========================================================
    # КАРТА ТА ПОЗА РОБОТА
    # =========================================================

    def map_callback(self, msg: OccupancyGrid) -> None:

        # Зберігає останню отриману карту для пошуку цілей.
        self.map_data = msg

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def calculate_goal_orientation(
        self,
        robot_x: float,
        robot_y: float,
        goal_x: float,
        goal_y: float
    ) -> float:
        """
        Обчислює орієнтацію робота в напрямку руху
        від поточного положення до кінцевої точки.
        """

        dx = goal_x - robot_x
        dy = goal_y - robot_y

        return math.atan2(dy, dx)

    def get_robot_pose(self) -> Optional[Tuple[float, float, float]]:

        try:
            # Отримує трансформацію між глобальною системою координат
            # та системою координат центра робота.
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_frame,
                rclpy.time.Time()
            )

            translation = transform.transform.translation
            rotation = transform.transform.rotation

            # Перетворює кватерніон орієнтації на кут yaw.
            sin_yaw = 2.0 * (
                rotation.w * rotation.z +
                rotation.x * rotation.y
            )

            cos_yaw = 1.0 - 2.0 * (
                rotation.y * rotation.y +
                rotation.z * rotation.z
            )

            yaw = math.atan2(sin_yaw, cos_yaw)

            return translation.x, translation.y, yaw

        except Exception as error:

            # Повертає відсутність позиції, якщо TF недоступний.
            self.get_logger().debug(
                f'Waiting for TF: {error}'
            )

            return None

    # =========================================================
    # ЗАБОРОНЕНА МЕЖА
    # =========================================================

    def create_or_replace_boundary(
        self,
        x: float,
        y: float,
        yaw: float
    ) -> None:

        # Розміщує межу позаду робота на заданій відстані.
        self.boundary_point = (
            x - self.boundary_rear_offset * math.cos(yaw),
            y - self.boundary_rear_offset * math.sin(yaw)
        )

        # Фіксує напрямок нормалі межі в глобальній системі map.
        self.boundary_yaw = yaw

        # Зберігає нову контрольну точку для наступного переміщення межі.
        self.current_point = (x, y)

        self.get_logger().info(
            f'New forbidden boundary: '
            f'({self.boundary_point[0]:.2f}, '
            f'{self.boundary_point[1]:.2f})'
        )

    def boundary_signed_distance(
        self,
        x: float,
        y: float
    ) -> float:

        # Повертає нескінченність, якщо межа ще не створена.
        if self.boundary_point is None or self.boundary_yaw is None:
            return float('inf')

        dx = x - self.boundary_point[0]
        dy = y - self.boundary_point[1]

        # Обчислює положення точки відносно нормалі межі.
        return (
            dx * math.cos(self.boundary_yaw) +
            dy * math.sin(self.boundary_yaw)
        )

    def is_forbidden(self, x: float, y: float) -> bool:

        # Відхиляє точки, які перебувають за забороненою межею.
        return self.boundary_signed_distance(x, y) < 0.0

    def footprint_support(self, yaw: float) -> float:

        # Повертає половину габариту прямокутного корпусу
        # у напрямку нормалі забороненої межі.
        if self.boundary_yaw is None:
            return 0.0

        angle = yaw - self.boundary_yaw

        return (
            0.5 * self.length * abs(math.cos(angle)) +
            0.5 * self.width * abs(math.sin(angle))
        )

    # =========================================================
    # ПЕРЕТВОРЕННЯ КООРДИНАТ КАРТИ
    # =========================================================

    def get_map_origin_yaw(self) -> float:

        # Отримує орієнтацію початку координат SLAM-карти.
        q = self.map_data.info.origin.orientation

        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def world_to_map_local(
        self,
        x: float,
        y: float
    ) -> Tuple[float, float]:

        # Перетворює глобальні координати точки на координати карти.
        info = self.map_data.info
        origin = info.origin.position

        origin_yaw = self.get_map_origin_yaw()

        dx = x - origin.x
        dy = y - origin.y

        local_x = (
            math.cos(origin_yaw) * dx +
            math.sin(origin_yaw) * dy
        )

        local_y = (
            -math.sin(origin_yaw) * dx +
            math.cos(origin_yaw) * dy
        )

        return local_x, local_y

    def map_local_to_world(
        self,
        local_x: float,
        local_y: float
    ) -> Tuple[float, float]:

        # Перетворює координати клітинки карти на глобальні координати.
        info = self.map_data.info
        origin = info.origin.position

        origin_yaw = self.get_map_origin_yaw()

        world_x = (
            origin.x +
            math.cos(origin_yaw) * local_x -
            math.sin(origin_yaw) * local_y
        )

        world_y = (
            origin.y +
            math.sin(origin_yaw) * local_x +
            math.cos(origin_yaw) * local_y
        )

        return world_x, world_y

    # =========================================================
    # ПЕРЕВІРКА КОЛА БЕЗПЕКИ
    # =========================================================

    def check_circle_safety(
        self,
        x: float,
        y: float
    ) -> Tuple[bool, str]:

        # Відхиляє перевірку, якщо карта відсутня.
        if self.map_data is None:
            return False, 'no_map'

        info = self.map_data.info
        resolution = info.resolution

        # Відхиляє карту з некоректною роздільною здатністю.
        if resolution <= 0.0:
            return False, 'invalid_resolution'

        center_x, center_y = self.world_to_map_local(x, y)

        # Визначає клітинки карти, які можуть перетинатися з колом.
        min_x = math.floor(
            (center_x - self.safe_radius) / resolution
        )

        max_x = math.floor(
            (center_x + self.safe_radius) / resolution
        )

        min_y = math.floor(
            (center_y - self.safe_radius) / resolution
        )

        max_y = math.floor(
            (center_y + self.safe_radius) / resolution
        )

        for cell_y in range(min_y, max_y + 1):

            for cell_x in range(min_x, max_x + 1):

                # Обчислює найближчу точку прямокутної клітинки до центра кола.
                square_min_x = cell_x * resolution
                square_max_x = square_min_x + resolution

                square_min_y = cell_y * resolution
                square_max_y = square_min_y + resolution

                nearest_x = min(
                    max(center_x, square_min_x),
                    square_max_x
                )

                nearest_y = min(
                    max(center_y, square_min_y),
                    square_max_y
                )

                distance = math.hypot(
                    center_x - nearest_x,
                    center_y - nearest_y
                )

                # Перевіряє лише клітинки, яких торкається коло безпеки.
                if distance > self.safe_radius:
                    continue

                # Відхиляє коло, якщо воно виходить за межі карти.
                if (
                    cell_x < 0 or
                    cell_y < 0 or
                    cell_x >= info.width or
                    cell_y >= info.height
                ):
                    return False, 'outside_map'

                index = cell_y * info.width + cell_x
                occupancy = self.map_data.data[index]

                # Відхиляє коло, якщо воно перетинає невідому область.
                if occupancy == -1:
                    return False, 'unknown_cell'

                # Відхиляє коло, якщо воно перетинає зайняту клітинку.
                if occupancy > 50:
                    return False, 'occupied_cell'

                # Відхиляє коло, якщо карта містить некоректне значення.
                if occupancy < -1:
                    return False, 'invalid_cell'

        # Дозволяє кандидата, якщо все коло перебуває у відомій вільній області.
        return True, 'safe'

    # =========================================================
    # ВІДВІДАНІ ТОЧКИ
    # =========================================================

    def is_visited(self, x: float, y: float) -> bool:

        # Відхиляє нову ціль, якщо вона розташована біля вже досягнутої цілі.
        return any(
            math.hypot(x - old_x, y - old_y) <= self.visited_radius
            for old_x, old_y in self.visited_goals
        )

    # =========================================================
    # ФОРМУВАННЯ КАНДИДАТІВ
    # =========================================================

    
    def build_candidates(
        self,
        robot_x: float,
        robot_y: float,
        robot_yaw: float
    ) -> List[Tuple[int, float, float, float]]:

        # ---------------------------------------------------------
        # 1. Перевірка наявності карти та LiDAR
        # ---------------------------------------------------------

        if self.map_data is None:
            self.get_logger().warn(
                'Cannot build candidates: SLAM map is not available.'
            )
            return []

        if self.latest_scan is None:
            self.get_logger().warn(
                'Cannot build candidates: LiDAR scan is not available.'
            )
            return []

        scan = self.latest_scan

        if not scan.header.frame_id:
            self.get_logger().warn(
                'Cannot build candidates: LiDAR frame_id is empty.'
            )
            return []

        if (
            scan.header.stamp.sec == 0
            and scan.header.stamp.nanosec == 0
        ):
            self.get_logger().warn(
                'Cannot build candidates: LiDAR scan has zero timestamp.'
            )
            return []

        # ---------------------------------------------------------
        # 2. Перевірка актуальності сканування
        # ---------------------------------------------------------

        scan_time = rclpy.time.Time.from_msg(
            scan.header.stamp,
            clock_type=self.get_clock().clock_type
        )

        now = self.get_clock().now()

        scan_age = (
            now - scan_time
        ).nanoseconds / 1e9

        if scan_age > self.scan_max_age or scan_age < -0.1:
            self.get_logger().warn(
                f'Cannot build candidates: LiDAR scan is stale or '
                f'has invalid future timestamp. Age={scan_age:.2f}s.'
            )
            return []

        # ---------------------------------------------------------
        # 3. Отримання трансформації LiDAR -> map
        # ---------------------------------------------------------

        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                scan.header.frame_id,
                scan_time
            )

        except Exception as error:
            self.get_logger().warn(
                f'Cannot transform LiDAR scan into map frame: {error}'
            )
            return []

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        tx = translation.x
        ty = translation.y
        tz = translation.z

        qx = rotation.x
        qy = rotation.y
        qz = rotation.z
        qw = rotation.w

        # ---------------------------------------------------------
        # 4. Підготовка діагностики
        # ---------------------------------------------------------

        total_scan_beams = len(scan.ranges)
        valid_scan_beams = 0
        invalid_scan_beams = 0
        no_return_beams = 0
        too_close_beams = 0

        free_scan_candidates = 0
        rejected_boundary_side = 0
        rejected_boundary_footprint = 0
        rejected_visited = 0

        circle_safe = 0
        circle_unknown = 0
        circle_occupied = 0
        circle_outside_map = 0
        circle_invalid = 0

        priority_0 = 0
        priority_1 = 0

        candidates_by_cell = {}

        # ---------------------------------------------------------
        # 5. Визначення відступів
        # ---------------------------------------------------------

        clearance = max(
            self.scan_goal_clearance,
            self.safe_radius + 0.10
        )

        min_goal_distance = max(
            0.5,
            self.safe_radius + 0.10
        )

        # ---------------------------------------------------------
        # 6. Перетворення точки з LiDAR frame у map frame
        # ---------------------------------------------------------

        def transform_point_to_map(px, py):

            # Початковий вектор точки в системі координат LiDAR.
            vx = px
            vy = py
            vz = 0.0

            # Поворот через кватерніон.
            # t = 2 * cross(q.xyz, v)

            t_x = 2.0 * (qy * vz - qz * vy)
            t_y = 2.0 * (qz * vx - qx * vz)
            t_z = 2.0 * (qx * vy - qy * vx)

            # v_rot = v + qw * t + cross(q.xyz, t)

            rotated_x = (
                vx
                + qw * t_x
                + (qy * t_z - qz * t_y)
            )

            rotated_y = (
                vy
                + qw * t_y
                + (qz * t_x - qx * t_z)
            )

            rotated_z = (
                vz
                + qw * t_z
                + (qx * t_y - qy * t_x)
            )

            return (
                tx + rotated_x,
                ty + rotated_y
            )

        # ---------------------------------------------------------
        # 7. Генерація кандидатів безпосередньо з LiDAR
        # ---------------------------------------------------------

        for index, measured_range in enumerate(scan.ranges):

            angle = (
                scan.angle_min
                + index * scan.angle_increment
            )

            # NaN, -inf та некоректні значення відкидаємо.
            if math.isnan(measured_range):
                invalid_scan_beams += 1
                continue

            if measured_range == -float('inf'):
                invalid_scan_beams += 1
                continue

            # +inf означає, що перешкоду не виявлено
            # в межах максимальної дальності датчика.
            if measured_range == float('inf'):
                measured_range = scan.range_max
                no_return_beams += 1

            if (
                not math.isfinite(measured_range)
                or measured_range < scan.range_min
                or measured_range > scan.range_max
            ):
                invalid_scan_beams += 1
                continue

            valid_scan_beams += 1

            # -----------------------------------------------------
            # 8. Розміщення кандидата перед перешкодою
            # -----------------------------------------------------

            candidate_distance = measured_range - clearance

            if candidate_distance <= min_goal_distance:
                too_close_beams += 1
                continue

            # Точка лежить на тому самому промені LiDAR,
            # але перед місцем виявлення перешкоди.
            local_x = candidate_distance * math.cos(angle)
            local_y = candidate_distance * math.sin(angle)

            x, y = transform_point_to_map(
                local_x,
                local_y
            )

            free_scan_candidates += 1

            # -----------------------------------------------------
            # 9. Перевірка забороненої півплощини
            # -----------------------------------------------------

            signed_distance = self.boundary_signed_distance(
                x,
                y
            )

            if signed_distance < 0.0:
                rejected_boundary_side += 1
                continue

            # -----------------------------------------------------
            # 10. Перевірка фізичного габариту робота
            # -----------------------------------------------------

            support = (
                self.footprint_support(robot_yaw)
                + self.boundary_safety_margin
            )

            if signed_distance < support:
                rejected_boundary_footprint += 1
                continue

            # -----------------------------------------------------
            # 11. Перевірка відвіданих точок
            # -----------------------------------------------------

            if self.is_visited(x, y):
                rejected_visited += 1
                continue

            # -----------------------------------------------------
            # 12. Перевірка кола безпеки за SLAM-картою
            # -----------------------------------------------------

            is_safe, reason = self.check_circle_safety(
                x,
                y
            )

            if not is_safe:

                if reason == 'unknown_cell':
                    circle_unknown += 1

                elif reason == 'occupied_cell':
                    circle_occupied += 1

                elif reason == 'outside_map':
                    circle_outside_map += 1

                else:
                    circle_invalid += 1

                continue

            circle_safe += 1

            # -----------------------------------------------------
            # 13. Визначення пріоритету кандидата
            # -----------------------------------------------------

            if signed_distance > self.safe_radius + 1e-6:
                tier = 0
                priority_0 += 1

            else:
                tier = 1
                priority_1 += 1

            distance = math.hypot(
                x - robot_x,
                y - robot_y
            )

            candidate = (
                tier,
                x,
                y,
                distance
            )

            # -----------------------------------------------------
            # 14. Усунення надто близьких кандидатів
            # -----------------------------------------------------

            cell_key = (
                int(math.floor(x / self.candidate_spacing)),
                int(math.floor(y / self.candidate_spacing))
            )

            previous = candidates_by_cell.get(cell_key)

            if previous is None:
                candidates_by_cell[cell_key] = candidate

            else:
                # У межах однієї комірки залишаємо найдальшого кандидата.
                if candidate[3] > previous[3]:
                    candidates_by_cell[cell_key] = candidate

        # ---------------------------------------------------------
        # 15. Формування фінального списку
        # ---------------------------------------------------------

        candidates = list(candidates_by_cell.values())

        # Найдальші допустимі кандидати перевіряються першими.
        candidates.sort(
            key=lambda candidate: -candidate[3]
        )

        # ---------------------------------------------------------
        # 16. Діагностика
        # ---------------------------------------------------------

        self.get_logger().info(
            '[LIDAR CANDIDATE DIAGNOSTICS] '
            f'beams={total_scan_beams}, '
            f'valid={valid_scan_beams}, '
            f'invalid={invalid_scan_beams}, '
            f'no_return={no_return_beams}, '
            f'too_close={too_close_beams}, '
            f'free_candidates={free_scan_candidates}, '
            f'boundary_side_rejections={rejected_boundary_side}, '
            f'boundary_footprint_rejections={rejected_boundary_footprint}, '
            f'visited_rejections={rejected_visited}, '
            f'circle_safe={circle_safe}, '
            f'circle_unknown={circle_unknown}, '
            f'circle_occupied={circle_occupied}, '
            f'circle_outside_map={circle_outside_map}, '
            f'circle_invalid={circle_invalid}, '
            f'tier_0={priority_0}, '
            f'tier_1={priority_1}, '
            f'final_candidates={len(candidates)}'
        )

        if not candidates:

            if valid_scan_beams == 0:
                diagnosis = 'NO_VALID_SCAN_BEAMS'

            elif free_scan_candidates == 0:
                diagnosis = 'NO_FREE_SCAN_CANDIDATES'

            elif (
                rejected_boundary_side
                + rejected_boundary_footprint
                > 0
            ):
                diagnosis = 'BOUNDARY_REJECTIONS'

            elif (
                circle_unknown
                + circle_occupied
                + circle_outside_map
                + circle_invalid
                > 0
            ):
                diagnosis = 'SAFETY_CIRCLE_REJECTIONS'

            elif rejected_visited > 0:
                diagnosis = 'VISITED_GOALS_REJECTIONS'

            else:
                diagnosis = 'NO_CANDIDATES_AFTER_FILTERING'

            self.get_logger().warn(
                f'[LIDAR CANDIDATE DIAGNOSIS] {diagnosis}'
            )

        return candidates


    # =========================================================
    # СТВОРЕННЯ ЦІЛІ ДЛЯ NAV2
    # =========================================================

    def make_pose(
        self,
        x: float,
        y: float,
        yaw: float
    ) -> PoseStamped:

        pose = PoseStamped()

        # Встановлює глобальну систему координат для навігаційної цілі.
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        # Встановлює орієнтацію цілі.
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    # =========================================================
    # ПЕРЕВІРКА ДОСЯЖНОСТІ КАНДИДАТІВ
    # =========================================================

    def start_planning(
        self,
        robot_pose: Tuple[float, float, float]
    ) -> None:

        # Перевіряє доступність сервера побудови маршруту.
        self.get_logger().info(
            '[BLOCK: NAV2] Checking ComputePathToPose server...'
        )

        if not self.path_client.wait_for_server(timeout_sec=0.1):

            self.get_logger().error(
                '[BLOCK: NAV2] ComputePathToPose server unavailable.'
            )

            return

        # Перевіряє доступність сервера виконання навігації.
        self.get_logger().info(
            '[BLOCK: NAV2] Checking NavigateToPose server...'
        )

        if not self.nav_client.wait_for_server(timeout_sec=0.1):

            self.get_logger().error(
                '[BLOCK: NAV2] NavigateToPose server unavailable.'
            )

            return

        self.get_logger().info(
            '[BLOCK: NAV2] Both action servers are available.'
        )

        # Формує список безпечних кандидатів на основі поточної SLAM-карти.
        self.candidates = self.build_candidates(
            robot_pose[0],
            robot_pose[1],
            robot_pose[2]
        )

        self.candidate_index = 0

        # Зупиняє планування, якщо жодна ціль не пройшла перевірки.
        if not self.candidates:

            self.get_logger().error(
                '[BLOCK: GOAL SELECTION] No safe goal candidates. '
                'Nav2 path planning was not started.'
            )

            return

        self.get_logger().info(
            f'[BLOCK: GOAL SELECTION] '
            f'{len(self.candidates)} candidates available. '
            f'Starting reachability checks.'
        )

        # Позначає початок перевірки досяжності кандидатів.
        self.planning = True

        self.try_next_candidate(robot_pose)

    def try_next_candidate(
        self,
        robot_pose: Tuple[float, float, float]
    ) -> None:

        # Завершує пошук, якщо всі кандидати вже перевірені.
        if self.candidate_index >= len(self.candidates):

            self.planning = False

            self.get_logger().error(
                '[BLOCK: NAV2 PATH PLANNING] '
                'Every generated candidate was tested, '
                'but none produced a valid path.\n'
                f'  Path requests: {self.nav_stats["path_requests"]}\n'
                f'  Accepted: {self.nav_stats["path_accepted"]}\n'
                f'  Rejected: {self.nav_stats["path_rejected"]}\n'
                f'  Successful: {self.nav_stats["path_succeeded"]}\n'
                f'  Failed: {self.nav_stats["path_failed"]}\n'
                f'  Empty paths: {self.nav_stats["path_empty"]}'
            )

            return

        robot_x, robot_y, _ = robot_pose

        tier, x, y, distance = self.candidates[
            self.candidate_index
        ]

        # Зберігає ціль, яка зараз перевіряється через Nav2.
        self.pending_goal = (x, y)

        # Обчислює орієнтацію за напрямком руху до кандидата.
        goal_yaw = self.calculate_goal_orientation(
            robot_x,
            robot_y,
            x,
            y
        )

        request = ComputePathToPose.Goal()

        request.goal = self.make_pose(
            x,
            y,
            goal_yaw
        )

        # Дозволяє Nav2 самостійно визначити початкову позицію.
        request.use_start = False
        request.planner_id = self.planner_id

        self.nav_stats['path_requests'] += 1

        self.get_logger().info(
            '[BLOCK: PATH CHECK] '
            f'Testing candidate {self.candidate_index + 1}/'
            f'{len(self.candidates)}: '
            f'position=({x:.2f}, {y:.2f}), '
            f'distance={distance:.2f} m, '
            f'priority={tier}.'
        )

        # Надсилає запит на побудову маршруту до поточного кандидата.
        future = self.path_client.send_goal_async(request)

        future.add_done_callback(
            lambda result: self.path_goal_response(
                result,
                robot_pose,
                goal_yaw
            )
        )

    def path_goal_response(
        self,
        future,
        robot_pose: Tuple[float, float, float],
        goal_yaw: float
    ) -> None:

        try:
            self.path_goal_handle = future.result()

            # Відхиляє кандидата, якщо Nav2 не прийняв запит на маршрут.
            if not self.path_goal_handle.accepted:

                self.nav_stats['path_rejected'] += 1

                self.get_logger().warn(
                    '[BLOCK: PATH CHECK] Nav2 rejected '
                    'ComputePathToPose request.'
                )

                self.candidate_index += 1
                self.try_next_candidate(robot_pose)

                return

            self.nav_stats['path_accepted'] += 1

            self.get_logger().info(
                '[BLOCK: PATH CHECK] ComputePathToPose request accepted.'
            )

            # Очікує результат побудови маршруту.
            result_future = (
                self.path_goal_handle.get_result_async()
            )

            result_future.add_done_callback(
                lambda result: self.path_result_callback(
                    result,
                    robot_pose,
                    goal_yaw
                )
            )

        except Exception as error:

            self.nav_stats['path_exceptions'] += 1

            self.get_logger().error(
                f'[BLOCK: PATH CHECK] Request exception: {error}'
            )

            self.candidate_index += 1
            self.try_next_candidate(robot_pose)

    def path_result_callback(
        self,
        future,
        robot_pose: Tuple[float, float, float],
        goal_yaw: float
    ) -> None:

        try:
            wrapped_result = future.result()
            path = wrapped_result.result.path

            # Відхиляє маршрут, якщо Nav2 повернув статус невдачі.
            if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:

                self.nav_stats['path_failed'] += 1

                self.get_logger().warn(
                    '[BLOCK: PATH CHECK] Nav2 failed to calculate path. '
                    f'Status={wrapped_result.status}.'
                )

                self.candidate_index += 1
                self.try_next_candidate(robot_pose)

                return

            # Відхиляє маршрут, якщо Nav2 не повернув жодної пози.
            if len(path.poses) == 0:

                self.nav_stats['path_empty'] += 1

                self.get_logger().warn(
                    '[BLOCK: PATH CHECK] Nav2 returned an empty path.'
                )

                self.candidate_index += 1
                self.try_next_candidate(robot_pose)

                return

            self.nav_stats['path_succeeded'] += 1

            self.get_logger().info(
                '[BLOCK: PATH CHECK] Valid path found. '
                f'Path poses: {len(path.poses)}.'
            )

            # Зупиняє передачу цілі, якщо поточна ціль відсутня.
            if self.pending_goal is None:

                self.get_logger().error(
                    '[BLOCK: NAVIGATION] No pending goal exists.'
                )

                self.planning = False
                return

            x, y = self.pending_goal

            # Передає ціль на виконання після успішної побудови маршруту.
            self.send_navigation_goal(
                x,
                y,
                goal_yaw
            )

        except Exception as error:

            self.nav_stats['path_exceptions'] += 1

            self.get_logger().error(
                f'[BLOCK: PATH CHECK] Result processing exception: {error}'
            )

            self.candidate_index += 1
            self.try_next_candidate(robot_pose)

    # =========================================================
    # ВИКОНАННЯ НАВІГАЦІЇ
    # =========================================================

    def send_navigation_goal(
        self,
        x: float,
        y: float,
        yaw: float
    ) -> None:

        goal = NavigateToPose.Goal()

        goal.pose = self.make_pose(
            x,
            y,
            yaw
        )

        self.nav_stats['navigation_requests'] += 1

        self.get_logger().info(
            '[BLOCK: NAVIGATION] Sending goal to NavigateToPose: '
            f'({x:.2f}, {y:.2f}).'
        )

        # Передає вибрану ціль серверу виконання навігації.
        future = self.nav_client.send_goal_async(goal)

        future.add_done_callback(
            self.nav_goal_response
        )

    def nav_goal_response(self, future) -> None:

        try:
            self.nav_goal_handle = future.result()

            # Зупиняє виконання, якщо Nav2 відхилив навігаційну ціль.
            if not self.nav_goal_handle.accepted:

                self.nav_stats['navigation_rejected'] += 1
                self.planning = False

                self.get_logger().error(
                    '[BLOCK: NAVIGATION] Nav2 rejected NavigateToPose goal.'
                )

                self.pending_goal = None
                return

            self.nav_stats['navigation_accepted'] += 1

            # Позначає початок фактичного виконання навігаційної цілі.
            self.navigating = True
            self.planning = False

            self.get_logger().info(
                '[BLOCK: NAVIGATION] Goal accepted. '
                'Nav2 is executing navigation.'
            )

            # Очікує завершення навігації.
            result_future = (
                self.nav_goal_handle.get_result_async()
            )

            result_future.add_done_callback(
                self.nav_result_callback
            )

        except Exception as error:

            self.nav_stats['navigation_exceptions'] += 1
            self.planning = False
            self.pending_goal = None

            self.get_logger().error(
                f'[BLOCK: NAVIGATION] Goal request exception: {error}'
            )

    def nav_result_callback(self, future) -> None:

        self.navigating = False

        try:
            result = future.result()

            # Додає ціль до списку відвіданих лише після успіху Nav2.
            if (
                result.status == GoalStatus.STATUS_SUCCEEDED
                and self.pending_goal is not None
            ):

                self.nav_stats['navigation_succeeded'] += 1

                self.visited_goals.append(
                    self.pending_goal
                )

                self.get_logger().info(
                    '[NAVIGATION RESULT] SUCCESS. '
                    f'Goal reached at '
                    f'({self.pending_goal[0]:.2f}, '
                    f'{self.pending_goal[1]:.2f}).'
                )

            else:

                self.nav_stats['navigation_failed'] += 1

                self.get_logger().error(
                    '[BLOCK: NAVIGATION] Navigation did not succeed. '
                    f'Action status={result.status}.'
                )

        except Exception as error:

            self.nav_stats['navigation_exceptions'] += 1

            self.get_logger().error(
                f'[BLOCK: NAVIGATION] Result exception: {error}'
            )

        # Виводить накопичену статистику запитів Nav2.
        self.get_logger().info(
            '[NAV2 STATISTICS]\n'
            f'  Path requests: {self.nav_stats["path_requests"]}\n'
            f'  Paths accepted: {self.nav_stats["path_accepted"]}\n'
            f'  Paths rejected: {self.nav_stats["path_rejected"]}\n'
            f'  Paths succeeded: {self.nav_stats["path_succeeded"]}\n'
            f'  Paths failed: {self.nav_stats["path_failed"]}\n'
            f'  Empty paths: {self.nav_stats["path_empty"]}\n'
            f'  Path exceptions: {self.nav_stats["path_exceptions"]}\n'
            f'  Navigation requests: {self.nav_stats["navigation_requests"]}\n'
            f'  Navigation accepted: {self.nav_stats["navigation_accepted"]}\n'
            f'  Navigation rejected: {self.nav_stats["navigation_rejected"]}\n'
            f'  Navigation succeeded: {self.nav_stats["navigation_succeeded"]}\n'
            f'  Navigation failed: {self.nav_stats["navigation_failed"]}\n'
            f'  Navigation exceptions: {self.nav_stats["navigation_exceptions"]}'
        )

        # Очищає поточну ціль після завершення навігації.
        self.pending_goal = None

    # =========================================================
    # RVIZ2 МАРКЕРИ
    # =========================================================

    def publish_markers(self) -> None:

        markers = MarkerArray()

        # Не публікує геометрію межі, якщо вона ще не створена.
        if (
            self.boundary_point is None
            or self.boundary_yaw is None
        ):

            self.marker_pub.publish(markers)
            return

        half_length = 100.0

        normal_x = math.cos(self.boundary_yaw)
        normal_y = math.sin(self.boundary_yaw)

        tangent_x = -normal_y
        tangent_y = normal_x

        # Створює лінію забороненої межі.
        line = Marker()

        line.header.frame_id = self.global_frame
        line.header.stamp = self.get_clock().now().to_msg()

        line.ns = 'phoenyx_forbidden_boundary'
        line.id = 0

        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD

        line.scale.x = 0.035

        line.color.r = 1.0
        line.color.g = 0.1
        line.color.b = 0.1
        line.color.a = 1.0

        line.points = [
            Point(
                x=self.boundary_point[0] - tangent_x * half_length,
                y=self.boundary_point[1] - tangent_y * half_length,
                z=0.05
            ),
            Point(
                x=self.boundary_point[0] + tangent_x * half_length,
                y=self.boundary_point[1] + tangent_y * half_length,
                z=0.05
            )
        ]

        markers.markers.append(line)

        # Показує контрольну точку, від якої вимірюється переміщення робота.
        if self.current_point is not None:

            point = Marker()

            point.header.frame_id = self.global_frame
            point.header.stamp = self.get_clock().now().to_msg()

            point.ns = 'phoenyx_current_point'
            point.id = 1

            point.type = Marker.SPHERE
            point.action = Marker.ADD

            point.pose.position.x = self.current_point[0]
            point.pose.position.y = self.current_point[1]
            point.pose.position.z = 0.08

            point.pose.orientation.w = 1.0

            point.scale.x = 0.16
            point.scale.y = 0.16
            point.scale.z = 0.16

            point.color.r = 1.0
            point.color.g = 0.8
            point.color.b = 0.0
            point.color.a = 1.0

            markers.markers.append(point)

        self.marker_pub.publish(markers)

    # =========================================================
    # ГОЛОВНИЙ ЦИКЛ
    # =========================================================

    def timer_callback(self) -> None:

        # Отримує поточну позицію та орієнтацію робота через TF.
        robot_pose = self.get_robot_pose()

        # Зупиняє цикл, якщо трансформація позиції робота недоступна.
        if robot_pose is None:

            self.get_logger().error(
                '[BLOCK: ROBOT POSE] Cannot obtain robot transform. '
                f'Check TF: {self.global_frame} -> {self.robot_frame}.'
            )

            return

        robot_x, robot_y, robot_yaw = robot_pose

        # Зупиняє цикл, якщо SLAM-карта ще не отримана.
        if self.map_data is None:

            self.get_logger().error(
                '[BLOCK: SLAM MAP] No map received. '
                f'Waiting for topic: {self.map_topic}.'
            )

            return

        # Створює початкову межу під час першого циклу.
        if self.boundary_point is None:

            self.create_or_replace_boundary(
                robot_x,
                robot_y,
                robot_yaw
            )

        # Перевіряє відстань від контрольної точки до поточної позиції.
        elif self.current_point is not None:

            traveled = math.hypot(
                robot_x - self.current_point[0],
                robot_y - self.current_point[1]
            )

            # Створює нову межу після досягнення заданої відстані.
            if traveled >= self.boundary_update_distance:

                self.get_logger().info(
                    '[BOUNDARY] Update threshold reached: '
                    f'{traveled:.2f} m.'
                )

                self.create_or_replace_boundary(
                    robot_x,
                    robot_y,
                    robot_yaw
                )

        # Оновлює маркери межі та контрольної точки в RViz2.
        self.publish_markers()

        # Не запускає новий пошук, поки Nav2 виконує поточну ціль.
        if self.navigating:

            self.get_logger().info(
                '[STATUS] Navigation is ACTIVE. '
                'Waiting for Nav2 result.'
            )

            return

        # Не запускає повторний пошук, поки перевіряються кандидати.
        if self.planning:

            self.get_logger().info(
                '[STATUS] Candidate/path planning is ACTIVE. '
                'Waiting for Nav2 response.'
            )

            return

        # Запускає новий цикл вибору та перевірки цілей.
        self.get_logger().info(
            '[STATUS] Starting exploration cycle. '
            f'Robot pose: x={robot_x:.2f}, '
            f'y={robot_y:.2f}, yaw={robot_yaw:.2f}.'
        )

        self.start_planning(robot_pose)

def main(args=None):

    rclpy.init(args=args)

    node = ExplorationManager()

    try:
        # Запускає обробку ROS 2 повідомлень, таймерів та відповідей Nav2.
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        # Знищує вузол і завершує роботу ROS 2.
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()