#!/usr/bin/env python3  # Запускає цей файл через Python 3 у середовищі ROS 2.
# -*- coding: utf-8 -*-  # Дозволяє використовувати українські коментарі у вихідному коді.

import math  # Математичні функції потрібні для координат, відстаней і кутів.
from typing import List, Optional, Tuple  # Типи роблять структуру даних та інтерфейси зрозумілішими.

import rclpy  # Основна Python-бібліотека ROS 2.
from action_msgs.msg import GoalStatus  # Константи статусів виконання ROS 2 action.
from geometry_msgs.msg import Point, PoseStamped  # Повідомлення координат і цільової пози.
from nav2_msgs.action import ComputePathToPose, NavigateToPose  # Дії Nav2 для перевірки маршруту та руху.
from nav2_msgs.msg import Costmap  # Сире повідомлення Costmap із числовими значеннями вартості клітинок.
from rclpy.action import ActionClient  # Клієнт для асинхронного виклику дій Nav2.
from rclpy.node import Node  # Базовий клас ROS 2 вузла.
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # QoS-профілі для Costmap і LiDAR.
from rclpy.time import Time  # Тип часу для синхронізованого отримання TF.
from sensor_msgs.msg import LaserScan  # Повідомлення з вимірами LiDAR.
from tf2_ros import Buffer, TransformException, TransformListener  # Отримання перетворень між системами координат.
from visualization_msgs.msg import Marker, MarkerArray  # Візуалізація забороненої межі в RViz2.


class ExplorationManager(Node):  # Вузол, який формує допустимі точки та вибирає ціль для робота.
    def __init__(self) -> None:  # Створює параметри, підписки, клієнти Nav2 та таймер.
        super().__init__('exploration_manager')  # Реєструє ROS 2 вузол під назвою exploration_manager.
        self.declare_parameter('global_frame', 'map')  # Задає глобальну систему координат SLAM.
        self.declare_parameter('robot_frame', 'base_footprint')  # Задає систему координат центра робота.
        self.declare_parameter('scan_topic', '/scan')  # Задає топік поточного сканування LiDAR.
        self.declare_parameter('global_costmap_topic', '/global_costmap/costmap_raw')  # Задає топік сирої глобальної Costmap Nav2.
        self.declare_parameter('candidate_diameter', 0.05)  # Задає діаметр однієї кандидатної точки, тобто 5 сантиметрів.
        self.declare_parameter('free_cost_value', 0)  # Дозволяє лише клітинки Costmap зі значенням повністю вільного простору.
        self.declare_parameter('lidar_endpoint_margin', 0.025)  # Відступ від кінця променя дорівнює половині діаметра кандидатної точки.
        self.declare_parameter('scan_max_age_sec', 1.0)  # Відкидає застаріле LiDAR-сканування старше вказаного часу.
        self.declare_parameter('costmap_max_age_sec', 2.0)  # Відкидає застарілу Costmap старше вказаного часу.
        self.declare_parameter('recheck_interval', 1.0)  # Задає період повторного формування списку допустимих точок.
        self.declare_parameter('planner_id', '')  # Порожнє значення використовує планувальник Nav2 за замовчуванням.
        self.declare_parameter('footprint_length', 0.76)  # Довжина робота потрібна для геометрії забороненої межі.
        self.declare_parameter('footprint_width', 0.66)  # Ширина робота потрібна лише для перевірки забороненої межі.
        self.declare_parameter('boundary_safety_margin', 0.02)  # Додає запас між прямокутним корпусом і забороненою межею.
        self.declare_parameter('boundary_extra_offset', 0.10)  # Додає 10 см зазор за задньою частиною робота під час створення межі.
        self.declare_parameter('boundary_update_extra', 0.20)  # Додає 20 см до довжини робота для інтервалу оновлення межі.
        self.declare_parameter('boundary_line_length', 100.0)  # Задає довжину лінії межі, що відображається в RViz2.
        self.global_frame = str(self.get_parameter('global_frame').value)  # Зберігає глобальну систему координат.
        self.robot_frame = str(self.get_parameter('robot_frame').value)  # Зберігає систему координат робота.
        self.scan_topic = str(self.get_parameter('scan_topic').value)  # Зберігає назву LiDAR-топіка.
        self.global_costmap_topic = str(self.get_parameter('global_costmap_topic').value)  # Зберігає назву топіка Global Costmap.
        self.candidate_diameter = float(self.get_parameter('candidate_diameter').value)  # Зберігає діаметр кандидатної точки в метрах.
        self.free_cost_value = int(self.get_parameter('free_cost_value').value)  # Зберігає єдине дозволене значення Costmap.
        self.lidar_endpoint_margin = max(0.0, float(self.get_parameter('lidar_endpoint_margin').value))  # Не дозволяє від'ємний відступ від точки вимірювання.
        self.scan_max_age_sec = max(0.1, float(self.get_parameter('scan_max_age_sec').value))  # Забезпечує додатний тайм-аут LiDAR.
        self.costmap_max_age_sec = max(0.1, float(self.get_parameter('costmap_max_age_sec').value))  # Забезпечує додатний тайм-аут Costmap.
        self.recheck_interval = max(0.1, float(self.get_parameter('recheck_interval').value))  # Забезпечує мінімальну частоту циклу пошуку.
        self.planner_id = str(self.get_parameter('planner_id').value)  # Зберігає ідентифікатор планувальника Nav2.
        self.footprint_length = max(0.0, float(self.get_parameter('footprint_length').value))  # Зберігає довжину корпусу для геометрії межі.
        self.footprint_width = max(0.0, float(self.get_parameter('footprint_width').value))  # Зберігає ширину корпусу лише для перевірки межі.
        self.boundary_safety_margin = max(0.0, float(self.get_parameter('boundary_safety_margin').value))  # Зберігає запас безпеки від забороненої межі.
        self.boundary_rear_offset = self.footprint_length / 2.0 + float(self.get_parameter('boundary_extra_offset').value)  # Розташовує лінію позаду корпуса.
        self.boundary_update_distance = self.footprint_length + float(self.get_parameter('boundary_update_extra').value)  # Визначає пройдений шлях до оновлення межі.
        self.boundary_line_length = max(1.0, float(self.get_parameter('boundary_line_length').value))  # Забезпечує ненульову довжину лінії RViz2.
        self.latest_scan: Optional[LaserScan] = None  # Зберігає останнє повідомлення LiDAR.
        self.costmap_data: Optional[Costmap] = None  # Зберігає останню повну сирої Costmap Nav2.
        self.boundary_point: Optional[Tuple[float, float]] = None  # Зберігає незмінну позицію поточної забороненої межі.
        self.boundary_yaw: Optional[float] = None  # Зберігає напрямок нормалі до поточної межі.
        self.boundary_reference_point: Optional[Tuple[float, float]] = None  # Зберігає позицію робота під час останнього оновлення межі.
        self.candidates: List[Tuple[float, float, float]] = []  # Зберігає допустимі точки у форматі відстань, X, Y.
        self.candidate_index = 0  # Зберігає індекс наступної точки для перевірки через Nav2.
        self.planning = False  # Позначає активну послідовність перевірки кандидатів.
        self.navigating = False  # Позначає фактичне виконання цілі через NavigateToPose.
        self.pending_goal: Optional[Tuple[float, float]] = None  # Зберігає координати кандидатної цілі, що перевіряється або виконується.
        self.planning_robot_pose: Optional[Tuple[float, float, float]] = None  # Зберігає позу робота на початку поточного циклу вибору.
        self.tf_buffer = Buffer()  # Створює буфер трансформацій TF.
        self.tf_listener = TransformListener(self.tf_buffer, self)  # Запускає отримання TF-повідомлень.
        costmap_qos = QoSProfile(  # Формує QoS для latched-публікації сирої Costmap Nav2.
            history=HistoryPolicy.KEEP_LAST,  # Зберігає останнє повідомлення Costmap.
            depth=1,  # Достатньо одного повного актуального повідомлення Costmap.
            reliability=ReliabilityPolicy.RELIABLE,  # Вимагає надійної доставки Costmap.
            durability=DurabilityPolicy.TRANSIENT_LOCAL  # Дозволяє отримати останню збережену Costmap після підписки.
        )  # Завершує налаштування QoS для Costmap.
        self.costmap_sub = self.create_subscription(Costmap, self.global_costmap_topic, self.costmap_callback, costmap_qos)  # Підписується на числові дані Global Costmap.
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, qos_profile_sensor_data)  # Підписується на LiDAR із сенсорним QoS.
        self.marker_pub = self.create_publisher(MarkerArray, '/phoenyx_exploration/markers', 10)  # Публікує маркер забороненої межі для RViz2.
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')  # Створює клієнт попередньої перевірки маршруту Nav2.
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')  # Створює клієнт виконання навігаційної цілі Nav2.
        self.timer = self.create_timer(self.recheck_interval, self.timer_callback)  # Запускає періодичний цикл формування і перевірки точок.
        self.get_logger().info('Exploration Manager initialized: LiDAR visibility + forbidden boundary + zero-cost Costmap.')  # Повідомляє про запуск вузла.
        self.get_logger().info(f'Candidate diameter: {self.candidate_diameter:.3f} m; Global Costmap: {self.global_costmap_topic}.')  # Виводить ключові параметри реалізації.

    @staticmethod  # Позначає функцію як незалежну від стану об'єкта.
    def quaternion_yaw(q) -> float:  # Обчислює кут yaw із кватерніона ROS.
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))  # Повертає кут повороту навколо вертикальної осі.

    @staticmethod  # Позначає функцію обертання вектора як статичну.
    def rotate_vector(qx: float, qy: float, qz: float, qw: float, vx: float, vy: float, vz: float) -> Tuple[float, float, float]:  # Повертає вектор після повороту заданим кватерніоном.
        tx = 2.0 * (qy * vz - qz * vy)  # Обчислює допоміжну X-компоненту подвійного векторного добутку.
        ty = 2.0 * (qz * vx - qx * vz)  # Обчислює допоміжну Y-компоненту подвійного векторного добутку.
        tz = 2.0 * (qx * vy - qy * vx)  # Обчислює допоміжну Z-компоненту подвійного векторного добутку.
        rx = vx + qw * tx + qy * tz - qz * ty  # Обчислює X-компоненту повернутого вектора.
        ry = vy + qw * ty + qz * tx - qx * tz  # Обчислює Y-компоненту повернутого вектора.
        rz = vz + qw * tz + qx * ty - qy * tx  # Обчислює Z-компоненту повернутого вектора.
        return rx, ry, rz  # Повертає три координати повернутого вектора.

    @staticmethod  # Позначає функцію застосування TF-перетворення як статичну.
    def apply_transform(transform, x: float, y: float, z: float = 0.0) -> Tuple[float, float, float]:  # Перетворює координату точки в цільову систему координат.
        translation = transform.transform.translation  # Отримує перенос трансформації.
        rotation = transform.transform.rotation  # Отримує кватерніон повороту.
        rx, ry, rz = ExplorationManager.rotate_vector(rotation.x, rotation.y, rotation.z, rotation.w, x, y, z)  # Повертає початкову координату кватерніоном TF.
        return translation.x + rx, translation.y + ry, translation.z + rz  # Додає перенос і повертає точку у цільовій системі координат.

    def costmap_callback(self, msg: Costmap) -> None:  # Приймає нову повну Costmap від Nav2.
        self.costmap_data = msg  # Зберігає останню отриману Costmap.

    def scan_callback(self, msg: LaserScan) -> None:  # Приймає нове сканування LiDAR.
        self.latest_scan = msg  # Зберігає останнє повідомлення LaserScan.

    def get_robot_pose(self) -> Optional[Tuple[float, float, float]]:  # Отримує поточну позу робота у глобальній системі координат.
        try:  # Починає захищений запит трансформації TF.
            transform = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, Time())  # Запитує актуальне перетворення map до base_footprint.
        except TransformException as error:  # Перехоплює помилку, якщо потрібна TF-трансформація ще недоступна.
            self.get_logger().warn(f'Robot TF is not available: {error}')  # Повідомляє, чому неможливо отримати позу робота.
            return None  # Не продовжує пошук без актуальної пози робота.
        translation = transform.transform.translation  # Отримує координати центра робота.
        yaw = self.quaternion_yaw(transform.transform.rotation)  # Отримує напрямок робота.
        return translation.x, translation.y, yaw  # Повертає X, Y та yaw робота.

    def create_or_update_boundary(self, robot_x: float, robot_y: float, robot_yaw: float) -> None:  # Створює нову нерухому межу позаду робота.
        self.boundary_point = (robot_x - self.boundary_rear_offset * math.cos(robot_yaw), robot_y - self.boundary_rear_offset * math.sin(robot_yaw))  # Розміщує межу позаду корпуса вздовж протилежного напрямку руху.
        self.boundary_yaw = robot_yaw  # Фіксує напрямок нормалі межі на момент її створення.
        self.boundary_reference_point = (robot_x, robot_y)  # Запам'ятовує позицію робота для вимірювання наступного переміщення.
        self.get_logger().info(f'Forbidden boundary updated at ({self.boundary_point[0]:.2f}, {self.boundary_point[1]:.2f}).')  # Повідомляє координати нової межі.

    def update_boundary_if_needed(self, robot_x: float, robot_y: float, robot_yaw: float) -> None:  # Перевіряє, чи настав час перенести заборонену межу.
        if self.boundary_point is None or self.boundary_reference_point is None:  # Перевіряє, чи межа ще не створена.
            self.create_or_update_boundary(robot_x, robot_y, robot_yaw)  # Створює початкову межу.
            return  # Завершує перевірку після початкового створення.
        reference_x, reference_y = self.boundary_reference_point  # Отримує позицію робота під час останнього оновлення межі.
        travelled = math.hypot(robot_x - reference_x, robot_y - reference_y)  # Обчислює пройдену відстань від контрольної позиції.
        if travelled >= self.boundary_update_distance:  # Перевіряє, чи пройшов робот необхідну відстань.
            self.create_or_update_boundary(robot_x, robot_y, robot_yaw)  # Створює нову межу з поточної пози та напрямку робота.

    def boundary_signed_distance(self, x: float, y: float) -> float:  # Обчислює знак відстані точки відносно забороненої межі.
        if self.boundary_point is None or self.boundary_yaw is None:  # Перевіряє, чи межа вже створена.
            return float('inf')  # До створення межі не відкидає жодної точки за цією умовою.
        dx = x - self.boundary_point[0]  # Обчислює різницю координат точки та початку межі по X.
        dy = y - self.boundary_point[1]  # Обчислює різницю координат точки та початку межі по Y.
        return dx * math.cos(self.boundary_yaw) + dy * math.sin(self.boundary_yaw)  # Додатне значення означає дозволену передню півплощину.

    def boundary_footprint_support(self, goal_yaw: float) -> float:  # Обчислює проєкцію корпусу на нормаль забороненої межі.
        if self.boundary_yaw is None:  # Перевіряє, чи напрямок межі вже визначений.
            return 0.0  # Не додає обмеження до створення межі.
        angle = goal_yaw - self.boundary_yaw  # Обчислює різницю між напрямком цілі та нормаллю межі.
        return 0.5 * self.footprint_length * abs(math.cos(angle)) + 0.5 * self.footprint_width * abs(math.sin(angle))  # Повертає половину прямокутного габариту вздовж нормалі межі.

    def scan_beam_index(self, scan: LaserScan, angle: float) -> Optional[int]:  # Знаходить найближчий промінь LiDAR для кута кандидатної точки.
        count = len(scan.ranges)  # Отримує кількість вимірювань у скануванні.
        increment = float(scan.angle_increment)  # Отримує кутовий крок між променями.
        if count == 0 or abs(increment) < 1e-12:  # Перевіряє, чи сканування містить промені з ненульовим кроком.
            return None  # Повертає відсутність індексу для некоректного сканування.
        span = abs(increment) * max(0, count - 1)  # Обчислює повний кутовий діапазон сканування.
        if span >= 2.0 * math.pi - 1.5 * abs(increment):  # Визначає сканер із повним або майже повним обертом.
            relative = (angle - scan.angle_min) % (2.0 * math.pi) if increment > 0.0 else (scan.angle_min - angle) % (2.0 * math.pi)  # Нормалізує кут для кругового сканування.
            floating_index = relative / abs(increment)  # Обчислює дробовий індекс променя.
        else:  # Обробляє сканери з неповним кутовим сектором.
            floating_index = (angle - scan.angle_min) / increment  # Обчислює індекс без циклічного переходу через межу кута.
        nearest_index = int(round(floating_index))  # Обирає найближчий до точки промінь.
        if nearest_index < 0 or nearest_index >= count:  # Перевіряє вихід індексу за межі сканування.
            return None  # Відкидає точки поза кутовим полем LiDAR.
        if abs(floating_index - nearest_index) > 0.500001:  # Перевіряє, чи точка належить сектору найближчого променя.
            return None  # Не зараховує точку поза сектором вимірювання.
        return nearest_index  # Повертає індекс найближчого променя.

    @staticmethod  # Позначає функцію перевірки виміру як незалежну від стану вузла.
    def valid_beam_range(scan: LaserScan, index: int) -> Optional[float]:  # Повертає валідну дальність променя або None.
        measured = float(scan.ranges[index])  # Отримує виміряну дальність вибраного променя.
        if math.isnan(measured) or measured == -float('inf'):  # Відкидає NaN та мінус нескінченність.
            return None  # Не використовує некоректний вимір.
        if measured == float('inf'):  # Перевіряє відсутність повернення перешкоди в межах дальності сенсора.
            measured = float(scan.range_max)  # Вважає видимий простір вільним до максимальної дальності LiDAR.
        if not math.isfinite(measured):  # Перевіряє, чи результат є скінченним числом.
            return None  # Відкидає некоректну дальність.
        if measured < float(scan.range_min) or measured > float(scan.range_max):  # Перевіряє допустимий діапазон вимірювання.
            return None  # Не використовує значення поза діапазоном сенсора.
        return measured  # Повертає перевірену дальність променя.

    def fresh_message_time(self, stamp, maximum_age: float, label: str) -> Optional[Time]:  # Перевіряє час повідомлення та його актуальність.
        if stamp.sec == 0 and stamp.nanosec == 0:  # Перевіряє нульову мітку часу повідомлення.
            self.get_logger().warn(f'{label} has a zero timestamp; candidate generation is skipped.')  # Пояснює, чому повідомлення не можна використовувати.
            return None  # Не використовує повідомлення без часу.
        message_time = Time.from_msg(stamp, clock_type=self.get_clock().clock_type)  # Перетворює ROS-повідомлення часу в об'єкт Time.
        age = (self.get_clock().now() - message_time).nanoseconds / 1e9  # Обчислює вік повідомлення в секундах.
        if age > maximum_age or age < -0.2:  # Відкидає старі дані та некоректний час із майбутнього.
            self.get_logger().warn(f'{label} is stale or has a future timestamp; age={age:.2f} s.')  # Виводить фактичний вік повідомлення.
            return None  # Забороняє пошук за неактуальними даними.
        return message_time  # Повертає часову мітку, яку можна передати до TF.

    def build_allowed_points(self, robot_pose: Tuple[float, float, float]) -> List[Tuple[float, float, float]]:  # Формує єдиний список точок, що пройшли всі три умови.
        if self.latest_scan is None:  # Перевіряє отримання LiDAR-сканування.
            self.get_logger().warn('Waiting for LiDAR scan.')  # Повідомляє, що сканування ще не отримано.
            return []  # Не створює точки без LiDAR.
        if self.costmap_data is None:  # Перевіряє отримання Global Costmap.
            self.get_logger().warn('Waiting for Global Costmap.')  # Повідомляє, що Costmap ще не отримана.
            return []  # Не створює точки без Costmap.
        scan = self.latest_scan  # Зберігає локальне посилання на актуальне сканування.
        costmap = self.costmap_data  # Зберігає локальне посилання на актуальну Costmap.
        if not scan.ranges or not math.isfinite(float(scan.range_max)) or float(scan.range_max) <= 0.0:  # Перевіряє наявність променів і скінченну максимальну дальність LiDAR.
            self.get_logger().warn('LiDAR scan has no usable beams or an invalid range_max.')  # Повідомляє, чому неможливо побудувати область видимості.
            return []  # Не запускає перебір клітинок за некоректної дальності LiDAR.
        if not scan.header.frame_id:  # Перевіряє наявність системи координат LiDAR.
            self.get_logger().warn('LiDAR frame_id is empty.')  # Повідомляє про відсутню систему координат сканування.
            return []  # Не продовжує без системи координат LiDAR.
        if not costmap.header.frame_id:  # Перевіряє наявність системи координат Costmap.
            self.get_logger().warn('Global Costmap frame_id is empty.')  # Повідомляє про відсутню систему координат Costmap.
            return []  # Не продовжує без системи координат Costmap.
        scan_time = self.fresh_message_time(scan.header.stamp, self.scan_max_age_sec, 'LiDAR scan')  # Перевіряє свіжість поточного LiDAR.
        costmap_time = self.fresh_message_time(costmap.header.stamp, self.costmap_max_age_sec, 'Global Costmap')  # Перевіряє свіжість Costmap.
        if scan_time is None or costmap_time is None:  # Перевіряє, чи обидва джерела даних актуальні.
            return []  # Не формує список за неактуальними даними.
        metadata = costmap.metadata  # Отримує геометрію сітки Costmap.
        resolution = float(metadata.resolution)  # Отримує розмір однієї клітинки Costmap у метрах.
        width = int(metadata.size_x)  # Отримує кількість клітинок Costmap по X.
        height = int(metadata.size_y)  # Отримує кількість клітинок Costmap по Y.
        if resolution <= 0.0 or width <= 0 or height <= 0:  # Перевіряє правильність геометрії Costmap.
            self.get_logger().error('Global Costmap metadata is invalid.')  # Повідомляє про некоректну геометрію Costmap.
            return []  # Не читає масив із некоректними розмірами.
        if not math.isclose(resolution, self.candidate_diameter, rel_tol=0.0, abs_tol=1e-6):  # Перевіряє, що одна клітинка відповідає точці діаметром 5 см.
            self.get_logger().error(f'Costmap resolution {resolution:.3f} m must equal candidate diameter {self.candidate_diameter:.3f} m.')  # Пояснює, чому розмір клітинки має відповідати розміру точки.
            return []  # Не змінює непомітно заданий користувачем діаметр точки.
        expected_data_size = width * height  # Обчислює очікувану кількість значень сирої Costmap.
        if len(costmap.data) != expected_data_size:  # Перевіряє, що отримано повну сітку, а не неповний масив.
            self.get_logger().warn(f'Global Costmap data length is {len(costmap.data)}, expected {expected_data_size}.')  # Виводить фактичний та очікуваний розмір масиву.
            return []  # Не читає неповні дані Costmap.
        try:  # Починає отримання трансформацій для координат Costmap та LiDAR.
            costmap_from_scan = self.tf_buffer.lookup_transform(costmap.header.frame_id, scan.header.frame_id, scan_time)  # Отримує позу LiDAR у системі координат Costmap на момент сканування.
            if costmap.header.frame_id == self.global_frame:  # Перевіряє, чи Costmap уже використовує глобальну систему координат.
                global_from_costmap = None  # Для однакових систем координат додаткова трансформація не потрібна.
            else:  # Обробляє Costmap, яка опублікована в іншій системі координат.
                global_from_costmap = self.tf_buffer.lookup_transform(self.global_frame, costmap.header.frame_id, scan_time)  # Отримує перетворення з Costmap у глобальну систему координат.
        except TransformException as error:  # Перехоплює помилки, якщо будь-яка необхідна TF-трансформація недоступна.
            self.get_logger().warn(f'Cannot transform Costmap and LiDAR into {self.global_frame}: {error}')  # Пояснює причину зупинки формування точок.
            return []  # Не використовує геометрично непорівнювані координати.
        origin = metadata.origin.position  # Отримує координати початку сітки Costmap.
        origin_yaw = self.quaternion_yaw(metadata.origin.orientation)  # Отримує орієнтацію початку сітки Costmap.
        candidate_plane_z = float(origin.z)  # Задає висоту площини кандидатів за висотою початку Costmap.
        sensor_origin = costmap_from_scan.transform.translation  # Отримує позицію LiDAR у системі координат Costmap.
        delta_x = sensor_origin.x - origin.x  # Обчислює різницю X між LiDAR та початком сітки.
        delta_y = sensor_origin.y - origin.y  # Обчислює різницю Y між LiDAR та початком сітки.
        sensor_local_x = math.cos(origin_yaw) * delta_x + math.sin(origin_yaw) * delta_y  # Перетворює X LiDAR у локальну вісь Costmap.
        sensor_local_y = -math.sin(origin_yaw) * delta_x + math.cos(origin_yaw) * delta_y  # Перетворює Y LiDAR у локальну вісь Costmap.
        maximum_range = float(scan.range_max)  # Обмежує пошук максимальною заявленою дальністю LiDAR.
        min_x = max(0, int(math.floor((sensor_local_x - maximum_range) / resolution)))  # Обчислює мінімальний індекс X області пошуку.
        max_x = min(width - 1, int(math.floor((sensor_local_x + maximum_range) / resolution)))  # Обчислює максимальний індекс X області пошуку.
        min_y = max(0, int(math.floor((sensor_local_y - maximum_range) / resolution)))  # Обчислює мінімальний індекс Y області пошуку.
        max_y = min(height - 1, int(math.floor((sensor_local_y + maximum_range) / resolution)))  # Обчислює максимальний індекс Y області пошуку.
        transform_rotation = costmap_from_scan.transform.rotation  # Зберігає кватерніон положення LiDAR у системі координат Costmap.
        inverse_qx = -transform_rotation.x  # Формує X-компоненту оберненого кватерніона.
        inverse_qy = -transform_rotation.y  # Формує Y-компоненту оберненого кватерніона.
        inverse_qz = -transform_rotation.z  # Формує Z-компоненту оберненого кватерніона.
        inverse_qw = transform_rotation.w  # Зберігає скалярну компоненту оберненого кватерніона.
        robot_x, robot_y, _ = robot_pose  # Отримує координати робота для розрахунку відстані до кандидатів.
        allowed_points: List[Tuple[float, float, float]] = []  # Створює порожній список допустимих точок.
        for cell_y in range(min_y, max_y + 1):  # Перебирає тільки рядки Costmap у межах дальності LiDAR.
            for cell_x in range(min_x, max_x + 1):  # Перебирає тільки стовпці Costmap у межах дальності LiDAR.
                data_index = cell_y * width + cell_x  # Обчислює індекс клітинки в масиві Costmap.
                cell_cost = int(costmap.data[data_index])  # Зчитує сире числове значення вартості клітинки.
                if cell_cost != self.free_cost_value:  # Відкидає inflation, occupied, unknown та всі інші ненульові значення.
                    continue  # Переходить до наступної клітинки, яка може бути повністю вільною.
                local_x = (cell_x + 0.5) * resolution  # Обчислює X центра клітинки в локальній сітці Costmap.
                local_y = (cell_y + 0.5) * resolution  # Обчислює Y центра клітинки в локальній сітці Costmap.
                costmap_x = origin.x + math.cos(origin_yaw) * local_x - math.sin(origin_yaw) * local_y  # Перетворює X центра клітинки у систему координат Costmap.
                costmap_y = origin.y + math.sin(origin_yaw) * local_x + math.cos(origin_yaw) * local_y  # Перетворює Y центра клітинки у систему координат Costmap.
                if global_from_costmap is None:  # Перевіряє, чи Costmap уже знаходиться в глобальній системі координат.
                    global_x, global_y = costmap_x, costmap_y  # Використовує координати клітинки без додаткового перетворення.
                else:  # Перетворює координати клітинки в глобальну систему координат.
                    global_x, global_y, _ = self.apply_transform(global_from_costmap, costmap_x, costmap_y, candidate_plane_z)  # Отримує координати кандидатної точки у map.
                goal_yaw = math.atan2(global_y - robot_y, global_x - robot_x)  # Обчислює напрямок руху від робота до кандидатної точки.
                boundary_clearance = self.boundary_footprint_support(goal_yaw) + self.boundary_safety_margin  # Визначає потрібний запас корпуса від забороненої межі.
                if self.boundary_signed_distance(global_x, global_y) < boundary_clearance:  # Перевіряє, чи ціль та проєкція корпуса залишаються на дозволеній стороні.
                    continue  # Відкидає точку всередині забороненої зони або надто близько до межі.
                relative_x = costmap_x - sensor_origin.x  # Переводить X точки відносно позиції LiDAR у Costmap.
                relative_y = costmap_y - sensor_origin.y  # Переводить Y точки відносно позиції LiDAR у Costmap.
                relative_z = candidate_plane_z - sensor_origin.z  # Враховує висоту LiDAR відносно площини кандидатних точок.
                scan_x, scan_y, _ = self.rotate_vector(inverse_qx, inverse_qy, inverse_qz, inverse_qw, relative_x, relative_y, relative_z)  # Перетворює кандидатну точку в систему координат LiDAR.
                scan_distance = math.hypot(scan_x, scan_y)  # Обчислює відстань від LiDAR до центра кандидатної точки.
                scan_angle = math.atan2(scan_y, scan_x)  # Обчислює кут кандидатної точки відносно LiDAR.
                beam_index = self.scan_beam_index(scan, scan_angle)  # Знаходить промінь, який відповідає напрямку кандидатної точки.
                if beam_index is None:  # Перевіряє, чи точка лежить у кутовому полі сканування.
                    continue  # Відкидає точку, яку LiDAR не охоплює за кутом.
                measured_range = self.valid_beam_range(scan, beam_index)  # Отримує валідну дальність відповідного променя.
                if measured_range is None:  # Перевіряє, чи вимір променя придатний для визначення видимості.
                    continue  # Не вважає невиміряну ділянку видимою.
                visible_limit = measured_range - self.lidar_endpoint_margin  # Відсуває межу видимості перед кінцем променя на половину точки.
                if scan_distance < float(scan.range_min) or scan_distance > visible_limit:  # Перевіряє, чи знаходиться точка між ближньою межею та виміряним кінцем променя.
                    continue  # Відкидає точку поза актуальною видимою ділянкою LiDAR.
                distance_from_robot = math.hypot(global_x - robot_x, global_y - robot_y)  # Обчислює евклідову відстань від центра робота до точки.
                allowed_points.append((distance_from_robot, global_x, global_y))  # Додає точку, яка пройшла видимість, межу та Costmap.
        allowed_points.sort(key=lambda item: item[0], reverse=True)  # Сортує допустимі точки за відстанню від найдальшої до найближчої.
        self.get_logger().info(f'Allowed points: {len(allowed_points)}; costmap cells checked: {(max_x - min_x + 1) * (max_y - min_y + 1)}.')  # Виводить кількість сформованих цілей та перевірених клітинок.
        return allowed_points  # Повертає відсортований список допустимих точок.

    def make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:  # Створює PoseStamped для дій Nav2.
        pose = PoseStamped()  # Створює повідомлення цільової пози.
        pose.header.frame_id = self.global_frame  # Задає глобальну систему координат цілі.
        pose.header.stamp = self.get_clock().now().to_msg()  # Ставить актуальну часову мітку.
        pose.pose.position.x = x  # Записує X координату цілі.
        pose.pose.position.y = y  # Записує Y координату цілі.
        pose.pose.position.z = 0.0  # Задає нульову висоту цілі на площині руху.
        pose.pose.orientation.z = math.sin(yaw / 2.0)  # Записує Z-компоненту кватерніона орієнтації.
        pose.pose.orientation.w = math.cos(yaw / 2.0)  # Записує W-компоненту кватерніона орієнтації.
        return pose  # Повертає готову цільову позу.

    def start_planning(self, robot_pose: Tuple[float, float, float]) -> None:  # Запускає цикл перевірки допустимих точок у Nav2.
        if not self.path_client.server_is_ready() or not self.nav_client.server_is_ready():  # Перевіряє доступність обох action-серверів Nav2.
            self.get_logger().warn('Nav2 path or navigation action server is not ready.')  # Повідомляє, що Nav2 поки не може приймати запити.
            return  # Чекає наступного циклу таймера.
        self.candidates = self.build_allowed_points(robot_pose)  # Формує та сортує список точок за трьома встановленими умовами.
        if not self.candidates:  # Перевіряє, чи залишилися допустимі точки після фільтрації.
            self.get_logger().warn('No allowed points are currently available.')  # Повідомляє, що список допустимих точок порожній.
            return  # Завершує поточний цикл без запиту до Nav2.
        self.candidate_index = 0  # Починає перевірку з найдальшої допустимої точки.
        self.planning_robot_pose = robot_pose  # Зберігає позу робота для обчислення орієнтації кандидатів.
        self.planning = True  # Позначає активний цикл перевірки маршрутів.
        self.get_logger().info(f'Checking candidates in descending distance order; farthest distance={self.candidates[0][0]:.2f} m.')  # Повідомляє відстань до першої перевірюваної точки.
        self.try_next_candidate()  # Надсилає Nav2 запит для найдальшої точки.

    def try_next_candidate(self) -> None:  # Надсилає запит ComputePathToPose для наступної точки зі списку.
        if not self.planning or self.planning_robot_pose is None:  # Перевіряє, чи поточний цикл планування залишається активним.
            return  # Не виконує запити поза активним циклом планування.
        if self.candidate_index >= len(self.candidates):  # Перевіряє, чи всі допустимі точки вже перевірені.
            self.planning = False  # Завершує цикл перевірки кандидатів.
            self.pending_goal = None  # Очищає координати останньої кандидатної цілі.
            self.get_logger().warn('Nav2 could not find a route to any allowed point in the current list.')  # Повідомляє, що жодна допустима точка не має маршруту.
            return  # Чекає наступного циклу формування точок.
        if not self.path_client.server_is_ready():  # Перевіряє доступність сервера попереднього планування.
            self.planning = False  # Зупиняє поточну послідовність до відновлення сервера.
            self.get_logger().warn('ComputePathToPose server became unavailable.')  # Повідомляє про недоступність сервера обчислення шляху.
            return  # Чекає наступного циклу таймера.
        distance, goal_x, goal_y = self.candidates[self.candidate_index]  # Отримує наступну точку у відсортованому списку.
        self.candidate_index += 1  # Пересуває індекс на наступну точку для випадку невдалого запиту.
        robot_x, robot_y, _ = self.planning_robot_pose  # Отримує початкову позицію робота цього циклу.
        goal_yaw = math.atan2(goal_y - robot_y, goal_x - robot_x)  # Задає початковий напрямок від робота до цілі як орієнтацію цілі.
        self.pending_goal = (goal_x, goal_y)  # Запам'ятовує точку, яку зараз перевіряє Nav2.
        request = ComputePathToPose.Goal()  # Створює запит на попереднє обчислення маршруту.
        request.goal = self.make_pose(goal_x, goal_y, goal_yaw)  # Передає координати та орієнтацію перевірюваної цілі.
        request.use_start = False  # Дозволяє Nav2 самостійно отримати актуальну початкову позу робота.
        request.planner_id = self.planner_id  # Використовує заданий планувальник або планувальник Nav2 за замовчуванням.
        self.get_logger().info(f'Nav2 path check {self.candidate_index}/{len(self.candidates)}: ({goal_x:.2f}, {goal_y:.2f}), distance={distance:.2f} m.')  # Показує номер і координати кандидатної точки.
        try:  # Починає асинхронне надсилання запиту Nav2.
            future = self.path_client.send_goal_async(request)  # Надсилає ComputePathToPose без блокування циклу ROS 2.
            future.add_done_callback(lambda result: self.path_goal_response(result, self.planning_robot_pose, (goal_x, goal_y), goal_yaw))  # Реєструє обробник прийняття запиту.
        except Exception as error:  # Перехоплює помилку надсилання запиту на маршрут.
            self.get_logger().error(f'Could not send ComputePathToPose request: {error}')  # Виводить текст помилки надсилання.
            self.pending_goal = None  # Очищає відхилену кандидатну точку.
            self.try_next_candidate()  # Перевіряє наступну допустиму точку.

    def path_goal_response(self, future, robot_pose: Tuple[float, float, float], goal_xy: Tuple[float, float], goal_yaw: float) -> None:  # Обробляє відповідь про прийняття запиту ComputePathToPose.
        try:  # Починає читання відповіді action-сервера.
            goal_handle = future.result()  # Отримує дескриптор прийнятого або відхиленого запиту.
            if not goal_handle.accepted:  # Перевіряє, чи Nav2 прийняв запит на побудову маршруту.
                self.get_logger().warn('Nav2 rejected ComputePathToPose request; trying the next allowed point.')  # Повідомляє про перехід до наступної точки.
                self.pending_goal = None  # Очищає поточну кандидатну точку.
                self.try_next_candidate()  # Надсилає запит для наступної найдальшої точки.
                return  # Завершує обробку відхиленого запиту.
            result_future = goal_handle.get_result_async()  # Запитує асинхронний результат обчислення маршруту.
            result_future.add_done_callback(lambda result: self.path_result_callback(result, robot_pose, goal_xy, goal_yaw))  # Реєструє обробник результату маршруту.
        except Exception as error:  # Перехоплює помилку відповіді action-сервера.
            self.get_logger().error(f'ComputePathToPose response failed: {error}')  # Виводить причину помилки відповіді.
            self.pending_goal = None  # Очищає поточну кандидатну точку.
            self.try_next_candidate()  # Продовжує перевірку наступних допустимих точок.

    def path_result_callback(self, future, robot_pose: Tuple[float, float, float], goal_xy: Tuple[float, float], goal_yaw: float) -> None:  # Обробляє результат попередньої перевірки маршруту Nav2.
        try:  # Починає читання результату ComputePathToPose.
            wrapped_result = future.result()  # Отримує статус action та тіло результату.
            path = wrapped_result.result.path  # Отримує обчислений Nav2 маршрут.
            if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED or not path.poses:  # Перевіряє успішний статус та наявність пози в маршруті.
                error_code = getattr(wrapped_result.result, 'error_code', 0)  # Отримує код помилки, якщо він наявний у версії Nav2.
                error_text = getattr(wrapped_result.result, 'error_msg', '')  # Отримує текст помилки, якщо він наявний у версії Nav2.
                self.get_logger().warn(f'No path to ({goal_xy[0]:.2f}, {goal_xy[1]:.2f}); code={error_code}; {error_text}; trying next point.')  # Повідомляє, що кандидат не має придатного маршруту.
                self.pending_goal = None  # Очищає координати невдалої кандидатної цілі.
                self.try_next_candidate()  # Переходить до наступної допустимої точки.
                return  # Завершує обробку невдалого маршруту.
            self.get_logger().info(f'Nav2 found a route to ({goal_xy[0]:.2f}, {goal_xy[1]:.2f}); sending this point to navigation.')  # Повідомляє про знайдений маршрут.
            self.send_navigation_goal(goal_xy[0], goal_xy[1], goal_yaw, robot_pose)  # Передає ту саму точку на фактичне виконання.
        except Exception as error:  # Перехоплює помилку під час отримання результату планування.
            self.get_logger().error(f'ComputePathToPose result failed: {error}')  # Виводить причину помилки обчислення маршруту.
            self.pending_goal = None  # Очищає поточну кандидатну точку.
            self.try_next_candidate()  # Перевіряє наступну точку зі списку.

    def send_navigation_goal(self, x: float, y: float, yaw: float, robot_pose: Tuple[float, float, float]) -> None:  # Передає перевірену Nav2 точку для фактичного руху.
        if not self.nav_client.server_is_ready():  # Перевіряє доступність сервера NavigateToPose.
            self.get_logger().warn('NavigateToPose server became unavailable; trying the next allowed point.')  # Повідомляє про недоступність сервера навігації.
            self.pending_goal = None  # Очищає поточну кандидатну точку.
            self.try_next_candidate()  # Перевіряє наступну точку за відстанню.
            return  # Не надсилає запит до недоступного сервера.
        goal = NavigateToPose.Goal()  # Створює повідомлення навігаційної дії.
        goal.pose = self.make_pose(x, y, yaw)  # Записує перевірену точку та її орієнтацію.
        try:  # Починає асинхронне надсилання навігаційної цілі.
            future = self.nav_client.send_goal_async(goal)  # Надсилає NavigateToPose без блокування ROS 2 вузла.
            future.add_done_callback(lambda result: self.nav_goal_response(result, robot_pose))  # Реєструє обробник відповіді сервера навігації.
        except Exception as error:  # Перехоплює помилку надсилання навігаційної цілі.
            self.get_logger().error(f'Could not send NavigateToPose goal: {error}')  # Виводить причину помилки надсилання цілі.
            self.pending_goal = None  # Очищає координати цілі, яку не вдалося передати.
            self.try_next_candidate()  # Продовжує перевірку наступної допустимої точки.

    def nav_goal_response(self, future, robot_pose: Tuple[float, float, float]) -> None:  # Обробляє відповідь сервера NavigateToPose.
        try:  # Починає читання відповіді навігаційного action-сервера.
            goal_handle = future.result()  # Отримує дескриптор навігаційної цілі.
            if not goal_handle.accepted:  # Перевіряє, чи Nav2 прийняв фактичну навігаційну ціль.
                self.get_logger().warn('NavigateToPose goal was rejected; trying the next allowed point.')  # Повідомляє про відхилення цілі.
                self.pending_goal = None  # Очищає точку, яку Nav2 не прийняв.
                self.try_next_candidate()  # Переходить до наступної допустимої точки.
                return  # Завершує обробку відхиленої цілі.
            self.planning = False  # Завершує послідовність перевірки кандидатів після прийняття цілі.
            self.navigating = True  # Позначає, що робот почав виконувати вибрану ціль.
            result_future = goal_handle.get_result_async()  # Запитує асинхронний результат руху.
            result_future.add_done_callback(self.nav_result_callback)  # Реєструє обробник завершення навігації.
            self.get_logger().info(f'Navigation started toward ({self.pending_goal[0]:.2f}, {self.pending_goal[1]:.2f}).')  # Виводить координати прийнятої цілі.
        except Exception as error:  # Перехоплює помилку відповіді NavigateToPose.
            self.get_logger().error(f'NavigateToPose response failed: {error}')  # Виводить причину помилки відповіді.
            self.pending_goal = None  # Очищає ціль, яку не вдалося передати.
            self.navigating = False  # Знімає ознаку активного руху.
            self.try_next_candidate()  # Перевіряє наступну допустиму точку.

    def nav_result_callback(self, future) -> None:  # Обробляє завершення руху до вибраної цілі.
        self.navigating = False  # Позначає, що поточна навігаційна дія більше не виконується.
        try:  # Починає читання результату NavigateToPose.
            wrapped_result = future.result()  # Отримує статус завершення навігаційної дії.
            if wrapped_result.status == GoalStatus.STATUS_SUCCEEDED:  # Перевіряє успішне досягнення цілі.
                self.get_logger().info('Navigation succeeded; a new LiDAR/Costmap selection cycle will start.')  # Повідомляє про успішне досягнення точки.
            else:  # Обробляє скасування або невдале завершення навігації.
                self.get_logger().warn(f'Navigation did not succeed; action status={wrapped_result.status}.')  # Виводить статус невдалої навігації.
        except Exception as error:  # Перехоплює помилку отримання результату навігації.
            self.get_logger().error(f'NavigateToPose result failed: {error}')  # Виводить причину помилки результату.
        self.pending_goal = None  # Очищає координати завершеної або невдалої цілі.
        self.planning_robot_pose = None  # Очищає початкову позу попереднього циклу пошуку.

    def publish_markers(self) -> None:  # Публікує поточну заборонену межу та контрольну позицію в RViz2.
        markers = MarkerArray()  # Створює порожній набір маркерів.
        if self.boundary_point is None or self.boundary_yaw is None:  # Перевіряє, чи межа вже створена.
            self.marker_pub.publish(markers)  # Публікує порожній масив до створення межі.
            return  # Завершує публікацію без геометрії.
        half_length = self.boundary_line_length / 2.0  # Обчислює половину повної довжини лінії межі.
        normal_x = math.cos(self.boundary_yaw)  # Обчислює X-компоненту нормалі межі.
        normal_y = math.sin(self.boundary_yaw)  # Обчислює Y-компоненту нормалі межі.
        tangent_x = -normal_y  # Обчислює X-компоненту дотичного напрямку лінії.
        tangent_y = normal_x  # Обчислює Y-компоненту дотичного напрямку лінії.
        line = Marker()  # Створює маркер лінії забороненої межі.
        line.header.frame_id = self.global_frame  # Задає систему координат лінії.
        line.header.stamp = self.get_clock().now().to_msg()  # Задає актуальний час публікації маркера.
        line.ns = 'phoenyx_forbidden_boundary'  # Задає простір імен маркера.
        line.id = 0  # Задає унікальний ідентифікатор лінії.
        line.type = Marker.LINE_STRIP  # Визначає тип маркера як ламану лінію.
        line.action = Marker.ADD  # Наказує RViz2 додати або оновити лінію.
        line.scale.x = 0.035  # Задає товщину лінії у метрах.
        line.color.r = 1.0  # Встановлює червону складову кольору межі.
        line.color.g = 0.1  # Встановлює зелену складову кольору межі.
        line.color.b = 0.1  # Встановлює синю складову кольору межі.
        line.color.a = 1.0  # Робить лінію повністю непрозорою.
        line.points = [Point(x=self.boundary_point[0] - tangent_x * half_length, y=self.boundary_point[1] - tangent_y * half_length, z=0.05), Point(x=self.boundary_point[0] + tangent_x * half_length, y=self.boundary_point[1] + tangent_y * half_length, z=0.05)]  # Задає два кінці прямої, перпендикулярної до напряму руху.
        markers.markers.append(line)  # Додає межу до масиву маркерів.
        if self.boundary_reference_point is not None:  # Перевіряє наявність контрольної позиції створення межі.
            point = Marker()  # Створює маркер контрольної точки.
            point.header.frame_id = self.global_frame  # Задає систему координат контрольної точки.
            point.header.stamp = self.get_clock().now().to_msg()  # Задає час публікації контрольної точки.
            point.ns = 'phoenyx_boundary_reference'  # Задає простір імен контрольної точки.
            point.id = 1  # Задає унікальний ідентифікатор контрольної точки.
            point.type = Marker.SPHERE  # Визначає форму контрольної точки як сферу.
            point.action = Marker.ADD  # Наказує RViz2 відобразити сферу.
            point.pose.position.x = self.boundary_reference_point[0]  # Задає X координату контрольної точки.
            point.pose.position.y = self.boundary_reference_point[1]  # Задає Y координату контрольної точки.
            point.pose.position.z = 0.08  # Піднімає сферу над площиною карти.
            point.pose.orientation.w = 1.0  # Задає одиничну орієнтацію сфери.
            point.scale.x = 0.16  # Задає діаметр сфери по X.
            point.scale.y = 0.16  # Задає діаметр сфери по Y.
            point.scale.z = 0.16  # Задає діаметр сфери по Z.
            point.color.r = 1.0  # Встановлює червону складову кольору контрольної точки.
            point.color.g = 0.8  # Встановлює зелену складову кольору контрольної точки.
            point.color.b = 0.0  # Встановлює синю складову кольору контрольної точки.
            point.color.a = 1.0  # Робить контрольну точку повністю непрозорою.
            markers.markers.append(point)  # Додає контрольну точку до масиву маркерів.
        self.marker_pub.publish(markers)  # Публікує межу та контрольну точку для RViz2.

    def timer_callback(self) -> None:  # Виконує один цикл вибору та запуску нової цілі.
        robot_pose = self.get_robot_pose()  # Отримує поточну глобальну позу робота.
        if robot_pose is None:  # Перевіряє, чи вдалося отримати TF пози робота.
            return  # Чекає наступного циклу, не створюючи неправильних цілей.
        robot_x, robot_y, robot_yaw = robot_pose  # Розпаковує координати та орієнтацію робота.
        self.update_boundary_if_needed(robot_x, robot_y, robot_yaw)  # Створює або оновлює заборонену межу за пройденою відстанню.
        self.publish_markers()  # Оновлює маркери забороненої межі у RViz2.
        if self.navigating:  # Перевіряє, чи робот уже виконує поточну ціль.
            return  # Не запускає паралельний цикл під час руху.
        if self.planning:  # Перевіряє, чи Nav2 ще перевіряє точки поточного списку.
            return  # Не створює другий паралельний список кандидатів.
        self.start_planning(robot_pose)  # Формує актуальні допустимі точки та перевіряє їх від найдальшої.


def main(args=None) -> None:  # Є точкою входу для ROS 2 console_script.
    rclpy.init(args=args)  # Ініціалізує клієнтську бібліотеку ROS 2.
    node = ExplorationManager()  # Створює вузол Exploration Manager.
    try:  # Запускає обробку підписок, таймера та відповідей Nav2.
        rclpy.spin(node)  # Обробляє ROS 2 callbacks, поки вузол працює.
    except KeyboardInterrupt:  # Дозволяє коректно завершити вузол через Ctrl+C.
        pass  # Не виводить помилку для штатного переривання з клавіатури.
    finally:  # Гарантує звільнення ROS 2 ресурсів.
        node.destroy_node()  # Знищує вузол та його підписки, publishers і action clients.
        rclpy.shutdown()  # Завершує роботу клієнтської бібліотеки ROS 2.


if __name__ == '__main__':  # Перевіряє, чи файл запущено безпосередньо як програму.
    main()  # Запускає Exploration Manager.
