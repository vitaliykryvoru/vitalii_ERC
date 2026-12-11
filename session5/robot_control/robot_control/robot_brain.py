import rclpy

from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

ROBOT_NAME = "robot"
TEAM_NUMBER = 0

FORWARD = "FORWARD"
TURN_LEFT = "TURN_LEFT"
TURN_RIGHT = "TURN_RIGHT"
STOP = "STOP"

LINEAR_SPEED = 5.0
ANGULAR_SPEED = 10.0

class RobotBrain(Node):

    def __init__(self, robot_name, team_number):
        super().__init__(f"{robot_name}_brain")

        self.robot_name = robot_name
        self.team_number = team_number

        self.safe_distance = 3.0

        self.left = 0.0
        self.front = 0.0
        self.right = 0.0

        # Subscribe to virtual sensor data
        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.process_scan,
            10
        )

        # Publish velocity commands
        self.velocity_publisher = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

        self.get_logger().info(
            f"Team {self.team_number}: {self.robot_name} brain is ready!"
        )

    def process_scan(self, scan):
        self.get_sensor_data(scan)

        action = self.decide_action()

        self.get_logger().info(f"DECISION: {action}")

        command = self.action_to_twist(action)

        self.velocity_publisher.publish(command)

    def get_sensor_data(self, scan):
        self.left, self.front, self.right = scan.ranges

        self.get_logger().info(f"LEFT: {self.left:.2f} m")
        self.get_logger().info(f"FRONT: {self.front:.2f} m")
        self.get_logger().info(f"RIGHT: {self.right:.2f} m")

    def decide_action(self):

        if self.front > self.safe_distance:
            return FORWARD

        left_free = self.left > self.safe_distance
        right_free = self.right > self.safe_distance

        if left_free and (
            not right_free or self.left >= self.right
        ):
            return TURN_LEFT

        if right_free:
            return TURN_RIGHT

        return STOP

    def action_to_twist(self, action):

        command = Twist()

        if action == FORWARD:
            command.linear.x = LINEAR_SPEED
            command.angular.z = 0.0

        elif action == TURN_LEFT:
            command.linear.x = LINEAR_SPEED
            command.angular.z = ANGULAR_SPEED

        elif action == TURN_RIGHT:
            command.linear.x = LINEAR_SPEED
            command.angular.z = -ANGULAR_SPEED

        else:
            command.linear.x = 0.0
            command.angular.z = 0.0

        return command

def main(args=None):

    rclpy.init(args=args)

    robot_brain = RobotBrain(
        ROBOT_NAME,
        TEAM_NUMBER
    )

    try:
        rclpy.spin(robot_brain)

    except KeyboardInterrupt:
        pass

    finally:
        robot_brain.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()