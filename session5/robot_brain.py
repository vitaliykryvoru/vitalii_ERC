from robot_arcade import RobotGame, FORWARD, TURN_LEFT, TURN_RIGHT, STOP

ROBOT_NAME = "robot"
TEAM_NUMBER = 0


class RobotBrain:
    def __init__(self, robot_name, team_number):
        self.robot_name = robot_name
        self.team_number = team_number
        self.safe_distance = 1.0
        self.left = 0.0
        self.front = 0.0
        self.right = 0.0
        self.decision_name = "STOP"
        print(f"Team {self.team_number}: {self.robot_name} brain is ready!")

    def process_scan(self, scan):
        self.get_sensor_data(scan)
        action = self.decide_action()
        print(f"DECISION: {self.decision_name}")
        return action

    def get_sensor_data(self, scan):
        self.left, self.front, self.right = scan.ranges
        print(f"LEFT: {self.left:.2f} m")
        print(f"FRONT: {self.front:.2f} m")
        print(f"RIGHT: {self.right:.2f} m")

    def decide_action(self):
        if self.front > self.safe_distance:
            self.decision_name = "FORWARD"
            return FORWARD

        left_free = self.left > self.safe_distance
        right_free = self.right > self.safe_distance

        if left_free and (not right_free or self.left >= self.right):
            self.decision_name = "TURN_LEFT"
            return TURN_LEFT
        if right_free:
            self.decision_name = "TURN_RIGHT"
            return TURN_RIGHT

        self.decision_name = "STOP"
        return STOP


def main():
    robot_brain = RobotBrain(ROBOT_NAME, TEAM_NUMBER)
    game = RobotGame(
        robot_name=robot_brain.robot_name,
        team_number=robot_brain.team_number,
        controller=robot_brain.process_scan
    )
    game.run()


if __name__ == "__main__":
    main()