from robot_arcade import (
    RobotGame,
    FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    STOP,
)

ROBOT_NAME = "robot"
TEAM_NUMBER = 0
SAFE_DISTANCE = 10.0

def print_sensor_data(scan):
    names = ["LEFT", "FRONT", "RIGHT"]
    for name, distance in zip(names, scan.ranges):
        print(f"{name}: {distance:.2f} m")

def decide_action(scan):
    left, front, right = scan.ranges

    if front > SAFE_DISTANCE:
        action, name = FORWARD, "FORWARD"
    else:
        left_free = left > SAFE_DISTANCE
        right_free = right > SAFE_DISTANCE

        if left_free and right_free:
            if left >= right:
                action, name = TURN_LEFT, "TURN_LEFT"
            else:
                action, name = TURN_RIGHT, "TURN_RIGHT"
        elif left_free:
            action, name = TURN_LEFT, "TURN_LEFT"
        elif right_free:
            action, name = TURN_RIGHT, "TURN_RIGHT"
        else:
            action, name = STOP, "STOP"

    print(f"DECISION: {name}")
    return action

def main():
    game = RobotGame(
        robot_name=ROBOT_NAME,
        controller=decide_action,
        sensor_reporter=print_sensor_data,
        team_number=TEAM_NUMBER,
)
    game.run()

if __name__ == "__main__":
    main()