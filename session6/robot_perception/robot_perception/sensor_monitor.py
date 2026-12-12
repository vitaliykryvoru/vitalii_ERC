import math

import rclpy

from rclpy.node import Node

from sensor_msgs.msg import LaserScan

class SensorMonitor(Node):

    def __init__(self):

        super().__init__('sensor_monitor')

        # Subscribe to the LiDAR topic
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.process_scan,
            10
        )

        self.get_logger().info(
            "Sensor Monitor is ready!"
        )

    def get_sensor_distance(
        self,
        scan,
        start_angle_deg,
        end_angle_deg
    ):

        # Convert degrees to radians
        start_angle = math.radians(start_angle_deg)
        end_angle = math.radians(end_angle_deg)

        # Store valid measurements
        distances = []

        # Process all LiDAR measurements
        for index, distance in enumerate(scan.ranges):

            # Calculate angle of current measurement
            angle = (
                scan.angle_min
                + index * scan.angle_increment
            )

            # Check if measurement belongs to requested sector
            if start_angle <= angle <= end_angle:

                # Discard invalid measurements
                if math.isfinite(distance):

                    if scan.range_min <= distance <= scan.range_max:

                        distances.append(distance)

        # Return minimum valid distance
        if distances:
            return min(distances)

        return float('inf')

    def process_scan(self, scan):

        # Extract distance on the right
        right = self.get_sensor_distance(
            scan,
            -90,
            -30
        )

        # Extract distance in front
        front = self.get_sensor_distance(
            scan,
            -30,
            30
        )

        # Extract distance on the left
        left = self.get_sensor_distance(
            scan,
            30,
            90
        )

        # Print distances
        self.get_logger().info(
            f"LEFT: {left:.2f} m | "
            f"FRONT: {front:.2f} m | "
            f"RIGHT: {right:.2f} m"
        )

def main(args=None):

    rclpy.init(args=args)

    sensor_monitor = SensorMonitor()

    try:

        rclpy.spin(sensor_monitor)

    except KeyboardInterrupt:

        pass

    finally:

        sensor_monitor.destroy_node()

        rclpy.shutdown()

if __name__ == '__main__':

    main()