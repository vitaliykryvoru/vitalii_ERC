#include <chrono>
#include <memory>
#include <string>
#include <iterator>
#include <cmath>
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "sensor_msgs/msg/imu.hpp"

#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/transform_broadcaster.h"

using std::placeholders::_1;

class Controller : public rclcpp::Node {

private:

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_wheel_pub;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr servo_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;


    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;

    double angle_data;

    #define ROVER_WHEEL_RADIUS 0.0818

    #define d1 0.177 // Distance from the center to the front-left wheel along the x-axis
    #define d2 0.310 // Distance from the center to the front-left wheel along the y-axis
    #define d3 0.274 // Distance from the center to the front-rear wheels along the y-axis
    #define d4 0.253 // Distance from the center to the center wheel along the x-axis

    double servo_theta = 0;
    double theta = 0;
    double l = 0; // linear, angular turning radius

    double theta_front_closest;
    double theta_front_farthest;
    rclcpp::Time last_time;
    // rclcpp::Time current_time;
    double angular_velocity_center, vel_middle_closest, vel_corner_closest, vel_corner_farthest, vel_middle_farthest;
    double ang_vel_middle_closest, ang_vel_corner_closest, ang_vel_corner_farthest, ang_vel_middle_farthest;
    double start_time, time, pre_time;

    geometry_msgs::msg::Twist pri_velocity;


    double fl_vel, fr_vel, ml_vel, mr_vel, rl_vel, rr_vel;
    double current_dl{0.0}, dl{0.0}, pre_dl{0.0};
    double x_postion{0.0}, y_postion{0.0};

    double previous_theta_{0.0};
    rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
    bool odom_initialized_{false};

    double FL_data, FR_data, ML_data, MR_data, RL_data, RR_data;

    double FR_servo_data, FL_servo_data, RR_servo_data, RL_servo_data;

    bool delay_ = true;

    double dt;
    double test1;
    double test = 0;
    nav_msgs::msg::Odometry odom_msg;

public:
    Controller() : Node("controller") {
        motor_wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/wheel_controller/commands", 1);
        servo_pub = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/servo_controller/joint_trajectory", 1);

        sub = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, std::bind(&Controller::msgCallback, this, std::placeholders::_1));

        joint_sub = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 1, std::bind(&Controller::jointStateCallback, this, std::placeholders::_1));

        imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu",
            rclcpp::SensorDataQoS(),
            std::bind(&Controller::imuCallback, this, std::placeholders::_1));

        odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("osr/odom", 10);

    }

    // PHOENYX_FIX_JOINT_STATE
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {

        const auto get_position =
            [this, &msg](const std::string &joint_name, double &value) -> bool {

                auto it = std::find(
                    msg->name.begin(),
                    msg->name.end(),
                    joint_name
                );

                if (it == msg->name.end()) {
                    RCLCPP_WARN_THROTTLE(
                        this->get_logger(),
                        *this->get_clock(),
                        5000,
                        "Joint '%s' is missing from /joint_states",
                        joint_name.c_str()
                    );
                    return false;
                }

                const auto index = static_cast<std::size_t>(
                    std::distance(msg->name.begin(), it)
                );

                if (index >= msg->position.size()) {
                    RCLCPP_WARN_THROTTLE(
                        this->get_logger(),
                        *this->get_clock(),
                        5000,
                        "Position array has no value for joint '%s'",
                        joint_name.c_str()
                    );
                    return false;
                }

                value = msg->position[index];
                return true;
            };

        if (!get_position("front_wheel_joint_left", fl_vel) ||
            !get_position("front_wheel_joint_right", fr_vel) ||
            !get_position("middle_wheel_joint_left", ml_vel) ||
            !get_position("middle_wheel_joint_right", mr_vel) ||
            !get_position("rear_wheel_joint_left", rl_vel) ||
            !get_position("rear_wheel_joint_right", rr_vel)) {
            return;
        }

        Odometry(theta);
    }

    // PHOENYX_FIX_ODOMETRY
    void Odometry(double angle)
    {
        current_dl =
            (fl_vel + fr_vel + ml_vel + mr_vel + rl_vel + rr_vel)
            * ROVER_WHEEL_RADIUS / 6.0;

        dl = current_dl - pre_dl;
        pre_dl = current_dl;

        x_postion += dl * std::cos(angle);
        y_postion += dl * std::sin(angle);

        const auto now = this->get_clock()->now();

        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint";

        odom_msg.pose.pose.position.x = x_postion;
        odom_msg.pose.pose.position.y = y_postion;
        odom_msg.pose.pose.position.z = 0.0;

        tf2::Quaternion quaternion;
        quaternion.setRPY(0.0, 0.0, angle);

        odom_msg.pose.pose.orientation.x = quaternion.x();
        odom_msg.pose.pose.orientation.y = quaternion.y();
        odom_msg.pose.pose.orientation.z = quaternion.z();
        odom_msg.pose.pose.orientation.w = quaternion.w();

        // Estimate forward and angular velocity from consecutive updates.
        odom_msg.twist.twist.linear.x = 0.0;
        odom_msg.twist.twist.angular.z = 0.0;

        if (odom_initialized_) {
            const double elapsed = (now - last_odom_time_).seconds();

            if (elapsed > 1e-6) {
                odom_msg.twist.twist.linear.x = dl / elapsed;

                const double delta_theta = std::atan2(
                    std::sin(angle - previous_theta_),
                    std::cos(angle - previous_theta_)
                );

                odom_msg.twist.twist.angular.z =
                    delta_theta / elapsed;
            }
        }

        last_odom_time_ = now;
        previous_theta_ = angle;
        odom_initialized_ = true;

        static tf2_ros::TransformBroadcaster br(this);
        geometry_msgs::msg::TransformStamped transformStamped;

        transformStamped.header.stamp = now;
        transformStamped.header.frame_id = "odom";
        transformStamped.child_frame_id = "base_footprint";

        transformStamped.transform.translation.x = x_postion;
        transformStamped.transform.translation.y = y_postion;
        transformStamped.transform.translation.z = 0.0;
        transformStamped.transform.rotation =
            odom_msg.pose.pose.orientation;

        br.sendTransform(transformStamped);

        odom_pub->publish(odom_msg);
    }

    // PHOENYX_FIX_IMU
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {

        if (msg->orientation_covariance[0] == -1.0) {
            return;
        }

        tf2::Quaternion quaternion;
        tf2::fromMsg(msg->orientation, quaternion);

        if (quaternion.length2() < 1e-12) {
            return;
        }

        quaternion.normalize();

        double roll, pitch, yaw;
        tf2::Matrix3x3 matrix(quaternion);
        matrix.getRPY(roll, pitch, yaw);

        theta = yaw;
    }

    void msgCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {

        if((pri_velocity.linear.x == msg->linear.x) && (pri_velocity.angular.z == msg->angular.z)) return;

        if(delay_)
        {
            delay_ = false;

            if (msg->angular.z == 0 && msg->linear.x != 0) { // linear velocity
                go_straight(msg);
                publishVelocity();
                publishAngles();
            }

            else if((msg->angular.z != 0)&&(msg->linear.x == 0))  // rotate in place
            {
                FL_servo_data = -atan(d3/d1);
                FR_servo_data = atan(d3/d1);
                RL_servo_data = atan(d2/d1);
                RR_servo_data = -atan(d2/d1);

                rotate_in_place(msg);
                publishAngles();                // servo angle pub
                publishVelocity();
            }

            else if((msg->angular.z != 0)&&(msg->linear.x != 0)) // rotation
            {
                // 1. Calculate turning radius
                twist_to_turning_radius(msg);

                // 2. Calculate servo motor angle
                calculate_servo_angle(l);

                // 3. Calculate wheel angular velocity
                calculate_drive_velocity(msg->linear.x, l);

                // 4. publish
                publishAngles();
                publishVelocity();
            }

            else if((msg->angular.z == 0)&&(msg->linear.x == 0))
            {
                stop();
                publishAngles();
                publishVelocity();
            }

            delay_ = true;
        }

        pri_velocity.linear.x = msg->linear.x;
        pri_velocity.angular.z = msg->angular.z;

    }

    void calculate_servo_angle(double l)
    {
        theta_front_closest = atan2(d3, abs(l) - d1);
        theta_front_farthest = atan2(d3, abs(l) + d1);

        if(l > 0)
        {
            FL_servo_data = theta_front_closest;
            FR_servo_data = theta_front_closest;
            RL_servo_data = -theta_front_closest;
            RR_servo_data = -theta_front_closest;
        }
        else
        {
            FL_servo_data = -theta_front_closest;
            FR_servo_data = -theta_front_closest;
            RL_servo_data = theta_front_closest;
            RR_servo_data = theta_front_closest;
        }

    }

    void calculate_drive_velocity(float velocity, double l)
    {
        angular_velocity_center = velocity / abs(l);

        vel_middle_closest = (abs(l) - d4) * angular_velocity_center;
        vel_corner_closest = hypot(abs(l) - d1, d3) * angular_velocity_center;
        vel_corner_farthest = hypot(abs(l) + d1, d3) * angular_velocity_center;
        vel_middle_farthest = (abs(l) + d4) * angular_velocity_center;

        ang_vel_middle_closest = vel_middle_closest / ROVER_WHEEL_RADIUS;
        ang_vel_corner_closest = vel_corner_closest / ROVER_WHEEL_RADIUS;
        ang_vel_corner_farthest = vel_corner_farthest / ROVER_WHEEL_RADIUS;
        ang_vel_middle_farthest = vel_middle_farthest / ROVER_WHEEL_RADIUS;

        if (l > 0)  // turning left
        {
            FL_data = float(ang_vel_corner_closest);
            RL_data = float(ang_vel_corner_closest);

            ML_data = float(ang_vel_middle_closest);
            FR_data = float(ang_vel_corner_farthest);

            RR_data = float(ang_vel_corner_farthest);
            MR_data = float(ang_vel_middle_farthest);
        }
        else        // turning right
        {
            FL_data = float(ang_vel_corner_farthest);
            RL_data = float(ang_vel_corner_farthest);

            ML_data = float(ang_vel_middle_farthest);
            FR_data = float(ang_vel_corner_closest);

            RR_data = float(ang_vel_corner_closest);
            MR_data = float(ang_vel_middle_closest);

        }

    }

    void stop()
    {
        FL_data = 0;
        RL_data = 0;

        ML_data = 0;
        FR_data = 0;

        RR_data = 0;
        MR_data = 0;


        FL_servo_data = 0;
        FR_servo_data = 0;
        RL_servo_data = 0;
        RR_servo_data = 0;
    }

    void go_straight(const geometry_msgs::msg::Twist::SharedPtr msg) {
        double velocity_data = msg->linear.x / ROVER_WHEEL_RADIUS;

        FL_data = velocity_data;
        FR_data = velocity_data;
        ML_data = velocity_data;
        MR_data = velocity_data;
        RL_data = velocity_data;
        RR_data = velocity_data;

        FL_servo_data = 0;
        FR_servo_data = 0;
        RL_servo_data = 0;
        RR_servo_data = 0;

    }

    void twist_to_turning_radius(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        l = msg->linear.x / msg->angular.z;
    }

    void rotate_in_place(const geometry_msgs::msg::Twist::SharedPtr& msg)
    {
        FL_data = -float(sqrt(d1*d1+d3*d3) * msg->angular.z / ROVER_WHEEL_RADIUS);
        RL_data = -float(sqrt(d1*d1+d2*d2) * msg->angular.z / ROVER_WHEEL_RADIUS);

        ML_data = -float(d4 * msg->angular.z / ROVER_WHEEL_RADIUS);
        FR_data = float(sqrt(d1*d1+d3*d3) * msg->angular.z / ROVER_WHEEL_RADIUS);

        RR_data = float(d4 * msg->angular.z / ROVER_WHEEL_RADIUS);
        MR_data = float(sqrt(d1*d1+d2*d2) * msg->angular.z / ROVER_WHEEL_RADIUS);
    }

    void publishVelocity() {

        std_msgs::msg::Float64MultiArray wheel;

        wheel.data = {ML_data, MR_data,
                        FL_data, FR_data,
                        RL_data, RR_data};

        motor_wheel_pub->publish(wheel);
    }

    void publishAngles()
    {

        auto servo = trajectory_msgs::msg::JointTrajectory();
        servo.joint_names = {"front_wheel_joint_R", "front_wheel_joint_L", "rear_wheel_joint_R", "rear_wheel_joint_L"};

        auto point = trajectory_msgs::msg::JointTrajectoryPoint();
        point.positions = {FR_servo_data, FL_servo_data,
                           RR_servo_data, RL_servo_data};
        point.velocities = {0.0, 0.0, 0.0, 0.0};
        point.time_from_start = rclcpp::Duration::from_seconds(0.2);

        servo.points.push_back(point);
        servo_pub->publish(servo);
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<Controller>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
