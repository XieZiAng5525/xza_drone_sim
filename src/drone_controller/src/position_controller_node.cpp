#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cmath>

class PositionControllerNode : public rclcpp::Node {
public:
    PositionControllerNode() : Node("position_controller_node") {
        goal_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
            "/drone/goal", 10,
            std::bind(&PositionControllerNode::goalCallback, this, std::placeholders::_1));
        rpm_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/drone/motor_rpm_cmd", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/drone/odom", 10,
            std::bind(&PositionControllerNode::odomCallback, this, std::placeholders::_1));

        goal_x_ = 0.0; goal_y_ = 0.0; goal_z_ = 1.5;
        error_z_int_ = 0.0; last_time_ = 0;

        RCLCPP_INFO(this->get_logger(), "=== VERSION 9.0: ULTRA-RIGID 3D MIXER ACTIVE ===");
    }

private:
    void goalCallback(const geometry_msgs::msg::Point::SharedPtr msg) {
        goal_x_ = msg->x; goal_y_ = msg->y; goal_z_ = msg->z;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        double current_time = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        if (last_time_ == 0) { last_time_ = current_time; return; }
        double dt = current_time - last_time_;
        last_time_ = current_time;
        if (dt <= 0.0 || dt > 0.1) dt = 0.005;

        double cx = msg->pose.pose.position.x; double cy = msg->pose.pose.position.y; double cz = msg->pose.pose.position.z;
        double vx = msg->twist.twist.linear.x; double vy = msg->twist.twist.linear.y; double vz = msg->twist.twist.linear.z;

        // 【极限参数调优】：大幅拉高水平增益，强化直角制动性能
        double Kp_xy = 3.5;  // 从 1.5 暴增到 3.5，让飞机极其敏锐地对抗水平位移误差
        double Kd_xy = 2.8;  // 从 1.2 暴增到 2.8，提供极其恐怖的“急刹车”反向阻尼力矩项

        double ax_cmd = Kp_xy * (goal_x_ - cx) - Kd_xy * vx;
        double ay_cmd = Kp_xy * (goal_y_ - cy) - Kd_xy * vy;

        // 高度 Z 轴控制 (稳如泰山)
        double error_z = goal_z_ - cz;
        error_z_int_ += error_z * dt;
        if (error_z_int_ > 0.2) error_z_int_ = 0.2;
        if (error_z_int_ < -0.2) error_z_int_ = -0.2;
        double Kp_z = 6.5; double Ki_z = 1.0; double Kd_z = 3.0;
        double az_cmd = Kp_z * error_z + Ki_z * error_z_int_ - Kd_z * vz;

        // 物理逆向映射
        double g = 9.81;
        double target_pitch = ax_cmd / g;
        double target_roll  = -ay_cmd / g;

        // 适当放宽物理倾角限幅（允许倾斜 20 度快速响应，快速回正）
        double max_angle = 20.0 * M_PI / 180.0;
        target_pitch = std::max(std::min(target_pitch, max_angle), -max_angle);
        target_roll  = std::max(std::min(target_roll, max_angle), -max_angle);

        double total_thrust = 1.0 * (g + az_cmd);
        if (total_thrust < 0.1) total_thrust = 0.1;

        // 动力学混控差分系数调强 (400.0) 迫使电机以最大的瞬时差速进行姿态偏转
        double k_pitch = 400.0;
        double k_roll  = 400.0;
        double base_rpm = std::sqrt(total_thrust / (4.0 * 1.5e-6));

        double rpm0 = base_rpm - k_roll * target_roll - k_pitch * target_pitch; // 右前
        double rpm1 = base_rpm + k_roll * target_roll + k_pitch * target_pitch; // 左后
        double rpm2 = base_rpm + k_roll * target_roll - k_pitch * target_pitch; // 左前
        double rpm3 = base_rpm - k_roll * target_roll + k_pitch * target_pitch; // 右后

        auto rpm_msg = std_msgs::msg::Float32MultiArray();
        rpm_msg.data.resize(4);
        double rpms[4] = {rpm0, rpm1, rpm2, rpm3};
        for(int i=0; i<4; i++) {
            if (rpms[i] > 4000.0) rpms[i] = 4000.0;
            if (rpms[i] < 0.0) rpms[i] = 0.0;
            rpm_msg.data[i] = rpms[i];
        }
        rpm_pub_->publish(rpm_msg);
    }

    double goal_x_, goal_y_, goal_z_;
    double error_z_int_; double last_time_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr goal_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PositionControllerNode>());
    rclcpp::shutdown();
    return 0;
}
