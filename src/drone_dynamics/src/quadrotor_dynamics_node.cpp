#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>

class QuadrotorDynamicsNode : public rclcpp::Node {
public:
    QuadrotorDynamicsNode() : Node("quadrotor_dynamics_node") {
        rpm_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/drone/motor_rpm_cmd", 10,
            std::bind(&QuadrotorDynamicsNode::rpmCallback, this, std::placeholders::_1));
        
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/drone/odom", 10);
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/drone/path", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // 基础参数配置
        path_msg_.header.frame_id = "map";

        // 初始物理状态
        x_ = 0.0;  y_ = 0.0;  z_ = 0.2;
        vx_ = 0.0; vy_ = 0.0; vz_ = 0.0;
        for(int i=0; i<4; i++) cmd_rpm_[i] = 0.0;

        // 200Hz 稳定物理更新
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(0.005),
            std::bind(&QuadrotorDynamicsNode::physicsUpdate, this));
        
        RCLCPP_INFO(this->get_logger(), "=== High-Fidelity 3D Aero-Dynamics Engine with Path Publisher Online ===");
    }

private:
    void rpmCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() == 4) {
            for (int i = 0; i < 4; i++) cmd_rpm_[i] = msg->data[i];
        }
    }

    void physicsUpdate() {
        double dt = 0.005;
        double kF = 1.5e-6;
        double mass = 1.0;
        double g = 9.81;

        // 1. 独立计算 4 个电机的非对称总推力
        double total_thrust = kF * (cmd_rpm_[0]*cmd_rpm_[0] + cmd_rpm_[1]*cmd_rpm_[1] + 
                                    cmd_rpm_[2]*cmd_rpm_[2] + cmd_rpm_[3]*cmd_rpm_[3]);

        // 2. 模拟内环姿态解耦：从非对称 RPM 差值中解算出实际的倾角 (Roll, Pitch)
        double diff_roll  = (-cmd_rpm_[0] + cmd_rpm_[1] + cmd_rpm_[2] - cmd_rpm_[3]);
        double diff_pitch = (-cmd_rpm_[0] + cmd_rpm_[1] - cmd_rpm_[2] + cmd_rpm_[3]);
        
        double current_roll  = diff_roll  * 2.0e-4; 
        double current_pitch = diff_pitch * 2.0e-4;

        // 3. 机体坐标系三维力学投影映射
        double ax = (total_thrust / mass) * std::sin(current_pitch) - 0.5 * vx_;
        double ay = -(total_thrust / mass) * std::sin(current_roll) - 0.5 * vy_;
        double az = (total_thrust / mass) * std::cos(current_roll) * std::cos(current_pitch) - g;

        // 4. 运动学前向时间积分
        vx_ += ax * dt;  vy_ += ay * dt;  vz_ += az * dt;
        x_  += vx_ * dt; y_  += vy_ * dt; z_  += vz_ * dt;

        // 地面刚性碰撞边界保护
        if (z_ < 0.2) { z_ = 0.2; vz_ = 0.0; vx_ = 0.0; vy_ = 0.0; }

        // 5. 发布标准 ROS2 里程计话题
        auto odom = nav_msgs::msg::Odometry();
        odom.header.stamp = this->get_clock()->now();
        odom.header.frame_id = "map";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = x_; odom.pose.pose.position.y = y_; odom.pose.pose.position.z = z_;
        
        // 四元数直接通过当前的倾角几何转换合成
        double cy = std::cos(0.0), sy = std::sin(0.0);
        double cp = std::cos(current_pitch * 0.5), sp = std::sin(current_pitch * 0.5);
        double cr = std::cos(current_roll * 0.5), sr = std::sin(current_roll * 0.5);
        odom.pose.pose.orientation.w = cr*cp*cy + sr*sp*sy;
        odom.pose.pose.orientation.x = sr*cp*cy - cr*sp*sy;
        odom.pose.pose.orientation.y = cr*sp*cy + sr*cp*sy;
        odom.pose.pose.orientation.z = cr*cp*sy - sr*sp*cy;

        odom.twist.twist.linear.x = vx_; odom.twist.twist.linear.y = vy_; odom.twist.twist.linear.z = vz_;
        odom_pub_->publish(odom);

        // 6. 记录并发布实时飞行轨迹 Path (降采样防止队列溢出)
        static int path_count = 0;
        if (path_count++ % 4 == 0) { 
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.stamp = odom.header.stamp;
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose = odom.pose.pose;
            path_msg_.poses.push_back(pose_stamped);
            path_msg_.header.stamp = odom.header.stamp;
            path_pub_->publish(path_msg_);
        }

        // 7. 发布坐标变换 TF
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = this->get_clock()->now(); t.header.frame_id = "map"; t.child_frame_id = "base_link";
        t.transform.translation.x = x_; t.transform.translation.y = y_; t.transform.translation.z = z_;
        t.transform.rotation = odom.pose.pose.orientation;
        tf_broadcaster_->sendTransform(t);
    }

    double cmd_rpm_[4];
    double x_, y_, z_, vx_, vy_, vz_;
    
    // 轨迹相关变量
    nav_msgs::msg::Path path_msg_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<QuadrotorDynamicsNode>());
    rclcpp::shutdown();
    return 0;
}
