#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <cmath>
#include <vector>
#include <fstream>
#include <iostream>
#include <string>

class DronePlannerNode : public rclcpp::Node {
public:
    DronePlannerNode() : Node("square_mission_node"), current_stage_(0), start_triggered_(false), is_mission_finished_(false), start_time_(-1.0) { 
        safe_goal_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/drone/goal", 10);
        planned_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/drone/planned_path", 10);
        
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/drone/odom", 10, std::bind(&DronePlannerNode::odomCallback, this, std::placeholders::_1));

        map_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
            "/map/obstacles", 10, std::bind(&DronePlannerNode::mapCallback, this, std::placeholders::_1));

        rpm_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/drone/motor_rpm_cmd", 10, std::bind(&DronePlannerNode::rpmCallback, this, std::placeholders::_1));

        this->declare_parameter<int>("exp_mode", 1);
        this->get_parameter("exp_mode", exp_mode_);

        if (exp_mode_ == 1) {
            wp_list_ = {{0.0, 0.0, 1.5}};
        } else if (exp_mode_ == 2) {
            wp_list_ = {{2.0, 1.0, 1.5}};
        } else if (exp_mode_ == 3) {
            wp_list_ = {{0.0, 0.0, 1.5}, {2.0, 0.0, 1.5}, {2.0, 2.0, 1.5}, {0.0, 2.0, 1.5}, {0.0, 0.0, 1.5}};
        } else if (exp_mode_ == 4) {
            wp_list_ = {{0.0, 0.0, 1.5}, {0.4, 1.2, 1.5}, {1.2, 2.0, 1.5}, {2.5, 2.5, 1.5}, {3.7, 2.7, 1.5}, {4.0, 4.0, 1.5}};
        } else if (exp_mode_ == 5) {
            wp_list_ = {{0.0, 0.0, 1.5}, {0.0, 1.8, 1.5}, {1.5, 1.8, 1.5}, {1.5, 3.2, 1.5}, {3.8, 3.2, 1.5}, {3.8, 4.0, 1.5}, {4.0, 4.0, 1.5}};
        }

        path_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500), std::bind(&DronePlannerNode::publishPlannedPath, this));
        
        current_rpm_ = {0.0, 0.0, 0.0, 0.0};
    }

private:
    void mapCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
        current_sensed_obstacles_.clear();
        for (const auto& marker : msg->markers) {
            current_sensed_obstacles_.push_back({marker.pose.position.x, marker.pose.position.y});
        }
    }

    void rpmCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() >= 4) {
            current_rpm_ = {msg->data[0], msg->data[1], msg->data[2], msg->data[3]};
        }
    }

    void publishPlannedPath() {
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = "map";
        path_msg.header.stamp = this->get_clock()->now();
        for (const auto& wp : wp_list_) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path_msg.header;
            pose.pose.position.x = wp[0]; pose.pose.position.y = wp[1]; pose.pose.position.z = wp[2];
            path_msg.poses.push_back(pose);
        }
        planned_path_pub_->publish(path_msg);
    }

    void saveDataLog() {
        std::string home_dir = getenv("HOME");
        std::ofstream file(home_dir + "/drone_sim_ws/flight_data.txt");
        if (file.is_open()) {
            file << "# Time cx cy cz tx ty tz error_dist rpm0 rpm1 rpm2 rpm3 min_obs_dist\n";
            for (const auto& log : flight_logs_) {
                file << log.t << " " << log.cx << " " << log.cy << " " << log.cz << " "
                     << log.tx << " " << log.ty << " " << log.tz << " " << log.error_dist << " "
                     << log.r0 << " " << log.r1 << " " << log.r2 << " " << log.r3 << " "
                     << log.min_obs_dist << "\n";
            }
            file.close();
        }

        std::ofstream obs_file(home_dir + "/drone_sim_ws/obstacles_data.txt");
        if (obs_file.is_open()) {
            obs_file << "# Obs_X Obs_Y\n";
            for (const auto& obs : current_sensed_obstacles_) {
                obs_file << obs[0] << " " << obs[1] << "\n";
            }
            obs_file.close();
        }
        std::cout << "[DATA_LOG] 数据成功固化，等待一键绘图..." << std::endl;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        double cx = msg->pose.pose.position.x;
        double cy = msg->pose.pose.position.y;
        double cz = msg->pose.pose.position.z;

        double now_sec = this->get_clock()->now().seconds();
        if (start_time_ < 0.0) start_time_ = now_sec;
        double t_rel = now_sec - start_time_;

        if (!start_triggered_) {
            auto first_goal = geometry_msgs::msg::Point();
            first_goal.x = 0.0; first_goal.y = 0.0; first_goal.z = 1.5;
            safe_goal_pub_->publish(first_goal);
            if (std::abs(cz - 1.5) < 0.15) {
                start_triggered_ = true;
            }
            return;
        }

        if (is_mission_finished_) {
            auto final_hold_goal = geometry_msgs::msg::Point();
            final_hold_goal.x = wp_list_.back()[0]; final_hold_goal.y = wp_list_.back()[1]; final_hold_goal.z = wp_list_.back()[2];
            safe_goal_pub_->publish(final_hold_goal);
            return;
        }

        if (current_stage_ < wp_list_.size()) {
            double dist = std::sqrt(std::pow(cx - wp_list_[current_stage_][0], 2) + std::pow(cy - wp_list_[current_stage_][1], 2));
            if (dist < 0.22) {
                current_stage_++;
                if (current_stage_ >= wp_list_.size()) {
                    is_mission_finished_ = true;
                    saveDataLog(); // 踩中终点瞬间，触发全自动保存
                    RCLCPP_INFO(this->get_logger(), "=== [SUCCESS] 终点悬停闭锁激活，飞行数据已自动导出！ ===");
                    return;
                }
            }
        }

        size_t target_idx = (current_stage_ >= wp_list_.size()) ? wp_list_.size() - 1 : current_stage_;
        double tx = wp_list_[target_idx][0]; double ty = wp_list_[target_idx][1]; double tz = wp_list_[target_idx][2];

        // 实时解算当前到所有障碍物的绝对最小距离
        double min_d = 999.0;
        for (const auto& obs : current_sensed_obstacles_) {
            double d = std::sqrt(std::pow(cx - obs[0], 2) + std::pow(cy - obs[1], 2));
            if (d < min_d) min_d = d;
        }

        double error_dist = std::sqrt(std::pow(cx - tx, 2) + std::pow(cy - ty, 2) + std::pow(cz - tz, 2));

        // 缓存入内存日志中
        LogStruct current_log = {t_rel, cx, cy, cz, tx, ty, tz, error_dist, current_rpm_[0], current_rpm_[1], current_rpm_[2], current_rpm_[3], min_d};
        flight_logs_.push_back(current_log);

        double K_att = 0.55; 
        double F_att_x = K_att * (tx - cx); double F_att_y = K_att * (ty - cy);

        double F_rep_x = 0.0; double F_rep_y = 0.0;
        if (exp_mode_ == 4) {
            double sense_radius = 1.0; double rho_0 = 0.65; double K_rep = 0.45;
            for (const auto& obs : current_sensed_obstacles_) {
                double dx = cx - obs[0]; double dy = cy - obs[1];
                double d = std::sqrt(dx*dx + dy*dy);
                if (d < sense_radius && d < rho_0 && d > 0.05) {
                    double factor = K_rep * (1.0 / d - 1.0 / rho_0) / (d * d * d);
                    F_rep_x += factor * dx; F_rep_y += factor * dy;
                }
            }
        }

        double F_total_x = F_att_x + F_rep_x; double F_total_y = F_att_y + F_rep_y;
        double step = 0.22; double total_force = std::sqrt(F_total_x*F_total_x + F_total_y*F_total_y);
        
        auto safe_goal = geometry_msgs::msg::Point();
        if (total_force > 0.01) {
            safe_goal.x = cx + (F_total_x / total_force) * step; safe_goal.y = cy + (F_total_y / total_force) * step;
        } else {
            safe_goal.x = tx; safe_goal.y = ty;
        }
        safe_goal.z = 1.5;

        safe_goal_pub_->publish(safe_goal);
    }

    struct LogStruct {
        double t, cx, cy, cz, tx, ty, tz, error_dist, r0, r1, r2, r3, min_obs_dist;
    };

    int exp_mode_;
    size_t current_stage_;
    bool start_triggered_;
    bool is_mission_finished_;
    double start_time_;
    std::vector<LogStruct> flight_logs_;
    std::vector<double> current_rpm_;
    std::vector<std::vector<double>> wp_list_;
    std::vector<std::vector<double>> current_sensed_obstacles_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr safe_goal_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_sub_;
    rclcpp::TimerBase::SharedPtr path_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DronePlannerNode>());
    rclcpp::shutdown();
    return 0;
}
