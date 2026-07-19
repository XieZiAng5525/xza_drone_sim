#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <vector>

class MapServerNode : public rclcpp::Node {
public:
    MapServerNode() : Node("map_server_node") {
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/map/obstacles", 10);
        this->declare_parameter<int>("exp_mode", 1);
        this->get_parameter("exp_mode", exp_mode_);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500), std::bind(&MapServerNode::publishObstacles, this));
        
        RCLCPP_INFO(this->get_logger(), ">>> 地图服务器已成功加载实验场景模式: 【%d】 <<<", exp_mode_);
    }

private:
    void publishObstacles() {
        visualization_msgs::msg::MarkerArray msg;

        if (exp_mode_ == 5) {
            // =================================================================
            // 【实验 5 工业废墟迷宫完全体】：与规划器高精对齐，留出完美的无模夹缝
            // =================================================================
            for (size_t i = 0; i < 4; ++i) {
                visualization_msgs::msg::Marker marker;
                marker.header.frame_id = "map"; 
                marker.header.stamp = this->get_clock()->now();
                marker.ns = "maze_walls"; 
                marker.id = i;
                marker.type = visualization_msgs::msg::Marker::CUBE; 
                marker.action = visualization_msgs::msg::Marker::ADD;

                if (i == 0) { 
                    // 横栏墙1：右侧截击墙。中心在 (2.2, 1.0)，给左侧空出大通道！
                    marker.pose.position.x = 2.2; marker.pose.position.y = 1.0; marker.pose.position.z = 1.5;
                    marker.scale.x = 2.4; marker.scale.y = 0.4; marker.scale.z = 3.0;
                } else if (i == 1) { 
                    // 竖切墙2：中心在 (2.6, 2.3)，给左侧 X=1.5 的笔直长廊完全让开路！
                    marker.pose.position.x = 2.6; marker.pose.position.y = 2.3; marker.pose.position.z = 1.5;
                    marker.scale.x = 0.4; marker.scale.y = 1.4; marker.scale.z = 3.0;
                } else if (i == 2) { 
                    // 横栏墙3：左侧截击墙。中心在 (0.0, 2.6)，完全放开右侧长廊空间！
                    marker.pose.position.x = 0.0; marker.pose.position.y = 2.6; marker.pose.position.z = 1.5;
                    marker.scale.x = 1.8; marker.scale.y = 0.4; marker.scale.z = 3.0;
                } else { 
                    // 防御墙4：拦截在终点下方。中心在 (2.4, 3.6)，给右上方空出直达终点的走廊！
                    marker.pose.position.x = 2.4; marker.pose.position.y = 3.6; marker.pose.position.z = 1.5;
                    marker.scale.x = 1.6; marker.scale.y = 0.4; marker.scale.z = 3.0;
                }

                marker.color.r = 1.0f; marker.color.g = 0.5f; marker.color.b = 0.0f; marker.color.a = 0.85f;
                msg.markers.push_back(marker);
            }
        } else if (exp_mode_ == 4) {
            // =================================================================
            // 【实验 4 密集梅花阵石柱群】：拉开完美穿梭间距，空间高精重对齐
            // =================================================================
            std::vector<std::vector<double>> obs = {
                {0.9, 1.2}, {1.6, 2.4}, {2.0, 1.4}, {2.8, 3.2}, {3.4, 2.2}
            };
            for (size_t i = 0; i < obs.size(); ++i) {
                visualization_msgs::msg::Marker marker;
                marker.header.frame_id = "map"; 
                marker.header.stamp = this->get_clock()->now();
                marker.ns = "desert_pillars"; 
                marker.id = i;
                marker.type = visualization_msgs::msg::Marker::CYLINDER; 
                marker.action = visualization_msgs::msg::Marker::ADD;
                
                marker.pose.position.x = obs[i][0]; 
                marker.pose.position.y = obs[i][1]; 
                marker.pose.position.z = 1.5;
                
                marker.scale.x = 0.5; marker.scale.y = 0.5; marker.scale.z = 3.0; 
                marker.color.r = 1.0f; marker.color.g = 0.0f; marker.color.b = 0.0f; marker.color.a = 0.8f; 
                msg.markers.push_back(marker);
            }
        }
        
        marker_pub_->publish(msg);
    }

    int exp_mode_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapServerNode>());
    rclcpp::shutdown();
    return 0;
}
