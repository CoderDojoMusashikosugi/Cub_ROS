#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
// #include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <fstream>
#include <vector>
#include <string>

class JsonLineVisualizer : public rclcpp::Node {
public:
    JsonLineVisualizer() : Node("json_line_visualizer") {
        // Publisher for line markers
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/wp_vis", 10);

        // 停止線の表示範囲。cub_behavior_tree の waypoint_navigator の同名パラメータと値を合わせること。
        stop_line_margin_ = this->declare_parameter<double>("stop_line_margin", 0.3);
        stop_line_half_width_ = this->declare_parameter<double>("stop_line_half_width", 3.0);

        // Load the waypoint file specified by the ROS parameter.
        const auto json_file = this->declare_parameter<std::string>(
            "json_file",
            "/home/cub/colcon_ws/src/cub/cub_behavior_tree/routes/furo_waypoints.yaml");
        if (!loadJsonFile(json_file)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load JSON file: %s", json_file.c_str());
            return;
        }

        // Timer to publish line markers every 10 seconds
        timer_ = this->create_wall_timer(
            std::chrono::seconds(10),
            std::bind(&JsonLineVisualizer::publishLineMarkers, this));

        RCLCPP_DEBUG(this->get_logger(), "Json Line Visualizer initialized. Publishing every 10 seconds.");
    }

private:
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<std::pair<double, double>> waypoints_; // Stores (x, y) pairs from JSON file
    // 停止線の両端の点。2点で1本の線分(LINE_LIST用)
    std::vector<geometry_msgs::msg::Point> stop_line_points_;
    double stop_line_margin_{0.3};
    double stop_line_half_width_{3.0};

    // 停止地点のwaypoint(x, y, yaw)の停止線を追加する。
    // 停止線はwaypointを通りyawに垂直な線分で、waypoint_navigator の reached_stop_line と同じ定義。
    void addStopLine(double x, double y, double yaw) {
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        // 到着判定はstop_line_marginだけ手前で行うので、線もその分手前に描く
        const double cx = x - stop_line_margin_ * c;
        const double cy = y - stop_line_margin_ * s;
        geometry_msgs::msg::Point p1, p2;
        p1.x = cx + stop_line_half_width_ * s;
        p1.y = cy - stop_line_half_width_ * c;
        p2.x = cx - stop_line_half_width_ * s;
        p2.y = cy + stop_line_half_width_ * c;
        stop_line_points_.push_back(p1);
        stop_line_points_.push_back(p2);
    }

    bool loadJsonFile(const std::string &filename) {

        try {
            YAML::Node config = YAML::LoadFile(filename);
            if (!config["waypoint_groups"]) {
                RCLCPP_ERROR(this->get_logger(), "YAML file does not contain 'waypoint_groups'.");
                return false;
            }

            for (const auto & group_node : config["waypoint_groups"]) {
                const YAML::Node wps = group_node["waypoints"];

                for (const auto & wp_node : wps) {
                    double x = wp_node["x"].as<double>();
                    double y = wp_node["y"].as<double>();
                    double yaw = wp_node["yaw"].as<double>();
                    // printf("%f,%f,%f\n",x,y,yaw);
                    waypoints_.emplace_back(x, y);
                }

                // require_inputグループの最後のwaypoint(停止地点)には停止線を表示する。
                // 行列グループ(queue: true, 2点以上)の最後はqueue_followerが走るので停止線は使わない。
                const bool require_input =
                    group_node["require_input"] && group_node["require_input"].as<bool>();
                const bool queue = group_node["queue"] && group_node["queue"].as<bool>();
                if (require_input && wps.size() > 0 && !(queue && wps.size() >= 2)) {
                    const YAML::Node last = wps[wps.size() - 1];
                    addStopLine(
                        last["x"].as<double>(), last["y"].as<double>(), last["yaw"].as<double>());
                }
            }

            RCLCPP_DEBUG(
                this->get_logger(), "Loaded %zu waypoints and %zu stop lines.",
                waypoints_.size(), stop_line_points_.size() / 2);

        return true;
        }
        catch (const YAML::Exception & e) {
        RCLCPP_ERROR(this->get_logger(), "YAML Exception: %s", e.what());
        return false;
        }
        catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "Exception: %s", e.what());
        return false;
        }
    }

    void publishLineMarkers() {
        auto marker = visualization_msgs::msg::Marker();
        marker.header.frame_id = "map"; // Change to your map frame
        marker.header.stamp = this->get_clock()->now();
        marker.ns = "json_line";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // Line width
        marker.scale.x = 0.1;

        // Line color (blue)
        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 1.0;

        // Add points to the line strip
        for (const auto &wp : waypoints_) {
            geometry_msgs::msg::Point point;
            point.x = wp.first;
            point.y = wp.second;
            point.z = 0.0; // Z-axis remains 0 for 2D visualization
            // printf("%f,%f\n",point.x,point.y);
            marker.points.push_back(point);
        }

        // Publish the line marker
        marker_pub_->publish(marker);
        RCLCPP_DEBUG(this->get_logger(), "Published line marker connecting %zu waypoints to RViz.", waypoints_.size());

        publishStopLineMarkers();
    }

    // 停止線(赤)を表示する
    void publishStopLineMarkers() {
        if (stop_line_points_.empty()) {
            return;
        }
        auto marker = visualization_msgs::msg::Marker();
        marker.header.frame_id = "map";
        marker.header.stamp = this->get_clock()->now();
        marker.ns = "stop_lines";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.15;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;
        marker.points = stop_line_points_;
        marker_pub_->publish(marker);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JsonLineVisualizer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
