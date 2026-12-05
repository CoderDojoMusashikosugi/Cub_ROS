#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <atomic>
#include <string>
#include <thread>
#include <vector>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/utils.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <std_msgs/msg/bool.hpp>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <nav2_behavior_tree/bt_action_node.hpp>

#include "cub_behavior_tree/action/acquire_front_target.hpp"

namespace cub_behavior_tree
{

class FollowModeEnabled : public BT::ConditionNode
{
public:
  FollowModeEnabled(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic", std::string("/follow_mode_enabled"), "Topic that enables front-follow mode")
    };
  }

  BT::NodeStatus tick() override
  {
    ensure_subscription();

    // Pump callbacks in case the executor thread is starved; ensures the latched
    // follow_mode flag is actually received before evaluating the condition.
    rclcpp::spin_some(node_);

    if (!got_message_.load()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "FollowModeEnabled: waiting for follow mode flag on topic %s", topic_.c_str());
      return BT::NodeStatus::FAILURE;
    }

    return enabled_.load() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  void ensure_subscription()
  {
    std::lock_guard<std::mutex> lock(sub_mutex_);
    if (sub_) {
      return;
    }

    topic_ = "/follow_mode_enabled";
    (void)getInput("topic", topic_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      topic_, qos,
      [this](std_msgs::msg::Bool::SharedPtr msg)
      {
        const bool previous = enabled_.exchange(msg->data);
        const bool first = !got_message_.exchange(true);
        if (first || previous != msg->data) {
          RCLCPP_INFO(
            node_->get_logger(), "FollowModeEnabled: received %s on %s",
            msg->data ? "true" : "false", topic_.c_str());
        }
      });

    RCLCPP_INFO(node_->get_logger(), "FollowModeEnabled: subscribed to %s", topic_.c_str());
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  std::atomic_bool enabled_{false};
  std::atomic_bool got_message_{false};
  std::string topic_;
  std::mutex sub_mutex_;
};

class IsInFollowZone : public BT::ConditionNode
{
public:
  IsInFollowZone(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Navigation goal pose"),
      BT::InputPort<double>("center_x", "Override zone center X (map frame)"),
      BT::InputPort<double>("center_y", "Override zone center Y (map frame)"),
      BT::InputPort<double>("radius", 1.0, "Radius of follow zone (m)"),
      BT::InputPort<std::string>("robot_frame", std::string("base_link"), "Robot base TF frame")
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {
      RCLCPP_WARN(node_->get_logger(), "IsInFollowZone: missing goal input");
      return BT::NodeStatus::FAILURE;
    }

    double center_x = goal.pose.position.x;
    double center_y = goal.pose.position.y;
    (void)getInput("center_x", center_x);
    (void)getInput("center_y", center_y);

    double radius = 1.0;
    (void)getInput("radius", radius);
    if (radius <= 0.0) {
      RCLCPP_WARN(node_->get_logger(), "IsInFollowZone: radius must be > 0");
      return BT::NodeStatus::FAILURE;
    }

    std::string robot_frame = "base_link";
    (void)getInput("robot_frame", robot_frame);

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform("map", robot_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(node_->get_logger(), "IsInFollowZone: TF lookup failed: %s", ex.what());
      return BT::NodeStatus::FAILURE;
    }

    const double dx = tf.transform.translation.x - center_x;
    const double dy = tf.transform.translation.y - center_y;
    const double dist_sq = dx * dx + dy * dy;
    const double radius_sq = radius * radius;
    
    RCLCPP_INFO(node_->get_logger(), "IsFollowZone radius_sq = %f, dist_sq = %f", radius_sq, dist_sq);

    return dist_sq <= radius_sq ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
};

class SetFrontFollowServerState : public BT::SyncActionNode
{
public:
  SetFrontFollowServerState(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("activate", true, "True to activate, false to deactivate")
    };
  }

  BT::NodeStatus tick() override
  {
    bool activate = true;
    (void)getInput("activate", activate);

    const bool previous = active_.exchange(activate);
    if (activate && !previous) {
      RCLCPP_INFO(node_->get_logger(), "Front-follow server activated");
    } else if (!activate && previous) {
      RCLCPP_INFO(node_->get_logger(), "Front-follow server deactivated");
    }

    return BT::NodeStatus::SUCCESS;
  }

  static bool is_active()
  {
    return active_.load();
  }

private:
  static std::atomic_bool active_;
  rclcpp::Node::SharedPtr node_;
};

std::atomic_bool SetFrontFollowServerState::active_{false};

class AcquireFrontTargetAction : public nav2_behavior_tree::BtActionNode<cub_behavior_tree::action::AcquireFrontTarget>
{
public:
  AcquireFrontTargetAction(const std::string & name, const BT::NodeConfiguration & conf)
  : nav2_behavior_tree::BtActionNode<cub_behavior_tree::action::AcquireFrontTarget>(
      name, "acquire_front_target", conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Navigation goal pose"),
      BT::InputPort<std::string>("scan_topic", std::string("/scan"), "LaserScan topic"),
      BT::InputPort<double>("max_offset_deg", 25.0, "Allowed heading offset (deg) from goal direction"),
      BT::InputPort<double>("front_fov_deg", 30.0, "Field of view to consider around robot front (deg)"),
      BT::InputPort<double>("max_range", 3.0, "Max range to consider (m)"),
      BT::InputPort<std::string>("robot_frame", std::string("base_link"), "Robot base TF frame"),
      BT::InputPort<double>("standoff_distance", 0.5, "Distance to stay in front of the detected object (m)"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("target", "Selected target pose in map frame")
    });
  }

  void on_tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {
      RCLCPP_WARN(node_->get_logger(), "AcquireFrontTarget: missing goal input");
      return;
    }

    goal_.goal = goal;
    (void)getInput("max_offset_deg", goal_.max_offset_deg);
    (void)getInput("front_fov_deg", goal_.front_fov_deg);
    (void)getInput("max_range", goal_.max_range);
    (void)getInput("robot_frame", goal_.robot_frame);
    (void)getInput("standoff_distance", goal_.standoff_distance);
    (void)getInput("scan_topic", goal_.scan_topic);
  }

  BT::NodeStatus on_success() override
  {
    setOutput("target", result_.result->target);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
};

struct FootprintRecoveryState
{
  std::mutex mutex;
  int level{0};
  bool has_origin{false};
  double origin_x{0.0};
  double origin_y{0.0};
  int64_t last_local_occupied_ns{0};

  static FootprintRecoveryState & instance()
  {
    static FootprintRecoveryState state;
    return state;
  }
};

geometry_msgs::msg::Polygon make_rect_polygon(double half_x, double half_y)
{
  geometry_msgs::msg::Polygon poly;
  poly.points.resize(4);
  poly.points[0].x = static_cast<float>(half_x);
  poly.points[0].y = static_cast<float>(half_y);
  poly.points[1].x = static_cast<float>(half_x);
  poly.points[1].y = static_cast<float>(-half_y);
  poly.points[2].x = static_cast<float>(-half_x);
  poly.points[2].y = static_cast<float>(-half_y);
  poly.points[3].x = static_cast<float>(-half_x);
  poly.points[3].y = static_cast<float>(half_y);
  return poly;
}

class ShrinkFootprintOnStartOccupied : public BT::SyncActionNode
{
public:
  ShrinkFootprintOnStartOccupied(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    ensure_ros_interfaces();
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<uint16_t>("error_code", 0, "ComputePathToPose error code"),
      BT::InputPort<uint16_t>("follow_error_code", 0, "FollowPath error code"),
      BT::InputPort<std::string>(
        "scan_topic", std::string("/scan"),
        "Primary LaserScan topic for footprint overlap check"),
      BT::InputPort<std::string>(
        "scan_livox_topic", std::string("/scan_livox"),
        "Secondary LaserScan topic for footprint overlap check"),
      BT::InputPort<std::string>(
        "global_footprint_topic", std::string("/global_costmap/footprint"),
        "Global costmap footprint topic"),
      BT::InputPort<std::string>(
        "local_footprint_topic", std::string("/local_costmap/footprint"),
        "Local costmap footprint topic"),
      BT::InputPort<double>("normal_global_x", 0.40, "Normal global footprint half-length X [m]"),
      BT::InputPort<double>("normal_global_y", 0.39, "Normal global footprint half-width Y [m]"),
      BT::InputPort<double>("normal_local_x", 0.25, "Normal local footprint half-length X [m]"),
      BT::InputPort<double>("normal_local_y", 0.29, "Normal local footprint half-width Y [m]"),
      BT::InputPort<double>("min_x", 0.20, "Minimum (actual) footprint half-length X [m]"),
      BT::InputPort<double>("min_y", 0.14, "Minimum (actual) footprint half-width Y [m]"),
      BT::InputPort<double>(
        "no_valid_path_near_distance", 0.5,
        "Shrink on NO_VALID_PATH if an obstacle is within this distance [m] from base_link (<=0 to disable)"),
      BT::InputPort<int>("num_steps", 3, "Number of shrink steps from normal to minimum"),
      BT::InputPort<std::string>("robot_frame", std::string("base_link"), "Robot base TF frame")
    };
  }

  BT::NodeStatus tick() override
  {
    ensure_ros_interfaces();
    rclcpp::spin_some(node_);

    uint16_t error_code = 0;
    uint16_t follow_error_code = 0;
    (void)getInput("error_code", error_code);
    (void)getInput("follow_error_code", follow_error_code);

    double normal_global_x = 0.40;
    double normal_global_y = 0.39;
    double normal_local_x = 0.25;
    double normal_local_y = 0.29;
    double min_x = 0.20;
    double min_y = 0.14;
    double no_valid_path_near_distance = 0.5;
    int num_steps = 3;
    std::string robot_frame = "base_link";
    (void)getInput("normal_global_x", normal_global_x);
    (void)getInput("normal_global_y", normal_global_y);
    (void)getInput("normal_local_x", normal_local_x);
    (void)getInput("normal_local_y", normal_local_y);
    (void)getInput("min_x", min_x);
    (void)getInput("min_y", min_y);
    (void)getInput("no_valid_path_near_distance", no_valid_path_near_distance);
    (void)getInput("num_steps", num_steps);
    (void)getInput("robot_frame", robot_frame);
    num_steps = std::max(1, num_steps);

    const bool start_occupied =
      (error_code == nav2_msgs::action::ComputePathToPose::Result::START_OCCUPIED);
    const bool no_valid_path =
      (error_code == nav2_msgs::action::ComputePathToPose::Result::NO_VALID_PATH);

    int current_level = 0;
    {
      std::lock_guard<std::mutex> lock(FootprintRecoveryState::instance().mutex);
      current_level = FootprintRecoveryState::instance().level;
    }

    const double cur_t = static_cast<double>(std::min(current_level, num_steps)) /
      static_cast<double>(num_steps);
    const double cur_lx = normal_local_x + (min_x - normal_local_x) * cur_t;
    const double cur_ly = normal_local_y + (min_y - normal_local_y) * cur_t;

    const bool occupied_now = is_local_footprint_occupied(robot_frame, cur_lx, cur_ly);
    const bool near_obstacle = (no_valid_path_near_distance > 0.0) &&
      has_obstacle_within_radius(robot_frame, no_valid_path_near_distance);
    const bool no_valid_path_near = no_valid_path && near_obstacle;
    const bool local_footprint_occupied = (follow_error_code != 0) && occupied_now;

    if (!start_occupied && !no_valid_path_near && !local_footprint_occupied) {
      RCLCPP_INFO(
        node_->get_logger(),
        "ShrinkFootprintOnStartOccupied: skipping (compute_err=%u, follow_err=%u, local_occupied=%s, near_%.2fm=%s)",
        error_code, follow_error_code, occupied_now ? "true" : "false",
        no_valid_path_near_distance, near_obstacle ? "true" : "false");
      return BT::NodeStatus::FAILURE;
    }

    auto & state = FootprintRecoveryState::instance();
    int new_level = 0;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      if (state.level >= num_steps) {
        return BT::NodeStatus::FAILURE;
      }
      state.level += 1;
      new_level = state.level;

      try {
        auto tf = tf_buffer_->lookupTransform("map", robot_frame, tf2::TimePointZero);
        state.origin_x = tf.transform.translation.x;
        state.origin_y = tf.transform.translation.y;
        state.has_origin = true;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
          node_->get_logger(),
          "ShrinkFootprintOnStartOccupied: TF lookup failed: %s", ex.what());
      }
    }

    const double t = static_cast<double>(new_level) / static_cast<double>(num_steps);
    const double gx = normal_global_x + (min_x - normal_global_x) * t;
    const double gy = normal_global_y + (min_y - normal_global_y) * t;
    const double lx = normal_local_x + (min_x - normal_local_x) * t;
    const double ly = normal_local_y + (min_y - normal_local_y) * t;

    global_pub_->publish(make_rect_polygon(gx, gy));
    local_pub_->publish(make_rect_polygon(lx, ly));

    const char * reason = "LOCAL_FOOTPRINT_OCCUPIED";
    if (start_occupied) {
      reason = "START_OCCUPIED";
    } else if (no_valid_path_near) {
      reason = "NO_VALID_PATH_NEAR_OBSTACLE";
    }

    RCLCPP_WARN(
      node_->get_logger(),
      "%s detected: shrinking footprint to level %d/%d "
      "(global: +/-%.3f x +/-%.3f m, local: +/-%.3f x +/-%.3f m)",
      reason,
      new_level, num_steps, gx, gy, lx, ly);

    return BT::NodeStatus::SUCCESS;
  }

private:
  void ensure_ros_interfaces()
  {
    if (!global_pub_) {
      std::string topic = "/global_costmap/footprint";
      (void)getInput("global_footprint_topic", topic);
      global_pub_ = node_->create_publisher<geometry_msgs::msg::Polygon>(topic, 10);
    }
    if (!local_pub_) {
      std::string topic = "/local_costmap/footprint";
      (void)getInput("local_footprint_topic", topic);
      local_pub_ = node_->create_publisher<geometry_msgs::msg::Polygon>(topic, 10);
    }
    if (!scan_sub_) {
      std::string topic = "/scan";
      (void)getInput("scan_topic", topic);
      scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          latest_scan_ = msg;
        });
    }
    if (!scan_livox_sub_) {
      std::string topic = "/scan_livox";
      (void)getInput("scan_livox_topic", topic);
      scan_livox_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          latest_scan_livox_ = msg;
        });
    }
  }

  bool scan_overlaps_footprint(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan,
    const std::string & robot_frame,
    double half_x, double half_y)
  {
    if (!scan || scan->ranges.empty()) {
      return false;
    }
    const double age_sec = (node_->get_clock()->now() - rclcpp::Time(scan->header.stamp)).seconds();
    if (age_sec > 2.0) {
      return false;
    }

    double tx = 0.0;
    double ty = 0.0;
    double yaw = 0.0;
    if (!scan->header.frame_id.empty() && scan->header.frame_id != robot_frame) {
      try {
        auto tf = tf_buffer_->lookupTransform(robot_frame, scan->header.frame_id, tf2::TimePointZero);
        tx = tf.transform.translation.x;
        ty = tf.transform.translation.y;
        yaw = tf2::getYaw(tf.transform.rotation);
      } catch (const tf2::TransformException &) {
        return false;
      }
    }
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r <= scan->range_min || r >= scan->range_max) {
        continue;
      }
      const double angle = static_cast<double>(scan->angle_min) +
        static_cast<double>(i) * static_cast<double>(scan->angle_increment);
      const double sx = static_cast<double>(r) * std::cos(angle);
      const double sy = static_cast<double>(r) * std::sin(angle);
      const double bx = tx + sx * c - sy * s;
      const double by = ty + sx * s + sy * c;
      if (std::abs(bx) <= half_x && std::abs(by) <= half_y) {
        return true;
      }
    }
    return false;
  }

  bool is_local_footprint_occupied(
    const std::string & robot_frame, double half_x, double half_y)
  {
    sensor_msgs::msg::LaserScan::SharedPtr scan1;
    sensor_msgs::msg::LaserScan::SharedPtr scan2;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan1 = latest_scan_;
      scan2 = latest_scan_livox_;
    }
    return scan_overlaps_footprint(scan1, robot_frame, half_x, half_y) ||
           scan_overlaps_footprint(scan2, robot_frame, half_x, half_y);
  }

  bool scan_within_radius(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan,
    const std::string & robot_frame,
    double radius)
  {
    if (!scan || scan->ranges.empty() || radius <= 0.0) {
      return false;
    }
    const double age_sec = (node_->get_clock()->now() - rclcpp::Time(scan->header.stamp)).seconds();
    if (age_sec > 2.0) {
      return false;
    }

    double tx = 0.0;
    double ty = 0.0;
    double yaw = 0.0;
    if (!scan->header.frame_id.empty() && scan->header.frame_id != robot_frame) {
      try {
        auto tf = tf_buffer_->lookupTransform(robot_frame, scan->header.frame_id, tf2::TimePointZero);
        tx = tf.transform.translation.x;
        ty = tf.transform.translation.y;
        yaw = tf2::getYaw(tf.transform.rotation);
      } catch (const tf2::TransformException &) {
        return false;
      }
    }
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double radius_sq = radius * radius;

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r <= scan->range_min || r >= scan->range_max) {
        continue;
      }
      const double angle = static_cast<double>(scan->angle_min) +
        static_cast<double>(i) * static_cast<double>(scan->angle_increment);
      const double sx = static_cast<double>(r) * std::cos(angle);
      const double sy = static_cast<double>(r) * std::sin(angle);
      const double bx = tx + sx * c - sy * s;
      const double by = ty + sx * s + sy * c;
      if (bx * bx + by * by <= radius_sq) {
        return true;
      }
    }
    return false;
  }

  bool has_obstacle_within_radius(const std::string & robot_frame, double radius)
  {
    sensor_msgs::msg::LaserScan::SharedPtr scan1;
    sensor_msgs::msg::LaserScan::SharedPtr scan2;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan1 = latest_scan_;
      scan2 = latest_scan_livox_;
    }
    return scan_within_radius(scan1, robot_frame, radius) ||
           scan_within_radius(scan2, robot_frame, radius);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr global_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr local_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_livox_sub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_livox_;
};

class RestoreFootprintIfMoved : public BT::SyncActionNode
{
public:
  RestoreFootprintIfMoved(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("restore_distance", 1.0, "Distance [m] to move before restoring normal footprint"),
      BT::InputPort<std::string>(
        "global_footprint_topic", std::string("/global_costmap/footprint"),
        "Global costmap footprint topic"),
      BT::InputPort<std::string>(
        "local_footprint_topic", std::string("/local_costmap/footprint"),
        "Local costmap footprint topic"),
      BT::InputPort<double>("normal_global_x", 0.40, "Normal global footprint half-length X [m]"),
      BT::InputPort<double>("normal_global_y", 0.39, "Normal global footprint half-width Y [m]"),
      BT::InputPort<double>("normal_local_x", 0.25, "Normal local footprint half-length X [m]"),
      BT::InputPort<double>("normal_local_y", 0.29, "Normal local footprint half-width Y [m]"),
      BT::InputPort<std::string>("robot_frame", std::string("base_link"), "Robot base TF frame")
    };
  }

  BT::NodeStatus tick() override
  {
    // Pump node callbacks at 1 Hz so local_costmap overlap is latched before recovery clears it.
    rclcpp::spin_some(node_);

    auto & state = FootprintRecoveryState::instance();
    bool is_shrunk = false;
    bool has_origin = false;
    double origin_x = 0.0;
    double origin_y = 0.0;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      is_shrunk = state.level > 0;
      has_origin = state.has_origin;
      origin_x = state.origin_x;
      origin_y = state.origin_y;
    }

    if (!is_shrunk) {
      return BT::NodeStatus::SUCCESS;
    }

    double restore_distance = 1.0;
    std::string robot_frame = "base_link";
    (void)getInput("restore_distance", restore_distance);
    (void)getInput("robot_frame", robot_frame);

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform("map", robot_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "RestoreFootprintIfMoved: TF lookup failed: %s", ex.what());
      return BT::NodeStatus::SUCCESS;
    }

    if (!has_origin) {
      std::lock_guard<std::mutex> lock(state.mutex);
      state.origin_x = tf.transform.translation.x;
      state.origin_y = tf.transform.translation.y;
      state.has_origin = true;
      return BT::NodeStatus::SUCCESS;
    }

    const double dist = std::hypot(
      tf.transform.translation.x - origin_x,
      tf.transform.translation.y - origin_y);
    if (dist < restore_distance) {
      return BT::NodeStatus::SUCCESS;
    }

    ensure_publishers();

    double normal_global_x = 0.40;
    double normal_global_y = 0.39;
    double normal_local_x = 0.25;
    double normal_local_y = 0.29;
    (void)getInput("normal_global_x", normal_global_x);
    (void)getInput("normal_global_y", normal_global_y);
    (void)getInput("normal_local_x", normal_local_x);
    (void)getInput("normal_local_y", normal_local_y);

    {
      std::lock_guard<std::mutex> lock(state.mutex);
      state.level = 0;
      state.has_origin = false;
    }

    global_pub_->publish(make_rect_polygon(normal_global_x, normal_global_y));
    local_pub_->publish(make_rect_polygon(normal_local_x, normal_local_y));

    RCLCPP_INFO(
      node_->get_logger(),
      "Moved %.2f m (>= %.2f m) from stuck pose: restored footprint to normal "
      "(global: +/-%.2f x +/-%.2f m, local: +/-%.2f x +/-%.2f m)",
      dist, restore_distance, normal_global_x, normal_global_y, normal_local_x, normal_local_y);

    return BT::NodeStatus::SUCCESS;
  }

private:
  void ensure_publishers()
  {
    if (!global_pub_) {
      std::string topic = "/global_costmap/footprint";
      (void)getInput("global_footprint_topic", topic);
      global_pub_ = node_->create_publisher<geometry_msgs::msg::Polygon>(topic, 10);
    }
    if (!local_pub_) {
      std::string topic = "/local_costmap/footprint";
      (void)getInput("local_footprint_topic", topic);
      local_pub_ = node_->create_publisher<geometry_msgs::msg::Polygon>(topic, 10);
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr global_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr local_pub_;
};

}  // namespace cub_behavior_tree

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cub_behavior_tree::FollowModeEnabled>("FollowModeEnabled");
  factory.registerNodeType<cub_behavior_tree::IsInFollowZone>("IsInFollowZone");
  factory.registerNodeType<cub_behavior_tree::AcquireFrontTargetAction>("AcquireFrontTarget");
  factory.registerNodeType<cub_behavior_tree::SetFrontFollowServerState>("SetFrontFollowServerState");
  factory.registerNodeType<cub_behavior_tree::ShrinkFootprintOnStartOccupied>("ShrinkFootprintOnStartOccupied");
  factory.registerNodeType<cub_behavior_tree::RestoreFootprintIfMoved>("RestoreFootprintIfMoved");
}
