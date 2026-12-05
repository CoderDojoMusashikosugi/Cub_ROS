// 行列区間を走るノード。
//
// QueueFollowアクションで点列(map座標)を受け取り、点をつないだ折れ線を行列区間として
//   1. 折れ線に沿ってpure pursuitで走る(急な角ではその場で旋回する)
//   2. 折れ線を中心とした幅 2*lane_half_width の通路の中で、一番近い前方の点(=前のロボット)との距離を見て
//      近ければ止まり、空いた状態が resume_delay 秒続いたら再発進する
//   3. 最後の点に着いたら止まってアクション完了
// を行う。通路は地図に固定しているので、機体が旋回しても通路の外の壁は無視される。
// 通路は各頂点・終点で丸く切っているので、角の先(元の向きの延長上)にある壁なども拾わない。
//
// 出力はNav2のcontroller_serverと同じ cmd_vel_nav なので、velocity_smoother と collision_monitor を通る。
// 行列走行中はwaypoint_navigatorがNav2のゴールをキャンセルしているので、出力がぶつかることはない。

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cub_behavior_tree/action/queue_follow.hpp"
#include "cub_behavior_tree/queue_path.hpp"

using QueueFollow = cub_behavior_tree::action::QueueFollow;
using QueuePath = cub_behavior_tree::QueuePath;
using GoalHandle = rclcpp_action::ServerGoalHandle<QueueFollow>;
using namespace std::chrono_literals;

class QueueFollower : public rclcpp::Node
{
public:
  QueueFollower()
  : Node("queue_follower")
  {
    // 通路の半幅[m]。折れ線からこれ以上横にある点は無視する
    lane_half_width_ = declare_parameter("lane_half_width", 0.4);
    // base_linkから機体前端までの距離[m]
    robot_front_offset_ = declare_parameter("robot_front_offset", 0.2);
    // 前方を見る距離[m]
    detect_range_ = declare_parameter("detect_range", 5.0);
    // 前の物体との空き距離がこれ以下なら止まる[m]
    stop_gap_ = declare_parameter("stop_gap", 0.6);
    // 止まっている時、空き距離がこれ以上になったら再発進する[m]
    resume_gap_ = declare_parameter("resume_gap", 1.0);
    // 停止中、前が空いた状態(検出なし、または空き距離 resume_gap 以上)がこれ[s]続いたら再発進する。
    // 前の物体を一瞬見失っただけで発進し、少しずつ詰めてしまうのを防ぐため
    resume_delay_ = declare_parameter("resume_delay", 1.0);
    // 折れ線に沿った空き距離がこれ以下の物体は、機体からの直線距離も見て近い方を空き距離とする[m]。
    // 角を曲がった先の物体は、折れ線に沿った距離より実際の距離の方が近いため。
    // 大きくしすぎると、蛇行した行列で隣の列にいる人にも反応して減速する。
    corner_gap_range_ = declare_parameter("corner_gap_range", 2.0);
    // 速度[m/s]
    max_speed_ = declare_parameter("max_speed", 0.5);
    min_speed_ = declare_parameter("min_speed", 0.1);
    // 前の物体・終点に近づいたときの減速の強さ (速度 = gain * 残り距離)
    slowdown_gain_ = declare_parameter("slowdown_gain", 0.5);
    // pure pursuitの先読み距離[m]
    lookahead_distance_ = declare_parameter("lookahead_distance", 1.0);
    max_angular_speed_ = declare_parameter("max_angular_speed", 0.6);
    // 先読み点の方向が機体の正面からこれ[rad]以上ずれていたら、前進せずその場で旋回する
    rotate_in_place_angle_ = declare_parameter("rotate_in_place_angle", 1.0);
    // 終点までの残りがこれ以下になったら到着[m]
    goal_tolerance_ = declare_parameter("goal_tolerance", 0.15);
    auto scan_topics = declare_parameter(
      "scan_topics", std::vector<std::string>{"/scan", "/scan_livox"});

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav", 10);

    // scanは各トピックの最新1つだけ保持する
    scans_.resize(scan_topics.size());
    scan_times_.resize(scan_topics.size());
    for (size_t i = 0; i < scan_topics.size(); ++i) {
      scan_subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topics[i], rclcpp::SensorDataQoS(),
        [this, i](sensor_msgs::msg::LaserScan::SharedPtr msg) {
          scans_[i] = msg;
          scan_times_[i] = now();
        }));
    }

    action_server_ = rclcpp_action::create_server<QueueFollow>(
      this, "queue_follow",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const QueueFollow::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> goal_handle) {on_new_goal(goal_handle);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(kControlPeriod), [this]() {control_loop();});
  }

private:
  static constexpr double kControlPeriod = 0.05;  // 20Hz

  void on_new_goal(std::shared_ptr<GoalHandle> goal_handle)
  {
    if (goal_) {
      finish(false, "preempted by a new goal");
    }
    std::vector<QueuePath::Point> points;
    for (const auto & p : goal_handle->get_goal()->path) {
      points.push_back(QueuePath::Point{p.x, p.y});
    }
    path_ = QueuePath(points);
    segment_ = 0;
    has_detect_s_ = false;
    goal_ = goal_handle;
    waiting_ = false;
    clear_since_.reset();
    RCLCPP_INFO(
      get_logger(), "Queue follow started: %zu points, %.1f m", points.size(),
      path_.valid() ? path_.length() : 0.0);
  }

  void control_loop()
  {
    if (!goal_) {
      return;
    }
    if (goal_->is_canceling()) {
      stop();
      auto result = std::make_shared<QueueFollow::Result>();
      result->message = "canceled";
      goal_->canceled(result);
      goal_.reset();
      return;
    }
    if (!path_.valid() || path_.length() < 0.1) {
      finish(false, "the queue path is too short (needs 2 or more distinct points)");
      return;
    }

    // ロボットの位置
    geometry_msgs::msg::TransformStamped robot_tf;
    try {
      robot_tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "TF error: %s", e.what());
      stop();
      clear_since_.reset();  // 前が見えていない間は「空いていた」時間に数えない
      return;
    }
    const double rx = robot_tf.transform.translation.x;
    const double ry = robot_tf.transform.translation.y;
    const double ryaw = tf2::getYaw(robot_tf.transform.rotation);

    // 折れ線上のロボットの位置 s (始点からの道のり)
    const double s_robot = path_.locate(rx, ry, segment_, lookahead_distance_ + 0.5);
    const double remaining = path_.length() - s_robot;
    if (remaining <= goal_tolerance_) {
      finish(true, "reached the end of the queue");
      return;
    }

    // 前の物体を探すときの基準位置。角の内側を通ると、近い区間が切り替わったところで s_robot が前に飛ぶ。
    // 飛んだ分の物体を「機体より後ろ」と見なして見落とさないよう、増え方を最大速度の2倍までに抑える
    if (!has_detect_s_) {
      detect_s_ = s_robot;
      has_detect_s_ = true;
    } else {
      detect_s_ = std::min(s_robot, detect_s_ + 2.0 * max_speed_ * kControlPeriod);
    }

    // 前の物体までの空き距離 (無ければ負)
    const double gap = find_front_gap(rx, ry, detect_s_ + robot_front_offset_);

    // 停止・再発進の判定 (停止と再発進で閾値を変えて、チラつかないようにしている)
    // 再発進は、前が空いた状態が resume_delay 続いたときだけ。途中で一度でも前の物体が近くに見えたら数え直す
    if (!waiting_) {
      if (gap >= 0.0 && gap <= stop_gap_) {
        waiting_ = true;
        clear_since_.reset();
        RCLCPP_INFO(get_logger(), "Waiting: gap %.2f m", gap);
      }
    } else if (gap >= 0.0 && gap < resume_gap_) {
      clear_since_.reset();
    } else {
      const rclcpp::Time t = now();
      if (!clear_since_) {
        clear_since_ = t;
      }
      if ((t - *clear_since_).seconds() >= resume_delay_) {
        waiting_ = false;
        clear_since_.reset();
        RCLCPP_INFO(get_logger(), "Resume: gap %.2f m (-1: nothing ahead)", gap);
      }
    }

    double v = 0.0;
    double w = 0.0;
    if (!waiting_) {
      // 速度: 前の物体・終点に近づくほど遅くする
      v = std::min(max_speed_, slowdown_gain_ * remaining);
      if (gap >= 0.0) {
        v = std::min(v, slowdown_gain_ * (gap - stop_gap_));
      }
      v = std::max(v, min_speed_);

      // 旋回: pure pursuit。折れ線上で lookahead_distance 先の点を目指す
      const auto target = path_.point_at(s_robot + lookahead_distance_);
      // 目標点をロボット座標に変換
      const double dx = target.x - rx;
      const double dy = target.y - ry;
      const double local_x = std::cos(ryaw) * dx + std::sin(ryaw) * dy;
      const double local_y = -std::sin(ryaw) * dx + std::cos(ryaw) * dy;
      const double alpha = std::atan2(local_y, local_x);
      if (std::fabs(alpha) > rotate_in_place_angle_) {
        // 目標点が横・後ろにある(急な角など): 前進せずその場で旋回する
        v = 0.0;
        w = std::copysign(max_angular_speed_, alpha);
      } else {
        const double curvature = 2.0 * local_y / std::max(local_x * local_x + local_y * local_y, 1e-6);
        w = v * curvature;
        if (std::fabs(w) > max_angular_speed_) {
          // 旋回が追いつかないときは、曲がり具合を保つように速度を落とす
          v = max_angular_speed_ / std::fabs(curvature);
          w = std::copysign(max_angular_speed_, curvature);
        }
      }
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = v;
    cmd.angular.z = w;
    cmd_pub_->publish(cmd);

    auto feedback = std::make_shared<QueueFollow::Feedback>();
    feedback->distance_to_end = remaining;
    feedback->gap = gap;
    feedback->waiting = waiting_;
    goal_->publish_feedback(feedback);
  }

  // 通路の中にあるscan点のうち、一番近い前方の点までの空き距離(機体前端から)を返す。
  // 前方とは、折れ線に沿った位置が s_front より先のこと。見つからなければ -1。
  // 改良案: ノイズ対策で「n点以上まとまっているもの」だけを物体とみなす、など。
  double find_front_gap(double rx, double ry, double s_front)
  {
    double min_gap = -1.0;

    for (size_t k = 0; k < scans_.size(); ++k) {
      const auto & scan = scans_[k];
      // 0.5秒以上届いていないscanは使わない
      if (!scan || (now() - scan_times_[k]).seconds() > 0.5) {
        continue;
      }
      geometry_msgs::msg::TransformStamped scan_tf;
      try {
        scan_tf = tf_buffer_->lookupTransform("map", scan->header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        continue;
      }
      tf2::Transform scan_to_map;
      tf2::fromMsg(scan_tf.transform, scan_to_map);

      for (size_t i = 0; i < scan->ranges.size(); ++i) {
        const double r = scan->ranges[i];
        if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
          continue;
        }
        // scan点をmap座標へ
        const double angle = scan->angle_min + i * scan->angle_increment;
        const tf2::Vector3 p = scan_to_map * tf2::Vector3(r * std::cos(angle), r * std::sin(angle), 0.0);

        // 通路の中で、折れ線に沿って s_front から detect_range 以内にある点だけを見る
        double s = 0.0;
        if (!path_.lane_position(p.x(), p.y(), lane_half_width_, s_front, s_front + detect_range_, s)) {
          continue;
        }
        double gap = s - s_front;
        // 角を曲がった先の物体は、折れ線に沿った距離より実際の距離の方が近い
        if (gap <= corner_gap_range_) {
          gap = std::min(gap, std::max(0.0, std::hypot(p.x() - rx, p.y() - ry) - robot_front_offset_));
        }
        if (min_gap < 0.0 || gap < min_gap) {
          min_gap = gap;
        }
      }
    }
    return min_gap;
  }

  void finish(bool success, const std::string & message)
  {
    stop();
    auto result = std::make_shared<QueueFollow::Result>();
    result->success = success;
    result->message = message;
    if (success) {
      goal_->succeed(result);
    } else {
      goal_->abort(result);
    }
    goal_.reset();
    RCLCPP_INFO(get_logger(), "Queue follow finished: %s", message.c_str());
  }

  void stop()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

  double lane_half_width_, robot_front_offset_, detect_range_;
  double stop_gap_, resume_gap_, resume_delay_, corner_gap_range_;
  double max_speed_, min_speed_, slowdown_gain_;
  double lookahead_distance_, max_angular_speed_, rotate_in_place_angle_, goal_tolerance_;

  std::shared_ptr<GoalHandle> goal_;  // 実行中のゴール (なければnull)
  QueuePath path_;                    // 実行中のゴールの折れ線
  size_t segment_{0};                 // ロボットが今いる折れ線の区間
  double detect_s_{0.0};              // 前の物体を探すときの基準位置(折れ線上の道のり)
  bool has_detect_s_{false};
  bool waiting_{false};               // 前の物体待ちで停止中
  std::optional<rclcpp::Time> clear_since_;  // 停止中、前が空いた状態が始まった時刻 (空いていなければ空)

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> scan_subs_;
  std::vector<sensor_msgs::msg::LaserScan::SharedPtr> scans_;
  std::vector<rclcpp::Time> scan_times_;  // 各scanの受信時刻
  rclcpp_action::Server<QueueFollow>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QueueFollower>());
  rclcpp::shutdown();
  return 0;
}
