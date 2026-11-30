// TTC（Time-To-Collision）局部规划评分插件
//
// 解决的问题：DWB 的 BaseObstacle 只在"当前时刻已进入膨胀圈"时才惩罚，
// 迎面行人（相对速度 0.3+0.5=0.8 m/s）在 0.75 m 预判距离内才被发现，来不及让行。
//
// 做法：订阅激光，取前向扇区内最近点并估计其接近速度（dr/dt），
// 在每条候选轨迹上计算"最近接近时间"，TTC 越小惩罚越大。
// 这样可以在不放大 costmap inflation（不卡通道）的前提下，
// 把避障影响范围扩展到 TTC × 相对速度（约 1 m 以上）。

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "dwb_core/trajectory_critic.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace dwb_critics
{

class TTCCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("TTCCritic: 无法获取节点句柄");
    }
    const std::string p = dwb_plugin_name_ + "." + name_ + ".";
    nav2_util::declare_parameter_if_not_declared(
      node, p + "ttc_threshold", rclcpp::ParameterValue(1.5));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "obstacle_radius", rclcpp::ParameterValue(0.22));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "robot_radius", rclcpp::ParameterValue(0.30));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "fov", rclcpp::ParameterValue(1.31));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "path_half_width", rclcpp::ParameterValue(0.70));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "max_range", rclcpp::ParameterValue(3.5));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "smoothing", rclcpp::ParameterValue(0.7));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "escape_ratio", rclcpp::ParameterValue(0.75));
    nav2_util::declare_parameter_if_not_declared(
      node, p + "scan_topic", rclcpp::ParameterValue(std::string("/scan")));

    node->get_parameter(p + "ttc_threshold", ttc_threshold_);
    node->get_parameter(p + "obstacle_radius", obstacle_radius_);
    node->get_parameter(p + "robot_radius", robot_radius_);
    node->get_parameter(p + "fov", fov_);
    node->get_parameter(p + "path_half_width", path_half_width_);
    node->get_parameter(p + "max_range", max_range_);
    node->get_parameter(p + "smoothing", smoothing_);
    node->get_parameter(p + "escape_ratio", escape_ratio_);
    node->get_parameter(p + "scan_topic", scan_topic_);

    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TTCCritic::scanCallback, this, std::placeholders::_1));
  }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_speed_ = 0.0;
    has_obstacle_ = false;
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & vel,
    const geometry_msgs::msg::Pose2D &,
    const nav_2d_msgs::msg::Path2D &) override
  {
    pose_ = pose;
    robot_speed_ = std::max(0.0, vel.x);

    std::lock_guard<std::mutex> lock(mutex_);
    has_obstacle_now_ = has_obstacle_;
    if (!has_obstacle_now_) {
      return true;
    }
    // 最近障碍点换算到代价地图系（costmap 全局系 = odom）
    const double ang = pose.theta + obstacle_bearing_;
    obs_x_ = pose.x + obstacle_range_ * std::cos(ang);
    obs_y_ = pose.y + obstacle_range_ * std::sin(ang);
    relative_speed_ = std::max(robot_speed_ + closing_speed_, 0.05);
    clearance_now_ = obstacle_range_ - (obstacle_radius_ + robot_radius_);
    const double ttc_now = clearance_now_ / relative_speed_;
    urgency_ = std::clamp(1.0 - ttc_now / ttc_threshold_, 0.0, 1.0);
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override
  {
    if (!has_obstacle_now_ || traj.poses.empty()) {
      return 0.0;
    }
    const double cs = std::cos(pose_.theta);
    const double sn = std::sin(pose_.theta);
    const double clearance_offset = obstacle_radius_ + robot_radius_;

    double min_clearance = std::numeric_limits<double>::infinity();
    double end_clearance = 0.0;
    for (const auto & p : traj.poses) {
      const double wx = pose_.x + cs * p.x - sn * p.y;
      const double wy = pose_.y + sn * p.x + cs * p.y;
      const double clearance = std::hypot(wx - obs_x_, wy - obs_y_) - clearance_offset;
      if (clearance <= 0.0) {
        return -1.0;  // 轨迹会碰撞，直接判为无效
      }
      min_clearance = std::min(min_clearance, clearance);
      end_clearance = clearance;
    }

    // 1) 相遇时间项：轨迹上最近点的 TTC 越小，惩罚越大
    double score = 0.0;
    if (std::isfinite(min_clearance)) {
      const double ttc = min_clearance / relative_speed_;
      if (ttc < ttc_threshold_) {
        const double ratio = 1.0 - ttc / ttc_threshold_;
        score += ratio * ratio;
      }
    }

    // 2) 逃逸项：按末端间隙变化区分"转身逃开 / 原地不动 / 继续靠近"
    //    gain > 0 表示轨迹末端离障碍更远（正在让开）
    const double gain = std::clamp((end_clearance - clearance_now_) / 0.30, -1.0, 1.0);
    score += escape_ratio_ * urgency_ * (1.0 - gain);
    return score;
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double best = std::numeric_limits<double>::infinity();
    double best_angle = 0.0;
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double r = msg->ranges[i];
      if (!std::isfinite(r) || r < msg->range_min || r > max_range_) {
        continue;
      }
      const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      if (std::abs(a) > fov_) {
        continue;
      }
      // "前向走廊"过滤：只认本条车道内的障碍（横向偏移 <= path_half_width）。
      // 否则 1.65/1.85 m 通道两侧的桌沿/墙会一直落在 ±75° 扇区内，
      // TTC 常年处于触发状态，导致正前方空旷时也被压速。
      if (std::abs(r * std::sin(a)) > path_half_width_) {
        continue;
      }
      if (r < best) {
        best = r;
        best_angle = a;
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time stamp(msg->header.stamp);
    if (has_obstacle_ && std::isfinite(best)) {
      const double dt = (stamp - last_stamp_).seconds();
      if (dt > 1e-3 && dt < 0.5) {
        // 距离缩短为正的接近速度
        const double closing = (obstacle_range_ - best) / dt;
        closing_speed_ = smoothing_ * closing_speed_ +
          (1.0 - smoothing_) * std::max(closing, 0.0);
      }
    }
    obstacle_range_ = best;
    obstacle_bearing_ = best_angle;
    has_obstacle_ = std::isfinite(best);
    last_stamp_ = stamp;
  }

  // 参数
  double ttc_threshold_{1.5};
  double obstacle_radius_{0.22};
  double robot_radius_{0.30};
  double fov_{1.31};
  double path_half_width_{0.70};
  double max_range_{3.5};
  double smoothing_{0.7};
  double escape_ratio_{0.75};
  std::string scan_topic_{"/scan"};

  // 激光状态（scan 回调写，prepare 读）
  std::mutex mutex_;
  bool has_obstacle_{false};
  double obstacle_range_{std::numeric_limits<double>::infinity()};
  double obstacle_bearing_{0.0};
  double closing_speed_{0.0};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};

  // 每周期快照
  geometry_msgs::msg::Pose2D pose_;
  bool has_obstacle_now_{false};
  double obs_x_{0.0};
  double obs_y_{0.0};
  double robot_speed_{0.0};
  double relative_speed_{0.05};
  double clearance_now_{0.0};
  double urgency_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace dwb_critics

PLUGINLIB_EXPORT_CLASS(dwb_critics::TTCCritic, dwb_core::TrajectoryCritic)
