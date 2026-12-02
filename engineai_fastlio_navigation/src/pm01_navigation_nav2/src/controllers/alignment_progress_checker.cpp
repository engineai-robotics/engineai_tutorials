// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <nav2_controller/plugins/simple_progress_checker.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "pm01_navigation_nav2/pivot_motion.hpp"
#include "pm01_navigation_nav2/revision_tracking.hpp"

namespace pm01_fastlio_nav {
class AlignmentProgressChecker : public nav2_controller::SimpleProgressChecker {
 public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
                  const std::string & name) override {
    SimpleProgressChecker::initialize(parent, name);
    const auto node = parent.lock();
    session_ = sessionKey();
    status_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/pm01/controller_status", rclcpp::QoS(1),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        if (message->status.size() != 1 || session_.empty()) return;
        const auto & s = message->status.front();
        if (s.name != "pm01/controller" || field(s,"session") != session_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        latest_.reset();
        if ((s.message != "alignment_turn" && s.message != "alignment_brake") ||
            field(s,"command_safe") != "true") return;
        const auto stamp = integer(field(s,"alignment_odom_ns"));
        const auto epoch = integer(field(s,"odom_epoch"));
        const auto goal = field(s,"goal");
        if (stamp < 0 || epoch < 0 || goal.size() != 32) return;
        try {
          latest_ = Sample{stamp, epoch, goal, std::stod(field(s,"alignment_body_yaw")),
            std::stod(field(s,"heading_error")), std::chrono::steady_clock::now()};
        } catch (const std::logic_error &) {
          return;
        }
      });
  }

  bool check(geometry_msgs::msg::PoseStamped & pose) override {
    const bool had_baseline = baseline_pose_set_;
    const auto last_baseline = baseline_time_.nanoseconds();
    const bool within_allowance = SimpleProgressChecker::check(pose);
    if (!had_baseline || baseline_time_.nanoseconds() != last_baseline) progress_.reset();

    std::optional<Sample> sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sample = std::exchange(latest_, std::nullopt);
    }
    const auto now = clock_->now();
    if (now.nanoseconds() < reset_at_) {
      reset();
      return true;
    }
    if (!sample || sample->stamp <= reset_at_ || now.nanoseconds() < sample->stamp ||
        now.nanoseconds() - sample->stamp > 300000000 ||
        std::chrono::steady_clock::now() - sample->received > std::chrono::milliseconds(300))
      return within_allowance;
    if (sample->goal != goal_ || sample->epoch != epoch_) {
      progress_.reset();
      goal_ = sample->goal;
      epoch_ = sample->epoch;
    }
    if (progress_.update(sample->stamp * 1e-9, sample->yaw, sample->error)) {
      // Preserve the motion baseline so small translations still add up.
      baseline_time_ = now;
      return true;
    }
    return within_allowance;
  }

  void reset() override {
    SimpleProgressChecker::reset();
    progress_.reset();
    reset_at_ = clock_->now().nanoseconds();
    std::lock_guard<std::mutex> lock(mutex_);
    latest_.reset();
  }

 private:
  struct Sample {
    int64_t stamp, epoch;
    std::string goal;
    double yaw, error;
    std::chrono::steady_clock::time_point received;
  };
  std::string session_, goal_;
  int64_t reset_at_{-1}, epoch_{-1};
  DirectedTurnProgress progress_;
  std::mutex mutex_;
  std::optional<Sample> latest_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
};
}  // namespace pm01_fastlio_nav

PLUGINLIB_EXPORT_CLASS(pm01_fastlio_nav::AlignmentProgressChecker, nav2_core::ProgressChecker)
