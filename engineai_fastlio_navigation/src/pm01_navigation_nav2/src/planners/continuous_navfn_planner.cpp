// SPDX-License-Identifier: Apache-2.0
#include "pm01_navigation_nav2/revision_static_layer.hpp"
#include "pm01_navigation_nav2/revision_tracking.hpp"
#include <algorithm>
#include <chrono>
#include <deque>
#include <cmath>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <limits>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_navfn_planner/navfn_planner.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace pm01_fastlio_nav {
using Pose = geometry_msgs::msg::PoseStamped;
using Point = geometry_msgs::msg::Point;
using Path = nav_msgs::msg::Path;

// A periodic plan update should not interrupt a safe route to the same goal.
class ContinuousNavfnPlanner : public nav2_navfn_planner::NavfnPlanner {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
      std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    NavfnPlanner::configure(parent, name, tf, costmap);
    costmap_ros_ = std::move(costmap);
    tf_buffer_ = std::move(tf);
    const auto node = parent.lock();
    plan_proof_ = node->create_publisher<std_msgs::msg::Header>("/pm01/validated_plan", 16);
    plan_proof_->on_activate();
    planning_gap_ = node->create_publisher<std_msgs::msg::Header>("/pm01/planning_gap", 1);
    planning_gap_->on_activate();
    localization_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/pm01/localization_status", rclcpp::SensorDataQoS(), [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        if (msg->status.size() != 1) return;
        const auto & s = msg->status.front();
        if (field(s,"session_id") != "\"" + sessionKey() + "\"") return;
        slam_mode_=field(s,"mode")=="\"slam\"";
        std::lock_guard<std::mutex> guard(alignment_mutex_);
        try {
          Alignment a{integer(field(s,"active_map_token")),integer(field(s,"alignment_tf_ns")),
            std::stod(field(s,"active_alignment_x")),std::stod(field(s,"active_alignment_y")),
            std::stod(field(s,"active_alignment_yaw"))};
          if (a.token<0 || a.stamp<0) return;
          if (!alignments_.empty() && alignments_.back().token!=a.token) alignments_.clear();
          if (!alignments_.empty() && a.stamp==alignments_.back().stamp) alignments_.pop_back();
          alignments_.push_back(a);
          if (alignments_.size()>12) alignments_.pop_front();
        } catch (...) { alignments_.clear(); }
      });
  }

  void deactivate() override {
    cached_ = Path{};
    NavfnPlanner::deactivate();
  }

  void cleanup() override {
    cached_ = Path{};
    localization_.reset();
    plan_proof_.reset();
    planning_gap_.reset(); last_issued_ns_=-1;
    costmap_ros_.reset();
    NavfnPlanner::cleanup();
  }

  Path createPlan(const Pose & start, const Pose & goal) override {
    auto * grid = costmap_ros_->getCostmap();
    const auto initial = committedToken();
    if (initial != cached_token_) { cached_ = Path{}; cached_token_ = initial; }
    Path path;
    try {
      path=plan(start,goal);
    } catch (const std::exception &) {
      reportGap(goal);
      throw;
    }
    if (path.poses.empty()) {reportGap(goal);return path;}
    // Every returned path has a distinct identity, including a retained route.
    last_plan_ns_=std::max(clock_->now().nanoseconds(),last_plan_ns_+1);
    path.header.stamp=rclcpp::Time(last_plan_ns_);
    for (auto & p : path.poses) p.header.stamp=path.header.stamp;
    last_issued_ns_=last_plan_ns_;
    issued_goal_=goal;
    if (!slam_mode_.load()) return path;
    // Navfn copies its working costs. Only the final footprint check and revision
    // read need to be atomic with respect to the layered costmap update.
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*grid->getMutex());
    const auto token = committedToken();
    std::string reason;
    if (token<0 || initial!=token) reason="grid_changed";
    else if (!alignmentApplied(token)) reason="waiting_for_grid_transform";
    else if (!costmap_ros_->isCurrent()) reason="global_observation_stale";
    else if (!clearPath(start,path)) reason="planned_cells_not_traversable";
    if (reason!=last_validation_reason_) {
      RCLCPP_INFO(logger_, "Path validation on grid %ld: %s", static_cast<long>(token),
        reason.empty()?"valid":reason.c_str());
      last_validation_reason_=reason;
    }
    if (reason.empty()) {
      std_msgs::msg::Header proof;
      proof.stamp=path.header.stamp;
      proof.frame_id = sessionKey() + "/" + std::to_string(token);
      plan_proof_->publish(proof);
    }
    return path;
  }

 private:
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr planning_gap_;
  Pose issued_goal_;
  int64_t last_issued_ns_{-1};
  void reportGap(const Pose& goal) {
    if (last_issued_ns_<0 || goal.header.frame_id!=issued_goal_.header.frame_id || goal.pose!=issued_goal_.pose) return;
    std_msgs::msg::Header gap;
    gap.frame_id=sessionKey();gap.stamp=rclcpp::Time(last_issued_ns_);
    planning_gap_->publish(gap);
  }

  int64_t committedToken() const {
    for (const auto & layer : *costmap_ros_->getLayeredCostmap()->getPlugins())
      if (auto tagged=std::dynamic_pointer_cast<RevisionStaticLayer>(layer)) return tagged->appliedToken();
    return -1;
  }
  bool clearPath(const Pose & start, const Path & path) const {
    const auto *previous = &start.pose.position;
    for (const auto & p : path.poses) {
      if (!clearSegment(*previous,p.pose.position,false)) return false;
      previous=&p.pose.position;
    }
    return true;
  }
  bool alignmentApplied(int64_t token) const {
    std::lock_guard<std::mutex> guard(alignment_mutex_);
    // TF and the status arrive on different DDS topics. Look for a broadcast
    // actually in this buffer at its exact timestamp, from this map revision.
    for (auto it=alignments_.rbegin(); it!=alignments_.rend(); ++it) {
      if (it->token!=token) continue;
      try {
        const auto t=tf_buffer_->lookupTransform(global_frame_,"odom",
          tf2::TimePoint(std::chrono::nanoseconds(it->stamp))).transform;
        if (std::hypot(t.translation.x-it->x,t.translation.y-it->y)<=1e-5 &&
            std::abs(std::remainder(tf2::getYaw(t.rotation)-it->yaw,2*std::acos(-1.)))<=1e-5) return true;
      } catch (const tf2::TransformException &) {}
    }
    return false;
  }
  int64_t last_plan_ns_ = -1;
  Path plan(const Pose & start, const Pose & goal) {
    const auto age = std::chrono::steady_clock::now() - planned_at_;
    const bool same_goal = goal.header.frame_id == goal_.header.frame_id &&
      goal.pose == goal_.pose && start.header.frame_id == global_frame_;
    Path remaining;
    if (!cached_.poses.empty() && same_goal && age <= std::chrono::seconds(3)) {
      remaining = traversableRemainder(start);
      if (!remaining.poses.empty() && age < std::chrono::seconds(2)) return remaining;
    }
    // A failed retry, including one after the BT clears its costmap, must not
    // revive a path that failed the cost check on this cycle.
    if (remaining.poses.empty()) cached_ = Path{};

    auto fresh = NavfnPlanner::createPlan(start, goal);
    if (!fresh.poses.empty()) {
      cached_ = fresh;
      goal_ = goal;
      planned_at_ = std::chrono::steady_clock::now();
      return fresh;
    }
    // Planning released the costmap lock. Check the current map again, even
    // if the same path passed just before makePlan.
    if (!remaining.poses.empty() &&
        std::chrono::steady_clock::now() - planned_at_ <= std::chrono::seconds(3)) {
      remaining = traversableRemainder(start);
      if (!remaining.poses.empty()) return remaining;
    }
    cached_ = Path{};
    return fresh;
  }

 private:
  Path traversableRemainder(const Pose & start) {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    // With a noncircular footprint, defer to the configured planner.
    if (!costmap_ros_->getUseRadius() || !costmap_ros_->isCurrent()) return Path{};
    const auto & poses = cached_.poses;
    const auto & robot = start.pose.position;
    std::size_t closest = 0;
    double distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < poses.size(); ++i) {
      const auto & p = poses[i].pose.position;
      const auto d = std::hypot(p.x - robot.x, p.y - robot.y);
      if (d < distance) { closest = i; distance = d; }
    }
    if (distance > costmap_ros_->getLayeredCostmap()->getInscribedRadius()) return Path{};
    const Point * previous = &robot;
    for (std::size_t i = closest; i < poses.size(); ++i) {
      const auto & p = poses[i].pose.position;
      if (!clearSegment(*previous, p)) return Path{};
      previous = &p;
    }
    Path path;
    path.header = cached_.header;
    path.header.stamp = clock_->now();
    if (distance > costmap_->getResolution() * 0.5) path.poses.push_back(start);
    path.poses.insert(path.poses.end(), poses.begin() + closest, poses.end());
    // These poses describe the route on the map we just checked.
    for (auto & pose : path.poses) pose.header = path.header;
    return path;
  }

  bool clearSegment(const Point & a, const Point & b, bool reusing_old_path=true) const {
    unsigned int x, y, end_x, end_y;
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
        !costmap_->worldToMap(a.x, a.y, x, y) || !costmap_->worldToMap(b.x, b.y, end_x, end_y))
      return false;
    const auto clear = [this](unsigned int col, unsigned int row) {
      return costmap_->getCost(col, row) < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };
    if (!clear(x, y)) return false;
    const double dx = b.x - a.x, dy = b.y - a.y;
    // Inflation covers known obstacles, but may leave unknown cells and the
    // outside of the grid uninflated. Check the whole swept circular footprint.
    // A newly generated path already passed Navfn on the inflated map. Recheck
    // its traversed cells under the update lock. Reusing an old path additionally
    // requires the whole swept footprint; the controller checks its local braking area.
    if (reusing_old_path) {
      const double radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
      if (!std::isfinite(radius) || radius <= 0.) return false;
      unsigned int left, bottom, right, top;
      if (!costmap_->worldToMap(std::min(a.x, b.x)-radius, std::min(a.y, b.y)-radius, left, bottom) ||
          !costmap_->worldToMap(std::max(a.x, b.x)+radius, std::max(a.y, b.y)+radius, right, top))
        return false;
      const double square = dx*dx + dy*dy;
      const double margin = radius + std::sqrt(0.5) * costmap_->getResolution();
      for (unsigned int row = bottom; row <= top; ++row) {
        for (unsigned int col = left; col <= right; ++col) {
          if (costmap_->getCost(col, row) < nav2_costmap_2d::LETHAL_OBSTACLE) continue;
          double cx, cy;
          costmap_->mapToWorld(col, row, cx, cy);
          const double along = square > 0. ?
            std::clamp(((cx-a.x)*dx + (cy-a.y)*dy)/square, 0., 1.) : 0.;
          if (std::hypot(cx-a.x-along*dx, cy-a.y-along*dy) <= margin) return false;
        }
      }
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(
      2 * std::hypot(dx, dy) / costmap_->getResolution())));
    for (int i = 1; i <= steps; ++i) {
      unsigned int nx = end_x, ny = end_y;
      const double fraction = static_cast<double>(i) / steps;
      if (i < steps && !costmap_->worldToMap(a.x + dx*fraction, a.y + dy*fraction, nx, ny)) return false;
      if ((nx != x || ny != y) && !clear(nx, ny)) return false;
      // A diagonal step can cross either adjacent cell before its endpoint.
      if (nx != x && ny != y && (!clear(nx, y) || !clear(x, ny))) return false;
      x = nx; y = ny;
    }
    return true;
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::chrono::steady_clock::time_point planned_at_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr plan_proof_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr localization_;
  std::atomic_bool slam_mode_{false};
  mutable std::mutex alignment_mutex_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  struct Alignment { int64_t token,stamp; double x,y,yaw; };
  std::deque<Alignment> alignments_;
  std::string last_validation_reason_;
  int64_t cached_token_{-1};
  Path cached_;
  Pose goal_;
};
}  // namespace pm01_fastlio_nav
PLUGINLIB_EXPORT_CLASS(pm01_fastlio_nav::ContinuousNavfnPlanner, nav2_core::GlobalPlanner)
