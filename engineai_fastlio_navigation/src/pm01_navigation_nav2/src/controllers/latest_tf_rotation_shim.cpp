// SPDX-License-Identifier: Apache-2.0
// Adapt the Nav2 rotation shim's sampling time to the asynchronous LIO TF tree.
#include <cmath>
#include "pm01_navigation_nav2/local_route_control.hpp"
#include <algorithm>
#include <optional>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include "pm01_navigation_nav2/revision_tracking.hpp"
#include <stdexcept>
#include <action_msgs/msg/goal_status_array.hpp>
#include <nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "pm01_navigation_nav2/quiet_window.hpp"
#include "pm01_navigation_nav2/pivot_motion.hpp"
#include "pm01_navigation_nav2/walking_command_limits.hpp"

namespace pm01_fastlio_nav {
class LatestTfRotationShimController
    : public nav2_rotation_shim_controller::RotationShimController {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
      std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    RotationShimController::configure(parent, name, tf, costmap);
    if (rotate_to_goal_heading_)
      throw std::invalid_argument("Use the primary settling controller for goal heading");
    const auto node = parent.lock();
    node->get_parameter_or(name + ".stopping_projection_time", stopping_time_, .85);
    double decel_x, decel_y;
    node->get_parameter_or(name + ".decel_lim_x", decel_x, -2.5);
    node->get_parameter_or(name + ".decel_lim_y", decel_y, -1.);
    braking_accel_ = std::max(.001, std::min(std::abs(decel_x),std::abs(decel_y)));
    min_rate_param_ = name + ".min_in_place_angular_vel";
    max_rate_param_ = name + ".rotate_to_heading_angular_vel";
    if (!node->has_parameter(min_rate_param_))
      node->declare_parameter(min_rate_param_, std::min(0.56, rotate_to_heading_angular_vel_));
    if (!validRates(node->get_parameter(min_rate_param_).as_double(), rotate_to_heading_angular_vel_))
      throw std::invalid_argument("In-place turn rates require 0 <= minimum <= maximum");
    controller_status_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/pm01/controller_status", 1);
    delivered_velocity_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(1).best_effort(), [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        delivered_pivot_rate_ = active_goal_ && msg->linear.x==0. && msg->linear.y==0. ?
          msg->angular.z : 0.;
        delivered_pivot_time_ = std::chrono::steady_clock::now();
      });
    odometry_ = node->create_subscription<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const double stamp=rclcpp::Time(msg->header.stamp).seconds();
        if (!std::isfinite(msg->twist.twist.angular.z) || stamp==newest_odom_) return;
        const auto previous_epoch=odom_epoch_;
        if (stamp < newest_odom_) handoff_.reset();
        const auto& p=msg->pose.pose.position;
        double yaw=tf2::getYaw(msg->pose.pose.orientation);
        if (!std::isfinite(p.x+p.y+yaw)) {odometry_history_.clear();newest_odom_=-1; ++odom_epoch_;return;}
        if (newest_odom_>0 && (stamp<newest_odom_ || std::hypot(p.x-odom_x_,p.y-odom_y_)>.20+1.2*(stamp-newest_odom_) ||
              std::abs(std::remainder(yaw-odom_yaw_,2*M_PI))>.25+2*(stamp-newest_odom_))) ++odom_epoch_;
        odom_x_=p.x;odom_y_=p.y;odom_yaw_=yaw;
        newest_odom_=stamp;
        if (previous_epoch!=odom_epoch_) odometry_history_.clear();
        odometry_history_.push_front({stamp,msg->twist.twist.angular.z,p.x,p.y,yaw,
          rclcpp::Time(msg->header.stamp).nanoseconds(),msg->header.frame_id=="odom",std::chrono::steady_clock::now()});
        if (odometry_history_.size()>8) odometry_history_.pop_back();
      });
    plan_proofs_ = node->create_subscription<std_msgs::msg::Header>("/pm01/validated_plan", 16,
      [this](std_msgs::msg::Header::ConstSharedPtr p) {
        const std::string prefix = sessionKey()+"/";
        if (p->frame_id.compare(0,prefix.size(),prefix) != 0) return;
        std::lock_guard<std::mutex> lock(mutex_);
        proofs_[rclcpp::Time(p->stamp).nanoseconds()] = integer(p->frame_id.substr(prefix.size()));
        while (proofs_.size() > 128) proofs_.erase(proofs_.begin());
      });
    localization_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/pm01/localization_status", rclcpp::SensorDataQoS(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) { observeAlignment(*msg); });
    local_authority_ = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/pm01/navigation_readiness", rclcpp::QoS(1).transient_local(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        if (msg->status.size()!=1) return;
        const auto& s=msg->status.front();
        std::lock_guard<std::mutex> lock(mutex_);
        const bool owner=field(s,"session")==sessionKey() && active_goal_ &&
          field(s,"continued_goal")==goalKey(*active_goal_);
        local_request_=owner ? integer(field(s,"local_segment")) : -1;
      });
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    for (const auto * topic : {"navigate_to_pose/_action/status", "navigate_through_poses/_action/status"}) {
      goal_subscriptions_.push_back(parent.lock()->create_subscription<Statuses>(topic, qos,
        [this](Statuses::ConstSharedPtr status) { observeGoals(*status); }));
    }
  }

  void activate() override {
    const auto node = node_.lock();
    if (!validRates(node->get_parameter(min_rate_param_).as_double(),
                    node->get_parameter(max_rate_param_).as_double()))
      throw std::invalid_argument("In-place turn rates require 0 <= minimum <= maximum");
    RotationShimController::activate();
    controller_status_->on_activate();
    // Register after the upstream updater, so invalid pairs are rejected before
    // it consumes a changed maximum. Read both proposed values for atomic sets.
    validate_rates_ = node->add_on_set_parameters_callback([this](const auto & changes) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      const auto node = node_.lock();
      auto minimum = node->get_parameter(min_rate_param_).as_double();
      auto maximum = node->get_parameter(max_rate_param_).as_double();
      for (const auto & p : changes) {
        if (p.get_name() != min_rate_param_ && p.get_name() != max_rate_param_) continue;
        if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          break;
        }
        if (p.get_name() == min_rate_param_) minimum = p.as_double();
        else maximum = p.as_double();
      }
      result.successful = result.successful && validRates(minimum, maximum);
      if (!result.successful) result.reason = "In-place turn rates require 0 <= minimum <= maximum";
      return result;
    });
  }

  void deactivate() override {
    validate_rates_.reset();
    controller_status_->on_deactivate();
    RotationShimController::deactivate();
    std::lock_guard<std::mutex> lock(mutex_);
    handoff_.reset();
    pivot_sway_.reset();
    after_pure_turn_ = false;
    path_updated_ = true;
    in_rotation_ = false;
  }

  void setPlan(const nav_msgs::msg::Path & path) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pinned_) {
      queued_plan_ = path;
      return;
    }
    installPlan(path);
  }

  void installPlan(const nav_msgs::msg::Path & path) {
    ++plan_sequence_; ++route_id_;
    bool align = path_updated_ || current_path_.poses.empty();
    if (!active_goal_ && !current_path_.poses.empty() && !path.poses.empty()) {
      const auto & a = current_path_.poses.back().pose;
      const auto & b = path.poses.back().pose;
      const bool new_goal = current_path_.header.frame_id != path.header.frame_id ||
        std::hypot(a.position.x-b.position.x, a.position.y-b.position.y) > 1e-4 ||
        std::abs(angles::shortest_angular_distance(tf2::getYaw(a.orientation), tf2::getYaw(b.orientation))) > 1e-4;
      if (new_goal) { handoff_.reset(); in_rotation_ = after_pure_turn_ = false; align = true; }
    }
    steering_path_.reset();
    RotationShimController::setPlan(path);
    path_updated_ = align;
  }

  void cleanup() override {
    goal_subscriptions_.clear();
    local_authority_.reset(); local_.reset(); local_request_=-1;
    delivered_velocity_.reset(); odometry_.reset(); plan_proofs_.reset(); localization_.reset(); controller_status_.reset();
    pinned_ = false; pending_loop_ = false; primary_plan_dirty_ = false; queued_plan_.reset(); proofs_.clear(); active_token_ = -1;
    active_goal_.reset();
    stationary_pose_.reset();
    pivot_sway_.reset();
    handoff_.reset();
    current_path_.poses.clear();
    RotationShimController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped & pose,
      const geometry_msgs::msg::Twist & velocity,
      nav2_core::GoalChecker * checker) override {
    uint64_t sequence;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pinned_ && !pending_loop_ && queued_plan_ && active_token_ >= 0 &&
          proofFor(*queued_plan_) == active_token_) {
        pinned_ = false;
        primary_plan_dirty_ = false;
        installPlan(*queued_plan_);
        queued_plan_.reset();
      } else if (pinned_ && primary_plan_dirty_) {
        // DWB owns mutable critics and a path vector. Only the control thread
        // installs a path in DWB, never the asynchronous localization callback.
        primary_controller_->setPlan(current_path_);
        primary_plan_dirty_ = false;
      }
      sequence = plan_sequence_;
      phase_ = "path_tracking";
      command_safe_=false;
      sway_filtered_=false;
      observed_error_ = alignment_target_ = std::numeric_limits<double>::quiet_NaN();
    }
    try {
      int64_t stamp;
      auto grid=LocalRouteControl::snapshot(*costmap_ros_,stamp);
      grid.occupied_by_robot={pose.pose.position.x,pose.pose.position.y};
      const auto transform=tf_->lookupTransform("odom","map",tf2::TimePointZero).transform;
      bool valid=false, bounded_sway=false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now=node_.lock()->now();
        if (seen_odom_epoch_!=odom_epoch_) {local_.reset();pivot_sway_.reset();seen_odom_epoch_=odom_epoch_;}
        odom_stamp_=-1.;
        alignment_odom_ns_=-1;
        for (const auto& sample:odometry_history_) {
          if (sample.stamp > now.seconds()) continue;
          odom_stamp_=sample.stamp; odom_yaw_rate_=sample.rate; odom_received_=sample.received;
          valid=now.seconds()-sample.stamp<=.3 &&
            std::chrono::steady_clock::now()-sample.received<std::chrono::milliseconds(300);
          if (valid && sample.in_odom_frame && active_goal_) {
            alignment_odom_ns_=sample.ns;
            alignment_body_yaw_=sample.heading;
            bounded_sway=pivot_sway_.update(sample.stamp,sample.x,sample.y,
              std::hypot(velocity.linear.x,velocity.linear.y),grid.cell);
          } else pivot_sway_.reset();
          break;
        }
        if (!valid) pivot_sway_.reset();
        bounded_sway=bounded_sway && !pending_loop_ && !pinned_ && local_request_<0;
        auto next=local_.prepare(current_path_,pose,velocity,transform,grid,stamp,now.nanoseconds(),
          active_goal_?goalKey(*active_goal_):"",local_request_,
          valid && !pending_loop_ && !pinned_,stopping_time_+.20,braking_accel_,sequence);
        if (auto mode=dynamic_cast<LocalWalkingMode*>(primary_controller_.get()))
          mode->forwardAndTurn(local_.forwardOnly());
        if (next) {
          // The rotation shim and DWB must aim at the same first stride.
          steering_path_=*next;
          primary_controller_->setPlan(*next);
        }
      }
      geometry_msgs::msg::TwistStamped command;
      command.header=pose.header;
      std::optional<geometry_msgs::msg::TwistStamped> proposed;
      if (valid && (!local_.blocked || local_.may_align_in_place))
        proposed=compute(pose,velocity,checker,grid,local_.blocked,bounded_sway);
      if (proposed) {
        command=*proposed;
        const double v=std::hypot(command.twist.linear.x,command.twist.linear.y);
        if (v>local_.limit) {
          const double scale=local_.limit/v;
          command.twist.linear.x*=scale; command.twist.linear.y*=scale;command.twist.angular.z*=scale;
        }
        const auto desired=command.twist;
        input_vx_=desired.linear.x; input_wz_=desired.angular.z;
        bool requested_clear=local_.canStop(grid,pose,desired,stopping_time_+.20,braking_accel_);
        // Reduce the actual DWB command until its braking arc fits. Keep its
        // curvature and recheck the complete footprint at each candidate speed.
        if (!requested_clear && v>.01) {
          for (double scale : {.75,.5,.25}) {
            command.twist.linear.x=desired.linear.x*scale;
            command.twist.linear.y=desired.linear.y*scale;
            command.twist.angular.z=desired.angular.z*scale;
            if (local_.canStop(grid,pose,command.twist,stopping_time_+.20,braking_accel_)) {
              requested_clear=true;
              local_.limit=std::hypot(command.twist.linear.x,command.twist.linear.y);
              phase_="local_clearance_braking";
              break;
            }
          }
        }
        bool measured_clear=local_.canStop(grid,pose,velocity,stopping_time_+.20,braking_accel_);
        const bool pivot=phase_=="alignment_turn" || phase_=="alignment_brake";
        const bool first_stride = !local_.blocked && std::hypot(command.twist.linear.x,command.twist.linear.y)>1e-6;
        if (!measured_clear && requested_clear && bounded_sway && ((pivot && v<=1e-6) || first_stride) &&
            costmap_ros_->getUseRadius() && circularFootprint()) {
          // The full requested stride already fits in observed space. Only a
          // sub-cell residual from measured gait sway can use this second check.
          measured_clear=local_.canStop(grid,pose,velocity,stopping_time_+.20,braking_accel_,
            corridor::Grid::Coverage::measured_obstacles);
          sway_filtered_=measured_clear;
        }
        if (!requested_clear || !measured_clear) {
          command.twist=geometry_msgs::msg::Twist{};local_.clear=false;
          phase_=pivot ? "turn_obstacle" :
            (requested_clear ? "measured_braking_space" : "requested_braking_space");
        } else {
          command_safe_=true;
          if (local_.side() && phase_=="path_tracking") phase_="local_detour";
        }
      } else phase_=valid ? local_.reason : "local_odometry_stale";
      previous_pivot_rate_ = command_safe_ && phase_ == "alignment_turn" ? command.twist.angular.z : 0.;
      previous_pivot_time_ = std::chrono::steady_clock::now();
      report(pose, velocity, command.twist, sequence, false);
      return command;
    } catch (const std::exception & failure) {
      previous_pivot_rate_ = 0.;
      report(pose, velocity, geometry_msgs::msg::Twist{}, sequence, true, failure.what());
      throw;
    }
  }

 private:
  std::optional<geometry_msgs::msg::TwistStamped> compute(
      const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
      nav2_core::GoalChecker * checker, const corridor::Grid & grid, bool turn_only, bool bounded_sway) {
    // Read the committed value before taking the plan mutex used by parameter callbacks.
    const double minimum = node_.lock()->get_parameter(min_rate_param_).as_double();
    geometry_msgs::msg::Pose goal_tolerance;
    geometry_msgs::msg::Twist stopped;
    const auto * tolerance = checker && checker->getTolerances(goal_tolerance, stopped)
      ? &goal_tolerance : nullptr;
    const double stopped_rate = std::isfinite(stopped.angular.z) && stopped.angular.z > 0.
      ? stopped.angular.z : 0.1;
    const double stopped_xy = tolerance && stopped.linear.x > 0. ? stopped.linear.x : 0.05;
    const bool walking = !bounded_sway && std::hypot(velocity.linear.x, velocity.linear.y) > stopped_xy;
    {
      auto * costmap = costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap->getMutex());
      std::lock_guard<std::mutex> plan_lock(mutex_);
      if (turn_only && (walking || !costmap_ros_->getUseRadius())) return std::nullopt;
      const bool stationary = tolerance && stationary_pose_.update(
        rclcpp::Time(pose.header.stamp).seconds(), pose.pose.position.x, pose.pose.position.y,
        tf2::getYaw(pose.pose.orientation), stopped.linear.x, stopped.angular.z);
      if (path_updated_ || stationary || after_pure_turn_) {
        const auto heading = alignmentHeading(tolerance, angular_disengage_threshold_);
        const bool starting = path_updated_ || (after_pure_turn_ && !walking);
        const bool coast = (path_updated_ || after_pure_turn_) &&
          needsTurnBrake(heading.error, velocity.angular.z, heading.tolerance, stopped_rate);
        const double entry = heading.endpoint ? heading.tolerance : angular_dist_threshold_;
        const bool realign = (starting || (stationary && heading.side_or_behind)) &&
          std::abs(heading.error) > entry;

        if (in_rotation_ || coast || realign) {
          path_updated_ = true;
          if (auto alignment = alignCommand(heading, pose, velocity.angular.z, minimum, stopped.angular.z, grid))
            return *alignment;
        }
        path_updated_ = false;
      }
      in_rotation_ = false;
    }
    if (turn_only) return std::nullopt;
    auto command = primary_controller_->computeVelocityCommands(pose, velocity, checker);
    const auto & twist = command.twist;
    const bool translating = std::hypot(twist.linear.x, twist.linear.y) > 1e-6;
    const bool pure_turn = !translating && std::abs(twist.angular.z) > 1e-6;
    // Check the next stride even when DWB itself initiated the turn. In
    // particular a primary-controller stop between turn and stride does not
    // mean the body has stopped rotating.
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
      *costmap_ros_->getCostmap()->getMutex(), std::defer_lock);
    if (pure_turn) costmap_lock.lock();
    std::lock_guard<std::mutex> plan_lock(mutex_);
    if (translating) after_pure_turn_ = false;
    if (pure_turn) {
      after_pure_turn_ = true;
      const auto heading = alignmentHeading(tolerance, angular_disengage_threshold_);
      path_updated_ = true;
      if (auto alignment = alignCommand(heading, pose, velocity.angular.z, minimum, stopped.angular.z, grid))
        return *alignment;
      // DWB asked to rotate, but the measured heading is already settled.
      // Give the next tracking sample a chance to translate.
      command.twist = geometry_msgs::msg::Twist{};
      phase_ = "alignment_complete";
    }
    if (!translating && !pure_turn) phase_ = "primary_stop";
    last_angular_vel_ = command.twist.angular.z;
    return command;
  }

 private:
  int64_t proofFor(const nav_msgs::msg::Path & path) const {
    if (path.poses.empty()) return -1;
    int64_t result = -1, last = -1;
    // Through-poses paths can concatenate segments from several planner calls.
    for (const auto & pose : path.poses) {
      const auto stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
      if (stamp == last) continue;
      last = stamp;
      auto it = proofs_.find(stamp);
      if (it == proofs_.end() || (result >= 0 && it->second != result)) return -1;
      result = it->second;
    }
    return result;
  }

  void observeAlignment(const diagnostic_msgs::msg::DiagnosticArray & msg) {
    if (msg.status.size() != 1) return;
    const auto & s = msg.status.front();
    if (field(s,"session_id") != "\"" + sessionKey() + "\"" || field(s,"mode") != "\"slam\"") return;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto next = integer(field(s,"active_map_token"));
    const bool preparing = field(s,"transition_started") != "null";
    // Retain the originally approved path in the continuous odometry frame.
    // Its coordinates remain valid even if the new TF arrives before setPlan.
    if (!pinned_ && (preparing || (active_token_ >= 0 && next != active_token_)) &&
        active_goal_ && have_alignment_ && current_path_.header.frame_id == "map" &&
        !current_path_.poses.empty()) {
      pinned_token_ = proofFor(current_path_);
      pinned_x_=alignment_x_; pinned_y_=alignment_y_; pinned_yaw_=alignment_yaw_;
      queued_plan_ = current_path_;
      auto local = current_path_;
      local.header.frame_id = "odom";
      for (auto & p : local.poses) {
        const auto x = p.pose.position.x - alignment_x_, y = p.pose.position.y - alignment_y_;
        const double c = std::cos(alignment_yaw_), sn = std::sin(alignment_yaw_);
        p.pose.position.x = c*x + sn*y; p.pose.position.y = -sn*x + c*y;
        tf2::Quaternion q; q.setRPY(0., 0., tf2::getYaw(p.pose.orientation) - alignment_yaw_);
        p.pose.orientation = tf2::toMsg(q); p.header.frame_id = "odom";
      }
      current_path_ = local;
      primary_plan_dirty_ = true;
      ++plan_sequence_;
      pinned_ = true;
    }
    active_token_ = next;
    pending_loop_ = preparing;
    checked_proposal_ = false;
    if (preparing && field(s,"transition_safe")=="true") {
      try {
        next_x_=std::stod(field(s,"pending_alignment_x")); next_y_=std::stod(field(s,"pending_alignment_y"));
        next_yaw_=std::stod(field(s,"pending_alignment_yaw"));
        checked_proposal_=true;
      } catch (...) {}
    }
    try { map_cell_=std::stod(field(s,"map_resolution")); } catch (...) { map_cell_=0.; }
    try {
      alignment_x_ = std::stod(field(s,"active_alignment_x"));
      alignment_y_ = std::stod(field(s,"active_alignment_y"));
      alignment_yaw_ = std::stod(field(s,"active_alignment_yaw"));
      have_alignment_ = std::isfinite(alignment_x_) && std::isfinite(alignment_y_) && std::isfinite(alignment_yaw_);
    } catch (...) { have_alignment_ = false; }
  }

  bool stoppingAreaClear(const geometry_msgs::msg::PoseStamped & pose,
                         const geometry_msgs::msg::Twist & velocity,
                         const geometry_msgs::msg::Twist & requested) const {
    const auto * grid = costmap_ros_->getCostmap();
    if (!costmap_ros_->isCurrent() ||
        pose.header.frame_id != costmap_ros_->getGlobalFrameID()) return false;
    if (pinned_) {
      if (map_cell_<=0. || !have_alignment_ || (pending_loop_ && !checked_proposal_)) return false;
      const auto x=pose.pose.position.x,y=pose.pose.position.y,yaw=tf2::getYaw(pose.pose.orientation);
      const double nx=pending_loop_?next_x_:alignment_x_, ny=pending_loop_?next_y_:alignment_y_;
      const double na=pending_loop_?next_yaw_:alignment_yaw_;
      for (const double ahead : {0.,.6}) {
        const double px=x+ahead*std::cos(yaw), py=y+ahead*std::sin(yaw);
        const double dx=pinned_x_-nx+(std::cos(pinned_yaw_)-std::cos(na))*px-
          (std::sin(pinned_yaw_)-std::sin(na))*py;
        const double dy=pinned_y_-ny+(std::sin(pinned_yaw_)-std::sin(na))*px+
          (std::cos(pinned_yaw_)-std::cos(na))*py;
        if (!(std::hypot(dx,dy)<=map_cell_)) return false;
      }
    }
    const double speed = std::max(std::hypot(velocity.linear.x,velocity.linear.y),
                                  std::hypot(requested.linear.x,requested.linear.y));
    const double cell = grid->getResolution();
    // Check the swept footprint in all directions reachable before braking.
    // This includes the smoother watchdog and a complete remaining stride.
    const double radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius()
      + speed * (stopping_time_ + .20) + .5 * speed * speed / braking_accel_ + cell/std::sqrt(2.);
    const auto x = pose.pose.position.x, y = pose.pose.position.y;
    unsigned int x0,y0,x1,y1;
    if (!std::isfinite(radius) || !grid->worldToMap(x-radius,y-radius,x0,y0) ||
        !grid->worldToMap(x+radius,y+radius,x1,y1)) return false;
    for (unsigned int j=y0;j<=y1;++j) for (unsigned int i=x0;i<=x1;++i) {
      double wx,wy; grid->mapToWorld(i,j,wx,wy);
      if (std::hypot(wx-x,wy-y)<=radius &&
          grid->getCost(i,j)>=nav2_costmap_2d::LETHAL_OBSTACLE) return false;
    }
    return true;
  }

  void report(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
              const geometry_msgs::msg::Twist & command, uint64_t sequence, bool error, const std::string & failure = {}) {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> grid_lock(*costmap_ros_->getCostmap()->getMutex());
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t token = pinned_ ? pinned_token_ : proofFor(current_path_);
    const bool moving = std::hypot(command.linear.x,command.linear.y) > .01 &&
      std::hypot(velocity.linear.x,velocity.linear.y) > .05;
    const double age=node_.lock()->now().seconds()-odom_stamp_;
    const bool fresh_odom = age>=-.05 && age<=.3 &&
      std::chrono::steady_clock::now() - odom_received_ < std::chrono::milliseconds(300);
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "pm01/controller"; s.message = error && phase_!="turn_obstacle" ? "controller_rejected" : phase_;
    const bool safe=!error && command_safe_ && fresh_odom && sequence==plan_sequence_;
    const bool pivot=phase_=="alignment_turn" || phase_=="alignment_brake" || phase_=="alignment_complete";
    const bool pivot_only=safe && pivot && local_.may_align_in_place &&
      command.linear.x==0. && command.linear.y==0.;
    addField(s,"path_stamp",std::to_string(current_path_.poses.empty() ? -1 :
      rclcpp::Time(current_path_.poses.front().header.stamp).nanoseconds()));
    addField(s,"command_safe",safe?"true":"false");
    addField(s,"corridor_blocked", (phase_=="insufficient_stopping_space" ||
        phase_=="requested_braking_space" || phase_=="measured_braking_space" || phase_=="turn_obstacle")?"true":"false");
    addField(s,"pivot_clear",pivot_only?"true":"false");
    addField(s,"pivot_blocked",phase_=="turn_obstacle"?"true":"false");
    addField(s,"forward_clear",safe && !pivot && !local_.blocked?"true":"false");
    addField(s,"stationary_turn_only",pivot_only || (local_.blocked && local_.may_align_in_place) ? "true":"false");
    addField(s,"pivot_sway_filtered",sway_filtered_ && pivot ? "true":"false");
    addField(s,"stride_sway_filtered",sway_filtered_ && !pivot ? "true":"false");
    if ((phase_=="alignment_turn" || phase_=="alignment_brake") && command_safe_ && fresh_odom &&
        sequence==plan_sequence_ && alignment_odom_ns_>=0 && seen_odom_epoch_==odom_epoch_) {
      addField(s,"alignment_odom_ns",std::to_string(alignment_odom_ns_));
      addField(s,"alignment_body_yaw",std::to_string(alignment_body_yaw_));
      addField(s,"odom_epoch",std::to_string(odom_epoch_));
    }
    addField(s,"local_input_vx",std::to_string(input_vx_));
    addField(s,"local_input_wz",std::to_string(input_wz_));
    addField(s,"segment_offer",std::to_string(local_.offer));
    addField(s,"segment_bound",std::to_string(local_.bound));
    addField(s,"segment_clear",(!error && fresh_odom && sequence==plan_sequence_ && local_.clear)?"true":"false");
    addField(s,"local_observation_ns",std::to_string(local_.stamp));
    addField(s,"local_speed_limit",std::to_string(local_.limit));
    addField(s,"odom_age_sec",std::to_string(age));
    addField(s,"detour_side",std::to_string(local_.side()));
    if (error) addField(s,"reason",failure);
    addField(s,"goal",active_goal_ ? goalKey(*active_goal_) : "");
    addField(s,"route_id",std::to_string(route_id_));
    addField(s,"session",sessionKey()); addField(s,"plan_token",std::to_string(token));
    addField(s,"pinned",pinned_ ? "true" : "false");
    addField(s,"safe_through_stop",!error && sequence == plan_sequence_ && active_goal_ &&
      fresh_odom && moving && token >= 0 && stoppingAreaClear(pose,velocity,command) ? "true" : "false");
    addField(s,"turn_target_rad_s",std::to_string(alignment_target_));
    addField(s,"requested_yaw",std::to_string(command.angular.z));
    addField(s,"measured_yaw_rate",std::to_string(velocity.angular.z));
    addField(s,"heading_error",std::to_string(observed_error_));
    diagnostic_msgs::msg::DiagnosticArray msg; msg.header.stamp = node_.lock()->now(); msg.status.push_back(std::move(s));
    controller_status_->publish(msg);
  }

  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr controller_status_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr localization_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr plan_proofs_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  std::map<int64_t,int64_t> proofs_;
  std::optional<nav_msgs::msg::Path> queued_plan_,steering_path_;
  std::string phase_;
  bool command_safe_{false};
  double input_vx_{0.}, input_wz_{0.};
  LocalRouteControl local_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr local_authority_;
  int64_t local_request_{-1};
  uint64_t odom_epoch_{0},seen_odom_epoch_{0};
  double odom_x_{},odom_y_{},odom_yaw_{};
  bool pinned_{false}, pending_loop_{false}, have_alignment_{false}, primary_plan_dirty_{false};
  int64_t active_token_{-1}, pinned_token_{-1};
  uint64_t plan_sequence_{0},route_id_{0};
  bool checked_proposal_{false};
  double pinned_x_{0.},pinned_y_{0.},pinned_yaw_{0.},next_x_{0.},next_y_{0.},next_yaw_{0.},map_cell_{0.};
  double alignment_x_{0},alignment_y_{0},alignment_yaw_{0},observed_error_{0},odom_stamp_{-1};
  struct OdomSample {
    double stamp,rate,x,y,heading;
    int64_t ns;
    bool in_odom_frame;
    std::chrono::steady_clock::time_point received;
  };
  PivotSway pivot_sway_;
  bool sway_filtered_{false};
  int64_t alignment_odom_ns_{-1};
  double alignment_body_yaw_{};
  double previous_pivot_rate_{};
  std::chrono::steady_clock::time_point previous_pivot_time_{};
  double delivered_pivot_rate_{};
  std::chrono::steady_clock::time_point delivered_pivot_time_{};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr delivered_velocity_;
  std::deque<OdomSample> odometry_history_;
  double newest_odom_{-1};
  double stopping_time_{.85}, braking_accel_{1.0}, odom_yaw_rate_{0.}, alignment_target_{0.};
  std::chrono::steady_clock::time_point odom_received_{};
  struct Heading { double error, tolerance; bool side_or_behind, endpoint; };
  StablePoseWindow stationary_pose_;
  TurnHandoff handoff_;
  bool after_pure_turn_{false};
  std::string min_rate_param_, max_rate_param_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_rates_;
  static bool validRates(double minimum, double maximum) {
    return std::isfinite(minimum) && std::isfinite(maximum) && minimum >= 0.0 && minimum <= maximum;
  }
  using Statuses = action_msgs::msg::GoalStatusArray;
  using GoalId = decltype(action_msgs::msg::GoalInfo().goal_id.uuid);
  std::optional<GoalId> active_goal_;
  std::vector<rclcpp::Subscription<Statuses>::SharedPtr> goal_subscriptions_;

  void observeGoals(const Statuses & message) {
    using Status = action_msgs::msg::GoalStatus;
    const Status * newest = nullptr;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & s : message.status_list) {
      if (s.status == Status::STATUS_EXECUTING || s.status == Status::STATUS_ACCEPTED) {
        if (!newest || rclcpp::Time(s.goal_info.stamp) >= rclcpp::Time(newest->goal_info.stamp))
          newest = &s;
      } else if (active_goal_ == s.goal_info.goal_id.uuid) {
        active_goal_.reset();
        pivot_sway_.reset();
      }
    }
    if (newest && active_goal_ != newest->goal_info.goal_id.uuid) {
      pinned_ = false;
      primary_plan_dirty_ = false;
      pending_loop_ = false;
      queued_plan_.reset();
      active_goal_ = newest->goal_info.goal_id.uuid;
      delivered_pivot_rate_=0.;
      pivot_sway_.reset();
      handoff_.reset();
      after_pure_turn_ = false;
      stationary_pose_.reset();
      path_updated_ = true;
      in_rotation_ = false;
    }
  }

  Heading alignmentHeading(const geometry_msgs::msg::Pose * tolerance, double path_tolerance) {
    const auto& steering=steering_path_ ? *steering_path_ : current_path_;
    const auto & points = steering.poses;
    if (points.empty()) throw nav2_core::PlannerException("No path to align");
    const auto to_base = tf_->lookupTransform(costmap_ros_->getBaseFrameID(),
      steering.header.frame_id, tf2::TimePointZero);
    geometry_msgs::msg::Pose local;
    tf2::doTransform(points.back().pose, local, to_base);
    if (tolerance && std::hypot(local.position.x, local.position.y) <= tolerance->position.x) {
      return {tf2::getYaw(local.orientation), std::abs(tf2::getYaw(tolerance->orientation)), false, true};
    }
    // The robot may already have traversed the beginning of this same plan.
    tf2::Transform path_in_base;
    tf2::fromMsg(to_base.transform, path_in_base);
    const auto robot = tf2::toMsg(path_in_base.inverse().getOrigin());
    geometry_msgs::msg::Point target;
    alignmentWaypoint(points, forward_sampling_distance_, &robot, &target);
    const auto ahead = path_in_base * tf2::Vector3(target.x, target.y, target.z);
    return {std::atan2(ahead.y(), ahead.x()), path_tolerance,
            ahead.x() < std::abs(ahead.y()), false};
  }

  std::optional<geometry_msgs::msg::TwistStamped> alignCommand(
      Heading heading, const geometry_msgs::msg::PoseStamped & pose, double measured,
      double minimum, double stopped_rate, const corridor::Grid & grid) {
    // Goal checkers which do not supply a stopped tolerance use the PM01 default.
    if (!std::isfinite(stopped_rate) || stopped_rate <= 0.0) stopped_rate = 0.1;
    observed_error_ = heading.error;
    const double sensor_age=node_.lock()->now().seconds()-odom_stamp_;
    if (sensor_age<-.05 || sensor_age>.3 || std::chrono::steady_clock::now()-odom_received_ >
        std::chrono::milliseconds(300)) {
      geometry_msgs::msg::TwistStamped stop;
      stop.header=pose.header; phase_="turn_odometry_stale"; last_angular_vel_=0.;
      return stop;
    }
    const auto now = std::chrono::steady_clock::now();
    const auto previous = now-previous_pivot_time_ < std::chrono::milliseconds(200) ? previous_pivot_rate_ : 0.;
    const bool delivered = now-delivered_pivot_time_ < std::chrono::milliseconds(150) &&
      delivered_pivot_rate_*previous > 0.;
    const double finish_input = heading.endpoint && delivered ?
      std::copysign(std::min(std::abs(previous),std::abs(delivered_pivot_rate_)),previous) : 0.;
    if (!heading.endpoint && handoff_.canStartStride(heading.error, heading.tolerance,
        angular_dist_threshold_, measured, odom_yaw_rate_, odom_stamp_)) {
      handoff_.reset();
      return std::nullopt;
    }
    const auto action = handoff_.update(heading.error, measured, heading.tolerance, stopped_rate,
      rclcpp::Time(pose.header.stamp).seconds(), tf2::getYaw(pose.pose.orientation), odom_stamp_, odom_yaw_rate_,
      finish_input, std::chrono::duration<double>(now.time_since_epoch()).count(), minimum);
    if (action == TurnHandoff::Command::track) return std::nullopt;
    in_rotation_ = true;
    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    const bool finish = action == TurnHandoff::Command::finish;
    phase_ = action == TurnHandoff::Command::brake ? "alignment_brake" : "alignment_turn";
    if (action == TurnHandoff::Command::turn || finish)
      command = turnCommand(heading, pose, measured, minimum, grid, finish);
    last_angular_vel_ = command.twist.angular.z;
    return command;
  }

  geometry_msgs::msg::TwistStamped turnCommand(Heading heading,
      const geometry_msgs::msg::PoseStamped & pose, double measured, double minimum,
      const corridor::Grid & grid, bool finishing = false) {
    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    if (!std::isfinite(measured)) return command;
    const double ceiling = minimum > 0. && TurnHandoff::fineTurn(heading.error, heading.tolerance)
      ? minimum : rotate_to_heading_angular_vel_;
    const double target = finishing ? std::copysign(minimum, heading.error)
      : alignmentSpeed(heading.error, measured, ceiling, max_angular_accel_, minimum,
                       handoff_.brakingTolerance(heading.tolerance));
    alignment_target_ = target;
    const bool have_previous = last_angular_vel_ != std::numeric_limits<double>::max();
    double previous = closed_loop_ ? measured : (have_previous ? last_angular_vel_ : 0.0);
    // While starting from rest, allow the command ramp to cross the gait's
    // deadband even when measured yaw has not started to respond yet.
    if (closed_loop_ && have_previous && measured*target >= 0.0 && last_angular_vel_*target > 0.0 &&
        std::abs(measured) < minimum) {
      previous = std::copysign(std::max(std::abs(measured),
        std::min(std::abs(last_angular_vel_), minimum)), target);
    }
    const double step = max_angular_accel_ * control_duration_;
    command.twist.angular.z = std::clamp(std::clamp(target, previous-step, previous+step),
      -rotate_to_heading_angular_vel_, rotate_to_heading_angular_vel_);
    // A circular footprint sweeps the same disk at every yaw. Its rasterized
    // polygon can touch different unknown edge cells as it rotates in place.
    // Check the whole disk for measured obstacles, including its interior.
    if (costmap_ros_->getUseRadius() && circularFootprint()) {
      if (grid.footprint({pose.pose.position.x,pose.pose.position.y})>=nav2_costmap_2d::LETHAL_OBSTACLE) {
        phase_="turn_obstacle";
        throw nav2_core::PlannerException("In-place turn blocked by the local costmap");
      }
      return command;
    }
    const auto footprint = costmap_ros_->getRobotFootprint();
    const double yaw = tf2::getYaw(pose.pose.orientation);
    const int steps = std::max(1, static_cast<int>(std::ceil(simulate_ahead_time_/control_duration_)));
    for (int i = 1; i <= steps; ++i) {
      const double dt = std::min(i*control_duration_, simulate_ahead_time_);
      const auto cost = collision_checker_->footprintCostAtPose(pose.pose.position.x,
        pose.pose.position.y, yaw + command.twist.angular.z*dt, footprint);
      if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        phase_="turn_obstacle";
        throw nav2_core::PlannerException("In-place turn blocked by the local costmap");
      }
    }
    return command;
  }

  bool circularFootprint() const {
    // A footprint supplied at runtime can replace the configured radius.
    const auto footprint=costmap_ros_->getUnpaddedRobotFootprint();
    const auto expected=nav2_costmap_2d::makeFootprintFromRadius(costmap_ros_->getRobotRadius());
    return footprint.size()==expected.size() && std::equal(footprint.begin(),footprint.end(),
      expected.begin(),[](const auto& a,const auto& b) {
        return std::abs(a.x-b.x)<1e-6 && std::abs(a.y-b.y)<1e-6;
      });
  }
};
}  // namespace pm01_fastlio_nav

PLUGINLIB_EXPORT_CLASS(pm01_fastlio_nav::LatestTfRotationShimController, nav2_core::Controller)
