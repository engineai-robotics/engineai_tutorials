#include <chrono>
#include <std_msgs/msg/header.hpp>
#include <memory>
#include <sstream>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pm01_navigation_nav2/navigation_readiness.hpp"
#include "pm01_navigation_nav2/navigation_command_gate.hpp"
#include "pm01_navigation_nav2/revision_tracking.hpp"

namespace pm01_navigation
{
class NavigationCommandGate : public rclcpp::Node
{
public:
  explicit NavigationCommandGate(const rclcpp::NodeOptions & options)
  : Node("navigation_command_gate", options)
  {
    readiness_.heartbeat_timeout = declare_parameter("heartbeat_timeout", 2.5);
    readiness_.observation_timeout = declare_parameter("observation_timeout", 1.0);
    readiness_.map_observation_timeout = declare_parameter("map_observation_timeout", 2.5);
    readiness_.resume_delay = declare_parameter("resume_delay", 1.);
    for (auto value : {readiness_.heartbeat_timeout, readiness_.observation_timeout,
        readiness_.map_observation_timeout, readiness_.resume_delay})
    {
      if (!std::isfinite(value) || value <= 0.) {throw std::invalid_argument("Invalid readiness timeout");}
    }
    if (declare_parameter("publish_commands", true)) {command_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);}
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/pm01/navigation_readiness", rclcpp::QoS(1).transient_local());
    for (const auto & entry : std::vector<std::pair<std::string, std::string>>{
        {"ground", "/pm01/ground_plane_status"}, {"scan", "/pm01/scan_status"},
        {"localization", "/pm01/localization_status"}, {"map", "/pm01/map_update_status"}})
    {
      subscriptions_.push_back(create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        entry.second, rclcpp::QoS(10).best_effort(),
        [this, key = entry.first](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          ObservationStatus status;
          status.received = wall_now();
          status.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
          // These topics each own one status; an empty/malformed update closes the gate.
          if (msg->status.size() == 1) {
            const auto & source = msg->status.front();
            status.level = source.level;
            status.reason = source.message;
            for (const auto & value : source.values) {status.values[value.key] = value.value;}
          }
          const auto clock_ns=now().nanoseconds();
          applyDue(clock_ns);
          const char * source_key = key=="scan" ? "cloud_stamp" : "source_stamp";
          const double lead = status.number(source_key) - clock_ns*1.e-9;
          // A sensor callback can precede this node's next /clock tick. Keep
          // the last reached measurement, and apply this one at its real time.
          if (key!="localization" && status.level==0 && lead>0. && lead<=.20) {
            pending_observations_[key] = std::move(status);
          } else {
            pending_observations_.erase(key);
            readiness_.observations[key] = std::move(status);
          }
          update();
        }));
    }
    applied_sub_=create_subscription<std_msgs::msg::Header>("/pm01/local_observation_applied",1,
      [this](std_msgs::msg::Header::ConstSharedPtr m) {
        if (m->frame_id==session_ && !session_.empty()) {
          applied_ns_=rclcpp::Time(m->stamp).nanoseconds();applied_wall_=wall_now();
        }
      });
    gap_sub_=create_subscription<std_msgs::msg::Header>("/pm01/planning_gap",1,
      [this](std_msgs::msg::Header::ConstSharedPtr m) {
        if (m->frame_id==session_ && !session_.empty()) {
          failed_path_ns_=rclcpp::Time(m->stamp).nanoseconds();
          update();
        }
      });
    watchStatus("/pm01/controller_status", controller_);
    watchStatus("/pm01/navigation/motion_status", motion_);
    for (const std::string name : {"navigate_to_pose", "navigate_through_poses", "follow_path"}) {
      goals_sub_.push_back(create_subscription<Statuses>(name + "/_action/status",
        rclcpp::QoS(1).reliable().transient_local(), [this, name](Statuses::ConstSharedPtr msg) {
          std::string executing;
          for (const auto & entry : msg->status_list) {
            if (entry.status == 1 || entry.status == 3 || (entry.status == 2 && !executing.empty())) {
              executing = "transition"; break;
            }
            if (entry.status == 2) executing = pm01_fastlio_nav::goalKey(entry.goal_info.goal_id.uuid);
          }
          goals_[name] = executing;
          update();
        }));
    }
    recovery_sub_ = create_subscription<geometry_msgs::msg::Twist>("navigation_recovery_cmd_vel", 1,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        const bool local_only=local_segment_>=0;
        update();
        if (local_only || local_segment_>=0 || !blocked_goal_.empty() || need_proof_ || planner_delayed_) return;
        grace_active_ = false;
        if (result_.ready && !pending_ && (!need_proof_ || (!navGoal().empty() && goals_["follow_path"].empty())) &&
            command_pub_) command_pub_->publish(*msg);
      });
    command_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "navigation_cmd_vel_requested", rclcpp::QoS(1),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        update();
        const bool translating = std::hypot(msg->linear.x, msg->linear.y) > .01;
        const bool tested_turn=local_segment_>=0 && controller_.flag("command_safe") &&
          controller_.flag("segment_clear") && std::abs(msg->angular.z)>.001;
        if ((ordinary_output_ || (grace_active_ && local_ack_ && (translating || tested_turn))) && command_pub_) {
          auto output=*msg;
          if (controller_.flag("stationary_turn_only")) {
            // The smoother can retain translation from the preceding command.
            geometry_msgs::msg::Twist turn;
            const auto checked=controller_.number("requested_yaw");
            const auto goal=navGoal();
            if (ordinary_output_ && !goal.empty() && value(controller_,"goal")==goal &&
                value(controller_,"session")==session_ && controller_.flag("command_safe") &&
                NavigationReadiness::fresh(wall_now(),controller_.received,.25) &&
                std::isfinite(checked) && std::isfinite(output.angular.z) && checked*output.angular.z>0.)
              turn.angular.z=std::copysign(std::min(std::abs(output.angular.z),std::abs(checked)),checked);
            command_pub_->publish(turn);
            return;
          }
          if (NavigationReadiness::fresh(wall_now(),controller_.received,.25) &&
              value(controller_,"session")==session_ && value(controller_,"goal")==navGoal()) {
            const auto limit=controller_.number("local_speed_limit");
            const auto speed=std::hypot(output.linear.x,output.linear.y);
            if (std::isfinite(limit) && limit>=0. && speed>limit) {
              const double scale=limit/speed;
              output.linear.x*=scale; output.linear.y*=scale; output.angular.z*=scale;
            }
          }
          command_pub_->publish(output);
          if (std::hypot(output.linear.x,output.linear.y)>.01) {
            last_walking_=wall_now();
            last_walk_goal_=value(controller_,"goal");
            last_walk_route_=value(controller_,"route_id");
          }
        } else if (command_pub_) {
          command_pub_->publish(geometry_msgs::msg::Twist{});
        }
        // No command cache: requests received while paused are discarded.
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {update();});
  }

private:
  static double wall_now()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  using Statuses = action_msgs::msg::GoalStatusArray;
  std::vector<rclcpp::Subscription<Statuses>::SharedPtr> goals_sub_;
  std::map<std::string,std::string> goals_;
  ObservationStatus controller_, motion_;
  std::string protected_goal_, protected_follow_, protected_manager_, protected_generation_, state_key_;
  std::string protected_route_, last_walk_route_, last_walk_goal_;
  int64_t old_token_ = -1, last_token_ = -1;
  double seen_start_ = -1., deadline_ = -1., last_walking_ = -10., last_report_ = -10., last_zero_ = -10.;
  bool grace_active_ = false, pending_ = false, ordinary_output_ = false, need_proof_ = false;
  int64_t cached_map_token_ = -1;
  double cached_source_ = -1., old_source_ = -1.;
  const std::string session_ = pm01_fastlio_nav::sessionKey();

  static std::string value(const ObservationStatus & status, const std::string & key) {
    auto it = status.values.find(key);
    return it == status.values.end() ? std::string{} : it->second;
  }

  std::map<std::string, ObservationStatus> pending_observations_;
  int64_t last_clock_ns_{-1};

  void applyDue(int64_t clock_ns) {
    if (last_clock_ns_>=0 && clock_ns<last_clock_ns_) {
      pending_observations_.clear();
      readiness_.observations.clear();
      readiness_.reset();
      last_offer_=local_segment_=applied_ns_=-1;
    }
    last_clock_ns_=clock_ns;
    for (auto it=pending_observations_.begin();it!=pending_observations_.end();) {
      const auto key=it->first=="scan" ? "cloud_stamp" : "source_stamp";
      if (it->second.number(key)>clock_ns*1.e-9) {++it;continue;}
      readiness_.observations[it->first]=std::move(it->second);
      it=pending_observations_.erase(it);
    }
  }

  void watchStatus(const std::string & topic, ObservationStatus & output) {
    subscriptions_.push_back(create_subscription<diagnostic_msgs::msg::DiagnosticArray>(topic,
      rclcpp::QoS(1), [this, &output](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        output = {};
        if (msg->status.size() == 1) {
          const auto & status = msg->status.front();
          output.reason = status.message;
          output.received = wall_now();
          output.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
          for (const auto & kv : status.values) output.values.emplace(kv.key, kv.value);
        }
        update();
      }));
  }

  std::string navGoal() const {
    std::string goal;
    for (const auto topic : {"navigate_to_pose", "navigate_through_poses"}) {
      auto it = goals_.find(topic);
      if (it == goals_.end() || it->second.empty()) continue;
      if (!goal.empty() || it->second.size() != 32) return {};
      goal = it->second;
    }
    return goal;
  }

  bool localInputsGood(double wall, int64_t now_ns) const {
    const auto & observations = readiness_.observations;
    for (const auto * key : {"ground","scan","localization","map"}) {
      auto it = observations.find(key);
      if (it == observations.end() ||
          !NavigationReadiness::fresh(wall,it->second.received,readiness_.heartbeat_timeout)) return false;
    }
    const auto & ground=observations.at("ground"), & scan=observations.at("scan"),
      & map=observations.at("map"), & loc=observations.at("localization");
    const double ros=now_ns * 1e-9;
    return ground.flag("ground_valid") && ground.flag("local_observation_usable") && scan.level==0 &&
      NavigationReadiness::fresh(ros,ground.number("source_stamp"),readiness_.observation_timeout) &&
      NavigationReadiness::fresh(ros,scan.number("cloud_stamp"),readiness_.observation_timeout) &&
      statusStampFresh(now_ns,loc.stamp_ns,readiness_.heartbeat_timeout) &&
      (map.flag("handover_map_usable") || map.flag("observation_usable")) &&
      NavigationReadiness::fresh(ros,map.number("source_stamp"),readiness_.map_observation_timeout) &&
      value(map,"session_id") == "\"" + session_ + "\"";
  }

  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr applied_sub_,gap_sub_;
  int64_t failed_path_ns_{-1};
  int64_t applied_ns_{-1};
  double applied_wall_{-1.};
  bool certified_controller_{false};
  std::string blocked_goal_;
  bool pivot_blocked_{false};
  int64_t pivot_block_sample_{-1}, pivot_clear_sample_{-1};
  double corridor_healthy_{-1.};
  int64_t local_segment_{-1}, original_path_stamp_{-1};
  std::string local_manager_,local_generation_,local_follow_,local_goal_,saved_generation_;
  bool local_ack_{true};
  double offered_at_{-1.}, entered_{-1.};
  int64_t last_offer_{-1};
  std::string offer_goal_,offer_follow_,offer_manager_,offer_generation_,offer_saved_,offer_route_;
  int64_t offer_path_{-1};
  bool planner_delayed_{false};

  void localRoute(double wall,int64_t now_ns,const ObservationStatus& loc) {
    const bool saved=value(loc,"mode")=="\"amcl\"";
    const auto goal=navGoal(), follow=goals_["follow_path"];
    const auto generation=value(motion_,"release_generation"),manager=value(motion_,"manager_id");
    const auto alignment=saved ? value(loc,"saved_map_generation") : std::string{};
    const auto route=value(controller_,"route_id");
    const auto proof=pm01_fastlio_nav::integer(value(controller_,"plan_token"));
    const auto path=pm01_fastlio_nav::integer(value(controller_,"path_stamp"));
    const auto token=pm01_fastlio_nav::integer(value(loc,"active_map_token"));
    const auto observed=pm01_fastlio_nav::integer(value(controller_,"local_observation_ns"));
    const bool data=observed>0 && now_ns-observed<=1000000000 && now_ns-observed>=-50000000 &&
      statusStampFresh(now_ns,controller_.stamp_ns,.25) && NavigationReadiness::fresh(wall,controller_.received,.25);
    const bool owner=follow.size()==32 && !goal.empty() && value(controller_,"goal")==goal &&
      value(controller_,"session")==session_ && !session_.empty() && !manager.empty() &&
      pm01_fastlio_nav::integer(generation)>=0 && NavigationReadiness::fresh(wall,motion_.received,.6) &&
      value(motion_,"session_id")=="\""+session_+"\"" && value(motion_,"state")=="\"enabled\"" &&
      motion_.flag("output_transport_ready");
    pending_=!saved && std::isfinite(loc.number("transition_started"));
    if (token>=0) last_token_=token;
    const bool trusted=loc.flag("matched") && loc.level==0;
    const bool alignment_ok=NavigationReadiness::fresh(wall,loc.received,readiness_.heartbeat_timeout) &&
      statusStampFresh(now_ns,loc.stamp_ns,readiness_.heartbeat_timeout) &&
      (pending_ ? loc.flag("transition_safe") : (trusted || (!saved && loc.reason=="waiting_for_global_costmap")));
    const bool valid_plan=saved ? trusted && pm01_fastlio_nav::integer(alignment)>0 :
      !pending_ && token>=0 && proof==token && !controller_.flag("pinned");
    bool delayed=owner && path>0 && (now_ns-path>2500000000LL || failed_path_ns_==path);
    planner_delayed_=delayed;
    const bool normal=result_.ready && !pending_ && !delayed;
    const bool soft=normal || delayed || pending_ || result_.state=="settling" ||
      result_.reason=="localization_unavailable:waiting_for_global_costmap" ||
      result_.reason=="map_status_stale" || result_.reason=="map_observation_stale" ||
      result_.reason.rfind("map_unavailable:",0)==0 ||
      result_.reason=="scan_status_stale" || result_.reason=="ground_status_stale" ||
      result_.reason=="scan_observation_stale" || result_.reason=="ground_observation_stale";
    const auto& ground=readiness_.observations["ground"];
    const auto& scan=readiness_.observations["scan"];
    const bool local_valid=soft && alignment_ok && data && controller_.flag("segment_clear") &&
      ground.flag("ground_valid") && ground.flag("local_observation_usable") && scan.level==0;
    if (local_segment_<0 && !normal && local_valid && owner && wall-offered_at_<=.30 &&
        wall-last_walking_<=.30 && last_walk_goal_==goal && offer_goal_==goal && offer_follow_==follow &&
        offer_route_==route && offer_manager_==manager && offer_generation_==generation && offer_saved_==alignment) {
      local_segment_=last_offer_;original_path_stamp_=offer_path_;entered_=wall;
      local_manager_=manager;local_generation_=generation;local_follow_=follow;local_goal_=goal;
      saved_generation_=alignment;last_offer_=-1;
    }
    grace_active_=false;local_ack_=true;
    if (local_segment_>=0) {
      local_ack_=pm01_fastlio_nav::integer(value(controller_,"segment_bound"))==local_segment_;
      if (!owner || goal!=local_goal_ || follow!=local_follow_ || manager!=local_manager_ ||
          generation!=local_generation_ || saved_generation_!=alignment || !local_valid ||
          (!local_ack_ && wall-entered_>.35)) {
        local_segment_=-1; local_ack_=false; last_offer_=-1; need_proof_=true; readiness_.reset();
        result_={false,"blocked","local_observation_or_corridor_unavailable",0.};
      } else if (normal && valid_plan && path>original_path_stamp_) {
        local_segment_=-1;need_proof_=false;
      } else {
        grace_active_=true;protected_goal_=goal;
        result_={false,"local_continuation","global_map_or_plan_delayed",0.};
      }
    }
    if (!grace_active_) protected_goal_.clear();
    if (need_proof_ && (goal.empty() || (valid_plan && path>original_path_stamp_))) need_proof_=false;
    ordinary_output_=result_.ready && !delayed && !pending_ && !need_proof_;
    if (normal && owner && local_valid && valid_plan && !need_proof_ && !grace_active_) {
      last_offer_=pm01_fastlio_nav::integer(value(controller_,"segment_offer"));
      offer_route_=route;offer_saved_=alignment;offer_goal_=goal;offer_follow_=follow;
      offer_manager_=manager;offer_generation_=generation;offer_path_=path;offered_at_=controller_.received;
    }
    if ((delayed || pending_ || need_proof_) && !ordinary_output_ && !grace_active_ && result_.ready)
      result_={false,"plan_recovery_wait","waiting_for_validated_path",0.};
  }

  void checkHandover(double wall, int64_t now_ns) {
    ordinary_output_ = result_.ready;
    auto it = readiness_.observations.find("localization");
    if (it == readiness_.observations.end()) return;
    const auto & loc=it->second;
    if (!session_.empty() && value(loc,"session_id")=="\"" + session_ + "\"") bound_session_=true;
    if (bound_session_ && value(loc,"session_id")!="\"" + session_ + "\"") {
      ordinary_output_=grace_active_=false;
      result_={false,"blocked","wrong_localization_session",0.};
      readiness_.reset(); return;
    }
    if (bound_session_ && value(controller_,"session")==session_ && controller_.values.count("segment_offer"))
      certified_controller_=true;
    if (certified_controller_) {
      if (now_ns-applied_ns_>1000000000 || now_ns-applied_ns_<-200000000 ||
          !NavigationReadiness::fresh(wall,applied_wall_,1.)) {
        ordinary_output_=grace_active_=false;local_segment_=last_offer_=-1;
        result_={false,"blocked","local_observation_not_current",0.};
        pivot_clear_sample_=-1;
        corridor_healthy_=-1.;
        readiness_.reset();return;
      }
      localRoute(wall,now_ns,loc);
      const auto goal=navGoal();
      if (blocked_goal_!=goal) {
        blocked_goal_.clear();pivot_blocked_=false;corridor_healthy_=-1.;
        pivot_block_sample_=pivot_clear_sample_=-1;
      }
      const bool current=!goal.empty() && value(controller_,"goal")==goal &&
        value(controller_,"session")==session_ && NavigationReadiness::fresh(wall,controller_.received,.30) &&
        statusStampFresh(now_ns,controller_.stamp_ns,.30);
      const auto observed=pm01_fastlio_nav::integer(value(controller_,"local_observation_ns"));
      if (current && controller_.flag("corridor_blocked") && !goals_["follow_path"].empty()) {
        blocked_goal_=goal;corridor_healthy_=-1.;
        if (controller_.flag("pivot_blocked")) {
          pivot_blocked_=true;
          pivot_block_sample_=observed;
          pivot_clear_sample_=-1;
        }
      }
      if (!blocked_goal_.empty()) {
        const bool pivot=current && controller_.flag("pivot_clear") && controller_.flag("stationary_turn_only") &&
          controller_.flag("command_safe") && local_segment_<0 && !pending_ &&
          observed>0 && now_ns-observed>=-50000000 && now_ns-observed<=1000000000 &&
          goals_["follow_path"].size()==32 && NavigationReadiness::fresh(wall,controller_.received,.25) &&
          statusStampFresh(now_ns,controller_.stamp_ns,.25);
        // A certified yaw command cannot clear a blocked forward stride.
        // A collision inside the turn itself must first recover normally.
        // A turn sweeps the same disk. Two new, consecutive clear observations
        // are enough to resume yaw; translation still has its own full hold.
        if (!pivot || !ordinary_output_ || observed<=pivot_block_sample_) pivot_clear_sample_=-1;
        else if (pivot_blocked_) {
          if (pivot_clear_sample_<0 || observed<pivot_clear_sample_ ||
              observed-pivot_clear_sample_>450000000) pivot_clear_sample_=observed;
          else if (observed>pivot_clear_sample_) pivot_blocked_=false;
        }
        const bool recovering=current && ordinary_output_ && controller_.flag("forward_clear");
        if (!recovering) corridor_healthy_=-1.;
        else if (corridor_healthy_<0.) corridor_healthy_=wall;
        else if (wall-corridor_healthy_>=readiness_.resume_delay) {
          pivot_blocked_=false;
          blocked_goal_.clear();
          pivot_block_sample_=pivot_clear_sample_=-1;
          corridor_healthy_=-1.;
        }
        if (!blocked_goal_.empty() && !(pivot && !pivot_blocked_ && ordinary_output_)) {
          ordinary_output_=grace_active_=false;
          if (result_.ready) result_={false,"local_obstacle_wait",
            pivot_blocked_?"turn_footprint_blocked":"forward_stopping_space_blocked",0.};
        }
      }
      if (!goals_["follow_path"].empty() && (!current || !controller_.flag("command_safe"))) {
        ordinary_output_=false;local_ack_=false;
      }
      return;
    }
    if (value(loc,"mode") != "\"slam\"" || session_.empty() ||
        value(loc,"session_id") != "\"" + session_ + "\"") {
      pending_=grace_active_=false;
      return;
    }
    const auto goal = navGoal(), follow = goals_["follow_path"];
    const int64_t token=pm01_fastlio_nav::integer(value(loc,"active_map_token"));
    const auto plan=pm01_fastlio_nav::integer(value(controller_,"plan_token"));
    const auto generation=value(motion_,"release_generation"), manager=value(motion_,"manager_id");
    const double start=loc.number("transition_started");
    pending_=std::isfinite(start);
    const bool controller_current = NavigationReadiness::fresh(wall,controller_.received,.2) &&
      statusStampFresh(now_ns,controller_.stamp_ns,.2) &&
      value(controller_,"session")==session_ && value(controller_,"goal")==goal && !goal.empty();
    const bool ownership = !goal.empty() && follow.size()==32 && !manager.empty() &&
      pm01_fastlio_nav::integer(generation)>=0 && NavigationReadiness::fresh(wall,motion_.received,.6) &&
      value(motion_,"session_id")=="\"" + session_ + "\"" &&
      value(motion_,"state")=="\"enabled\"" && motion_.flag("output_transport_ready");
    const auto map = readiness_.observations.find("map");
    if (map != readiness_.observations.end() && token>=0 &&
        pm01_fastlio_nav::integer(value(map->second,"published_map_token"))==token) {
      cached_map_token_=token;
      cached_source_=map->second.number("source_stamp");
    }
    if (pending_ && start > seen_start_) {
      old_source_ = cached_map_token_==token ? cached_source_ : -1.;
      need_proof_ = need_proof_ || !goal.empty();
      old_token_=token; seen_start_=start; deadline_=start+1.5;
      protected_goal_=goal; protected_follow_=follow; protected_manager_=manager; protected_generation_=generation;
      // A grant may only originate from an already forwarded regular walking command.
      protected_route_=value(controller_,"route_id");
      grace_active_=normal_previous_ && wall-last_walking_<=.2 && token>=0 && plan==token &&
        !protected_route_.empty() && protected_route_==last_walk_route_ && goal==last_walk_goal_;
    }
    if (pending_) deadline_=std::min(deadline_,start+1.5);
    if (!pending_ && token>=0 && last_token_>=0 && token!=last_token_ && protected_goal_.empty()) {
      protected_goal_=goal;
      need_proof_ = need_proof_ || !goal.empty(); // Even a fast switch needs a verified new plan.
    }
    if (token>=0) last_token_=token;
    if (protected_goal_ != goal) { protected_goal_.clear(); grace_active_=false; }
    const bool signed_new = !pending_ && token>=0 && controller_current && plan==token &&
      !controller_.flag("pinned");
    const bool same_owner=ownership && protected_manager_==manager && protected_generation_==generation &&
      protected_follow_==follow && protected_goal_==goal;
    if (grace_active_) {
      const bool coherent = pending_ ? loc.flag("transition_safe") :
        ((loc.flag("matched") && loc.level==0) || loc.reason=="waiting_for_global_costmap");
      grace_active_=same_owner && wall>=seen_start_ && wall<deadline_ &&
        NavigationReadiness::fresh(now_ns*1e-9,old_source_,readiness_.map_observation_timeout) &&
        localInputsGood(wall,now_ns) && controller_current && controller_.flag("safe_through_stop") &&
        NavigationReadiness::fresh(wall,loc.received,.35) &&
        coherent && ((plan==old_token_ && protected_route_==value(controller_,"route_id") &&
        (pending_ || controller_.flag("pinned"))) || signed_new);
      if (grace_active_ && signed_new) {
        if (readiness_.resumeCoherent(wall, now_ns)) result_=readiness_.update(wall,now_ns);
        grace_active_=false;
      }
    }
    if (signed_new && follow.size()==32) {
      need_proof_=false;
      protected_goal_.clear();
    }
    ordinary_output_=result_.ready && !pending_ && !need_proof_;
  }

  void update()
  {
    const bool was_permitted = ordinary_output_ || grace_active_;
    const double wall_time=wall_now();
    const int64_t ros_time=now().nanoseconds();
    applyDue(ros_time);
    result_ = readiness_.update(wall_time, ros_time);
    checkHandover(wall_time, ros_time);
    normal_previous_=ordinary_output_ && result_.ready;
    const bool permitted=ordinary_output_ || (grace_active_ && local_ack_);
    const std::string output_reason=!permitted && result_.ready ?
      (controller_.reason.empty() || !NavigationReadiness::fresh(wall_time,controller_.received,.30) ?
        "waiting_for_current_controller" : "controller:"+controller_.reason) : result_.reason;
    if (!permitted && command_pub_ && (was_permitted || wall_time-last_zero_>=.05)) {
      command_pub_->publish(geometry_msgs::msg::Twist{}); last_zero_=wall_time;
    }
    if (was_permitted && !permitted) {
      std::ostringstream ages;
      ages.setf(std::ios::fixed); ages.precision(3);
      const auto ros = now().seconds(), wall = wall_now();
      for (const auto & entry : readiness_.observations) {
        const auto source = entry.first == "localization" ? entry.second.stamp_ns * 1e-9 :
          entry.second.number(entry.first == "scan" ? "cloud_stamp" : "source_stamp");
        ages << " " << entry.first << "(source_age=" << ros - source <<
          ", heartbeat_age=" << wall - entry.second.received << ")";
      }
      RCLCPP_WARN(get_logger(), "Navigation paused: %s;%s", output_reason.c_str(), ages.str().c_str());
    } else if (!was_permitted && permitted) {
      RCLCPP_INFO(get_logger(), "Navigation observations ready");
    }
    const bool awaiting_plan = !pending_ && need_proof_ && !navGoal().empty();
    const auto key = result_.state + "/" + result_.reason + "/" + (grace_active_ ? protected_goal_ : "") +
      "/" + std::to_string(last_token_) + (pending_ ? "/pending" : "") + (awaiting_plan ? "/plan" : "");
    if (key==state_key_ && wall_time-last_report_<.2) return;
    state_key_=key; last_report_=wall_time;
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "pm01/navigation_readiness";
    status.level = result_.ready ? 0 : 1;
    status.message = result_.reason;
    auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue field;
        field.key = key; field.value = value; status.values.push_back(field);
      };
    add("session",session_);
    add("local_segment",std::to_string(local_segment_));
    add("ready", result_.ready ? "true" : "false");
    add("controller_output_allowed", permitted ? "true" : "false");
    add("output_reason", output_reason);
    add("active_map_token", std::to_string(last_token_));
    add("map_pending", pending_ ? "true" : "false");
    add("awaiting_plan", awaiting_plan ? "true" : "false");
    add("continue_current_goal", grace_active_ ? "true" : "false");
    add("continued_goal", grace_active_ ? protected_goal_ : "");
    add("state", result_.state);
    add("reason", result_.reason);
    add("healthy_duration_sec", std::to_string(result_.healthy_duration));
    for (const auto & entry : readiness_.observations) {
      const auto source = entry.first == "localization" ? entry.second.stamp_ns * 1e-9 :
        entry.second.number(entry.first == "scan" ? "cloud_stamp" : "source_stamp");
      add("source_" + entry.first + "_stamp", std::to_string(source));
      add("source_" + entry.first + "_age_sec", std::to_string(now().seconds() - source));
    }
    // Map and command gate run on the same host. Measure recovery with its
    // monotonic clock, independently of simulated time or clock adjustments.
    const auto map = readiness_.observations.find("map");
    if (map != readiness_.observations.end()) {
      const auto & fields = map->second.values;
      const auto epoch = fields.find("loop_epoch"), revision = fields.find("loop_revision");
      const double published = map->second.number("loop_map_published_monotonic_sec");
      if (epoch != fields.end() && revision != fields.end() && std::isfinite(published)) {
        if (epoch->second != loop_epoch_ || revision->second != loop_revision_) {
          loop_epoch_ = epoch->second;
          loop_revision_ = revision->second;
          loop_resume_sec_.reset();
        }
        if (result_.ready && !loop_resume_sec_ && wall_now() >= published) {
          loop_resume_sec_ = wall_now() - published;
        }
        add("loop_epoch", loop_epoch_);
        add("loop_revision", loop_revision_);
        if (loop_resume_sec_) {add("loop_resume_sec", std::to_string(*loop_resume_sec_));}
      }
    }
    msg.status.push_back(std::move(status));
    status_pub_->publish(msg);
  }

  bool normal_previous_ = false, bound_session_ = false;
  std::string loop_epoch_, loop_revision_;
  std::optional<double> loop_resume_sec_;
  NavigationReadiness readiness_;
  ReadinessResult result_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_, recovery_sub_;
  std::vector<rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
};
std::shared_ptr<rclcpp::Node> make_navigation_command_gate(const rclcpp::NodeOptions & options)
{
  return std::make_shared<NavigationCommandGate>(options);
}
}  // namespace pm01_navigation
