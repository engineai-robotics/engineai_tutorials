#include <cstdlib>
#include <action_msgs/msg/goal_status_array.hpp>
#include <gtest/gtest.h>
#include <thread>
#include <vector>
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "pm01_navigation_nav2/navigation_command_gate.hpp"

class CommandGateTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    setenv("PM01_NAV_SESSION_ID","handover-test",1);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "/pm01/navigation_readiness:=/test_command_gate/readiness",
      "-r", "/pm01/ground_plane_status:=/test_command_gate/ground",
      "-r", "/pm01/scan_status:=/test_command_gate/scan",
      "-r", "/pm01/localization_status:=/test_command_gate/localization",
      "-r", "/pm01/map_update_status:=/test_command_gate/map",
      "-r", "navigation_cmd_vel_requested:=/test_command_gate/requested",
      "-r", "cmd_vel:=/test_command_gate/output"});
    options.parameter_overrides({rclcpp::Parameter("resume_delay", .1)});
    gate = pm01_navigation::make_navigation_command_gate(options);
    node = std::make_shared<rclcpp::Node>("command_gate_test", options);
    executor.add_node(gate); executor.add_node(node);
    for (const auto & topic : {"/pm01/ground_plane_status", "/pm01/scan_status",
        "/pm01/localization_status", "/pm01/map_update_status"})
    {
      statuses.push_back(node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(topic, 10));
    }
    // Controller and recovery requests have independently guarded inlets.
    controller = node->create_publisher<geometry_msgs::msg::Twist>("navigation_cmd_vel_requested", 1);
    backup = node->create_publisher<geometry_msgs::msg::Twist>("navigation_recovery_cmd_vel", 1);
    output = node->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {received.push_back(*msg);});
    spin(.25);
  }
  void TearDown() override
  {
    executor.remove_node(gate); executor.remove_node(node);
  }
  void spin(double seconds)
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < until) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
  void observations(bool matched = true, double localization_stamp_offset = 0.)
  {
    for (size_t i = 0; i < statuses.size(); ++i) {
      diagnostic_msgs::msg::DiagnosticArray msg;
      msg.header.stamp = node->now() + rclcpp::Duration::from_seconds(
        i == 2 ? localization_stamp_offset : 0.);
      diagnostic_msgs::msg::DiagnosticStatus s;
      s.level = (i == 2 && !matched) ? 1 : 0;
      s.message = i == 1 ? "projecting" : (matched ? "tracking" : "recovering");
      for (const auto & key : {"ground_valid", "local_observation_usable",
          "map_alignment_usable", "observation_usable", "matched", "source_stamp", "cloud_stamp"})
      {
        diagnostic_msgs::msg::KeyValue value;
        value.key = key;
        value.value = std::string(key).find("stamp") != std::string::npos ?
          std::to_string(node->now().seconds()) : (std::string(key) == "matched" && !matched ? "false" : "true");
        s.values.push_back(value);
      }
      msg.status.push_back(s); statuses[i]->publish(msg);
    }
    spin(.025);
  }
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  using Actions = action_msgs::msg::GoalStatusArray;
  using Fields = std::map<std::string,std::string>;
  rclcpp::Publisher<Diagnostics>::SharedPtr certificate, ownership;
  rclcpp::Publisher<Actions>::SharedPtr goal_status, follow_status;
  std::string goal = std::string(31,'0') + "1";
  static double wallTime() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  void diag(rclcpp::Publisher<Diagnostics>::SharedPtr pub, const Fields & fields, int level=0,
            const std::string & reason="tracking") {
    Diagnostics m; m.header.stamp=node->now(); diagnostic_msgs::msg::DiagnosticStatus s;
    s.level=level; s.message=reason;
    for (const auto & kv: fields) {
      diagnostic_msgs::msg::KeyValue f; f.key=kv.first; f.value=kv.second; s.values.push_back(f);
    }
    m.status.push_back(s); pub->publish(m);
  }
  void action(rclcpp::Publisher<Actions>::SharedPtr pub, uint8_t id, int state) {
    Actions m; action_msgs::msg::GoalStatus s; s.goal_info.goal_id.uuid.back()=id;
    s.status=state; m.status_list.push_back(s); pub->publish(m); spin(.008);
  }
  void path(bool clear=true, bool pinned=false, int token=10, int route=1) {
    diag(certificate,{{"goal",goal},{"plan_token",std::to_string(token)},{"route_id",std::to_string(route)},{"session","handover-test"},
      {"safe_through_stop",clear?"true":"false"},{"pinned",pinned?"true":"false"}});
    spin(.008);
  }
  void motion(int generation=0, bool enabled=true) {
    diag(ownership,{{"state",enabled?"\"enabled\"":"\"disabled\""},{"session_id","\"handover-test\""},
      {"manager_id","\"manager\""},{"release_generation",std::to_string(generation)},
      {"output_transport_ready",enabled?"true":"false"}});
    spin(.008);
  }
  void location(double start, bool safe=true, int token=10) {
    bool pending=start>=0;
    diag(statuses[2],{{"mode","\"slam\""},{"session_id","\"handover-test\""},
      {"active_map_token",std::to_string(token)},{"transition_started",pending?std::to_string(start):"null"},
      {"matched",pending?"false":"true"},{"transition_safe",safe?"true":"false"}},
      pending?1:0,pending?"waiting_for_optimized_map":"tracking");
    spin(.008);
  }
  void grid(double age=0.) {
    diag(statuses[3],{{"session_id","\"handover-test\""},{"published_map_token","10"},
      {"local_observation_usable","true"},{"map_alignment_usable","true"},{"observation_usable","true"},
      {"handover_map_usable","true"},{"source_stamp",std::to_string(node->now().seconds()-age)}});
    spin(.008);
  }
  bool forward() {
    received.clear(); geometry_msgs::msg::Twist cmd; cmd.linear.x=.25; controller->publish(cmd);
    spin(.016); return moving();
  }
  void beginWalking() {
    certificate=node->create_publisher<Diagnostics>("/pm01/controller_status",1);
    ownership=node->create_publisher<Diagnostics>("/pm01/navigation/motion_status",1);
    auto qos=rclcpp::QoS(1).transient_local().reliable();
    goal_status=node->create_publisher<Actions>("navigate_to_pose/_action/status",qos);
    follow_status=node->create_publisher<Actions>("follow_path/_action/status",qos);
    spin(.10); action(goal_status,1,2); action(follow_status,2,2);
    observations(); location(-1); grid(); spin(.12); motion(); path(); ASSERT_TRUE(forward());
  }
  bool moving() const
  {
    for (const auto & msg : received) {
      if (msg.linear.x != 0. || msg.linear.y != 0. || msg.angular.z != 0.) {return true;}
    }
    return false;
  }
  rclcpp::Node::SharedPtr gate, node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr> statuses;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr controller, backup;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr output;
  std::vector<geometry_msgs::msg::Twist> received;
};

TEST_F(CommandGateTest, BlocksControllerAndRecoveryAndDoesNotReplayOldCommand)
{
  geometry_msgs::msg::Twist forward, reverse;
  forward.linear.x = .4; reverse.linear.x = -.1;
  controller->publish(forward); backup->publish(reverse); spin(.03);
  EXPECT_FALSE(moving());
  observations(); spin(.12); observations(); received.clear();
  controller->publish(forward); spin(.03);
  ASSERT_TRUE(moving());
  observations(false); received.clear();
  controller->publish(forward); backup->publish(reverse); spin(.03);
  EXPECT_FALSE(moving());
  observations(); spin(.12); observations(); received.clear(); spin(.03);
  EXPECT_FALSE(moving());  // Recovery alone must not replay a pre-pause command.
  backup->publish(reverse); spin(.03);
  EXPECT_TRUE(moving());
}

TEST_F(CommandGateTest, OneClockTickAheadStatusDoesNotBlockFreshObservations)
{
  observations(true, .1); spin(.12); observations(true, .1);
  received.clear();
  geometry_msgs::msg::Twist command;
  command.linear.x = .4;
  controller->publish(command); spin(.03);
  EXPECT_TRUE(moving());
}

TEST_F(CommandGateTest, SmallRevisionResumesOnlyAfterNewPlanOnCommittedGrid) {
  beginWalking();
  auto start=wallTime();
  location(start); path(true,true); EXPECT_TRUE(forward());
  location(-1,true,20);
  EXPECT_TRUE(forward()); // The old path is pinned in odom and still certified.
  path(true,false,20);
  EXPECT_TRUE(forward());
}

TEST_F(CommandGateTest, HazardRevokesOnceAndRecoveryCannotBorrowGrant) {
  beginWalking(); const double start=wallTime();
  location(start); EXPECT_TRUE(forward()); path(false,true); EXPECT_FALSE(forward());
  path(true,true); location(start); EXPECT_FALSE(forward());
  received.clear(); geometry_msgs::msg::Twist reverse; reverse.linear.x=-.1;
  backup->publish(reverse); spin(.02); EXPECT_FALSE(moving());
}

TEST_F(CommandGateTest, DeadlineStartsAtFirstEvent) {
  beginWalking(); const double start=wallTime()-1.40;
  location(start); EXPECT_TRUE(forward()); spin(.13); path(true,true);
  location(start); EXPECT_FALSE(forward());
}

TEST_F(CommandGateTest, RejectsLargeOrUnverifiableRevision) {
  beginWalking(); auto start=wallTime();
  location(start,false); EXPECT_FALSE(forward()); location(start,true); EXPECT_FALSE(forward());
}

TEST_F(CommandGateTest, ReleaseInvalidatesGrantEvenIfOutputIsReenabled) {
  beginWalking(); const double start=wallTime();
  location(start); EXPECT_TRUE(forward()); motion(1,false); EXPECT_FALSE(forward());
  motion(1,true); location(start); EXPECT_FALSE(forward());
}

TEST_F(CommandGateTest, GoalReplacementCannotInheritTheOldPath) {
  beginWalking(); const double start=wallTime();
  location(start); EXPECT_TRUE(forward()); action(goal_status,1,3); EXPECT_FALSE(forward());
  action(goal_status,3,2); location(-1,true,20); path(true,false,10); EXPECT_FALSE(forward());
}

TEST_F(CommandGateTest, LostMeasurementsStopAnOtherwiseEligibleHandover) {
  beginWalking(); location(wallTime()); EXPECT_TRUE(forward());
  diag(statuses[1],{{"cloud_stamp",std::to_string(node->now().seconds()-1.1)}});
  spin(.01); EXPECT_FALSE(forward());
}

TEST_F(CommandGateTest, AReplacementPathForTheSameGoalCannotBorrowGrace) {
  beginWalking(); location(wallTime()); EXPECT_TRUE(forward());
  path(true,true,10,2); EXPECT_FALSE(forward());
}
