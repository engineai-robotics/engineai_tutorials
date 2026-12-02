#include "pm01_navigation_nav2/revision_static_layer.hpp"

#include <cstdlib>
#include <nav2_util/validate_messages.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace pm01_fastlio_nav {
void RevisionStaticLayer::onInitialize() {
  global_frame_ = layered_costmap_->getGlobalFrameID();
  getParameters();
  auto node = node_.lock();
  if (!node) throw std::runtime_error("Global costmap unavailable");
  auto qos = rclcpp::QoS(10);
  if (map_subscribe_transient_local_) qos.transient_local().reliable().keep_last(1);
  ack_ = node->create_publisher<std_msgs::msg::Header>("/pm01/global_map_applied",
    rclcpp::QoS(1).reliable().transient_local());
  ack_->on_activate();
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic_, qos,
    [this](nav_msgs::msg::OccupancyGrid::SharedPtr grid) {
      if (!nav2_util::validateMsg(*grid)) return;
      std::lock_guard<std::mutex> lock(inbox_mutex_);
      inbox_ = std::move(grid);
    });
  if (subscribe_to_updates_) map_update_sub_ = node->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
    map_topic_ + "_updates", rclcpp::SystemDefaultsQoS(),
    [this](map_msgs::msg::OccupancyGridUpdate::SharedPtr msg) { incomingUpdate(msg); });
}

void RevisionStaticLayer::updateBounds(double x, double y, double yaw, double * min_x, double * min_y,
                                      double * max_x, double * max_y) {
  nav_msgs::msg::OccupancyGrid::SharedPtr grid;
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    grid.swap(inbox_);
  }
  if (grid) {
    incomingMap(grid);
    staged_ = rclcpp::Time(grid->info.map_load_time).nanoseconds();
  }
  StaticLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
}

void RevisionStaticLayer::updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int x1, int y1) {
  StaticLayer::updateCosts(master, x0, y0, x1, y1);
  if (!enabled_ || !map_received_in_update_bounds_ || staged_ < 0 || x1 <= x0 || y1 <= y0) return;
  if (applied_.exchange(staged_) == staged_) return;
  std_msgs::msg::Header marker;
  const char * session = std::getenv("PM01_NAV_SESSION_ID");
  if (session) marker.frame_id = session;
  marker.stamp = rclcpp::Time(staged_);
  ack_->publish(marker);
}
}  // namespace pm01_fastlio_nav
PLUGINLIB_EXPORT_CLASS(pm01_fastlio_nav::RevisionStaticLayer, nav2_costmap_2d::Layer)
