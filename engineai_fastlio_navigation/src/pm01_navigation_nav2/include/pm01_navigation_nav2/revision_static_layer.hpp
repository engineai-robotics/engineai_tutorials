#pragma once

#include <atomic>
#include <mutex>
#include <nav2_costmap_2d/static_layer.hpp>
#include <std_msgs/msg/header.hpp>

namespace pm01_fastlio_nav {
class RevisionStaticLayer : public nav2_costmap_2d::StaticLayer {
public:
  void onInitialize() override;
  void updateBounds(double x, double y, double yaw, double * min_x, double * min_y,
                    double * max_x, double * max_y) override;
  void updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int x1, int y1) override;
  int64_t appliedToken() const { return applied_.load(); }

private:
  std::mutex inbox_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr inbox_;
  int64_t staged_{-1};
  std::atomic<int64_t> applied_{-1};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr ack_;
};
}  // namespace pm01_fastlio_nav
