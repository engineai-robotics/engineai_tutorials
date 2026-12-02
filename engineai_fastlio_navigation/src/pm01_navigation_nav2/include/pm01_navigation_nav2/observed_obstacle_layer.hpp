#pragma once
#include <deque>
#include <std_msgs/msg/header.hpp>
#include "revision_tracking.hpp"
#include <nav2_costmap_2d/obstacle_layer.hpp>

namespace pm01_fastlio_nav {
// The master grid is locked across updateBounds, updateCosts and controller reads.
class ObservedObstacleLayer : public nav2_costmap_2d::ObstacleLayer {
public:
  void onInitialize() override {
    ObstacleLayer::onInitialize();
    const auto node=node_.lock();
    applied_pub_=node->create_publisher<std_msgs::msg::Header>("/pm01/local_observation_applied",1);
    applied_pub_->on_activate();
  }
  void updateBounds(double x,double y,double yaw,double* x0,double* y0,double* x1,double* y1) override {
    std::vector<nav2_costmap_2d::Observation> marks;
    pending_mark_ = pending_clear_ = -1;
    if (enabled_ && getMarkingObservations(marks) && marks.size()==1)
      pending_mark_ = rclcpp::Time(marks.front().cloud_->header.stamp).nanoseconds();
    ObstacleLayer::updateBounds(x,y,yaw,x0,y0,x1,y1);
  }
  void updateCosts(nav2_costmap_2d::Costmap2D& master,int x0,int y0,int x1,int y1) override {
    ObstacleLayer::updateCosts(master,x0,y0,x1,y1);
    const int64_t latest = enabled_ && current_ && x1>x0 && y1>y0 ? std::min(pending_mark_,pending_clear_) : -1;
    if (latest<=0 || (!stamps_.empty() && latest<stamps_.front())) stamps_.clear();
    if (latest>0 && (stamps_.empty() || latest!=stamps_.front())) stamps_.push_front(latest);
    if (stamps_.size()>8) stamps_.pop_back();
    const auto stamp=applied(clock_->now().nanoseconds());
    if (stamp>0 && stamp!=published_) {
      std_msgs::msg::Header msg;msg.frame_id=sessionKey();msg.stamp=rclcpp::Time(stamp);
      applied_pub_->publish(msg);published_=stamp;
    }
  }
  void reset() override {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
    stamps_.clear();published_=-1;
    ObstacleLayer::reset();
  }
  int64_t applied(int64_t now) const {
    for (auto stamp:stamps_) if (stamp<=now) return stamp;
    return -1;
  }

private:
  void raytraceFreespace(const nav2_costmap_2d::Observation& obs,double* x0,double* y0,double* x1,double* y1) override {
    unsigned int i,j;
    if (obs.cloud_->width && worldToMap(obs.origin_.x,obs.origin_.y,i,j))
      pending_clear_ = rclcpp::Time(obs.cloud_->header.stamp).nanoseconds();
    ObstacleLayer::raytraceFreespace(obs,x0,y0,x1,y1);
  }
  int64_t pending_mark_{-1}, pending_clear_{-1};
  std::deque<int64_t> stamps_;
  int64_t published_{-1};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr applied_pub_;
};
}  // namespace pm01_fastlio_nav
