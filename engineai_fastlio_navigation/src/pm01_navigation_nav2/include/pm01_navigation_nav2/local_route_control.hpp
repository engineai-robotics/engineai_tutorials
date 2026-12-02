#pragma once
#include "local_corridor.hpp"
#include "observed_obstacle_layer.hpp"
#include <nav_msgs/msg/path.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <deque>
#include <optional>

namespace pm01_fastlio_nav {
// Accessed by the controller thread only. An authorization names an immutable
// odom segment derived from an earlier, accepted global plan.
class LocalRouteControl {
  using Point=corridor::Point;
  using Line=corridor::Line;
  using Grid=corridor::Grid;
  using Path=nav_msgs::msg::Path;
  struct Segment {
    int64_t id;
    Grid grid;
    Line line;
    geometry_msgs::msg::Transform odom_from_map;
    geometry_msgs::msg::PoseStamped destination;
  };
  std::deque<Segment> history_;
  std::optional<Segment> fixed_;
  corridor::Arc arc_;
  bool overriding_{false}, obstacle_detour_{false};
  int installed_side_{0};
  std::string goal_;
  int64_t serial_{0},searched_stamp_{-1}, last_bound_{-1};
  uint64_t installed_sequence_{0},searched_sequence_{0};
public:
  int64_t offer{-1}, bound{-1}, stamp{-1};
  std::string reason;
  bool clear{false}, blocked{false}, may_align_in_place{false};
  double limit{0.};
  int side() const {return obstacle_detour_ ? arc_.side : 0;}
  bool forwardOnly() const {return !arc_.points.empty() || fixed_.has_value();}
  void reset() {history_.clear(); fixed_.reset(); arc_={}; obstacle_detour_=false; offer=bound=-1; overriding_=false;searched_stamp_=-1;installed_sequence_=0;}

  bool canStop(const Grid& live,const geometry_msgs::msg::PoseStamped& pose,
               const geometry_msgs::msg::Twist& twist,double delay,double decel,
               Grid::Coverage coverage = Grid::Coverage::observed) const {
    const double speed=std::hypot(twist.linear.x,twist.linear.y);
    if (!std::isfinite(speed) || !std::isfinite(twist.angular.z)) return false;
    const double yaw=tf2::getYaw(pose.pose.orientation);
    const double duration=delay+speed/(2*decel);
    // The extra envelope of a verified stationary pivot still checks every
    // measured obstacle. Never relax a frozen segment or a sweep over one cell.
    if (coverage==Grid::Coverage::measured_obstacles && (fixed_ || speed*duration>live.cell))
      return false;
    const int steps=std::max(1,int(std::ceil(speed*duration/(.4*live.cell))));
    const double dt=duration/steps;
    Point q{pose.pose.position.x,pose.pose.position.y};
    for (int j=0;j<=steps;++j) {
      if (live.footprint(q,coverage)>=254 || (fixed_ && fixed_->grid.footprint(q)>=254)) return false;
      if (fixed_) {
        const auto& end=fixed_->line.back();
        const auto& before=fixed_->line[fixed_->line.size()-2];
        if ((q.x-end.x)*(end.x-before.x)+(q.y-end.y)*(end.y-before.y)>0.) return false;
      }
      const double angle=yaw+(j+.5)*dt*twist.angular.z;
      q.x+=dt*(twist.linear.x*std::cos(angle)-twist.linear.y*std::sin(angle));
      q.y+=dt*(twist.linear.x*std::sin(angle)+twist.linear.y*std::cos(angle));
    }
    return true;
  }

  // A full 6 x 6 m grid is 3.6 kB. Search after releasing the map mutex.
  static Grid snapshot(nav2_costmap_2d::Costmap2DROS& ros,int64_t& stamp) {
    auto* grid=ros.getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    Grid result{grid->getSizeInCellsX(),grid->getSizeInCellsY(),grid->getOriginX(),
      grid->getOriginY(),grid->getResolution(),ros.getLayeredCostmap()->getCircumscribedRadius(),{}};
    result.cost.assign(grid->getCharMap(),grid->getCharMap()+size_t(result.w)*result.h);
    stamp=-1;
    for (const auto& p:*ros.getLayeredCostmap()->getPlugins())
      if (auto source=std::dynamic_pointer_cast<ObservedObstacleLayer>(p); source && ros.isCurrent()) {
        stamp=source->applied(ros.now().nanoseconds());
        if (source->getSizeInCellsX()!=result.w || source->getSizeInCellsY()!=result.h ||
            std::abs(source->getOriginX()-result.x)>1e-5 || std::abs(source->getOriginY()-result.y)>1e-5) {
          stamp=-1;break;
        }
        for (size_t i=0;i<result.cost.size();++i) {
          const auto hit=source->getCharMap()[i];
          if (hit==nav2_costmap_2d::LETHAL_OBSTACLE) result.cost[i]=hit;
          else if (hit==nav2_costmap_2d::NO_INFORMATION &&
              result.cost[i]!=nav2_costmap_2d::LETHAL_OBSTACLE) result.cost[i]=hit;
        }
      }
    return result;
  }

  std::optional<Path> prepare(const Path& path,const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,const geometry_msgs::msg::Transform& transform,
    const Grid& grid,int64_t observed,int64_t now,const std::string& goal,int64_t request,
    bool may_offer,double delay,double decel,uint64_t sequence) {
    if (goal!=goal_) {reset(); goal_=goal;}
    reason="waiting_for_local_grid";clear=false; blocked=true; may_align_in_place=false; limit=0.; stamp=observed;
    if (request<0) {fixed_.reset(); bound=-1;}
    if (request>=0 && bound!=request) {
      fixed_.reset(); bound=-1;
      for (const auto& s:history_) if (s.id==request) {fixed_=s; bound=request; break;}
      if (!fixed_) {reason="local_segment_expired";return {};}
      // Keep the observed strip around the original finite route. In a wide
      // open room an unrelated corner of the old grid cannot extend the grant.
      auto& old=fixed_->grid;
      const double width=.9+old.radius;
      std::vector<uint8_t> inside(old.cost.size());
      for (const auto& p:fixed_->line) {
        const int x=std::floor((p.x-old.x)/old.cell),y=std::floor((p.y-old.y)/old.cell);
        const int n=std::ceil(width/old.cell);
        for (int j=std::max(0,y-n);j<=std::min(int(old.h)-1,y+n);++j) {
          for (int i=std::max(0,x-n);i<=std::min(int(old.w)-1,x+n);++i) {
            const double dx=old.x+(i+.5)*old.cell-p.x,dy=old.y+(j+.5)*old.cell-p.y;
            if (dx*dx+dy*dy<=width*width) inside[size_t(j)*old.w+i]=1;
          }
        }
      }
      for (size_t i=0;i<inside.size();++i) if (!inside[i]) old.cost[i]=255;
      arc_={};
    }
    offer=-1;
    if (goal.empty() || path.poses.empty() || observed<=0 || now-observed>1000000000 ||
        now-observed< -50000000 || pose.header.frame_id!="odom" || grid.radius<=0.) return {};
    Point robot{pose.pose.position.x,pose.pose.position.y};
    const double yaw=tf2::getYaw(pose.pose.orientation);
    reason="local_alignment_changed";
    if (fixed_) {
      // Bound the change of map alignment at both the feet and the next stride.
      tf2::Transform a,b;tf2::fromMsg(fixed_->odom_from_map,a);tf2::fromMsg(transform,b);
      for (double ahead:{0.,.6}) {
        tf2::Vector3 p(robot.x+ahead*std::cos(yaw),robot.y+ahead*std::sin(yaw),0.);
        if ((a.inverse()*p-b.inverse()*p).length()>grid.cell) return {};
      }
    }
    Line route;
    geometry_msgs::msg::TransformStamped tx; tx.transform=transform;tx.header=pose.header;
    geometry_msgs::msg::PoseStamped destination;
    if (fixed_) {route=fixed_->line; destination=fixed_->destination;}
    else {
      for (const auto& entry:path.poses) {
        if (entry.header.frame_id=="odom") destination=entry;
        else if (entry.header.frame_id=="map") tf2::doTransform(entry,destination,tx);
        else return {};
        route.push_back({destination.pose.position.x,destination.pose.position.y});
      }
    }
    // A live, correctly framed path can supply a heading even when its first
    // forward stride is blocked. The controller checks the swept turn separately.
    may_align_in_place=may_offer && request<0 && !fixed_;
    const Grid* region=fixed_?&fixed_->grid:nullptr;
    auto direct=corridor::visible(grid,region,route,robot,2.65);
    const double direct_length=corridor::length(direct.line);
    auto ahead=direct;
    auto i=corridor::nearest(route,robot);
    bool use_arc=false, new_arc=false;
    if (!arc_.points.empty()) {
      // Replans can resample the global path. Match the fixed merge position.
      const auto end=arc_.points.back();
      arc_.join=corridor::nearest(route,end);
      auto check=corridor::visible(grid,region,arc_.points,robot,6.);
      use_arc=distance(robot,end)>.16 && distance(route[arc_.join],end)<.22 && !check.hit;
    }
    const double forward=std::max(.4,std::hypot(velocity.linear.x,velocity.linear.y));
    const double stopping_range=grid.cell+forward*delay+.5*forward*forward/decel;
    if (!use_arc && direct.hit && direct_length<(direct.occupied ? 2.15 : stopping_range)) {
      obstacle_detour_=direct.occupied;
      const int previous_side=arc_.side;
      arc_={};
      if (searched_stamp_!=stamp || searched_sequence_!=sequence || last_bound_!=bound) {
        arc_=corridor::bypass(grid,region,route,robot,previous_side,yaw);
        if (arc_.points.empty()) arc_=corridor::connectedBypass(grid,region,route,robot,previous_side,yaw);
        searched_stamp_=stamp;searched_sequence_=sequence;new_arc=!arc_.points.empty();
      }
      use_arc=!arc_.points.empty();
    } else if (!use_arc) {arc_={};obstacle_detour_=false;}
    Line reference;
    if (use_arc) {
      const size_t first=corridor::nearest(arc_.points,robot);
      reference.assign(arc_.points.begin()+first,arc_.points.end());
      reference.insert(reference.end(),route.begin()+arc_.join+1,route.end());
      ahead=corridor::visible(grid,region,reference,robot,2.65);
    } else reference.assign(route.begin()+i,route.end());

    const double available=corridor::length(ahead.line);
    const double measured=std::hypot(velocity.linear.x,velocity.linear.y);
    const bool limited=ahead.hit || fixed_.has_value();
    limit=limited ? corridor::speedFor(std::max(0.,available-grid.cell),delay,decel) : INFINITY;
    // The gait needs a usable forward command. These are ceilings only:
    // the measured free distance and actual braking sweep can lower either.
    if (use_arc && obstacle_detour_) limit=std::min(limit,.28);
    if (fixed_) limit=std::min(limit,.24);
    reason="insufficient_stopping_space";
    if (limited && measured*delay+measured*measured/(2*decel)>available) return {};
    blocked=limit<.01;
    clear=!blocked && available>grid.cell+measured*delay+.5*measured*measured/decel;
    if (may_offer && !fixed_ && clear) {
      history_.push_back({++serial_,grid,ahead.line,transform,destination});
      while (history_.size()>8) history_.pop_front();
      offer=serial_;
    }
    if (!use_arc && !fixed_) {
      if (!overriding_) return {};
      overriding_=false;return path;
    }
    // Keep the true destination (including requested yaw) for settling and
    // goal checking. Physical travel is separately capped at the fixed end.
    if (overriding_ && !new_arc && installed_sequence_==sequence && last_bound_==bound &&
        installed_side_==arc_.side) return {};
    installed_sequence_=sequence;last_bound_=bound;installed_side_=arc_.side;
    Path result; result.header=pose.header;
    for (size_t k=0;k<reference.size();++k) {
      auto entry=destination;entry.header=result.header;
      entry.pose.position.x=reference[k].x;entry.pose.position.y=reference[k].y;
      if (k+1<reference.size()) {
        tf2::Quaternion q;q.setRPY(0,0,std::atan2(reference[k+1].y-reference[k].y,reference[k+1].x-reference[k].x));
        entry.pose.orientation=tf2::toMsg(q);
      }
      result.poses.push_back(entry);
    }
    if (result.poses.empty() || distance(reference.back(),{destination.pose.position.x,destination.pose.position.y})>.001)
      result.poses.push_back(destination);
    else result.poses.back()=destination;
    overriding_=true;
    return result;
  }
};
}  // namespace pm01_fastlio_nav
