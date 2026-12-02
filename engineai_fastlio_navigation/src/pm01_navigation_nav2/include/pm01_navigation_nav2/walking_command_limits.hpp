#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace pm01_fastlio_nav {
// The shim selects this constraint only while tracking a local diversion.
class LocalWalkingMode {
public:
  virtual ~LocalWalkingMode() = default;
  virtual void forwardAndTurn(bool enabled) = 0;
};

// Sample a fixed arc length beyond the robot's projection on the polyline.
// Splitting a segment into more poses leaves the steering reference unchanged.
template<class PointAt>
inline std::size_t alignmentWaypoint(std::size_t count, PointAt pointAt, double lookahead,
    const geometry_msgs::msg::Vector3 * robot, geometry_msgs::msg::Point * target) {
  if (count == 0) throw std::invalid_argument("Cannot align to an empty path");
  const auto interpolate = [](const auto & a, const auto & b, double t) {
    geometry_msgs::msg::Point p;
    p.x = a.x + (b.x-a.x)*t;
    p.y = a.y + (b.y-a.y)*t;
    p.z = a.z + (b.z-a.z)*t;
    return p;
  };
  auto start = pointAt(0);
  std::size_t next = 1;
  if (robot) {
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < count; ++i) {
      const auto & a = pointAt(i-1);
      const auto & b = pointAt(i);
      const double dx = b.x-a.x, dy = b.y-a.y, sq = dx*dx+dy*dy;
      if (sq == 0.) continue;
      const double t = std::clamp(((robot->x-a.x)*dx + (robot->y-a.y)*dy)/sq, 0., 1.);
      const auto p = interpolate(a, b, t);
      const double ex = p.x-robot->x, ey = p.y-robot->y, distance = ex*ex+ey*ey;
      if (distance < nearest) {
        nearest = distance;
        start = p;
        next = i;
      }
    }
  }
  for (std::size_t i = next; i < count; ++i) {
    const auto & end = pointAt(i);
    const double length = std::hypot(end.x-start.x, end.y-start.y);
    if (length > 0. && lookahead <= length) {
      if (target) *target = interpolate(start, end, std::max(0., lookahead)/length);
      return i;
    }
    lookahead -= length;
    start = end;
  }
  if (target) *target = pointAt(count-1);
  return count-1;
}

inline std::size_t alignmentWaypoint(const std::vector<geometry_msgs::msg::PoseStamped> & path,
    double lookahead, const geometry_msgs::msg::Vector3 * robot = nullptr,
    geometry_msgs::msg::Point * target = nullptr) {
  return alignmentWaypoint(path.size(), [&](std::size_t i) -> const auto & {
    return path[i].pose.position;
  }, lookahead, robot, target);
}

constexpr double alignment_coast_seconds = 0.5;

inline bool needsTurnBrake(double error, double measured, double tolerance, double stopped_rate) {
  const double predicted = error - measured * alignment_coast_seconds;
  return std::abs(measured) > stopped_rate &&
    (std::abs(error) <= tolerance ||
     (std::abs(predicted) > tolerance &&
      (error * predicted <= 0.0 || std::abs(predicted) > std::abs(error))));
}

class TurnHandoff {
 public:
  enum class Command { turn, finish, brake, track };
  static constexpr double finish_seconds = .30;
  static constexpr double finish_travel = .10;

  void reset() { *this = TurnHandoff{}; }

  static bool fineTurn(double error, double tolerance) {
    return std::abs(error) <= tolerance + .20;
  }

  bool canStartStride(double error, double tolerance, double entry, double rate,
                      double body_rate, double odom_stamp) {
    const auto within = [&](double speed) {
      return std::abs(std::remainder(error - speed * alignment_coast_seconds,
                                     2. * std::acos(-1.))) <= entry;
    };
    if (!(std::abs(error) <= tolerance && within(rate) && within(body_rate))) {
      stride_stamp_.reset();
      return false;
    }
    if (!stride_stamp_ || odom_stamp < *stride_stamp_ || odom_stamp-*stride_stamp_ > .30) {
      stride_stamp_ = odom_stamp;
      return false;
    }
    return odom_stamp > *stride_stamp_;
  }

  double brakingTolerance(double accepted) const {
    // Short turns need room inside the handoff band for a settling stride.
    // Preserve the earlier braking point of a turn that started far away.
    if (initial_error_ > 2.0 * accepted) return accepted;
    return accepted - std::min(accepted * 0.5, 0.1);
  }

  Command update(double error, double measured, double tolerance,
                 double stopped_rate, double stamp, double yaw, double odom_stamp, double prediction_rate,
                 double delivered_turn = 0., double wall_time = 0., double minimum_rate = 0.) {
    constexpr double settle_seconds = 0.4;
    if (!std::isfinite(error) || !std::isfinite(measured) || !std::isfinite(stamp) || !std::isfinite(yaw) ||
        !std::isfinite(prediction_rate)) {
      reset();
      braking_ = true;
      return Command::brake;
    }
    const bool aligned = std::abs(error) <= tolerance;
    if (direction_ == 0) {
      initial_error_ = std::abs(error);
      turn_start_ = stamp;
      start_yaw_ = yaw;
    }
    const double brake_at = brakingTolerance(tolerance);
    const int direction = error < 0.0 ? -1 : 1;
    const bool crossing = direction_ != 0 && direction != direction_ &&
      std::abs(error - previous_error_) < std::acos(-1.);
    previous_error_ = error;
    const bool coast_to_target = direction * prediction_rate > stopped_rate &&
      direction * prediction_rate * alignment_coast_seconds >= std::abs(error) - brake_at;
    // A gait sway away from a distant target cannot carry the body past that target.
    // Continue accelerating in the requested direction. An actual crossing is handled below.
    // On a short pivot two samples of gait sway can predict arrival before
    // the body has even started turning. Give it a short continuous command
    // and require real, same-direction rotation before braking on prediction.
    const bool short_pivot = fineTurn(initial_error_, tolerance);
    const double turned = direction * std::remainder(yaw - start_yaw_, 2. * std::acos(-1.));
    const bool predicted_brake = coast_to_target &&
      (!short_pivot || (stamp - turn_start_ >= .30 && turned >= .04));
    if (!predicted_brake || odom_stamp < prediction_stamp_ || odom_stamp - prediction_stamp_ > .3)
      prediction_samples_ = 0;
    if (predicted_brake && odom_stamp > prediction_stamp_) ++prediction_samples_;
    prediction_stamp_ = odom_stamp;
    // Complete an already executable terminal turn while there is room left.
    // A command held by the safety gate cannot start or sustain this interval.
    const double body_rate = std::max(direction_ * prediction_rate, direction_ * measured);
    const bool can_finish = aligned && !crossing && direction_ && minimum_rate > 0. &&
      direction_ * delivered_turn >= minimum_rate - 1e-6 &&
      direction_ * error > .05 + std::max(0., body_rate) * alignment_coast_seconds &&
      body_rate <= .30 && std::min(direction_*prediction_rate,direction_*measured) >= -stopped_rate;
    if (!finish_start_ && !braking_ && can_finish) {
      finish_start_ = wall_time;
      finish_yaw_ = yaw;
    }
    if (finish_start_) {
      const double advance = direction_ * std::remainder(yaw-finish_yaw_, 2.*std::acos(-1.));
      if (can_finish &&
          wall_time >= *finish_start_ && wall_time-*finish_start_ < finish_seconds &&
          std::abs(advance) < finish_travel) return Command::finish;
      finish_start_.reset();
      braking_ = true;
    }
    if (aligned ||
        crossing || prediction_samples_ >= 2) braking_ = true;
    if (braking_) {
      if (aligned != was_aligned_ || stamp < last_stamp_ || stamp - last_stamp_ > settle_seconds)
        quiet_since_.reset();
      was_aligned_ = aligned;
      last_stamp_ = stamp;
      if (std::abs(measured) > stopped_rate) quiet_since_.reset();
      else if (!quiet_since_ ||
          std::abs(std::remainder(yaw - quiet_yaw_, 2.0 * std::acos(-1.0))) > stopped_rate * settle_seconds) {
        quiet_since_ = stamp;
        quiet_yaw_ = yaw;
      }
      if (!quiet_since_ || stamp - *quiet_since_ < settle_seconds) return Command::brake;
      reset();
      if (aligned) return Command::track;
      initial_error_ = std::abs(error);
      turn_start_ = stamp;
      start_yaw_ = yaw;
    }
    direction_ = direction;
    return Command::turn;
  }

 private:
  int direction_{0}, prediction_samples_{0};
  double initial_error_{0.}, previous_error_{0.}, prediction_stamp_{-1.};
  double turn_start_{0.}, start_yaw_{0.};
  double finish_yaw_{0.};
  std::optional<double> finish_start_;
  std::optional<double> stride_stamp_;
  bool braking_{false}, was_aligned_{false};
  double last_stamp_{0.0}, quiet_yaw_{0.0};
  std::optional<double> quiet_since_;
};

inline double alignmentSpeed(double angle, double measured_rate, double max_rate, double acceleration,
                             double min_rate = 0.0, double tolerance = 0.0) {
  if (std::abs(angle) <= tolerance) return 0.0;
  const double direction = std::copysign(1.0, angle);
  const double coast = std::max(0.0, direction * measured_rate) * alignment_coast_seconds;
  const double remaining = std::max(0.0, std::abs(angle) - coast);
  return direction * std::min(max_rate, std::max(min_rate, std::sqrt(2.0 * acceleration * remaining)));
}

// Lateral corrections need a walking stride. A large lateral component alone
// must not make a stationary or sub-threshold longitudinal command executable.
inline bool reachableWalkingCommand(double vx, double vy, double wz,
                                    double min_linear, double min_angular,
                                    double epsilon = 0.001) {
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) return false;
  const bool stationary_xy = std::hypot(vx, vy) <= epsilon;
  return (stationary_xy || std::abs(vx) >= min_linear) &&
         (std::abs(wz) <= epsilon || std::abs(wz) >= min_angular);
}
}  // namespace pm01_fastlio_nav
