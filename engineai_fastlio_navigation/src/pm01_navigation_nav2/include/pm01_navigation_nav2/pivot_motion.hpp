// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>

namespace pm01_fastlio_nav {

// Certify bounded gait sway from measured centre positions, including while
// a requested first stride is still being held at the command outlet.
class PivotSway {
 public:
  void reset() { samples_.clear(); anchor_.reset(); }

  bool update(double stamp, double x, double y, double speed, double cell) {
    if (!std::isfinite(stamp) || !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(speed) || !(cell > 0.0)) {
      reset();
      return false;
    }
    if (!samples_.empty() && (stamp < samples_.back().stamp || stamp - samples_.back().stamp > 0.25))
      reset();
    const Sample current{stamp, x, y};
    const double radius = std::min(0.04, cell * 0.4);
    if (speed > 0.12) { reset(); return false; }
    if (anchor_ && distance(current, *anchor_) > radius) reset();
    if (!anchor_) anchor_ = current;
    if (samples_.empty() || stamp > samples_.back().stamp) samples_.push_back(current);
    while (samples_.size() > 1 && samples_[1].stamp <= stamp - 0.6) samples_.pop_front();
    if (samples_.size() < 4 || stamp - samples_.front().stamp < 0.30) return false;
    double travel = 0.0;
    const Sample * previous = &samples_.front();
    for (const auto & sample : samples_) {
      if (distance(sample, *anchor_) > radius) return false;
      travel += distance(sample, *previous);
      previous = &sample;
    }
    const double net = distance(current, samples_.front());
    // A small but sustained displacement in one direction is a slide.
    return net <= std::min(0.015, radius * 0.6) && (net <= 0.004 || net <= 0.75 * travel);
  }

 private:
  struct Sample { double stamp, x, y; };
  static double distance(const Sample & a, const Sample & b) { return std::hypot(a.x-b.x, a.y-b.y); }
  std::deque<Sample> samples_;
  std::optional<Sample> anchor_;
};

// Count a new angular excursion only when it takes the body toward the
// requested heading. Holding position while the planner changes its bearing,
// or repeating the same left/right swing, cannot keep a stalled goal alive.
class DirectedTurnProgress {
 public:
  void reset() { *this = DirectedTurnProgress{}; }
  bool update(double stamp, double yaw, double error) {
    constexpr double increment = 0.15;
    if (!std::isfinite(stamp) || !std::isfinite(yaw) || !std::isfinite(error)) return false;
    if (stamp <= last_stamp_) return false;
    if (stamp - last_stamp_ > 0.3) confirming_since_.reset();
    last_stamp_ = stamp;
    const double bearing = wrap(yaw + error);
    if (!origin_) origin_ = yaw;
    if (!bearing_ || std::abs(wrap(bearing - *bearing_)) > increment) {
      bearing_ = bearing;
      previous_error_ = std::abs(error);
      credited_yaw_ = yaw;
      confirming_since_.reset();
      return false;
    }
    const double excursion = std::abs(wrap(yaw - *origin_));
    const double error_at_last_credit = std::abs(wrap(yaw + error - credited_yaw_));
    if (excursion - best_ < increment || previous_error_ - std::abs(error) < increment ||
        error_at_last_credit - std::abs(error) < increment) {
      confirming_since_.reset();
      return false;
    }
    if (!confirming_since_) confirming_since_ = stamp;
    if (stamp - *confirming_since_ < 0.2) return false;
    best_ = excursion;
    bearing_ = bearing;
    previous_error_ = std::abs(error);
    credited_yaw_ = yaw;
    confirming_since_.reset();
    return true;
  }

 private:
  static double wrap(double angle) { return std::remainder(angle, 2.0 * std::acos(-1.0)); }
  std::optional<double> origin_, bearing_, confirming_since_;
  double credited_yaw_{}, previous_error_{}, best_{}, last_stamp_{-1.0};
};
}  // namespace pm01_fastlio_nav
