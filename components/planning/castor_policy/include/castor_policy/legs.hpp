// Payload moves longer than one training episode, flown as legs the policy has seen, free of ROS so it can be
// unit-tested.
//
// Training spawns the payload anywhere in the goal box and draws the goal anywhere in the same box
// (marl_hover_env_cfg.py: reset_base and goal_range, x/y in [-1, 1], z in [0.5, 1.5]), in a frame fixed to the env.
// So the policy has only seen moves across that box, starting and ending inside it. A move from where the payload is
// to the commanded goal is split into equal straight legs, each spanning at most `fraction` of the box on every axis,
// and each leg is flown in its own leg frame: the world frame shifted so that the leg's midpoint sits at the box
// centre, which puts both its start and its end inside the box. When the payload is within the goal tolerance of a
// leg's end (the env's goal_achieved), the next leg and its frame are taken.
//
// Only what the policy observes is expressed in the leg frame (payload and own position; the goal error is the same
// in any frame). Setpoints, odometry, RAPTOR, commands and status stay in the world frame: the policy's actions are
// increments to a world-frame setpoint, so they need no transform back. Assumes the policy is translation-equivariant
// in x, y and z (it sees no ground and no world landmark); untested.

#pragma once

#include <algorithm>
#include <cmath>

#include "castor_policy/flycrane.hpp"

namespace castor_policy {

struct LegConfig {
  Vec3 box_lo{}, box_hi{};  // the payload positions training covered (the model's flight.goal_box)
  double fraction{0.5};     // a leg spans at most this fraction of the box on each axis, in (0, 1]
};

// A straight move from `start` to `goal` (world frame) in `count` equal legs; `index` is the leg being flown.
struct Legs {
  Vec3 start{}, goal{};
  int count{1}, index{0};

  Vec3 waypoint(int k) const {
    if (k >= count) return goal;  // exactly, not to rounding
    const double t = static_cast<double>(k) / count;
    return {start[0] + t * (goal[0] - start[0]), start[1] + t * (goal[1] - start[1]),
            start[2] + t * (goal[2] - start[2])};
  }
  Vec3 from() const { return waypoint(index); }
  Vec3 to() const { return waypoint(index + 1); }
  bool last() const { return index + 1 >= count; }
};

inline Legs plan_legs(const Vec3 &start, const Vec3 &goal, const LegConfig &cfg) {
  Legs legs;
  legs.start = start;
  legs.goal = goal;
  for (int i = 0; i < 3; ++i) {
    const double span = (cfg.box_hi[i] - cfg.box_lo[i]) * cfg.fraction;
    if (span <= 0.0) continue;
    // the small tolerance keeps a move of exactly n spans at n legs
    const int n = static_cast<int>(std::ceil(std::fabs(goal[i] - start[i]) / span - 1e-9));
    legs.count = std::max(legs.count, n);
  }
  return legs;
}

// The current leg frame's origin, in the world frame: a world point p is p - origin in the leg frame.
inline Vec3 leg_origin(const Legs &legs, const LegConfig &cfg) {
  const Vec3 a = legs.from(), b = legs.to();
  Vec3 o{};
  for (int i = 0; i < 3; ++i) o[i] = 0.5 * (a[i] + b[i]) - 0.5 * (cfg.box_lo[i] + cfg.box_hi[i]);
  return o;
}

}  // namespace castor_policy
