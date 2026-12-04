// The RAPTOR figure-8 switch: a drone that is already flying (Position or Hold) flies a flat
// figure 8 in PX4's RAPTOR mode while the app's switch for it is on. Free of ROS so it can be
// unit-tested; src/raptor8_node.cpp feeds it at 50 Hz and carries out its outputs.
//
//   OFF -switch on, checks pass-> ENGAGING (stream the start point, ask PX4 for RAPTOR) -> FLYING (the 8, looped)
//   OFF -switch on, a check fails-> REFUSED (reason)                    latched until the switch goes off
//   FLYING -switch off, or no command for command_timeout_s-> RETURNING (slow down to the centre of the 8)
//     -> LEAVING (ask PX4 for Position; Hold if Position is refused) -> OFF
//   PX4 leaving RAPTOR (RC switch, QGC, PX4 itself) or a failsafe while it flies -> ABORTED: nothing more is
//     sent and nothing is retried; latched until the switch goes off.
//
// The switch is a level the app keeps sending (/team/raptor, through LoRa and the payload's ESP32), so a
// lost packet changes nothing. Only a change from off to on starts a flight; a node that starts while the
// switch is already on waits for it to go off first, so a restart never takes off on its own.
//
// The 8 (lemniscate of Gerono) is centred where the drone is when switched on, at that height and
// heading, its long side along the nose: forward = length/2 sin(th), left = width/2 sin(2 th). th goes
// 2 pi per lap. It speeds up from rest over ramp_s. Switched off, it keeps going at full speed to the
// next pass through the centre (th a multiple of pi) and brakes into it, stopping exactly there in
// ramp_s / 2: at most half a lap plus that. Heading stays fixed.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>

namespace castor_supervisor::raptor8 {

// castor_interfaces/RaptorState values (the ESP sends them to the ground as they are).
enum State : uint8_t { OFF = 0, REFUSED = 1, ENGAGING = 2, FLYING = 3, RETURNING = 4, LEAVING = 5, ABORTED = 6 };
enum Reason : uint8_t {
  NONE = 0, NO_CONTROL = 1, NO_FC = 2, NO_POSITION = 3, NOT_ARMED = 4, LANDED = 5, TOO_LOW = 6,
  WRONG_MODE = 7, FAILSAFE = 8, NO_RAPTOR = 9, MODE_CHANGED = 10, COMMAND_LOST = 11, POSITION_REFUSED = 12
};

// PX4 vehicle_status nav_state values used here.
constexpr int NAV_POSCTL = 2, NAV_AUTO_LOITER = 4;

struct Config {
  double length{4.0};             // m, along the nose
  double width{2.0};              // m, across
  double period_s{12.0};          // one lap at full speed (4 x 2 m: ~1.5 m/s at the centre)
  double ramp_s{4.0};             // rest to full speed
  double min_height{1.5};         // m above the local origin
  double prestream_s{0.5};        // setpoints before RAPTOR is asked for (PX4 wants them first)
  double engage_timeout_s{3.0};   // PX4 must be in RAPTOR by then
  double command_timeout_s{5.0};  // no /team/raptor this long while flying: fly back and leave
  double leave_timeout_s{3.0};    // per mode asked for at the end (Position, then Hold)
  double command_interval_s{1.0}; // a mode request is repeated this often until PX4 follows
  int raptor_nav_state{23};       // NAVIGATION_STATE_EXTERNAL1: RAPTOR (it replaces Offboard with MC_RAPTOR_OFFB 1)
  bool control_enabled{false};    // robot.yaml fc.control: without it the vehicle component forwards nothing
};

struct Inputs {
  double t{0.0};                    // s, monotonic
  bool vehicle_fresh{false};        // vehicle state recent and fc_connected
  bool armed{false}, landed{true}, failsafe{false};
  int nav_state{0};
  bool odom_fresh{false};
  double x{0.0}, y{0.0}, z{0.0}, yaw{0.0};  // ENU world frame; z above the local origin
  std::optional<bool> switch_on;    // a /team/raptor arrived this step: is this drone's switch on
  bool command_fresh{false};        // a /team/raptor within command_timeout_s
};

struct Setpoint {
  double x, y, z, vx, vy, vz, yaw, yaw_rate;  // ENU
};

enum class Command { NONE, RAPTOR, POSITION, HOLD };

struct Outputs {
  State state{OFF};
  Reason reason{NONE};
  uint16_t laps{0};
  std::optional<Setpoint> setpoint;  // send this now (50 Hz while engaging or flying)
  Command command{Command::NONE};
  std::string text;
};

inline const char *state_name(State s) {
  switch (s) {
    case OFF: return "off";
    case REFUSED: return "refused";
    case ENGAGING: return "engaging RAPTOR";
    case FLYING: return "flying the 8";
    case RETURNING: return "returning to the centre";
    case LEAVING: return "leaving RAPTOR";
    case ABORTED: return "aborted";
  }
  return "?";
}

inline const char *reason_text(Reason r) {
  switch (r) {
    case NONE: return "";
    case NO_CONTROL: return "fc.control is off in robot.yaml";
    case NO_FC: return "no link to PX4";
    case NO_POSITION: return "no position from PX4";
    case NOT_ARMED: return "not armed";
    case LANDED: return "landed";
    case TOO_LOW: return "too low";
    case WRONG_MODE: return "not in Position or Hold";
    case FAILSAFE: return "PX4 failsafe";
    case NO_RAPTOR: return "PX4 did not switch to RAPTOR";
    case MODE_CHANGED: return "PX4 left RAPTOR";
    case COMMAND_LOST: return "lost the switch command";
    case POSITION_REFUSED: return "PX4 took neither Position nor Hold";
  }
  return "?";
}

class Raptor8 {
public:
  explicit Raptor8(const Config &cfg) : cfg_(cfg) {}

  State state() const { return state_; }

  Outputs step(const Inputs &in) {
    const double dt = t_prev_ ? std::clamp(in.t - *t_prev_, 0.0, 0.1) : 0.0;
    t_prev_ = in.t;
    bool edge_on = false, explicit_off = false;
    if (in.switch_on) {
      edge_on = *in.switch_on && !last_on_;
      explicit_off = !*in.switch_on;
      last_on_ = *in.switch_on;
    }
    Command cmd = Command::NONE;

    switch (state_) {
      case OFF:
        if (edge_on) {
          const Reason r = check(in);
          if (r != NONE) {
            go(REFUSED, r, in.t);
          } else {
            cx_ = in.x; cy_ = in.y; cz_ = in.z; yaw_ = in.yaw;
            th_ = th_dot_ = 0.0;
            lost_ = false;
            go(ENGAGING, NONE, in.t);
          }
        }
        break;
      case REFUSED:
      case ABORTED:
        if (explicit_off) go(OFF, NONE, in.t);
        break;
      case ENGAGING:
        if (in.failsafe) { go(ABORTED, FAILSAFE, in.t); break; }
        if (!in.vehicle_fresh) { go(ABORTED, NO_FC, in.t); break; }
        if (explicit_off) { go(LEAVING, NONE, in.t); break; }
        if (in.nav_state == cfg_.raptor_nav_state) { go(FLYING, NONE, in.t); break; }
        if (in.nav_state != NAV_POSCTL && in.nav_state != NAV_AUTO_LOITER) { go(ABORTED, MODE_CHANGED, in.t); break; }
        if (in.t - t_state_ > cfg_.engage_timeout_s) { go(REFUSED, NO_RAPTOR, in.t); break; }
        if (in.t - t_state_ >= cfg_.prestream_s) cmd = request(Command::RAPTOR, in.t);
        break;
      case FLYING:
      case RETURNING:
        if (in.failsafe) { go(ABORTED, FAILSAFE, in.t); break; }
        if (!in.vehicle_fresh) { go(ABORTED, NO_FC, in.t); break; }
        if (in.nav_state != cfg_.raptor_nav_state) { go(ABORTED, MODE_CHANGED, in.t); break; }
        if (state_ == FLYING && (explicit_off || !in.command_fresh)) {
          lost_ = !explicit_off;
          brake();
          go(RETURNING, NONE, in.t);
        } else if (state_ == RETURNING && edge_on) {
          lost_ = false;
          go(FLYING, NONE, in.t);  // switched on again on the way back: carry on
        }
        advance(dt);
        if (state_ == RETURNING && th_dot_ <= 0.0) go(LEAVING, NONE, in.t);
        break;
      case LEAVING: {
        if (in.failsafe) { go(ABORTED, FAILSAFE, in.t); break; }
        if (!in.vehicle_fresh) { go(ABORTED, NO_FC, in.t); break; }
        const bool in_raptor = in.nav_state == cfg_.raptor_nav_state;
        if (!in_raptor && in.t - t_state_ > 0.2) {  // PX4 has left RAPTOR: done, whatever it went to
          if (lost_) go(ABORTED, COMMAND_LOST, in.t); else go(OFF, NONE, in.t);
          break;
        }
        const double waited = in.t - t_state_;
        if (waited > 2 * cfg_.leave_timeout_s) { go(ABORTED, POSITION_REFUSED, in.t); break; }
        if (in_raptor) cmd = request(waited <= cfg_.leave_timeout_s ? Command::POSITION : Command::HOLD, in.t);
        break;
      }
    }

    Outputs out;
    out.state = state_;
    out.reason = reason_;
    out.laps = static_cast<uint16_t>(std::min(th_ / (2 * M_PI), 65535.0));
    out.command = cmd;
    if (state_ == ENGAGING || state_ == FLYING || state_ == RETURNING || state_ == LEAVING) out.setpoint = setpoint();
    out.text = state_name(state_);
    if (reason_ != NONE) out.text += std::string(": ") + reason_text(reason_);
    if (state_ == REFUSED && reason_ == TOO_LOW)
      out.text += " (" + fmt(z_at_refusal_) + " m, needs " + fmt(cfg_.min_height) + " m)";
    if (state_ == FLYING || state_ == RETURNING) out.text += ", lap " + std::to_string(out.laps + 1);
    return out;
  }

  // The 8 at angle th with angular speed th_dot, in ENU.
  Setpoint shape(double th, double th_dot) const {
    const double a = cfg_.length / 2, b = cfg_.width / 2;
    const double f = a * std::sin(th), l = b * std::sin(2 * th);                      // forward, left
    const double vf = a * std::cos(th) * th_dot, vl = 2 * b * std::cos(2 * th) * th_dot;
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    return {cx_ + c * f - s * l, cy_ + s * f + c * l, cz_, c * vf - s * vl, s * vf + c * vl, 0.0, yaw_, 0.0};
  }

private:
  double omega() const { return 2 * M_PI / cfg_.period_s; }
  double accel() const { return omega() / cfg_.ramp_s; }
  double brake_accel() const { return 2 * accel(); }  // full speed to rest in ramp_s / 2

  Reason check(const Inputs &in) {
    if (!cfg_.control_enabled) return NO_CONTROL;
    if (!in.vehicle_fresh) return NO_FC;
    if (in.failsafe) return FAILSAFE;
    if (!in.armed) return NOT_ARMED;
    if (in.landed) return LANDED;
    if (!in.odom_fresh) return NO_POSITION;
    if (in.z < cfg_.min_height) { z_at_refusal_ = in.z; return TOO_LOW; }
    if (in.nav_state != NAV_POSCTL && in.nav_state != NAV_AUTO_LOITER) return WRONG_MODE;
    return NONE;
  }

  void go(State s, Reason r, double t) {
    state_ = s;
    reason_ = r;
    t_state_ = t;
    last_request_.reset();
    if (s == FLYING) braking_ = false;
  }

  Command request(Command c, double t) {
    if (last_request_ && last_request_->first == c && t - last_request_->second < cfg_.command_interval_s)
      return Command::NONE;
    last_request_ = {c, t};
    return c;
  }

  // Stop at the next centre crossing (th = k pi) that can still be reached braking with at most brake_accel().
  void brake() {
    braking_ = true;
    const double need = th_dot_ * th_dot_ / (2 * brake_accel());
    th_end_ = std::ceil((th_ + need) / M_PI - 1e-9) * M_PI;
  }

  void advance(double dt) {
    if (dt <= 0) return;
    if (!braking_) {
      th_dot_ = std::min(omega(), th_dot_ + accel() * dt);
      th_ += th_dot_ * dt;
      return;
    }
    const double left = th_end_ - th_;
    if (left <= 1e-6 || th_dot_ <= 1e-6) { th_ = th_end_; th_dot_ = 0.0; return; }
    // Up to full speed (still speeding up if switched off early) until braking has to start, so the way
    // back is at most about half a lap plus the braking.
    const auto stop_in = [this](double w) { return w * w / (2 * brake_accel()); };
    if (left - th_dot_ * dt > stop_in(th_dot_)) {
      const double up = std::min(omega(), th_dot_ + accel() * dt);
      if (left - up * dt > stop_in(up)) th_dot_ = up;
      th_ += th_dot_ * dt;
      return;
    }
    const double a = th_dot_ * th_dot_ / (2 * left);  // constant deceleration that ends exactly at th_end_
    const double next = th_dot_ - a * dt;
    if (next <= 0.0) { th_ = th_end_; th_dot_ = 0.0; return; }
    th_ += (th_dot_ + next) / 2 * dt;
    th_dot_ = next;
    if (th_ >= th_end_) { th_ = th_end_; th_dot_ = 0.0; }
  }

  Setpoint setpoint() const { return shape(th_, th_dot_); }

  static std::string fmt(double v) {
    char b[16];
    std::snprintf(b, sizeof b, "%.1f", v);
    return b;
  }

  Config cfg_;
  State state_{OFF};
  Reason reason_{NONE};
  double t_state_{0.0};
  std::optional<double> t_prev_;
  bool last_on_{true};  // until an explicit "off" is seen, an "on" is not a change
  bool lost_{false}, braking_{false};
  double cx_{0}, cy_{0}, cz_{0}, yaw_{0};
  double th_{0}, th_dot_{0}, th_end_{0};
  double z_at_refusal_{0};
  std::optional<std::pair<Command, double>> last_request_;
};

}  // namespace castor_supervisor::raptor8
