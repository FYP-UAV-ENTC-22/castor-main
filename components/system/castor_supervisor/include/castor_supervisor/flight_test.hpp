// TEMPORARY (feat/flight-tests): the app's two quick team flight tests, free of ROS so they can be unit-tested;
// src/flight_test_node.cpp feeds it at 50 Hz. Removed when the system layer (dev-docs system map, phase 4) replaces it.
//
//   Test 1  all drones take off together, climb to test1_height (default 3 m, the launch file sets it) above their
//           own take-off point, hover hold_s, come down slowly to 0.3 m, touch down slowly, disarm.
//   Test 2  in the map frame (datum = the RTK base): take off together to the team's ground level + 4 m, turn to
//           drone 1's heading ("forward"), fly to the slots of an equilateral triangle (side 3 m, drone 1 fixed at
//           the front vertex, drone 2 behind-left, drone 3 behind-right), down to ground level + 3 m, then move the
//           formation forward / back / left / right on command; land on command.
//
// How the team stays together. Every drone runs this same code. The drone in team slot 0 (drone 1) is the leader:
// only it turns the app's start / move / land into a plan (phase, start time, duration, level, heading, anchor),
// which it publishes in its state at 10 Hz. Every drone, the leader included, flies its own part of the leader's
// plan from the plan's start time on its own clock (the Pis are synced to the payload's ESP32), with the same
// smooth (quintic) profile and the same duration, so they move together even when a few messages are lost.
// The leader moves to the next phase only when every drone reports it has finished the current one.
//
// Any subset of the team can fly test 1 (one drone first); the drone with the lowest robot id in it leads. Test 2
// needs drone 1 (team slot 0): it is the front vertex and the leader.
//
// Who flies: PX4's Offboard mode follows the setpoints from the ground up; with mode 1 the drones switch to RAPTOR
// once they are at least raptor_min_height up, and back to Offboard before coming down. The last land_height (0.3 m)
// is flown in Offboard too, at v_touchdown (0.2 m/s), the reference going on to at most land_below under the ground,
// until PX4's land detector says landed. PX4's own Land cannot come down slower than 0.6 m/s (MPC_LAND_SPEED, no
// distance sensor) and touched down at ~0.8 m/s, so it is only the fallback: not landed land_timeout_s after the
// reference stopped, PX4 Land. soft_landing false: PX4 Land from land_height, as before.
//
// Safety, on every drone: the hold button, or a teammate silent for mate_timeout_s, stopped, too close, at another
// height, or far off its own reference -> HELD (the reference freezes; the leader tells the whole team to hold).
// Silent for silent_land_s -> it comes down on its own. A PX4 mode it did not ask for (RC, QGC), a failsafe or the
// PX4 link lost -> ABORTED: nothing more is sent, the pilot has it. The abort button -> PX4 Hold in the air, disarm
// on the ground. Nothing starts unless every drone passed its checks; the climb starts only if every drone armed.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace castor_supervisor::flight_test {

// castor_interfaces/FlightTestState values (the ESP sends them to the ground as they are).
enum State : uint8_t {
  IDLE = 0, REFUSED = 1, READY = 2, ARMING = 3, CLIMB = 4, HOVER = 5, YAW = 6, FORM = 7, LEVEL = 8,
  FORMED = 9, MOVE = 10, HELD = 11, DESCEND = 12, LANDING = 13, DONE = 14, ABORTED = 15
};

enum Reason : uint8_t {
  NONE = 0, NO_CONTROL = 1, NO_FC = 2, NO_POSITION = 3, NO_MAP = 4, ARMED = 5, NOT_LANDED = 6, FAILSAFE = 7,
  TEAM_MISSING = 8, TEAM_REFUSED = 9, DATUM_MISMATCH = 10, GROUND_LEVEL = 11, TOO_CLOSE = 12, SLOTS_CROSS = 13,
  CLOCK = 14, ARM_FAILED = 15, TEAM_NOT_ARMED = 16, MODE_CHANGED = 17, TEAM_STOPPED = 18, TEAM_SILENT = 19,
  SEPARATION = 20, HEIGHT_SPREAD = 21, TRACKING = 22, GEOFENCE = 23, HOLD_COMMAND = 24, ABORT_COMMAND = 25,
  LAND_COMMAND = 26, NEED_DRONE1 = 27, NOT_MEMBER = 28
};

// PX4 vehicle_status nav_state values used here.
constexpr int NAV_AUTO_LOITER = 4, NAV_OFFBOARD = 14, NAV_AUTO_LAND = 18;

enum class Cmd { START, HOLD, LAND, MOVE, ABORT };
enum Dir : int { FORWARD = 1, BACK = 2, LEFT = 3, RIGHT = 4 };

// One command from the app (/team/test). seq is the app's: a repeat of the same seq is ignored.
struct Command {
  int seq{0};
  Cmd cmd{Cmd::HOLD};
  int test{0};         // START: 1 or 2
  int mode{0};         // START: 0 Offboard, 1 RAPTOR in the air
  double hold_s{10.0}; // START, test 1: hover time
  int dir{0};          // MOVE
  double dist{0.0};    // MOVE [m]
  std::vector<uint32_t> members;  // START: robot ids flying the test (TeamCommand.robot_ids); empty = every drone heard
};

// "test <seq> start <test> <mode> <hold_s>", "test <seq> move <fwd|back|left|right> <metres>",
// "test <seq> hold|land|abort" (what the payload's ESP32 publishes for the app's 0xCD frame).
inline std::optional<Command> parse_command(const std::string &text) {
  char word[8] = {0}, what[8] = {0}, a[8] = {0};
  int seq = 0;
  double b = 0, c = 0;
  const int n = std::sscanf(text.c_str(), "%7s %d %7s %7s %lf %lf", word, &seq, what, a, &b, &c);
  if (n < 3 || std::string(word) != "test" || seq < 0 || seq > 255) return std::nullopt;
  Command cmd;
  cmd.seq = seq;
  const std::string w(what), arg(a);
  if (w == "start") {
    if (n < 5) return std::nullopt;
    cmd.cmd = Cmd::START;
    cmd.test = std::atoi(a);
    cmd.mode = static_cast<int>(b);
    cmd.hold_s = n >= 6 ? c : 10.0;
    if ((cmd.test != 1 && cmd.test != 2) || (cmd.mode != 0 && cmd.mode != 1) || !(cmd.hold_s >= 0 && cmd.hold_s <= 120))
      return std::nullopt;
  } else if (w == "move") {
    if (n < 5) return std::nullopt;
    cmd.cmd = Cmd::MOVE;
    cmd.dir = arg == "fwd" ? FORWARD : arg == "back" ? BACK : arg == "left" ? LEFT : arg == "right" ? RIGHT : 0;
    cmd.dist = b;
    if (cmd.dir == 0 || !std::isfinite(cmd.dist)) return std::nullopt;
  } else if (w == "hold") {
    cmd.cmd = Cmd::HOLD;
  } else if (w == "land") {
    cmd.cmd = Cmd::LAND;
  } else if (w == "abort") {
    cmd.cmd = Cmd::ABORT;
  } else {
    return std::nullopt;
  }
  return cmd;
}

struct Config {
  uint32_t robot_id{1};
  int team_index{0};             // team slot: 0 = drone 1, the front vertex; 1 behind-left; 2 behind-right
  bool control_enabled{false};   // robot.yaml fc.control
  double side{3.0};              // m, the triangle
  double test1_height{3.0};      // m above the take-off point
  double test2_level{3.0};       // m above the team's ground level
  double test2_extra{1.0};       // test 2 turns and forms this much higher
  double land_height{0.3};       // m above the ground: the descent's end, then the touchdown
  bool soft_landing{true};       // touch down in Offboard at v_touchdown (else PX4 Land from land_height)
  double v_touchdown{0.2};       // m/s, constant, the last land_height
  double land_below{0.5};        // m, the touchdown reference stops this far under the ground (height may be off)
  double land_timeout_s{3.0};    // not landed this long after the reference stopped -> PX4 Land
  double v_climb{0.5}, v_descend{0.3}, v_move{0.5};  // peak speeds [m/s]
  double yaw_rate{0.4};          // peak [rad/s]
  double start_delay_s{5.0};     // all ready -> climb starts (arming happens in this window)
  double offboard_lead_s{4.0};   // ask PX4 for Offboard this long before the start
  double arm_lead_s{3.0};        // and to arm (once in Offboard)
  double armed_by_s{0.4};        // armed and in Offboard this long before the start, or no climb
  double phase_delay_s{0.5};     // the next phase starts this long after the leader announces it
  double mode_switch_s{2.0};     // time to leave RAPTOR before the descent starts
  double raptor_min_height{2.0}; // m above the take-off point
  double raptor_timeout_s{3.0};  // PX4 must be in RAPTOR by then, else stay in Offboard
  double ready_timeout_s{8.0};   // the team must be ready by then
  double mate_timeout_s{1.0};    // a teammate's state older than this is silent
  double silent_land_s{10.0};    // silent this long while flying: come down alone
  double max_clock_skew_s{0.5};
  double min_separation{2.0};    // m, any two drones in the air
  double min_ground_separation{2.5};
  double max_ground_spread{0.3}; // test 2: the drones' ground heights in the map frame
  double max_height_spread{0.5}; // in the air
  double max_tracking{1.5};      // m from its own reference
  double settle_tol{0.3};        // m from the end of the phase
  double geofence{30.0};         // m from where the drone took off (test 2: from drone 1's ground position)
  double max_move{20.0};         // m, one move command
  double command_interval_s{0.5};
  double land_disarm_s{2.0};     // landed this long -> disarm
  int raptor_nav_state{23};      // NAVIGATION_STATE_EXTERNAL1
};

struct Plan {
  uint16_t seq{0};
  State phase{IDLE};
  uint8_t test{0}, mode{0};
  double t0{0}, duration{0};
  double level{0}, psi{0};     // test 2
  double ax{0}, ay{0};         // test 2: drone 1's slot at the end of the phase
  double hold_s{0};            // test 1
};

// What a drone publishes (castor_interfaces/FlightTestState).
struct Report {
  double stamp{0};
  uint32_t robot_id{0};
  int team_index{0};
  State state{IDLE};
  Reason reason{NONE};
  uint8_t test{0}, seq_done{0}, mode{0};
  uint16_t datum{0};
  int16_t z_error_cm{0};
  bool map_ok{false}, armed{false}, settled{false};
  uint16_t applied{0};
  double x{0}, y{0}, z{0}, yaw{0}, height{0};
  Plan plan;
  std::string text;
};

struct Mate {
  Report r;
  double age{0};   // s since it arrived
  double skew{0};  // s: arrival time minus its stamp (clock difference plus latency)
};

struct Inputs {
  double t{0};                                 // s, ROS time (the same clock on every drone)
  bool vehicle_fresh{false};
  bool armed{false}, landed{true}, failsafe{false};
  int nav_state{0};
  bool odom_fresh{false};
  double x{0}, y{0}, z{0}, yaw{0};             // ENU, the drone's own (PX4) frame
  std::optional<std::array<double, 3>> offset; // its own frame's origin in the map frame (none: no map)
  uint16_t datum{0};                           // the datum id its map frame uses
  std::optional<Command> command;
  std::vector<Mate> mates;
};

struct Setpoint {
  double x, y, z, vx, vy, vz, yaw, yaw_rate;  // ENU, the drone's own frame
};

enum class Fc { NONE, OFFBOARD, RAPTOR, ARM, DISARM, LAND, HOLD };

struct Outputs {
  Report report;
  std::optional<Setpoint> setpoint;
  Fc fc{Fc::NONE};
};

inline const char *state_name(State s) {
  switch (s) {
    case IDLE: return "idle";
    case REFUSED: return "refused";
    case READY: return "ready";
    case ARMING: return "arming";
    case CLIMB: return "climbing";
    case HOVER: return "hovering";
    case YAW: return "turning to drone 1's heading";
    case FORM: return "forming the triangle";
    case LEVEL: return "down to the formation level";
    case FORMED: return "in formation";
    case MOVE: return "moving";
    case HELD: return "holding";
    case DESCEND: return "descending";
    case LANDING: return "landing";
    case DONE: return "done";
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
    case NO_MAP: return "no map frame (datum)";
    case ARMED: return "already armed";
    case NOT_LANDED: return "not on the ground";
    case FAILSAFE: return "PX4 failsafe";
    case TEAM_MISSING: return "not every drone is ready";
    case TEAM_REFUSED: return "a teammate refused";
    case DATUM_MISMATCH: return "the drones use different datums";
    case GROUND_LEVEL: return "the drones' ground heights disagree";
    case TOO_CLOSE: return "drones too close on the ground";
    case SLOTS_CROSS: return "paths to the triangle cross: put drone 2 behind-left and drone 3 behind-right of drone 1";
    case CLOCK: return "a teammate's clock is off";
    case ARM_FAILED: return "PX4 did not arm in Offboard";
    case TEAM_NOT_ARMED: return "a teammate did not arm";
    case MODE_CHANGED: return "PX4 left the mode (RC or QGC)";
    case TEAM_STOPPED: return "a teammate stopped";
    case TEAM_SILENT: return "a teammate is silent";
    case SEPARATION: return "two drones too close";
    case HEIGHT_SPREAD: return "drones at different heights";
    case TRACKING: return "far off its reference";
    case GEOFENCE: return "outside the geofence";
    case HOLD_COMMAND: return "hold from the app";
    case ABORT_COMMAND: return "abort from the app";
    case LAND_COMMAND: return "land from the app";
    case NEED_DRONE1: return "test 2 needs drone 1 (team slot 0)";
    case NOT_MEMBER: return "not in this test";
  }
  return "?";
}

inline double wrap(double a) { return std::remainder(a, 2 * M_PI); }

// Rest-to-rest quintic: position fraction and its derivative [1/s] at time t of a move of `dur` from t0.
inline std::pair<double, double> quintic(double t, double t0, double dur) {
  if (dur <= 0 || t >= t0 + dur) return {1.0, 0.0};
  if (t <= t0) return {0.0, 0.0};
  const double u = (t - t0) / dur;
  const double s = u * u * u * (10 - 15 * u + 6 * u * u);
  const double ds = 30 * u * u * (1 - 2 * u + u * u) / dur;
  return {s, ds};
}

// The duration that keeps a quintic move of `dist` under peak speed `v` (the quintic peaks at 1.875 x the mean).
inline double duration_for(double dist, double v) { return std::max(1.0, 1.875 * std::fabs(dist) / v); }

struct Pose {
  double x{0}, y{0}, z{0}, yaw{0};
};

struct Segment {
  Pose a, b;
  double t0{0}, dur{0};
  bool linear{false};  // constant speed (the touchdown), else the rest-to-rest quintic
  Setpoint at(double t) const {
    auto [s, ds] = quintic(t, t0, dur);
    if (linear) {
      s = dur <= 0 || t >= t0 + dur ? 1.0 : t <= t0 ? 0.0 : (t - t0) / dur;
      ds = dur > 0 && t > t0 && t < t0 + dur ? 1.0 / dur : 0.0;
    }
    const double dyaw = wrap(b.yaw - a.yaw);
    return {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s,
            (b.x - a.x) * ds,      (b.y - a.y) * ds,      (b.z - a.z) * ds,
            wrap(a.yaw + dyaw * s), dyaw * ds};
  }
  Pose pose(double t) const {
    const Setpoint p = at(t);
    return {p.x, p.y, p.z, p.yaw};
  }
  bool done(double t) const { return t >= t0 + dur; }
};

// Smallest distance between two drones flying straight from s_i to e_i and s_j to e_j over the same time.
inline double closest_approach(const std::array<double, 2> &si, const std::array<double, 2> &ei,
                               const std::array<double, 2> &sj, const std::array<double, 2> &ej) {
  const double d0x = si[0] - sj[0], d0y = si[1] - sj[1];
  const double ddx = (ei[0] - ej[0]) - d0x, ddy = (ei[1] - ej[1]) - d0y;
  const double dd = ddx * ddx + ddy * ddy;
  const double u = dd > 1e-12 ? std::clamp(-(d0x * ddx + d0y * ddy) / dd, 0.0, 1.0) : 0.0;
  return std::hypot(d0x + ddx * u, d0y + ddy * u);
}

class FlightTest {
public:
  explicit FlightTest(const Config &cfg) : cfg_(cfg) {}

  State state() const { return state_; }
  bool leader() const { return leader_id_ == cfg_.robot_id; }

  // Team slot k's place in the triangle: forward, left of drone 1 [m].
  std::array<double, 2> slot_offset(int k) const {
    if (k <= 0) return {0.0, 0.0};
    const double back = -cfg_.side * std::sqrt(3.0) / 2;
    return {back, k == 1 ? cfg_.side / 2 : -cfg_.side / 2};
  }
  std::array<double, 2> slot(int k, double ax, double ay, double psi) const {
    const auto o = slot_offset(k);
    return {ax + std::cos(psi) * o[0] - std::sin(psi) * o[1], ay + std::sin(psi) * o[0] + std::cos(psi) * o[1]};
  }

  Outputs step(const Inputs &in) {
    in_ = &in;
    fc_ = Fc::NONE;
    note_.clear();
    if (in.offset) offset_ = *in.offset;
    have_pos_ = in.odom_fresh && (test_ != 2 || offset_);
    if (have_pos_) pos_ = work(in);

    if (in.command && in.command->seq != last_seq_) {
      last_seq_ = in.command->seq;
      command(*in.command);
    }
    if (!leader()) follow(mate(leader_id_));
    run();
    if (leader()) lead_team();

    Outputs out;
    out.fc = fc_;
    // Setpoints while it flies, and in LANDING until PX4 has left Offboard / RAPTOR (no gap PX4 would see as lost).
    const bool streaming = state_ == LANDING && (in.nav_state == NAV_OFFBOARD || in.nav_state == cfg_.raptor_nav_state);
    if ((flying() || streaming) && seg_) out.setpoint = own_frame(seg_->at(in.t));
    out.report = report(out);
    in_ = nullptr;
    return out;
  }

private:
  // ---------- frames ----------
  // The frame the test works in: test 1 the drone's own, test 2 the map.
  Pose work(const Inputs &in) const {
    Pose p{in.x, in.y, in.z, in.yaw};
    if (test_ == 2 && offset_) {
      p.x += (*offset_)[0];
      p.y += (*offset_)[1];
      p.z += (*offset_)[2];
    }
    return p;
  }
  Setpoint own_frame(Setpoint s) const {
    if (test_ == 2 && offset_) {
      s.x -= (*offset_)[0];
      s.y -= (*offset_)[1];
      s.z -= (*offset_)[2];
    }
    return s;
  }
  // Where the drone is in the map frame, for the team's distance checks (none without a map).
  std::optional<std::array<double, 3>> map_pos() const {
    if (!in_->odom_fresh || !offset_) return std::nullopt;
    return std::array<double, 3>{in_->x + (*offset_)[0], in_->y + (*offset_)[1], in_->z + (*offset_)[2]};
  }

  bool flying() const {
    return state_ == ARMING || state_ == CLIMB || state_ == HOVER || state_ == YAW || state_ == FORM ||
           state_ == LEVEL || state_ == FORMED || state_ == MOVE || state_ == HELD || state_ == DESCEND;
  }
  bool airborne_phase() const { return flying() && state_ != ARMING; }
  bool checked_phase() const {  // where the team checks apply
    return state_ == CLIMB || state_ == HOVER || state_ == YAW || state_ == FORM || state_ == LEVEL ||
           state_ == FORMED || state_ == MOVE;
  }

  // ---------- the app's commands ----------
  void command(const Command &c) {
    seq_done_ = static_cast<uint8_t>(c.seq);
    switch (c.cmd) {
      case Cmd::START:
        if (state_ == IDLE || state_ == REFUSED || state_ == DONE ||
            (state_ == ABORTED && in_->landed && !in_->armed)) {
          start(c);
        } else {
          note_ = "start ignored: busy";
        }
        break;
      case Cmd::HOLD:
        if (state_ == READY) go(IDLE, HOLD_COMMAND);
        else if (state_ == ARMING) abort_ground(HOLD_COMMAND);
        else if (checked_phase()) hold(HOLD_COMMAND);
        break;
      case Cmd::ABORT:
        if (state_ == READY) go(IDLE, ABORT_COMMAND);
        else if (state_ == ARMING) abort_ground(ABORT_COMMAND);
        else if (airborne_phase() || state_ == LANDING) abort_air(ABORT_COMMAND);
        break;
      case Cmd::LAND:
        if (state_ == READY) go(IDLE, LAND_COMMAND);
        else if (state_ == ARMING) abort_ground(LAND_COMMAND);
        else if (leader()) pending_ = c;  // the leader plans the team's descent
        else if (airborne_phase() && state_ != DESCEND && !leader_planning())
          descend(in_->t + cfg_.mode_switch_s, duration_for(seg_->pose(in_->t).z - ground_.z, cfg_.v_descend));
        break;
      case Cmd::MOVE:
        if (leader()) pending_ = c;
        break;
    }
  }

  void start(const Command &c) {
    members_.clear();
    if (c.members.empty()) {
      for (const auto &m : in_->mates)
        if (m.age < cfg_.mate_timeout_s) members_.push_back(m.r.robot_id);
    } else {
      if (std::find(c.members.begin(), c.members.end(), cfg_.robot_id) == c.members.end()) {
        note_ = "start for other drones";
        return;
      }
      for (const uint32_t id : c.members)
        if (id != cfg_.robot_id && std::find(members_.begin(), members_.end(), id) == members_.end()) members_.push_back(id);
    }
    leader_id_ = cfg_.robot_id;
    for (const uint32_t id : members_) leader_id_ = std::min(leader_id_, id);
    test_ = static_cast<uint8_t>(c.test);
    mode_ = static_cast<uint8_t>(c.mode);
    hold_s_ = c.hold_s;
    start_seq_ = c.seq;
    formed_ = false;
    raptor_failed_ = false;
    seg_.reset();
    have_pos_ = in_->odom_fresh && (test_ != 2 || offset_);
    if (have_pos_) pos_ = work(*in_);
    const Reason r = check();
    if (r != NONE) { go(REFUSED, r); return; }
    ground_ = pos_;
    ground_own_z_ = in_->z;
    applied_ = 0;
    go(READY, NONE);
  }

  Reason check() const {
    if (!cfg_.control_enabled) return NO_CONTROL;
    if (!in_->vehicle_fresh) return NO_FC;
    if (in_->failsafe) return FAILSAFE;
    if (in_->armed) return ARMED;
    if (!in_->landed) return NOT_LANDED;
    if (!in_->odom_fresh) return NO_POSITION;
    if (test_ == 2 && (!offset_ || in_->datum == 0)) return NO_MAP;
    return NONE;
  }

  // ---------- following the leader ----------
  const Mate *mate(uint32_t robot_id) const {
    for (const auto &m : in_->mates)
      if (m.r.robot_id == robot_id) return &m;
    return nullptr;
  }

  // The leader is flying a plan the team can follow.
  bool leader_planning() const {
    if (leader()) return true;
    const Mate *l = mate(leader_id_);
    if (!l || l->age > cfg_.mate_timeout_s) return false;
    const State s = l->r.state;
    return s == CLIMB || s == HOVER || s == YAW || s == FORM || s == LEVEL || s == FORMED || s == MOVE || s == HELD;
  }

  void follow(const Mate *lead) {
    if (!lead || lead->age > cfg_.mate_timeout_s) return;
    const Report &l = lead->r;
    if (state_ == READY) {
      if (l.state == REFUSED && l.seq_done == start_seq_ && l.test == test_) { go(REFUSED, TEAM_REFUSED); return; }
      if (l.plan.seq != applied_ && l.plan.phase == CLIMB && l.plan.test == test_ && l.plan.t0 > in_->t)
        apply(l.plan);
      return;
    }
    if (!flying() || state_ == ARMING) return;
    if (l.plan.seq == applied_ || l.plan.test != test_) return;
    apply(l.plan);
  }

  // Fly this drone's part of a plan.
  void apply(const Plan &p) {
    applied_ = p.seq;
    plan_ = p;
    const double t = in_->t;
    const Pose now = seg_ ? seg_->pose(t) : pos_;
    const int k = cfg_.team_index;
    switch (p.phase) {
      case CLIMB: {
        const Pose a = have_pos_ ? pos_ : ground_;
        fence_ = test_ == 2 ? std::array<double, 2>{p.ax, p.ay} : std::array<double, 2>{ground_.x, ground_.y};
        Pose b = a;
        b.z = test_ == 1 ? ground_.z + cfg_.test1_height : p.level + cfg_.test2_extra;
        seg_ = Segment{a, b, p.t0, p.duration};
        go(ARMING, NONE);
        break;
      }
      case HOVER:
        seg_ = Segment{now, now, t, 0};
        go(HOVER, NONE);
        break;
      case YAW: {
        Pose b = now;
        b.yaw = p.psi;
        seg_ = Segment{now, b, p.t0, p.duration};
        go(YAW, NONE);
        break;
      }
      case FORM:
      case LEVEL:
      case MOVE: {
        const auto s = slot(k, p.ax, p.ay, p.psi);
        const Pose b{s[0], s[1], p.phase == FORM ? p.level + cfg_.test2_extra : p.level, p.psi};
        seg_ = Segment{now, b, p.t0, p.duration};
        go(p.phase, NONE);
        break;
      }
      case FORMED:
        seg_ = Segment{now, now, t, 0};
        formed_ = true;
        go(FORMED, NONE);
        break;
      case HELD:
        if (state_ != HELD) hold(TEAM_STOPPED);
        break;
      case DESCEND:
        descend(p.t0, p.duration);
        break;
      default:
        break;
    }
  }

  void descend(double t0, double dur) {
    const Pose now = seg_ ? seg_->pose(in_->t) : pos_;
    Pose b = now;
    land_ground_z_ = test_ == 2 ? plan_.level - cfg_.test2_level : ground_.z;
    b.z = land_ground_z_ + cfg_.land_height;
    seg_ = Segment{now, b, t0, dur};
    go(DESCEND, NONE);
  }

  // ---------- this drone ----------
  void run() {
    const double t = in_->t;
    switch (state_) {
      case READY:
        if (t - t_state_ > cfg_.ready_timeout_s + (leader() ? 0.0 : 2.0)) go(REFUSED, TEAM_MISSING);
        else if (const Reason r = check(); r != NONE) go(REFUSED, r);
        break;
      case ARMING:
        arming();
        break;
      case LANDING:
        landing();
        break;
      case ABORTED:
        if (abort_hold_ && in_->vehicle_fresh && in_->nav_state != NAV_AUTO_LOITER && t - t_state_ < 3.0)
          request(Fc::HOLD);
        if (abort_disarm_ && in_->vehicle_fresh && in_->armed && in_->landed && t - t_state_ < 5.0)
          request(Fc::DISARM);
        break;
      default:
        if (airborne_phase()) airborne();
        break;
    }
  }

  void arming() {
    const double t = in_->t, t0 = seg_->t0;
    if (!in_->vehicle_fresh) { abort_ground(NO_FC); return; }
    if (in_->failsafe) { abort_ground(FAILSAFE); return; }
    if (in_->nav_state == NAV_OFFBOARD) offboard_seen_ = true;
    else if (offboard_seen_) { abort_ground(MODE_CHANGED); return; }
    const bool ok = in_->armed && in_->nav_state == NAV_OFFBOARD;
    if (t >= t0) {
      if (!ok) { abort_ground(ARM_FAILED); return; }
      for (const uint32_t id : members_) {
        const Mate *m = mate(id);
        if (!m || !m->r.armed || (m->r.state != ARMING && m->r.state != CLIMB)) { abort_ground(TEAM_NOT_ARMED); return; }
      }
      go(CLIMB, NONE);
      return;
    }
    if (t > t0 - cfg_.armed_by_s && !ok) { abort_ground(ARM_FAILED); return; }
    if (t >= t0 - cfg_.offboard_lead_s && in_->nav_state != NAV_OFFBOARD) request(Fc::OFFBOARD);
    else if (t >= t0 - cfg_.arm_lead_s && in_->nav_state == NAV_OFFBOARD && !in_->armed) request(Fc::ARM);
  }

  void airborne() {
    const double t = in_->t;
    if (!in_->vehicle_fresh) { go(ABORTED, NO_FC); return; }
    if (in_->failsafe) { go(ABORTED, FAILSAFE); return; }
    if (in_->nav_state != NAV_OFFBOARD && in_->nav_state != cfg_.raptor_nav_state) { go(ABORTED, MODE_CHANGED); return; }

    // Silent teammates: hold; for long, come down alone.
    double oldest = 0;
    for (const uint32_t id : members_) {
      const Mate *m = mate(id);
      oldest = std::max(oldest, m ? m->age : 1e9);
    }
    if (oldest > cfg_.silent_land_s && state_ != DESCEND) {
      descend(t + cfg_.mode_switch_s, duration_for(seg_->pose(t).z - ground_.z, cfg_.v_descend));
      note_ = "teammate silent: coming down alone";
      return;
    }

    if (checked_phase()) {
      if (const Reason r = team_problem(oldest); r != NONE) { hold(r); return; }
    }

    // RAPTOR in the air if asked for; back to Offboard to come down.
    const bool in_raptor = in_->nav_state == cfg_.raptor_nav_state && cfg_.raptor_nav_state != NAV_OFFBOARD;
    if (state_ == DESCEND) {
      if (in_raptor) request(Fc::OFFBOARD);
    } else if (mode_ == 1 && state_ != CLIMB && !raptor_failed_ && !in_raptor &&
               in_->z - ground_own_z_ >= cfg_.raptor_min_height) {
      if (!raptor_asked_) raptor_asked_ = t;
      if (t - *raptor_asked_ > cfg_.raptor_timeout_s) { raptor_failed_ = true; note_ = "PX4 did not take RAPTOR: staying in Offboard"; }
      else request(Fc::RAPTOR);
    }

    if (state_ == DESCEND && seg_->done(t) && (settled() || t > seg_->t0 + seg_->dur + 3.0)) go(LANDING, NONE);
  }

  Reason team_problem(double oldest) const {
    if (oldest > cfg_.mate_timeout_s) return TEAM_SILENT;
    const auto me = map_pos();
    const double my_h = test_ == 2 && me ? (*me)[2] : in_->z - ground_own_z_;
    for (const uint32_t id : members_) {
      const Mate *mp = mate(id);
      if (!mp) continue;
      const Mate &m = *mp;
      const State s = m.r.state;
      if (s == ABORTED || s == REFUSED || s == IDLE || s == DONE) return TEAM_STOPPED;
      if (me && m.r.map_ok) {
        const double d = std::sqrt(std::pow(m.r.x - (*me)[0], 2) + std::pow(m.r.y - (*me)[1], 2) +
                                   std::pow(m.r.z - (*me)[2], 2));
        if (d < cfg_.min_separation) return SEPARATION;
      }
      const double h = test_ == 2 && m.r.map_ok ? m.r.z : m.r.height;
      if ((test_ == 1 || (me && m.r.map_ok)) && s != ARMING && std::fabs(h - my_h) > cfg_.max_height_spread)
        return HEIGHT_SPREAD;
    }
    if (have_pos_ && seg_) {
      const Pose r = seg_->pose(in_->t);
      if (std::sqrt(std::pow(pos_.x - r.x, 2) + std::pow(pos_.y - r.y, 2) + std::pow(pos_.z - r.z, 2)) > cfg_.max_tracking)
        return TRACKING;
      if (std::hypot(pos_.x - fence_x(), pos_.y - fence_y()) > cfg_.geofence) return GEOFENCE;
    }
    return NONE;
  }
  double fence_x() const { return fence_[0]; }
  double fence_y() const { return fence_[1]; }

  void landing() {
    const double t = in_->t;
    if (!in_->vehicle_fresh) return;
    if (in_->landed) {
      if (!landed_at_) landed_at_ = t;
      if (!in_->armed) { go(DONE, NONE); return; }
      if (t - *landed_at_ > cfg_.land_disarm_s) request(Fc::DISARM);
      return;
    }
    landed_at_.reset();
    if (cfg_.soft_landing && !land_fallback_) {
      if (in_->nav_state == NAV_AUTO_LAND) { land_fallback_ = true; return; }  // PX4 landing on its own: let it
      if (in_->nav_state == cfg_.raptor_nav_state && cfg_.raptor_nav_state != NAV_OFFBOARD) { request(Fc::OFFBOARD); return; }
      if (in_->nav_state != NAV_OFFBOARD) { go(ABORTED, MODE_CHANGED); return; }  // the pilot has it
      if (seg_ && seg_->done(t) && t > seg_->t0 + seg_->dur + cfg_.land_timeout_s) {
        land_fallback_ = true;
        note_ = "not landed: PX4 Land";
      }
      if (!land_fallback_) return;
    }
    if (in_->nav_state != NAV_AUTO_LAND) request(Fc::LAND);
  }

  // The touchdown: from where the descent ended down at v_touchdown to land_below under the ground, then stay.
  void touchdown() {
    const double t = in_->t;
    const Pose a = seg_ ? seg_->pose(t) : pos_;
    Pose b = a;
    b.z = land_ground_z_ - std::max(0.0, cfg_.land_below);
    const double v = std::max(0.05, cfg_.v_touchdown);
    seg_ = Segment{a, b, t, std::max(0.0, a.z - b.z) / v, true};
  }

  void hold(Reason r) {
    const double t = in_->t;
    const Pose p = seg_ ? seg_->pose(t) : pos_;
    seg_ = Segment{p, p, t, 0};
    go(HELD, r);
  }

  void abort_ground(Reason r) {
    go(ABORTED, r);
    abort_disarm_ = true;
    abort_hold_ = false;
  }
  void abort_air(Reason r) {
    go(ABORTED, r);
    abort_hold_ = true;
    abort_disarm_ = false;
  }

  bool settled() const {
    if (!seg_ || !seg_->done(in_->t) || !have_pos_) return false;
    const Pose &b = seg_->b;
    return std::sqrt(std::pow(pos_.x - b.x, 2) + std::pow(pos_.y - b.y, 2) + std::pow(pos_.z - b.z, 2)) < cfg_.settle_tol &&
           std::fabs(wrap(pos_.yaw - b.yaw)) < 0.15;
  }

  // ---------- the leader ----------
  void lead_team() {
    const double t = in_->t;
    if (state_ == READY) {
      std::vector<const Mate *> team;
      for (const uint32_t id : members_) {
        const Mate *m = mate(id);
        if (m && m->age < cfg_.mate_timeout_s && m->r.seq_done == start_seq_ && m->r.state == REFUSED) {
          go(REFUSED, TEAM_REFUSED);
          return;
        }
        if (!m || m->age > cfg_.mate_timeout_s || m->r.state != READY || m->r.test != test_ || m->r.seq_done != start_seq_)
          return;  // not everyone yet (run() gives up after ready_timeout_s)
        team.push_back(m);
      }
      if (const Reason r = team_start_check(team); r != NONE) { go(REFUSED, r); return; }
      Plan p = next_plan(CLIMB);
      p.t0 = t + cfg_.start_delay_s;
      if (test_ == 2) {
        double low = ground_.z, high = ground_.z;
        double sum = ground_.z;
        for (const Mate *m : team) { sum += m->r.z; low = std::min(low, m->r.z); high = std::max(high, m->r.z); }
        const double ground_level = sum / (team.size() + 1);
        p.level = ground_level + cfg_.test2_level;
        p.psi = ground_.yaw;
        p.ax = ground_.x;
        p.ay = ground_.y;
        p.duration = duration_for(p.level + cfg_.test2_extra - low, cfg_.v_climb);
      } else {
        p.duration = duration_for(cfg_.test1_height, cfg_.v_climb);
      }
      announce(p);
      return;
    }
    if (!flying() || state_ == ARMING || state_ == DESCEND) { pending_.reset(); return; }

    // Commands from the app.
    if (pending_) {
      const Command c = *pending_;
      pending_.reset();
      if (c.cmd == Cmd::LAND) {
        double highest = 0;
        for (const double h : team_heights()) highest = std::max(highest, h);
        Plan p = next_plan(DESCEND);
        p.t0 = t + (mode_ == 1 ? cfg_.mode_switch_s : cfg_.phase_delay_s);
        p.duration = duration_for(highest - cfg_.land_height, cfg_.v_descend);
        announce(p);
        return;
      }
      if (c.cmd == Cmd::MOVE) {
        if (test_ != 2 || !formed_ || (state_ != FORMED && state_ != HELD)) { note_ = "move ignored: not in formation"; }
        else if (!(c.dist > 0 && c.dist <= cfg_.max_move)) { note_ = "move ignored: 0 to 20 m"; }
        else {
          const double psi = plan_.psi;
          const double fx = std::cos(psi), fy = std::sin(psi);
          double dx = 0, dy = 0;
          if (c.dir == FORWARD) { dx = fx; dy = fy; }
          if (c.dir == BACK) { dx = -fx; dy = -fy; }
          if (c.dir == LEFT) { dx = -fy; dy = fx; }
          if (c.dir == RIGHT) { dx = fy; dy = -fx; }
          const Pose here = seg_->pose(t);
          const double ax = here.x + dx * c.dist, ay = here.y + dy * c.dist;
          if (std::hypot(ax - fence_[0], ay - fence_[1]) > cfg_.geofence - cfg_.side) {
            note_ = "move ignored: it would leave the geofence";
          } else {
            Plan p = next_plan(MOVE);
            p.t0 = t + cfg_.phase_delay_s;
            p.duration = duration_for(c.dist, cfg_.v_move);
            p.ax = ax;
            p.ay = ay;
            announce(p);
            return;
          }
        }
      }
    }

    // A teammate holding what the team flies now (or the leader itself holding): the whole team holds.
    if (state_ == HELD) {
      if (plan_.phase != HELD) {
        Plan p = next_plan(HELD);
        p.t0 = t;
        p.ax = seg_->b.x;
        p.ay = seg_->b.y;
        announce(p);
      }
      return;
    }
    for (const uint32_t id : members_) {
      const Mate *mp = mate(id);
      if (!mp) continue;
      const Mate &m = *mp;
      if (m.r.state == HELD && m.r.applied == plan_.seq && m.age < cfg_.mate_timeout_s) {
        hold(TEAM_STOPPED);
        return;  // announced next step
      }
    }

    // A hover ends on time.
    if (state_ == HOVER) {
      if (t >= plan_.t0 + plan_.hold_s) {
        Plan p = next_plan(DESCEND);
        p.t0 = t + (mode_ == 1 ? cfg_.mode_switch_s : cfg_.phase_delay_s);
        double highest = 0;
        for (const double h : team_heights()) highest = std::max(highest, h);
        p.duration = duration_for(highest - cfg_.land_height, cfg_.v_descend);
        announce(p);
      }
      return;
    }

    // Next phase once everyone has finished this one.
    if (!all_settled()) return;
    switch (state_) {
      case CLIMB:
        if (test_ == 1) {
          Plan p = next_plan(HOVER);
          p.t0 = t;
          p.hold_s = hold_s_;
          announce(p);
        } else {
          double turn = 0;
          for (const double y : team_yaws()) turn = std::max(turn, std::fabs(wrap(plan_.psi - y)));
          Plan p = next_plan(YAW);
          p.t0 = t + cfg_.phase_delay_s;
          p.duration = std::max(2.0, duration_for(turn, cfg_.yaw_rate));
          announce(p);
        }
        break;
      case YAW: {
        // Straight to the slots, all over the same time: refuse if two paths come too close.
        std::vector<std::pair<int, std::array<double, 2>>> at = team_xy();
        double far = 0;
        for (size_t i = 0; i < at.size(); ++i) {
          const auto ei = slot(at[i].first, plan_.ax, plan_.ay, plan_.psi);
          far = std::max(far, std::hypot(ei[0] - at[i].second[0], ei[1] - at[i].second[1]));
          for (size_t j = i + 1; j < at.size(); ++j) {
            const auto ej = slot(at[j].first, plan_.ax, plan_.ay, plan_.psi);
            if (closest_approach(at[i].second, ei, at[j].second, ej) < cfg_.min_separation + 0.2) {
              hold(SLOTS_CROSS);
              return;
            }
          }
        }
        Plan p = next_plan(FORM);
        p.t0 = t + cfg_.phase_delay_s;
        p.duration = duration_for(far, cfg_.v_move);
        announce(p);
        break;
      }
      case FORM: {
        Plan p = next_plan(LEVEL);
        p.t0 = t + cfg_.phase_delay_s;
        p.duration = duration_for(cfg_.test2_extra, cfg_.v_descend);
        announce(p);
        break;
      }
      case LEVEL:
      case MOVE: {
        Plan p = next_plan(FORMED);
        p.t0 = t;
        announce(p);
        break;
      }
      default:
        break;
    }
  }

  Reason team_start_check(const std::vector<const Mate *> &team) const {
    if (test_ == 2) {
      if (cfg_.team_index != 0) return NEED_DRONE1;
      for (const Mate *m : team)
        if (m->r.team_index <= 0 || m->r.team_index > 2) return NEED_DRONE1;
      if (team.size() == 2 && team[0]->r.team_index == team[1]->r.team_index) return NEED_DRONE1;
    }
    for (const Mate *m : team)
      if (std::fabs(m->skew) > cfg_.max_clock_skew_s) return CLOCK;
    const auto me = map_pos();
    if (test_ == 2) {
      for (const Mate *m : team)
        if (!m->r.map_ok || m->r.datum != in_->datum) return DATUM_MISMATCH;
      double low = ground_.z, high = ground_.z;
      for (const Mate *m : team) { low = std::min(low, m->r.z); high = std::max(high, m->r.z); }
      if (high - low > cfg_.max_ground_spread) return GROUND_LEVEL;
    }
    // Ground separation, where positions are comparable (map frame).
    std::vector<std::array<double, 2>> xy;
    if (me) xy.push_back({(*me)[0], (*me)[1]});
    for (const Mate *m : team) if (m->r.map_ok) xy.push_back({m->r.x, m->r.y});
    if (me) {
      for (size_t i = 0; i < xy.size(); ++i)
        for (size_t j = i + 1; j < xy.size(); ++j)
          if (std::hypot(xy[i][0] - xy[j][0], xy[i][1] - xy[j][1]) < cfg_.min_ground_separation) return TOO_CLOSE;
    }
    if (test_ == 2) {
      std::vector<std::pair<int, std::array<double, 2>>> at{{cfg_.team_index, {ground_.x, ground_.y}}};
      for (const Mate *m : team) at.push_back({m->r.team_index, {m->r.x, m->r.y}});
      for (size_t i = 0; i < at.size(); ++i)
        for (size_t j = i + 1; j < at.size(); ++j) {
          const auto ei = slot(at[i].first, ground_.x, ground_.y, ground_.yaw);
          const auto ej = slot(at[j].first, ground_.x, ground_.y, ground_.yaw);
          if (closest_approach(at[i].second, ei, at[j].second, ej) < cfg_.min_separation + 0.2) return SLOTS_CROSS;
        }
    }
    return NONE;
  }

  bool all_settled() const {
    if (!settled() || plan_.phase != state_) return false;
    for (const uint32_t id : members_) {
      const Mate *m = mate(id);
      if (!m || m->age > cfg_.mate_timeout_s || !m->r.settled || m->r.applied != plan_.seq) return false;
    }
    return true;
  }
  std::vector<double> team_heights() const {  // above each one's own take-off point
    std::vector<double> h{seg_ ? seg_->pose(in_->t).z - ground_.z : 0.0};
    for (const uint32_t id : members_)
      if (const Mate *m = mate(id)) h.push_back(m->r.height);
    return h;
  }
  std::vector<double> team_yaws() const {
    std::vector<double> y{seg_ ? seg_->pose(in_->t).yaw : ground_.yaw};
    for (const uint32_t id : members_)
      if (const Mate *m = mate(id)) y.push_back(m->r.yaw);
    return y;
  }
  std::vector<std::pair<int, std::array<double, 2>>> team_xy() const {
    std::vector<std::pair<int, std::array<double, 2>>> v{{cfg_.team_index, {seg_->b.x, seg_->b.y}}};
    for (const uint32_t id : members_)
      if (const Mate *m = mate(id)) v.push_back({m->r.team_index, {m->r.x, m->r.y}});
    return v;
  }

  Plan next_plan(State phase) const {
    Plan p = plan_;
    p.seq = static_cast<uint16_t>(last_plan_seq_ + 1);
    p.phase = phase;
    p.test = test_;
    p.mode = mode_;
    p.duration = 0;
    return p;
  }
  void announce(const Plan &p) {
    last_plan_seq_ = p.seq;
    apply(p);
  }

  // ---------- bookkeeping ----------
  void go(State s, Reason r) {
    if (s != state_) {
      t_state_ = in_->t;
      if (s == LANDING) {
        landed_at_.reset();
        land_fallback_ = false;
        if (cfg_.soft_landing) touchdown();
      }
      if (s == ARMING) offboard_seen_ = false;
      if (s == IDLE || s == READY || s == REFUSED) { abort_hold_ = abort_disarm_ = false; raptor_asked_.reset(); }
    }
    state_ = s;
    reason_ = r;
    last_request_.reset();
  }

  void request(Fc c) {
    const double t = in_->t;
    if (last_request_ && last_request_->first == c && t - last_request_->second < cfg_.command_interval_s) return;
    last_request_ = std::make_pair(c, t);
    fc_ = c;
  }

  Report report(const Outputs &out) const {
    Report r;
    r.stamp = in_->t;
    r.robot_id = cfg_.robot_id;
    r.team_index = cfg_.team_index;
    r.state = state_;
    r.reason = reason_;
    r.test = test_;
    r.seq_done = seq_done_;
    r.mode = mode_;
    r.datum = in_->datum;
    r.armed = in_->armed;
    r.applied = applied_;
    r.settled = (state_ == plan_.phase) && settled();
    const auto m = map_pos();
    r.map_ok = m.has_value();
    if (m) { r.x = (*m)[0]; r.y = (*m)[1]; r.z = (*m)[2]; }
    else { r.x = in_->x; r.y = in_->y; r.z = in_->z; }
    r.yaw = in_->yaw;
    r.height = in_->z - ground_own_z_;
    if (out.setpoint && in_->odom_fresh) {
      const double e = std::clamp((in_->z - out.setpoint->z) * 100.0, -32767.0, 32767.0);
      r.z_error_cm = static_cast<int16_t>(std::lround(e));
    }
    if (leader()) r.plan = plan_;
    r.text = state_name(state_);
    if (test_) r.text = "test " + std::to_string(test_) + ": " + r.text;
    if (reason_ != NONE) r.text += std::string(": ") + reason_text(reason_);
    if (!note_.empty()) r.text += " (" + note_ + ")";
    return r;
  }

  Config cfg_;
  const Inputs *in_{nullptr};
  State state_{IDLE};
  Reason reason_{NONE};
  double t_state_{0};
  uint8_t test_{0}, mode_{0}, seq_done_{0};
  int last_seq_{-1}, start_seq_{-1};
  std::vector<uint32_t> members_;  // the other drones in this test (robot ids)
  uint32_t leader_id_{0};
  double hold_s_{10};
  bool formed_{false}, raptor_failed_{false}, offboard_seen_{false}, abort_hold_{false}, abort_disarm_{false};
  bool have_pos_{false}, land_fallback_{false};
  Pose pos_, ground_;
  double ground_own_z_{0}, land_ground_z_{0};
  std::array<double, 2> fence_{0, 0};
  std::optional<std::array<double, 3>> offset_;
  std::optional<Segment> seg_;
  Plan plan_;
  uint16_t applied_{0}, last_plan_seq_{0};
  std::optional<Command> pending_;
  std::optional<double> landed_at_, raptor_asked_;
  std::optional<std::pair<Fc, double>> last_request_;
  Fc fc_{Fc::NONE};
  std::string note_;
};

}  // namespace castor_supervisor::flight_test
