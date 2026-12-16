// TEMPORARY (feat/flight-tests): the flight tests flown by a team of simple simulated drones. Each drone runs its own
// FlightTest; they hear each other's reports at 10 Hz, as over the bridge. The vehicle model: PX4 follows the
// setpoint with a 0.3 s lag in Offboard or RAPTOR, Land comes down at 0.7 m/s (PX4's MPC_LAND_SPEED), Hold stays put.

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <map>
#include <vector>

#include "castor_supervisor/flight_test.hpp"

using namespace castor_supervisor::flight_test;

namespace {

constexpr int NAV_POSCTL = 2;
constexpr double DT = 0.02;

struct Drone {
  Config cfg;
  FlightTest ft{Config{}};
  // the vehicle, in its own frame
  double x{0}, y{0}, z{0}, yaw{0}, ground{0};
  std::array<double, 3> offset{0, 0, 0};  // its own frame's origin in the map frame
  bool armed{false}, landed{true}, failsafe{false}, fresh{true}, can_arm{true}, has_map{true};
  int nav{NAV_POSCTL};
  uint16_t datum{0x1a2b};
  bool silent{false};          // its reports stop reaching the others
  std::optional<Command> cmd;  // delivered on the next step
  Outputs out;
  Report heard;                // what the others last heard from it
  double heard_at{-1};
  std::vector<Fc> requests;
  double max_z{-1e9};
  double left_ground_at{-1};
  double max_descent_rate{0};
  bool detector_stuck{false};  // PX4's land detector never says landed in Offboard (height estimate off)
  double touchdown_speed{-1};  // vertical speed when it reached the ground [m/s]
  double lowest_setpoint{1e9}; // over the ground [m]

  double map_x() const { return x + offset[0]; }
  double map_y() const { return y + offset[1]; }
  double map_z() const { return z + offset[2]; }
};

class Team {
public:
  double t{1000.0};
  std::vector<Drone> d;

  // Drone i (0-based) is robot i+1 in team slot i. Positions in the map frame; yaw ENU.
  void add(double mx, double my, double mz, double yaw, std::array<double, 3> offset, bool control = true) {
    Drone x;
    x.cfg.robot_id = static_cast<uint32_t>(d.size() + 1);
    x.cfg.team_index = static_cast<int>(d.size());
    x.cfg.control_enabled = control;
    x.ft = FlightTest(x.cfg);
    x.offset = offset;
    x.x = mx - offset[0];
    x.y = my - offset[1];
    x.z = x.ground = mz - offset[2];
    x.yaw = yaw;
    d.push_back(x);
  }

  // Three drones on the ground in the triangle's places: drone 1 facing north at (10, 20), drone 2 behind-left,
  // drone 3 behind-right; each with its own frame somewhere else.
  static Team triangle() {
    Team team;
    const double n = M_PI / 2;
    team.add(10.0, 20.0, 0.1, n, {3.0, -4.0, 0.5});
    team.add(8.0, 17.0, 0.0, n + 0.3, {-6.0, 2.0, -0.4});
    team.add(12.0, 17.2, -0.1, n - 0.5, {12.0, 9.0, 0.2});
    return team;
  }

  void send(Command c, std::vector<uint32_t> to = {}) {
    if (c.cmd == Cmd::START && c.members.empty())
      for (const auto &x : d) c.members.push_back(x.cfg.robot_id);
    for (size_t i = 0; i < d.size(); ++i)
      if (to.empty() || std::find(to.begin(), to.end(), d[i].cfg.robot_id) != to.end()) d[i].cmd = c;
  }
  void start(int test, int mode = 0, double hold_s = 5.0, std::vector<uint32_t> members = {}) {
    Command c;
    c.seq = ++seq;
    c.cmd = Cmd::START;
    c.test = test;
    c.mode = mode;
    c.hold_s = hold_s;
    c.members = members;
    send(c, members);
  }
  void simple(Cmd what) {
    Command c;
    c.seq = ++seq;
    c.cmd = what;
    send(c);
  }
  void move(int dir, double dist) {
    Command c;
    c.seq = ++seq;
    c.cmd = Cmd::MOVE;
    c.dir = dir;
    c.dist = dist;
    send(c);
  }

  void step() {
    t += DT;
    const bool publish = std::fmod(std::round(t / DT), 5.0) == 0.0;  // 10 Hz
    for (size_t i = 0; i < d.size(); ++i) {
      Drone &me = d[i];
      Inputs in;
      in.t = t;
      in.vehicle_fresh = me.fresh;
      in.armed = me.armed;
      in.landed = me.landed;
      in.failsafe = me.failsafe;
      in.nav_state = me.nav;
      in.odom_fresh = true;
      in.x = me.x;
      in.y = me.y;
      in.z = me.z;
      in.yaw = me.yaw;
      if (me.has_map) {
        in.offset = me.offset;
        in.datum = me.datum;
      }
      in.command = me.cmd;
      me.cmd.reset();
      for (size_t j = 0; j < d.size(); ++j) {
        if (j == i || d[j].heard_at < 0) continue;
        in.mates.push_back({d[j].heard, t - d[j].heard_at, 0.0});
      }
      me.out = me.ft.step(in);
      if (me.out.fc != Fc::NONE) me.requests.push_back(me.out.fc);
    }
    for (auto &me : d) {
      fly(me);
      if (publish && !me.silent) {
        me.heard = me.out.report;
        me.heard_at = t;
      }
    }
  }

  void run(double seconds, const std::function<bool()> &until = nullptr) {
    const double end = t + seconds;
    while (t < end) {
      step();
      if (until && until()) return;
    }
  }
  void configure(const std::function<void(Config &)> &f) {
    for (auto &x : d) {
      f(x.cfg);
      x.ft = FlightTest(x.cfg);
    }
  }
  bool all(State s) const {
    for (const auto &x : d)
      if (x.ft.state() != s) return false;
    return true;
  }

private:
  int seq{0};

  void fly(Drone &me) {
    switch (me.out.fc) {
      case Fc::OFFBOARD: me.nav = NAV_OFFBOARD; break;
      case Fc::RAPTOR: me.nav = 23; break;
      case Fc::ARM:
        if (me.can_arm && me.nav == NAV_OFFBOARD) me.armed = true;
        break;
      case Fc::DISARM:
        if (me.landed) me.armed = false;
        break;
      case Fc::LAND: me.nav = NAV_AUTO_LAND; break;
      case Fc::HOLD: me.nav = NAV_AUTO_LOITER; break;
      case Fc::NONE: break;
    }
    const double z0 = me.z;
    if (me.armed && (me.nav == NAV_OFFBOARD || me.nav == 23) && me.out.setpoint) {
      const auto &s = *me.out.setpoint;
      const double k = DT / 0.3;
      me.x += (s.x - me.x) * k;
      me.y += (s.y - me.y) * k;
      me.z += (s.z - me.z) * k;
      me.yaw += wrap(s.yaw - me.yaw) * k;
    } else if (me.armed && me.nav == NAV_AUTO_LAND) {
      me.z -= 0.7 * DT;
    }
    if (me.armed && me.out.setpoint) me.lowest_setpoint = std::min(me.lowest_setpoint, me.out.setpoint->z - me.ground);
    me.z = std::max(me.z, me.ground);
    if (me.z <= me.ground && z0 > me.ground && me.left_ground_at >= 0) me.touchdown_speed = (z0 - me.z) / DT;
    me.landed = me.z < me.ground + 0.02 && !(me.detector_stuck && me.nav != NAV_AUTO_LAND);
    if (!me.landed && me.left_ground_at < 0) me.left_ground_at = t;
    me.max_z = std::max(me.max_z, me.z - me.ground);
    if (me.nav != NAV_AUTO_LAND) me.max_descent_rate = std::max(me.max_descent_rate, (z0 - me.z) / DT);
  }
};

}  // namespace

// ---------------------------------------------------------------- pieces

TEST(FlightTestParts, ParsesTheAppsCommands) {
  auto c = parse_command("test 7 start 2 1 15");
  ASSERT_TRUE(c);
  EXPECT_EQ(c->seq, 7);
  EXPECT_EQ(c->cmd, Cmd::START);
  EXPECT_EQ(c->test, 2);
  EXPECT_EQ(c->mode, 1);
  EXPECT_DOUBLE_EQ(c->hold_s, 15);
  c = parse_command("test 8 move left 10.5");
  ASSERT_TRUE(c);
  EXPECT_EQ(c->cmd, Cmd::MOVE);
  EXPECT_EQ(c->dir, LEFT);
  EXPECT_DOUBLE_EQ(c->dist, 10.5);
  EXPECT_EQ(parse_command("test 9 hold")->cmd, Cmd::HOLD);
  EXPECT_EQ(parse_command("test 10 land")->cmd, Cmd::LAND);
  EXPECT_EQ(parse_command("test 11 abort")->cmd, Cmd::ABORT);
  EXPECT_FALSE(parse_command("figure8"));
  EXPECT_FALSE(parse_command("test 12 start 3 0 10"));   // no test 3
  EXPECT_FALSE(parse_command("test 13 move up 5"));
  EXPECT_FALSE(parse_command("test 14 jump"));
  EXPECT_FALSE(parse_command("test 300 hold"));
}

TEST(FlightTestParts, QuinticStartsAndStopsAtRest) {
  EXPECT_DOUBLE_EQ(quintic(0, 0, 10).first, 0.0);
  EXPECT_DOUBLE_EQ(quintic(5, 0, 10).first, 0.5);
  EXPECT_DOUBLE_EQ(quintic(10, 0, 10).first, 1.0);
  EXPECT_DOUBLE_EQ(quintic(0, 0, 10).second, 0.0);
  EXPECT_DOUBLE_EQ(quintic(10, 0, 10).second, 0.0);
  // peak speed of a 4 m climb at 0.5 m/s
  const double dur = duration_for(4.0, 0.5);
  EXPECT_NEAR(4.0 * quintic(dur / 2, 0, dur).second, 0.5, 1e-9);
}

TEST(FlightTestParts, ClosestApproachOfTwoStraightPaths) {
  // head-on swap: they meet
  EXPECT_NEAR(closest_approach({0, 0}, {4, 0}, {4, 0}, {0, 0}), 0.0, 1e-9);
  // parallel 3 m apart
  EXPECT_NEAR(closest_approach({0, 0}, {5, 0}, {0, 3}, {5, 3}), 3.0, 1e-9);
}

TEST(FlightTestParts, TriangleSlotsAreThreeMetresApart) {
  FlightTest f{Config{}};
  const double psi = 0.7;
  const auto a = f.slot(0, 1, 2, psi), b = f.slot(1, 1, 2, psi), c = f.slot(2, 1, 2, psi);
  EXPECT_NEAR(std::hypot(a[0] - b[0], a[1] - b[1]), 3.0, 1e-9);
  EXPECT_NEAR(std::hypot(b[0] - c[0], b[1] - c[1]), 3.0, 1e-9);
  EXPECT_NEAR(std::hypot(a[0] - c[0], a[1] - c[1]), 3.0, 1e-9);
  // drone 2 is to the left of the heading, drone 3 to the right
  const double fx = std::cos(psi), fy = std::sin(psi);
  EXPECT_GT(fx * (b[1] - a[1]) - fy * (b[0] - a[0]), 0.0);
  EXPECT_LT(fx * (c[1] - a[1]) - fy * (c[0] - a[0]), 0.0);
}

// ---------------------------------------------------------------- test 1

TEST(FlightTest1, TheTeamTakesOffTogetherHoversAndLandsSlowly) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 5.0);
  team.run(120.0, [&] { return team.all(DONE); });
  ASSERT_TRUE(team.all(DONE)) << team.d[0].out.report.text;
  double first = 1e9, last = -1e9;
  for (const auto &x : team.d) {
    EXPECT_NEAR(x.max_z, 3.0, 0.1) << "robot " << x.cfg.robot_id;
    EXPECT_FALSE(x.armed);
    EXPECT_LT(x.max_descent_rate, 0.35);
    EXPECT_GT(x.touchdown_speed, 0.0);
    EXPECT_LT(x.touchdown_speed, 0.25) << "robot " << x.cfg.robot_id << " touched down hard";
    EXPECT_GE(x.lowest_setpoint, -0.5 - 1e-6) << "the reference went too far under the ground";
    EXPECT_EQ(std::count(x.requests.begin(), x.requests.end(), Fc::LAND), 0) << "PX4 Land was not needed";
    first = std::min(first, x.left_ground_at);
    last = std::max(last, x.left_ground_at);
  }
  EXPECT_LT(last - first, 0.1) << "the drones left the ground at different times";
}

TEST(FlightTest1, NotLandedInOffboardFallsBackToPx4Land) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 2.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  ASSERT_TRUE(team.all(HOVER));
  team.d[1].detector_stuck = true;
  team.run(120.0, [&] { return team.all(DONE); });
  ASSERT_TRUE(team.all(DONE)) << team.d[1].out.report.text;
  EXPECT_GT(std::count(team.d[1].requests.begin(), team.d[1].requests.end(), Fc::LAND), 0);
  EXPECT_GE(team.d[1].lowest_setpoint, -0.5 - 1e-6);
  EXPECT_FALSE(team.d[1].armed);
  EXPECT_EQ(std::count(team.d[0].requests.begin(), team.d[0].requests.end(), Fc::LAND), 0);
}

TEST(FlightTest1, WithoutSoftLandingPx4LandsTheLastPart) {
  Team team = Team::triangle();
  team.configure([](Config &c) { c.soft_landing = false; });
  team.run(1.0);
  team.start(1, 0, 2.0);
  team.run(120.0, [&] { return team.all(DONE); });
  ASSERT_TRUE(team.all(DONE));
  for (const auto &x : team.d) EXPECT_GT(std::count(x.requests.begin(), x.requests.end(), Fc::LAND), 0);
}

TEST(FlightTest1, FlysToTheConfiguredHeight) {
  Team team = Team::triangle();
  team.configure([](Config &c) { c.test1_height = 5.0; });
  team.run(1.0);
  team.start(1, 0, 2.0);
  team.run(150.0, [&] { return team.all(DONE); });
  ASSERT_TRUE(team.all(DONE));
  for (const auto &x : team.d) EXPECT_NEAR(x.max_z, 5.0, 0.1) << "robot " << x.cfg.robot_id;
}

TEST(FlightTest1, APilotTakingOverInTheTouchdownAborts) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 2.0);
  team.run(120.0, [&] { return team.d[0].ft.state() == LANDING; });
  ASSERT_EQ(team.d[0].ft.state(), LANDING);
  team.d[0].nav = NAV_POSCTL;
  team.run(0.5);
  EXPECT_EQ(team.d[0].ft.state(), ABORTED);
  EXPECT_EQ(std::count(team.d[0].requests.begin(), team.d[0].requests.end(), Fc::LAND), 0);
}

TEST(FlightTest1, OneDroneAloneLeadsItself) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 2.0, {2});
  team.run(90.0, [&] { return team.d[1].ft.state() == DONE; });
  EXPECT_EQ(team.d[1].ft.state(), DONE) << team.d[1].out.report.text;
  EXPECT_NEAR(team.d[1].max_z, 3.0, 0.1);
  EXPECT_EQ(team.d[0].ft.state(), IDLE);
  EXPECT_FALSE(team.d[0].armed);
  EXPECT_EQ(team.d[2].ft.state(), IDLE);
}

TEST(FlightTest1, HoversInRaptorAndComesDownInOffboard) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 1, 8.0);
  team.run(60.0, [&] { return team.all(HOVER) && team.d[0].nav == 23 && team.d[1].nav == 23 && team.d[2].nav == 23; });
  for (const auto &x : team.d) EXPECT_EQ(x.nav, 23) << "robot " << x.cfg.robot_id << " not in RAPTOR";
  team.run(30.0, [&] { return team.all(DESCEND); });
  team.run(3.0);
  for (const auto &x : team.d) EXPECT_EQ(x.nav, NAV_OFFBOARD) << "robot " << x.cfg.robot_id << " still in RAPTOR";
  team.run(90.0, [&] { return team.all(DONE); });
  EXPECT_TRUE(team.all(DONE));
}

TEST(FlightTest1, LandFromTheAppCutsTheHoverShort) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 60.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  ASSERT_TRUE(team.all(HOVER));
  team.simple(Cmd::LAND);
  team.run(2.0);
  EXPECT_TRUE(team.all(DESCEND));
  team.run(60.0, [&] { return team.all(DONE); });
  EXPECT_TRUE(team.all(DONE));
}

// ---------------------------------------------------------------- refusals: nothing arms

TEST(FlightTestStart, ATeammateThatRefusesStopsEveryone) {
  Team team = Team::triangle();
  team.d[2].cfg.control_enabled = false;
  team.d[2].ft = FlightTest(team.d[2].cfg);
  team.run(1.0);
  team.start(1);
  team.run(5.0);
  EXPECT_EQ(team.d[2].ft.state(), REFUSED);
  EXPECT_EQ(team.d[2].out.report.reason, NO_CONTROL);
  EXPECT_EQ(team.d[0].ft.state(), REFUSED);
  EXPECT_EQ(team.d[0].out.report.reason, TEAM_REFUSED);
  EXPECT_EQ(team.d[1].ft.state(), REFUSED);
  for (const auto &x : team.d) EXPECT_FALSE(x.armed);
}

TEST(FlightTestStart, AMissingTeammateTimesOut) {
  Team team = Team::triangle();
  team.d[2].silent = true;
  team.run(1.0);
  team.start(1);
  team.run(15.0);
  EXPECT_EQ(team.d[0].ft.state(), REFUSED);
  EXPECT_EQ(team.d[0].out.report.reason, TEAM_MISSING);
  EXPECT_EQ(team.d[1].ft.state(), REFUSED);
  for (const auto &x : team.d) EXPECT_FALSE(x.armed);
}

TEST(FlightTestStart, RefusesWhenAlreadyFlying) {
  Team team = Team::triangle();
  team.d[1].z += 1.0;  // hovering
  team.run(1.0);
  team.start(1);
  team.run(0.1);
  EXPECT_EQ(team.d[1].ft.state(), REFUSED);
  EXPECT_EQ(team.d[1].out.report.reason, NOT_LANDED);
}

TEST(FlightTestStart, Test2NeedsOneDatum) {
  Team team = Team::triangle();
  team.d[2].datum = 0x7777;
  team.run(1.0);
  team.start(2);
  team.run(5.0);
  EXPECT_EQ(team.d[0].ft.state(), REFUSED);
  EXPECT_EQ(team.d[0].out.report.reason, DATUM_MISMATCH);
}

TEST(FlightTestStart, Test2NeedsAMap) {
  Team team = Team::triangle();
  team.d[1].has_map = false;
  team.run(1.0);
  team.start(2);
  team.run(0.1);
  EXPECT_EQ(team.d[1].ft.state(), REFUSED);
  EXPECT_EQ(team.d[1].out.report.reason, NO_MAP);
}

TEST(FlightTestStart, Test2NeedsOneGroundLevel) {
  Team team = Team::triangle();
  team.d[2].z -= 0.5;  // half a metre lower in the map frame than the others
  team.d[2].ground = team.d[2].z;
  team.run(1.0);
  team.start(2);
  team.run(5.0);
  EXPECT_EQ(team.d[0].out.report.reason, GROUND_LEVEL);
}

TEST(FlightTestStart, Test2RefusesSwappedDrones) {
  Team swapped;
  const double n = M_PI / 2;
  swapped.add(10.0, 20.0, 0.0, n, {0, 0, 0});
  swapped.add(12.0, 17.0, 0.0, n, {0, 0, 0});  // drone 2 behind-right: its slot is behind-left
  swapped.add(8.0, 17.0, 0.0, n, {0, 0, 0});
  swapped.run(1.0);
  swapped.start(2);
  swapped.run(5.0);
  EXPECT_EQ(swapped.d[0].ft.state(), REFUSED);
  EXPECT_EQ(swapped.d[0].out.report.reason, SLOTS_CROSS);
}

TEST(FlightTestStart, ArmingFailureKeepsEveryoneOnTheGround) {
  Team team = Team::triangle();
  team.d[2].can_arm = false;
  team.run(1.0);
  team.start(1);
  team.run(15.0);
  EXPECT_EQ(team.d[2].ft.state(), ABORTED);
  EXPECT_EQ(team.d[2].out.report.reason, ARM_FAILED);
  for (int i : {0, 1}) {
    EXPECT_EQ(team.d[i].ft.state(), ABORTED);
    EXPECT_EQ(team.d[i].out.report.reason, TEAM_NOT_ARMED);
  }
  for (const auto &x : team.d) {
    EXPECT_LT(x.max_z, 0.05) << "robot " << x.cfg.robot_id << " left the ground";
    EXPECT_FALSE(x.armed);
  }
}

// ---------------------------------------------------------------- test 2

namespace {
void expect_triangle(const Team &team, double ax, double ay, double psi, double level) {
  FlightTest f{Config{}};
  for (const auto &x : team.d) {
    const auto s = f.slot(x.cfg.team_index, ax, ay, psi);
    EXPECT_NEAR(x.map_x(), s[0], 0.1) << "robot " << x.cfg.robot_id;
    EXPECT_NEAR(x.map_y(), s[1], 0.1) << "robot " << x.cfg.robot_id;
    EXPECT_NEAR(x.map_z(), level, 0.05) << "robot " << x.cfg.robot_id;
    EXPECT_NEAR(wrap(x.yaw - psi), 0.0, 0.05) << "robot " << x.cfg.robot_id;
  }
}
}  // namespace

TEST(FlightTest2, FormsTheTriangleMovesAndLands) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(2);
  team.run(150.0, [&] { return team.all(FORMED); });
  ASSERT_TRUE(team.all(FORMED)) << team.d[0].out.report.text << " / " << team.d[1].out.report.text << " / "
                                << team.d[2].out.report.text;
  const double n = M_PI / 2, level = 0.0 + 3.0;  // mean ground level 0.0 in the map frame
  for (const auto &x : team.d) EXPECT_NEAR(x.max_z + x.ground + x.offset[2], level + 1.0, 0.1);  // formed at +4 m
  expect_triangle(team, 10.0, 20.0, n, level);

  team.move(FORWARD, 10.0);
  team.run(60.0, [&] { return team.all(MOVE); });
  team.run(60.0, [&] { return team.all(FORMED); });
  ASSERT_TRUE(team.all(FORMED));
  expect_triangle(team, 10.0, 30.0, n, level);

  team.move(RIGHT, 4.0);
  team.run(60.0, [&] { return team.all(MOVE); });
  team.run(60.0, [&] { return team.all(FORMED); });
  expect_triangle(team, 14.0, 30.0, n, level);

  team.simple(Cmd::LAND);
  team.run(90.0, [&] { return team.all(DONE); });
  EXPECT_TRUE(team.all(DONE));
  for (const auto &x : team.d) EXPECT_FALSE(x.armed);
}

TEST(FlightTest2, HoldStopsTheMoveAndTheTeamCanLand) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(2);
  team.run(150.0, [&] { return team.all(FORMED); });
  ASSERT_TRUE(team.all(FORMED));
  team.move(FORWARD, 10.0);
  team.run(10.0);
  ASSERT_TRUE(team.all(MOVE));
  team.simple(Cmd::HOLD);
  team.run(1.0);
  EXPECT_TRUE(team.all(HELD));
  team.run(2.0);
  std::vector<double> y;
  for (const auto &x : team.d) y.push_back(x.map_y());
  team.run(3.0);
  for (size_t i = 0; i < team.d.size(); ++i) EXPECT_NEAR(team.d[i].map_y(), y[i], 0.02) << "still moving";
  EXPECT_GT(y[0], 21.0);
  EXPECT_LT(y[0], 29.0);
  // a move from the hold carries on from there
  team.move(BACK, 2.0);
  team.run(30.0, [&] { return team.all(FORMED); });
  EXPECT_TRUE(team.all(FORMED));
  team.simple(Cmd::LAND);
  team.run(90.0, [&] { return team.all(DONE); });
  EXPECT_TRUE(team.all(DONE));
}

TEST(FlightTest2, MovesOutOfRangeAreIgnored) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(2);
  team.run(150.0, [&] { return team.all(FORMED); });
  team.move(FORWARD, 25.0);
  team.run(3.0);
  EXPECT_TRUE(team.all(FORMED));
  expect_triangle(team, 10.0, 20.0, M_PI / 2, 3.0);
}

// ---------------------------------------------------------------- safety in the air

TEST(FlightTestSafety, APilotTakingOverAbortsThatDroneAndTheOthersHold) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 60.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  team.d[1].nav = NAV_POSCTL;  // RC switch
  team.run(1.0);
  EXPECT_EQ(team.d[1].ft.state(), ABORTED);
  EXPECT_EQ(team.d[1].out.report.reason, MODE_CHANGED);
  EXPECT_FALSE(team.d[1].out.setpoint);
  EXPECT_EQ(team.d[0].ft.state(), HELD);
  EXPECT_EQ(team.d[2].ft.state(), HELD);
  team.simple(Cmd::LAND);
  team.run(60.0, [&] { return team.d[0].ft.state() == DONE && team.d[2].ft.state() == DONE; });
  EXPECT_EQ(team.d[0].ft.state(), DONE);
  EXPECT_EQ(team.d[2].ft.state(), DONE);
  EXPECT_EQ(team.d[1].nav, NAV_POSCTL);  // nothing sent to the drone the pilot has
}

TEST(FlightTestSafety, ASilentTeammateHoldsTheTeamThenTheyComeDownAlone) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 60.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  team.d[2].silent = true;
  team.run(2.0);
  EXPECT_EQ(team.d[0].ft.state(), HELD);
  EXPECT_EQ(team.d[0].out.report.reason, TEAM_SILENT);
  EXPECT_EQ(team.d[1].ft.state(), HELD);
  team.run(60.0, [&] { return team.d[0].ft.state() == DONE && team.d[1].ft.state() == DONE; });
  EXPECT_EQ(team.d[0].ft.state(), DONE);
  EXPECT_EQ(team.d[1].ft.state(), DONE);
}

TEST(FlightTestSafety, AbortInTheAirHandsOverToPx4Hold) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 60.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  team.simple(Cmd::ABORT);
  team.run(0.5);
  for (const auto &x : team.d) {
    EXPECT_EQ(x.ft.state(), ABORTED);
    EXPECT_EQ(x.nav, NAV_AUTO_LOITER);
    EXPECT_FALSE(x.out.setpoint);
  }
}

TEST(FlightTestSafety, DronesTooCloseHold) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(2);
  team.run(150.0, [&] { return team.all(FORMED); });
  ASSERT_TRUE(team.all(FORMED));
  // a gust pushes drone 3 1.5 m towards drone 2
  team.d[2].x -= 1.5;
  team.run(1.0);
  EXPECT_TRUE(team.all(HELD));
}

TEST(FlightTestSafety, ARepeatedCommandIsTakenOnce) {
  Team team = Team::triangle();
  team.run(1.0);
  team.start(1, 0, 60.0);
  team.run(60.0, [&] { return team.all(HOVER); });
  Command land;
  land.seq = 99;
  land.cmd = Cmd::LAND;
  team.send(land);
  team.run(40.0, [&] { return team.all(DONE); });
  ASSERT_TRUE(team.all(DONE));
  // the same start again (a late repeat) does nothing; a new one starts
  Command again;
  again.seq = 99;
  again.cmd = Cmd::START;
  again.test = 1;
  team.send(again);
  team.run(1.0);
  EXPECT_TRUE(team.all(DONE));
}
