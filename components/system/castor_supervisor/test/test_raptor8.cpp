#include <gtest/gtest.h>

#include <cmath>

#include "castor_supervisor/raptor8.hpp"

using namespace castor_supervisor::raptor8;

namespace {

constexpr double DT = 0.02;
constexpr int RAPTOR = 23;

Config cfg() {
  Config c;
  c.control_enabled = true;
  return c;
}

// Hovering at 2 m in Position, switch messages fresh.
Inputs hover(double t) {
  Inputs in;
  in.t = t;
  in.vehicle_fresh = true;
  in.armed = true;
  in.landed = false;
  in.nav_state = NAV_POSCTL;
  in.odom_fresh = true;
  in.x = 10.0;
  in.y = -5.0;
  in.z = 2.0;
  in.yaw = 0.5;
  in.command_fresh = true;
  return in;
}

struct Sim {
  Raptor8 sm{cfg()};
  double t{0.0};
  int nav{NAV_POSCTL};
  Outputs last;
  Inputs base(std::optional<bool> sw) {
    Inputs in = hover(t);
    in.nav_state = nav;
    in.switch_on = sw;
    return in;
  }
  Outputs tick(std::optional<bool> sw = std::nullopt) {
    last = sm.step(base(sw));
    t += DT;
    return last;
  }
  Outputs run(double seconds, std::optional<bool> sw = std::nullopt) {
    for (double end = t + seconds; t < end;) tick(sw);
    return last;
  }
  // Off seen, then on: a real switch-on.
  void switch_on() {
    tick(false);
    tick(true);
  }
};

}  // namespace

TEST(Raptor8, OnWithoutAnOffFirstDoesNothing) {
  // A node that starts while the switch is already on must not take off on its own.
  Sim s;
  for (int i = 0; i < 50; ++i) EXPECT_EQ(s.tick(true).state, OFF);
  s.tick(false);
  EXPECT_EQ(s.tick(true).state, ENGAGING);
}

TEST(Raptor8, ChecksAtSwitchOn) {
  const auto refused = [](Inputs in, Config c = cfg()) {
    Raptor8 sm(c);
    in.switch_on = false;
    sm.step(in);
    in.switch_on = true;
    in.t += DT;
    return sm.step(in);
  };
  Config off = cfg();
  off.control_enabled = false;
  EXPECT_EQ(refused(hover(0), off).reason, NO_CONTROL);
  Inputs in = hover(0);
  in.armed = false;
  EXPECT_EQ(refused(in).reason, NOT_ARMED);
  in = hover(0);
  in.landed = true;
  EXPECT_EQ(refused(in).reason, LANDED);
  in = hover(0);
  in.z = 1.2;
  auto out = refused(in);
  EXPECT_EQ(out.state, REFUSED);
  EXPECT_EQ(out.reason, TOO_LOW);
  EXPECT_NE(out.text.find("1.2 m"), std::string::npos);
  in = hover(0);
  in.nav_state = 1;  // Altitude
  EXPECT_EQ(refused(in).reason, WRONG_MODE);
  in = hover(0);
  in.failsafe = true;
  EXPECT_EQ(refused(in).reason, FAILSAFE);
  in = hover(0);
  in.nav_state = NAV_AUTO_LOITER;  // Hold is fine too
  EXPECT_EQ(refused(in).state, ENGAGING);
}

TEST(Raptor8, RefusedStaysUntilOff) {
  Sim s;
  s.nav = 1;
  s.switch_on();
  EXPECT_EQ(s.last.state, REFUSED);
  s.nav = NAV_POSCTL;  // fixed, but the switch has to go off and on again
  EXPECT_EQ(s.run(2.0, true).state, REFUSED);
  EXPECT_FALSE(s.last.setpoint);
  EXPECT_EQ(s.tick(false).state, OFF);
  EXPECT_EQ(s.tick(true).state, ENGAGING);
}

TEST(Raptor8, FullFlight) {
  Sim s;
  s.switch_on();
  ASSERT_EQ(s.last.state, ENGAGING);
  // Streams the start point first, then asks for RAPTOR once, then again a second later.
  ASSERT_TRUE(s.last.setpoint);
  EXPECT_NEAR(s.last.setpoint->x, 10.0, 1e-9);
  EXPECT_NEAR(s.last.setpoint->y, -5.0, 1e-9);
  EXPECT_NEAR(s.last.setpoint->z, 2.0, 1e-9);
  EXPECT_NEAR(s.last.setpoint->yaw, 0.5, 1e-9);
  int raptor_requests = 0;
  for (int i = 0; i < 70; ++i) raptor_requests += s.tick().command == Command::RAPTOR;
  EXPECT_EQ(raptor_requests, 1);
  EXPECT_EQ(s.last.state, ENGAGING);

  s.nav = RAPTOR;
  EXPECT_EQ(s.tick().state, FLYING);

  // Two laps: continuous, never faster than ~1.5 m/s, flat, always within the 4 x 2 m box.
  Setpoint prev = *s.last.setpoint;
  double vmax = 0, step_max = 0;
  for (double end = s.t + 30; s.t < end;) {
    s.tick();
    ASSERT_EQ(s.last.state, FLYING);
    const Setpoint p = *s.last.setpoint;
    step_max = std::max(step_max, std::hypot(p.x - prev.x, p.y - prev.y));
    vmax = std::max(vmax, std::hypot(p.vx, p.vy));
    EXPECT_NEAR(p.z, 2.0, 1e-9);
    EXPECT_NEAR(p.yaw, 0.5, 1e-9);
    EXPECT_LE(std::hypot(p.x - 10.0, p.y + 5.0), 2.0 + 1e-6);
    prev = p;
  }
  EXPECT_LT(vmax, 1.55);
  EXPECT_GT(vmax, 1.4);
  EXPECT_LT(step_max, 1.55 * DT + 1e-3);
  EXPECT_GE(s.last.laps, 2);
  EXPECT_NE(s.last.text.find("lap"), std::string::npos);

  // Off: on to the centre, braking into it, then asks for Position.
  const double t_off = s.t;
  EXPECT_EQ(s.tick(false).state, RETURNING);
  Setpoint back = *s.last.setpoint;
  while (s.last.state == RETURNING) {
    s.tick();
    ASSERT_LT(s.t, 60);
    const Setpoint p = *s.last.setpoint;
    EXPECT_LT(std::hypot(p.vx, p.vy), 1.55);
    EXPECT_LT(std::hypot(p.x - back.x, p.y - back.y), 1.55 * DT + 1e-3);  // no jump on the way back either
    back = p;
  }
  ASSERT_EQ(s.last.state, LEAVING);
  EXPECT_LT(s.t - t_off, 12.0 / 2 + 2.0 + 0.1);  // at most half a lap plus the braking
  EXPECT_NEAR(s.last.setpoint->x, 10.0, 1e-6);
  EXPECT_NEAR(s.last.setpoint->y, -5.0, 1e-6);
  EXPECT_NEAR(std::hypot(s.last.setpoint->vx, s.last.setpoint->vy), 0.0, 1e-9);
  Outputs o = s.last;
  int position_requests = o.command == Command::POSITION;
  for (int i = 0; i < 10; ++i) position_requests += s.tick().command == Command::POSITION;
  EXPECT_EQ(position_requests, 1);
  s.nav = NAV_POSCTL;
  s.run(0.5);
  EXPECT_EQ(s.last.state, OFF);
  EXPECT_FALSE(s.last.setpoint);
}

TEST(Raptor8, ModeChangeAbortsAndNeverRetries) {
  Sim s;
  s.switch_on();
  s.run(0.6);
  s.nav = RAPTOR;
  s.run(5.0);
  ASSERT_EQ(s.last.state, FLYING);
  s.nav = NAV_POSCTL;  // the pilot flips the RC switch
  EXPECT_EQ(s.tick().state, ABORTED);
  EXPECT_EQ(s.last.reason, MODE_CHANGED);
  for (int i = 0; i < 300; ++i) {
    s.tick(true);  // the app keeps saying "on"
    EXPECT_EQ(s.last.state, ABORTED);
    EXPECT_FALSE(s.last.setpoint);
    EXPECT_EQ(s.last.command, Command::NONE);
  }
  EXPECT_EQ(s.tick(false).state, OFF);
}

TEST(Raptor8, FailsafeAborts) {
  Sim s;
  s.switch_on();
  s.run(0.6);
  s.nav = RAPTOR;
  s.run(3.0);
  Inputs in = s.base(std::nullopt);
  in.failsafe = true;
  const Outputs out = s.sm.step(in);
  EXPECT_EQ(out.state, ABORTED);
  EXPECT_EQ(out.reason, FAILSAFE);
  EXPECT_FALSE(out.setpoint);
}

TEST(Raptor8, PX4NeverSwitchesToRaptor) {
  Sim s;
  s.switch_on();
  s.run(3.5);
  EXPECT_EQ(s.last.state, REFUSED);
  EXPECT_EQ(s.last.reason, NO_RAPTOR);
  EXPECT_FALSE(s.last.setpoint);
}

TEST(Raptor8, LostCommandFliesBackAndLeaves) {
  Sim s;
  s.switch_on();
  s.run(0.6);
  s.nav = RAPTOR;
  s.run(7.0);
  ASSERT_EQ(s.last.state, FLYING);
  // Commands stop arriving.
  Outputs out;
  for (int i = 0; i < 1000 && s.sm.state() != LEAVING; ++i) {
    Inputs in = s.base(std::nullopt);
    in.command_fresh = false;
    out = s.sm.step(in);
    s.t += DT;
  }
  ASSERT_EQ(out.state, LEAVING);
  s.nav = NAV_POSCTL;
  for (int i = 0; i < 20; ++i) {
    Inputs in = s.base(std::nullopt);
    in.command_fresh = false;
    out = s.sm.step(in);
    s.t += DT;
  }
  EXPECT_EQ(out.state, ABORTED);
  EXPECT_EQ(out.reason, COMMAND_LOST);
}

TEST(Raptor8, HoldWhenPositionIsRefused) {
  Sim s;
  s.switch_on();
  s.run(0.6);
  s.nav = RAPTOR;
  s.tick();
  s.tick(false);
  s.run(0.5);
  ASSERT_EQ(s.last.state, LEAVING);
  bool hold = false;
  for (int i = 0; i < 200; ++i) hold |= s.tick().command == Command::HOLD;
  EXPECT_TRUE(hold);
  s.run(4.0);
  EXPECT_EQ(s.last.state, ABORTED);
  EXPECT_EQ(s.last.reason, POSITION_REFUSED);
}

TEST(Raptor8, SwitchedOnAgainOnTheWayBack) {
  Sim s;
  s.switch_on();
  s.run(0.6);
  s.nav = RAPTOR;
  s.run(6.0);
  s.tick(false);
  ASSERT_EQ(s.last.state, RETURNING);
  EXPECT_EQ(s.tick(true).state, FLYING);
  s.run(2.0);
  EXPECT_EQ(s.last.state, FLYING);
}

TEST(Raptor8, OffAtAnyMomentEndsAtTheCentreWithoutAJump) {
  for (double fly = 0.0; fly < 14.0; fly += 0.37) {
    Sim s;
    s.switch_on();
    s.run(0.6);
    s.nav = RAPTOR;
    s.run(fly);
    const double t_off = s.t;
    Setpoint prev = *s.last.setpoint;
    s.tick(false);
    while (s.last.state == RETURNING) {
      const Setpoint p = *s.last.setpoint;
      ASSERT_LT(std::hypot(p.x - prev.x, p.y - prev.y), 1.55 * DT + 1e-3) << "switched off after " << fly << " s";
      prev = p;
      s.tick();
    }
    ASSERT_EQ(s.last.state, LEAVING) << fly;
    EXPECT_LT(s.t - t_off, 9.0) << fly;  // half a lap at full speed is 6 s
    EXPECT_NEAR(s.last.setpoint->x, 10.0, 1e-6) << fly;
    EXPECT_NEAR(s.last.setpoint->y, -5.0, 1e-6) << fly;
    EXPECT_LT(std::hypot(s.last.setpoint->x - prev.x, s.last.setpoint->y - prev.y), 1.55 * DT + 1e-3) << fly;
  }
}
