#!/usr/bin/env python3
"""The payload's ESP32-S3 and the ground LoRa receiver, simulated, as one TCP port.

On the aircraft two ESP32-S3 boards carry this link:

  on the payload   builds a 0xCA status frame once a second from every drone's
                   `localization/payload_link` and `system/raptor`, and sends it over LoRa. It
                   listens the rest of the time, and passes the ground station's 0xCB switch
                   frame on to the drones as `/team/raptor`.
  on the laptop    `castor-dashboard/firmware/lora_ground`, on USB. It prints one text line per
                   packet and an ALIVE line every 2 s, which is how the dashboard finds it.

This program is both of them. It subscribes to the same ROS topics the payload ESP reads, packs
the same frame, and serves the receiver's text protocol on a TCP port, so the dashboard's LoRa
link opens `tcp://host:7511` instead of a serial device and cannot tell the difference.

Run it where the simulated stacks run, on the ground station's ROS domain (20), in the system
image: it needs rclpy and castor_interfaces, and no pymavlink. Isaac's Python in the simulation
image has rclpy but not castor_interfaces. After `stack_sim.sh up` and the simulator:

    components/simulation/stack_sim/stack_sim.sh lora
    components/simulation/stack_sim/stack_sim.sh lora --loss 0.05

The frame layout is `castor-payload/main/lora_link.cpp`, and the dashboard decodes it in
`gcs/swarmgcs/lora.py`. Keep all three in step.

Uplink. Two frames come up from the dashboard:

  0xCB  the RAPTOR switches, one byte of them, sent after every status frame. The payload ESP
        passes them to the drones as `/team/raptor`, and so does this program.
  0xCC  a team command: take off, land, a goal, and the three state commands. **This frame does
        not exist on the real payload yet.** It is the dashboard's mission panel talking to the
        simulator, and whether the real ESP32 should carry it is an open question. The dashboard
        only offers the panel when it is connected to a simulator, for that reason.

        0 u8 0xCC   1 u8 1 (version)   2 u8 seq
        3 u8 command: 1 preflight, 2 abort, 3 reset, 4 takeoff, 5 land, 6 goal
        4 u8 robots (bit 0 = drone 1); 0 = every robot
        5 i16 x   7 i16 y   9 i16 z  [cm, world frame ENU]   11 i16 yaw [0.1 deg]
        13 bytes. Only sent when somebody presses a button, so it costs no steady airtime.
  0xCD  TEMPORARY (feat/flight-tests): a flight-test command, passed on as /team/test (castor_supervisor
        flight_test). The real payload ESP carries it too (castor-payload feat/flight-tests).
        0 u8 0xCD   1 u8 1   2 u8 seq   3 u8 command: 1 start, 2 hold, 3 land, 4 move, 5 abort
        4 u8 drones (bit 0 = drone 1; 0 = every drone)
        5 u8 start: test 1 or 2; move: direction 1 forward, 2 back, 3 left, 4 right
        6 u8 start: 0 Offboard, 1 RAPTOR in the air
        7 u8 start: hover seconds (test 1); move: distance [0.1 m]
        8 bytes.
  0xCE  TEMPORARY (feat/flight-tests): the datum (the RTK base), passed on as /team/datum once a second.
        0 u8 0xCE   1 u8 1   2 u16 datum id   4 i32 latitude [1e-7 deg]   8 i32 longitude [1e-7 deg]
        12 i32 altitude [mm]. 16 bytes.

Status frame v3 (feat/flight-tests) is v2 with a 12-byte head (9 u8 sequence number of the last flight-test
command heard, 10 u16 datum id held, 0 none) and 24 bytes a drone: v2's 16, then the flight test from
<drone>/system/test: 16 u8 state, 17 u8 reason, 18 u8 flags (bits 0-1 test, bit2 RAPTOR, bit3 report fresh,
bit4 armed, bit5 map frame, bit6 settled), 19 u8 seq done, 20 u16 datum id, 22 i8 height error [cm, clamped],
23 u8 height above take-off [0.1 m].

Commands on its own input, one per line:

    loss <fraction>     status frames lost on the way down, 0 to 1
    rate <seconds>      seconds between status frames (the real link sends one a second)
    status              what is connected, the counters, and every drone's last report
    quit
"""

import argparse
import math
import os
import random
import struct
import sys
import threading
import time

from mock_link import Served

MAGIC, VERSION = 0xCA, 3
SWITCH_MAGIC, TEAM_MAGIC, TEST_MAGIC, DATUM_MAGIC = 0xCB, 0xCC, 0xCD, 0xCE
HEAD, PER = 12, 24                  # v3: a 12-byte head, then 24 bytes a drone
TEST_CMDS = {1: "start", 2: "hold", 3: "land", 4: "move", 5: "abort"}
TEST_DIRS = {1: "fwd", 2: "back", 3: "left", 4: "right"}
TEST_REPEAT_S, TEST_REPEATS = 0.5, 4  # the real ESP repeats a test command 4 times, 0.5 s apart
STALE = 3.0                         # s without a drone's report before it is not fresh
SWITCH_STALE = 3.0                  # s without a switch frame: nothing is passed on (raptor8.hpp)
TEAM = {1: "preflight", 2: "abort", 3: "reset", 4: "takeoff", 5: "land"}
NONE = 0xFFFF                       # "no figure" in the frame


def say(*a):
    print(f"[payload_esp] {' '.join(str(x) for x in a)}", flush=True)


def tenths(ms):
    """A delay in ms as the frame carries it: tenths of a ms, clamped, 0xFFFF for none."""
    if ms is None or ms < 0 or not math.isfinite(ms):
        return NONE
    return min(NONE - 1, int(ms * 10 + 0.5))


class Drone:
    """What this program knows about one drone, from its two topics."""

    def __init__(self, num, ns):
        self.num, self.ns = num, ns
        self.link_at = 0.0          # when its payload_link last arrived
        self.rate = 0.0
        self.since = -1.0
        self.p50 = self.p99 = self.max = -1.0
        self.raptor_at = 0.0
        self.state = self.reason = self.laps = 0
        self.mission = ""           # system/mission, for `status` and the panel's feedback
        self.test_at = 0.0          # system/test (feat/flight-tests)
        self.test = None
        self.rssi = -55             # the simulated Wi-Fi: the ESP's own measurement has no model

    def pack(self):
        now = time.time()
        fresh = now - self.link_at < STALE
        rf = now - self.raptor_at < STALE
        # A delay is only valid when poses arrived this second and the clocks agree. In simulation
        # the clocks are one clock, so "valid" is just "there are poses".
        dly = fresh and self.p50 >= 0
        flags = ((1 if fresh else 0)            # bit0 on castor-wifi: in simulation, as long as it reports
                 | (2 if fresh else 0)          # bit1 stream session open
                 | (4 if fresh else 0)          # bit2 link report fresh
                 | (8 if dly else 0)            # bit3 delay figures valid
                 | (16 if rf else 0))           # bit4 RAPTOR report fresh
        since = NONE
        if fresh and self.since >= 0:
            since = min(65534, int(self.since))
        return self.pack_v2(fresh, flags, since, dly, rf) + self.pack_test(now)

    def pack_test(self, now):
        t = self.test
        if t is None or now - self.test_at > STALE:
            return struct.pack("<BBBBHbB", 0xFF, 0, 0, 0, 0, 0, 0)
        flags = ((t.test & 3) | (4 if t.mode else 0) | 8 | (16 if t.armed else 0) | (32 if t.map_ok else 0)
                 | (64 if t.settled else 0))
        return struct.pack("<BBBBHbB", t.state, t.reason, flags, t.seq_done, t.datum_id,
                           max(-127, min(127, t.z_error_cm)), max(0, min(255, int(round(t.height * 10)))))

    def pack_v2(self, fresh, flags, since, dly, rf):
        return struct.pack("<BBbBHHHHBBBB", self.num, flags, self.rssi,
                           min(255, int(self.rate + 0.5)) if fresh else 0,
                           tenths(self.p50) if dly else NONE,
                           tenths(self.p99) if dly else NONE,
                           tenths(self.max) if dly else NONE,
                           since,
                           self.state if rf else 0, self.reason if rf else 0,
                           min(255, self.laps) if rf else 0, 0)


class Esp:
    """The payload ESP32-S3: the status frame, and what it passes on to the drones."""

    def __init__(self, args, publish):
        self.a, self.publish = args, publish
        self.port = Served(args.bind, args.lora_port, "LoRa", say)
        self.drones = [Drone(i + 1, f"drone{i + 1}") for i in range(args.drones)]
        self.by_ns = {d.ns: d for d in self.drones}
        self.seq = 0
        self.sent = self.lost = self.bad = 0
        self.switch_mask, self.switch_seq, self.switch_at = 0, 0, 0.0
        self.team_seq, self.teams = -1, 0
        self.test_seq = -1                  # feat/flight-tests
        self.datum = None                   # (id, lat, lon, alt)
        self.line = b""
        threading.Thread(target=self.down, daemon=True).start()
        threading.Thread(target=self.up, daemon=True).start()
        threading.Thread(target=self.datum_loop, daemon=True).start()

    # ---------------------------------------------------------------- downlink
    def build(self):
        fwd = time.time() - self.switch_at < SWITCH_STALE
        flags = (1                              # bit0 poses going out
                 | 2                            # bit1 the ESP's clock is real: one clock in simulation
                 | 4                            # bit2 flight controller heard: the simulator gives the payload's pose
                 | 16)                          # bit4 the stream is switched on
        # bit5 (the payload FC armed) stays clear: the simulated payload has no flight controller to arm, and a
        # dashboard showing "Armed" while every drone is disarmed would be a made-up reading.
        head = struct.pack("<BBHBBBBBBH", MAGIC, VERSION, self.seq & 0xFFFF, flags,
                           len(self.drones), self.switch_mask if fwd else 0,
                           1 if fwd else 0, self.switch_seq, max(self.test_seq, 0),
                           self.datum[0] if self.datum else 0)
        self.seq += 1
        return head + b"".join(d.pack() for d in self.drones)

    def down(self):
        """One status frame a second, as the receiver's USB line, and an ALIVE line every 2 s."""
        alive = 0.0
        while True:
            now = time.time()
            if now - alive > 2.0:
                alive = now
                self.port.send(f"ALIVE castor-lora-ground rx={self.sent} crc={self.bad} tx={self.teams}\n".encode())
            frame = self.build()
            if random.random() < self.a.loss:
                self.lost += 1
            else:
                # The receiver prints the signal it measured. The numbers are a quiet bench link.
                rssi = -60 - random.random() * 8
                snr = 9.0 + random.random() * 2
                if self.port.send(f"PKT {rssi:.1f} {snr:.1f} {frame.hex()}\n".encode()):
                    self.sent += 1
            time.sleep(max(0.05, self.a.rate))

    # ------------------------------------------------------------------ uplink
    def up(self):
        """The dashboard's lines. The ground receiver takes `TX <hex>` and transmits those bytes,
        so that is what arrives here."""
        while True:
            d = self.port.recv()
            if not d:
                time.sleep(0.01)
                continue
            self.line += d
            while b"\n" in self.line:
                one, _, self.line = self.line.partition(b"\n")
                self.heard(one.strip())
            if len(self.line) > 4096:
                self.line = b""

    def heard(self, line):
        if not line.upper().startswith(b"TX "):
            return
        try:
            frame = bytes.fromhex(line[3:].decode().strip())
        except (UnicodeDecodeError, ValueError):
            self.bad += 1
            return
        self.teams += 1
        if len(frame) == 4 and frame[0] == SWITCH_MAGIC and frame[1] == 1:
            self.switch_seq, self.switch_mask, self.switch_at = frame[2], frame[3], time.time()
            self.publish.raptor(self.ids(self.switch_mask))
        elif len(frame) == 13 and frame[0] == TEAM_MAGIC and frame[1] == 1:
            if frame[2] == self.team_seq:
                return                          # the dashboard repeats a frame it is unsure of
            self.team_seq = frame[2]
            cmd, mask = frame[3], frame[4]
            x, y, z, yaw = struct.unpack_from("<hhhh", frame, 5)
            if cmd == 6:
                self.publish.goal(x / 100.0, y / 100.0, z / 100.0, math.radians(yaw / 10.0))
                say(f"goal {x / 100.0:.2f} {y / 100.0:.2f} {z / 100.0:.2f} yaw {yaw / 10.0:.1f} deg")
            elif cmd in TEAM:
                self.publish.command(TEAM[cmd], self.ids(mask))
                say(f"team command {TEAM[cmd]}" + (f", drones {self.ids(mask)}" if mask else ", every drone"))
            else:
                self.bad += 1
        elif len(frame) == 8 and frame[0] == TEST_MAGIC and frame[1] == 1:
            self.flight_test(frame)
        elif len(frame) == 16 and frame[0] == DATUM_MAGIC and frame[1] == 1:
            did, lat, lon, alt = struct.unpack_from("<Hiii", frame, 2)
            if did in (0, 0xFFFF):
                self.bad += 1
                return
            if not self.datum or self.datum[0] != did:
                say(f"datum {did:04x}: {lat / 1e7:.7f} {lon / 1e7:.7f} {alt / 1000:.3f} m")
            self.datum = (did, lat / 1e7, lon / 1e7, alt / 1000.0)
        else:
            self.bad += 1

    def flight_test(self, frame):
        """0xCD -> /team/test, as the real ESP passes it on (castor-payload zpub.c)."""
        seq, cmd, mask, a, b, c = frame[2], frame[3], frame[4], frame[5], frame[6], frame[7]
        if seq == self.test_seq:
            return                              # the dashboard sends each command 3 times
        if cmd not in TEST_CMDS or (cmd == 1 and a not in (1, 2)) or (cmd == 4 and a not in TEST_DIRS):
            self.bad += 1
            return
        self.test_seq = seq
        text = f"test {seq} {TEST_CMDS[cmd]}"
        if cmd == 1:
            text += f" {a} {b} {c}"
        elif cmd == 4:
            text += f" {TEST_DIRS[a]} {c / 10.0:g}"
        ids = self.ids(mask)
        say(f"flight test: {text}" + (f", drones {ids}" if mask else ", every drone"))
        for i in range(TEST_REPEATS):
            threading.Timer(i * TEST_REPEAT_S, self.publish.test, (text, ids)).start()

    def datum_loop(self):
        while True:
            time.sleep(1.0)
            if self.datum:
                did, lat, lon, alt = self.datum
                self.publish.datum(f"datum {did:04x} {lat:.7f} {lon:.7f} {alt:.3f}")

    def ids(self, mask):
        return [d.num for d in self.drones if mask & (1 << (d.num - 1))]

    def report(self):
        say(f"client {self.port.peer or 'none'}, frames sent {self.sent}, lost {self.lost}, "
            f"uplink frames {self.teams}, refused {self.bad}")
        now = time.time()
        for d in self.drones:
            age = now - d.link_at
            say(f"  {d.ns}: " + ("no payload_link yet" if not d.link_at else
                                 f"{d.rate:.0f} poses/s, p50 {d.p50:.1f} ms, p99 {d.p99:.1f} ms, "
                                 f"report {age:.1f} s old") + f", mission {d.mission or '--'}"
                + (f", test: {d.test.text}" if d.test is not None else ""))


class Ros:
    """The ROS side: the topics the payload ESP reads, and the two it would pass a command on to."""

    def __init__(self, esp_holder):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from castor_interfaces.msg import PayloadLink, RaptorState, MissionState, TeamCommand
        try:
            from castor_interfaces.msg import FlightTestState   # feat/flight-tests
        except ImportError:
            FlightTestState = None

        self.holder = esp_holder
        self.PoseStamped, self.TeamCommand = PoseStamped, TeamCommand
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("payload_esp")
        qos = rclpy.qos.qos_profile_sensor_data
        self.cmd = self.node.create_publisher(TeamCommand, "/team/command", 10)
        self.rap = self.node.create_publisher(TeamCommand, "/team/raptor", 10)
        self.goalp = self.node.create_publisher(PoseStamped, "/team/goal", 10)
        self.testp = self.node.create_publisher(TeamCommand, "/team/test", 10)
        self.datump = self.node.create_publisher(TeamCommand, "/team/datum", 10)
        for d in esp_holder.esp.drones:
            self.node.create_subscription(PayloadLink, f"/{d.ns}/localization/payload_link",
                                          lambda m, d=d: self.on_link(d, m), 10)
            self.node.create_subscription(RaptorState, f"/{d.ns}/system/raptor",
                                          lambda m, d=d: self.on_raptor(d, m), qos)
            self.node.create_subscription(MissionState, f"/{d.ns}/system/mission",
                                          lambda m, d=d: self.on_mission(d, m), qos)
            if FlightTestState is not None:
                self.node.create_subscription(FlightTestState, f"/{d.ns}/system/test",
                                              lambda m, d=d: self.on_test(d, m), qos)
        say(f"subscribed to {len(esp_holder.esp.drones)} drones on ROS domain "
            f"{os.environ.get('ROS_DOMAIN_ID', '0')}")

    def on_link(self, d, m):
        d.link_at = time.time()
        d.rate, d.since = m.rate_hz, m.since_last_ms
        d.p50, d.p99, d.max = m.delay_p50_ms, m.delay_p99_ms, m.delay_max_ms

    def on_raptor(self, d, m):
        d.raptor_at = time.time()
        d.state, d.reason, d.laps = m.state, m.reason, int(getattr(m, "laps", 0))

    def on_mission(self, d, m):
        d.mission = m.state

    def on_test(self, d, m):
        d.test_at, d.test = time.time(), m

    def test(self, text, ids):
        m = self.TeamCommand()
        m.command, m.robot_ids = text, [int(i) for i in ids]
        self.testp.publish(self.stamp(m))

    def datum(self, text):
        m = self.TeamCommand()
        m.command = text
        self.datump.publish(self.stamp(m))

    def stamp(self, m):
        m.stamp = self.node.get_clock().now().to_msg()
        return m

    def command(self, what, ids):
        m = self.TeamCommand()
        m.command, m.robot_ids = what, [int(i) for i in ids]
        self.cmd.publish(self.stamp(m))

    def raptor(self, ids):
        m = self.TeamCommand()
        m.command, m.robot_ids = "figure8", [int(i) for i in ids]
        self.rap.publish(self.stamp(m))

    def goal(self, x, y, z, yaw):
        g = self.PoseStamped()
        g.header.stamp = self.node.get_clock().now().to_msg()
        g.header.frame_id = "map"
        g.pose.position.x, g.pose.position.y, g.pose.position.z = x, y, z
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goalp.publish(g)

    def spin(self):
        self.rclpy.spin(self.node)


class Holder:
    """Breaks the circle: the ESP needs somewhere to publish, ROS needs the drones to subscribe to."""

    def __init__(self):
        self.esp = None
        self.ros = None

    def command(self, what, ids):
        if self.ros:
            self.ros.command(what, ids)

    def raptor(self, ids):
        if self.ros:
            self.ros.raptor(ids)

    def goal(self, *a):
        if self.ros:
            self.ros.goal(*a)

    def test(self, text, ids):
        if self.ros:
            self.ros.test(text, ids)

    def datum(self, text):
        if self.ros:
            self.ros.datum(text)


def commands(esp, args):
    for line in sys.stdin:
        w = line.split()
        if not w:
            continue
        if w[0] == "quit":
            return
        if w[0] == "status":
            esp.report()
        elif w[0] == "loss" and len(w) > 1:
            try:
                args.loss = max(0.0, min(1.0, float(w[1])))
                say(f"loss {args.loss}")
            except ValueError:
                say("loss <fraction>")
        elif w[0] == "rate" and len(w) > 1:
            try:
                args.rate = max(0.05, float(w[1]))
                say(f"a frame every {args.rate} s")
            except ValueError:
                say("rate <seconds>")
        else:
            say("loss <fraction> | rate <seconds> | status | quit")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--drones", type=int, default=3)
    p.add_argument("--bind", default="0.0.0.0", help="0.0.0.0 to let another computer connect")
    p.add_argument("--lora-port", type=int, default=7511)
    p.add_argument("--loss", type=float, default=0.0, help="status frames lost on the way down, 0 to 1")
    p.add_argument("--rate", type=float, default=1.0, help="s between status frames")
    p.add_argument("--no-ros", action="store_true", help="serve empty reports, for a check without a stack")
    args = p.parse_args()

    hold = Holder()
    hold.esp = Esp(args, hold)
    say(f"LoRa receiver on tcp/{args.lora_port}, bound to {args.bind}, {args.drones} drones")
    say("set the dashboard to Simulator and press Connect. Type `status`, or `loss 0.2` to drop frames.")
    if not args.no_ros:
        hold.ros = Ros(hold)
        threading.Thread(target=hold.ros.spin, daemon=True).start()
    else:
        say("--no-ros: no topics are read, so every drone reports nothing")
    commands(hold.esp, args)


if __name__ == "__main__":
    main()
