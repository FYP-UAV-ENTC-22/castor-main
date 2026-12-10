#!/usr/bin/env python3
"""The ground station's radio links, simulated: what castor-dashboard would find on this laptop's
USB if the drones were real, served over TCP so the dashboard may run on another computer.

It stands in for two pieces of hardware at once:

  base radio    the multipoint SiK pair. One UDP socket per PX4 SITL instance (it sends a GCS
                heartbeat to 127.0.0.1:18570+i until PX4 latches onto it, which is what a real
                ground station does), and one TCP port the dashboard opens as its radio. Traffic
                crosses an airtime model: slots for 5 nodes every 0.35 s, a byte budget each way,
                a per-drone buffer that overflows, and a loss rate. Everything on the way down is
                re-packed as MAVLink 1, so messages a real SiK link could not carry are dropped
                here too (see dev-docs knowledge/hardware/qgc-and-the-telemetry-radio.md).
  base station  recorded RTCM on a second TCP port, so the dashboard's Corrections page has a
                real stream to rate-limit and measure. Nothing in the simulated chain consumes
                RTCM: PX4 SITL's GPS reports a fix type and never reads corrections. To test what
                the dashboard does when RTK degrades, use the `rtk` command below, which rewrites
                GPS_RAW_INT.fix_type on its way through.

Not here: the payload's LoRa status frames. On the aircraft those come from the ESP32-S3, which
reads each drone's `localization/payload_link`, so the honest source is that topic over ROS; this
program has no ROS dependency on purpose.

Run it on the machine the simulator runs on, after `stack_sim.sh up` and the simulator, then press
Connect in the dashboard with Setup -> Simulator -> Simulator chosen and its address set here.

    ./ground_link.py --drones 3
    ./ground_link.py --drones 3 --bind 0.0.0.0 --loss 0.05

Commands on its own input, one per line:

    rtk float | fixed | 3d | none    what every drone reports as its GPS fix ("none" = PX4's own)
    loss <fraction>                  message loss each way, 0 to 1
    down <bytes/s> | up <bytes/s>    the airtime budget
    status                           what is connected, and the counters
    quit
"""

import argparse
import collections
import json
import os
import random
import select
import socket
import struct
import sys
import threading
import time

from pymavlink.dialects.v20 import common as mav

SLOTS = 5                   # the radio gives a slot to this many nodes, whether they are there or not
CYCLE = 0.35                # s for one round of slots
BUFFER = 2048               # B a drone's radio holds before it drops
FIX = {"3d": 3, "float": 5, "fixed": 6}
HERE = os.path.dirname(os.path.abspath(__file__))
RTCM = os.path.join(HERE, "../../../castor-dashboard/gcs/tests/oct6_rtcm.jsonl")


def say(*a):
    print(f"[ground_link] {' '.join(str(x) for x in a)}", flush=True)


class Served:
    """A TCP port the dashboard opens. One client at a time: a new one replaces the old, because
    pressing Connect again must not leave a dead reader holding the port."""

    def __init__(self, bind, port, name):
        self.name, self.lock = name, threading.Lock()
        self.sock, self.peer = None, ""
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port))
        self.srv.listen(1)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                s, a = self.srv.accept()
            except OSError:
                return
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                old, self.sock, self.peer = self.sock, s, f"{a[0]}:{a[1]}"
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            say(f"{self.name}: {self.peer} connected")

    def drop(self, s):
        with self.lock:
            if self.sock is s:
                self.sock, self.peer = None, ""
        try:
            s.close()
        except OSError:
            pass
        say(f"{self.name}: client gone")

    def send(self, b):
        with self.lock:
            s = self.sock
        if s is None:
            return False
        try:
            s.sendall(b)
            return True
        except OSError:
            self.drop(s)
            return False

    def recv(self, n=4096):
        """What the client sent, or b"". b"" also means there is no client."""
        with self.lock:
            s = self.sock
        if s is None:
            return b""
        try:
            if not select.select([s], [], [], 0)[0]:
                return b""
            d = s.recv(n)
        except OSError:
            self.drop(s)
            return b""
        if not d:
            self.drop(s)
        return d


class Radio:
    """The multipoint pair: PX4 instances on UDP, the dashboard on TCP, an airtime model between."""

    def __init__(self, args):
        self.a = args
        self.port = Served(args.bind, args.radio_port, "radio")
        self.up = collections.deque()                   # dashboard -> drones, whole MAVLink 1 messages
        self.q = [collections.deque() for _ in range(args.drones)]      # per drone, waiting to go down
        self.held = [0] * args.drones
        self.overflow = [0] * args.drones
        self.sent = self.dropped = self.refused = 0
        self.fix = None                                 # None: whatever PX4 says
        self.heard = [0.0] * args.drones
        self.s = []
        for i in range(args.drones):
            u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            u.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            u.bind((args.px4_host, args.local_base + i))
            u.setblocking(False)
            self.s.append(u)
        self.out = mav.MAVLink(None, srcSystem=255, srcComponent=190)    # for our own latch heartbeats
        self.down = mav.MAVLink(None, srcSystem=1, srcComponent=1)       # for re-packing as MAVLink 1
        self.parse = mav.MAVLink(None)
        self.parse.robust_parsing = True
        threading.Thread(target=self.from_dashboard, daemon=True).start()
        threading.Thread(target=self.air, daemon=True).start()
        threading.Thread(target=self.latch, daemon=True).start()

    def gcs(self, i):
        return (self.a.px4_host, self.a.px4_base + i)

    def latch(self):
        """PX4's GCS link starts with -p: it streams to whoever talks to it on that port. A real
        ground station's heartbeat does that; so does ours, until the instance answers."""
        beat = mav.MAVLink_heartbeat_message(6, 8, 0, 0, 4, 3)          # GCS, as the dashboard sends
        while True:
            now = time.time()
            for i in range(self.a.drones):
                if now - self.heard[i] > 2.0:
                    try:
                        self.s[i].sendto(beat.pack(self.out, force_mavlink1=True), self.gcs(i))
                    except OSError:
                        pass
            time.sleep(1.0)

    def from_dashboard(self):
        """Whole messages only, so a half-written one never reaches the air model."""
        while True:
            d = self.port.recv()
            if not d:
                time.sleep(0.01)
                continue
            for m in self.parse.parse_buffer(d) or ():
                if m.get_type() == "BAD_DATA":
                    continue
                b = bytes(m.get_msgbuf())
                if b[0] != 0xFE:
                    self.refused += 1       # the real firmware carries MAVLink 1 only
                    continue
                self.up.append(b)

    def as_mavlink1(self, m):
        """A message from PX4 as the radio would carry it: MAVLink 1, or nothing when it cannot be.
        This is also where a forced GPS fix type is applied, to test the dashboard's RTK warnings."""
        if m.get_msgId() > 255:
            return None
        if self.fix is not None and m.get_type() == "GPS_RAW_INT":
            m.fix_type = self.fix
        try:
            return m.pack(self.down, force_mavlink1=True)
        except Exception:               # noqa: BLE001 - a field a v1 frame has no room for
            return None

    def air(self):
        cyc, up_credit, credit = CYCLE, 0.0, [0.0] * self.a.drones
        last, parsers = 0.0, [mav.MAVLink(None) for _ in range(self.a.drones)]
        for p in parsers:
            p.robust_parsing = True
        status = mav.MAVLink(None, srcSystem=51, srcComponent=68)
        while True:
            up_credit = min(up_credit + self.a.up * cyc, self.a.up * cyc * 2)
            while self.up and up_credit >= len(self.up[0]):
                b = self.up.popleft()
                up_credit -= len(b)
                for i in range(self.a.drones):          # one air frame reaches every node
                    if random.random() >= self.a.loss:
                        try:
                            self.s[i].sendto(b, self.gcs(i))
                        except OSError:
                            pass
            for i in range(self.a.drones):
                time.sleep(cyc / SLOTS)
                while select.select([self.s[i]], [], [], 0)[0]:
                    try:
                        raw = self.s[i].recv(65536)
                    except OSError:
                        break
                    self.heard[i] = time.time()
                    for m in parsers[i].parse_buffer(raw) or ():
                        if m.get_type() == "BAD_DATA":
                            continue
                        b = self.as_mavlink1(m)
                        if b is None:
                            continue
                        if self.held[i] + len(b) > BUFFER:
                            self.overflow[i] += len(b)
                            continue
                        self.q[i].append(b)
                        self.held[i] += len(b)
                credit[i] = min(credit[i] + self.a.down * cyc, self.a.down * cyc * 2)
                while self.q[i] and credit[i] >= len(self.q[i][0]):
                    b = self.q[i].popleft()
                    self.held[i] -= len(b)
                    credit[i] -= len(b)
                    if random.random() < self.a.loss:
                        self.dropped += 1
                    elif self.port.send(b):
                        self.sent += 1
            if time.time() - last > 1:      # each drone's radio reports how full it is, as ours does
                last = time.time()
                for i in range(self.a.drones):
                    free = max(0, 100 - self.held[i] * 100 // BUFFER)
                    r = mav.MAVLink_radio_status_message(198, 190, free, 35, 40, 0, 0)
                    b = self.as_mavlink1(r)
                    if b and self.port.send(b):
                        self.sent += 1


class Base:
    """The RTK base station: recorded RTCM over TCP, one packet per second as a receiver sends it."""

    def __init__(self, args):
        self.port = Served(args.bind, args.rtcm_port, "corrections")
        self.a, self.n = args, 0
        try:
            with open(args.rtcm) as f:
                self.data = [bytes.fromhex(json.loads(line)[1]) for line in f if line.strip()]
        except (OSError, ValueError, IndexError) as e:
            self.data = []
            say(f"corrections: {args.rtcm} not readable ({e}); the base will stay quiet")
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        i = 0
        while True:
            if self.data and self.port.send(self.data[i % len(self.data)]):
                self.n += 1
                i += 1
            time.sleep(1.0 / max(0.1, self.a.rtcm_rate))


def commands(radio, base, args):
    for line in sys.stdin:
        w = line.split()
        if not w:
            continue
        c = w[0].lower()
        try:
            if c in ("quit", "exit"):
                return
            elif c == "rtk":
                want = (w[1] if len(w) > 1 else "none").lower()
                radio.fix = FIX.get(want)
                say("GPS fix forced to", want if radio.fix else "whatever PX4 reports")
            elif c == "loss":
                args.loss = max(0.0, min(1.0, float(w[1])))
                say("loss", args.loss)
            elif c in ("up", "down"):
                setattr(args, c, max(1.0, float(w[1])))
                say(c, getattr(args, c))
            elif c == "status":
                say(f"radio client {radio.port.peer or 'none'}, corrections client {base.port.peer or 'none'}")
                say(f"heard from PX4: {[i + 1 for i, t in enumerate(radio.heard) if time.time() - t < 3] or 'none yet'}")
                say(f"to the dashboard {radio.sent}, lost {radio.dropped}, refused {radio.refused}, "
                    f"overflow {radio.overflow} B, RTCM packets {base.n}")
            else:
                say("rtk | loss | up | down | status | quit")
        except (IndexError, ValueError):
            say(f"{c}: needs a number")


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--drones", type=int, default=3)
    p.add_argument("--bind", default="0.0.0.0", help="0.0.0.0 to let another computer connect")
    p.add_argument("--radio-port", type=int, default=7510)
    p.add_argument("--rtcm-port", type=int, default=7512)
    p.add_argument("--px4-host", default="127.0.0.1", help="where the PX4 SITL instances run")
    p.add_argument("--px4-base", type=int, default=18570, help="PX4 instance i's GCS link port, + i")
    p.add_argument("--local-base", type=int, default=24550, help="our port for instance i, + i")
    p.add_argument("--up", type=float, default=1150.0, help="B/s from the ground station")
    p.add_argument("--down", type=float, default=1150.0, help="B/s to the ground station, shared")
    p.add_argument("--loss", type=float, default=0.02, help="messages lost each way, 0 to 1")
    p.add_argument("--rtcm", default=os.path.normpath(RTCM), help="recorded RTCM, one JSON line per packet")
    p.add_argument("--rtcm-rate", type=float, default=1.0, help="RTCM packets a second")
    args = p.parse_args()
    try:
        radio, base = Radio(args), Base(args)
    except OSError as e:
        say(f"could not start: {e}")
        return 1
    say(f"radio on tcp/{args.radio_port}, corrections on tcp/{args.rtcm_port}, bound to {args.bind}")
    say(f"{args.drones} PX4 instances at {args.px4_host}:{args.px4_base}..{args.px4_base + args.drones - 1}")
    say("set the dashboard to Simulator and press Connect. Type `status`, or `rtk float` to degrade RTK.")
    try:
        commands(radio, base, args)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
