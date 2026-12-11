#!/usr/bin/env python3
"""stack_sim's GNSS receivers: one RTK receiver per drone whose fix (fixed, float, 3d, none...) is changed while the
simulator runs, each fix with its own error, so PX4's estimator, the stacks and the dashboard all get what a drone gets
when RTK degrades.

Corrections are not simulated. On the aircraft the receiver turns the base's RTCM into an RTK fix, and PX4 only passes
the bytes on to it; PX4 SITL has no receiver, so RTCM sent to it is dropped. Here a command sets the fix instead:

    components/simulation/stack_sim/stack_sim.sh rtk float 2      # drone2 to RTK float
    components/simulation/stack_sim/stack_sim.sh rtk 3d           # every drone to a plain 3D fix
    components/simulation/stack_sim/stack_sim.sh rtk              # every drone's fix
    python3 components/simulation/stack_sim/gnss.py rtk fixed 1 3 # the same without stack_sim.sh

ground_link.py's `rtk` command sends the same thing. The simulator answers on UDP 127.0.0.1:7513.

The profiles are px4_sitl.yaml's gps.profiles, one per fix the command accepts. Per axis (east, north, up) the error is
white noise (sigma_h, sigma_v) plus a first-order Gauss-Markov bias (bias_h, bias_v, bias_tau), discretised exactly.
`common` is the share of the bias variance that every receiver in the same fix has in common: receivers a few metres
apart in a standalone fix see the same satellites through the same air, so a team that drops to 3d together is moved
more than it is torn apart. When a receiver's fix changes, its own bias is drawn afresh from the new fix's spread, so a
receiver that loses or regains RTK jumps, as a real one does. The receiver reports the profile's eph and epv, which
PX4's EKF2 uses to weight the fix (and below fix_type 3 it stops using GNSS).

No Isaac or Pegasus import here, and the command client runs with any Python 3, numpy or not.
"""

import math
import socket
import sys

try:
    import numpy as np
except ImportError:  # the command client (send, and this file run as a script) needs no numpy
    np = None

PORT = 7513
KEYS = ("fix_type", "eph", "epv", "sigma_h", "sigma_v", "bias_h", "bias_v", "bias_tau", "common", "vel_sigma",
        "satellites")


class GnssConfigError(ValueError):
    pass


def check_profiles(profiles: dict, start: str) -> dict:
    """The profiles with every value a number, or GnssConfigError naming what is wrong."""
    if not isinstance(profiles, dict) or not profiles:
        raise GnssConfigError("gps.profiles: no profiles")
    out = {}
    for name, p in profiles.items():
        if not isinstance(p, dict):
            raise GnssConfigError(f"gps.profiles.{name}: not a mapping")
        missing, extra = set(KEYS) - set(p), set(p) - set(KEYS)
        if missing or extra:
            raise GnssConfigError(f"gps.profiles.{name}: missing {sorted(missing)}, unknown {sorted(extra)}")
        q = {k: float(p[k]) for k in KEYS}
        if any(q[k] < 0 for k in KEYS):
            raise GnssConfigError(f"gps.profiles.{name}: a value is negative")
        if q["bias_tau"] <= 0 or not 0.0 <= q["common"] <= 1.0:
            raise GnssConfigError(f"gps.profiles.{name}: bias_tau must be > 0 and common within 0..1")
        q["fix_type"], q["satellites"] = int(p["fix_type"]), int(p["satellites"])
        out[str(name)] = q
    if start not in out:
        raise GnssConfigError(f"gps.receiver.start {start!r} is not one of the profiles {sorted(out)}")
    return out


class TeamGnss:
    """The fix and error of every drone's receiver, and the command port that changes the fix."""

    def __init__(self, profiles: dict, start: str, n: int, seed=None, port: int | None = PORT):
        self.profiles, self.n = profiles, n
        self.rng = np.random.default_rng(seed)
        self.fix = [start] * n
        self.own = [self._draw(start, "own") for _ in range(n)]           # each receiver's own bias, ENU m
        self.common = {k: self._draw(k, "common") for k in profiles}      # shared by receivers in the same fix
        self.common_t = {k: 0.0 for k in profiles}
        self.sock = None
        # other commands the same port answers: name -> fn(args, t) -> answer (stack_sim_pegasus.py adds drop and cut)
        self.handlers = {}
        if port:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.bind(("127.0.0.1", port))
            except OSError as e:
                s.close()
                print(f"[gnss] udp {port} not available ({e}): the fix cannot be changed in this run", flush=True)
            else:
                s.setblocking(False)
                self.sock = s

    def _sigma(self, name: str, part: str) -> np.ndarray:
        p = self.profiles[name]
        share = p["common"] if part == "common" else 1.0 - p["common"]
        return math.sqrt(share) * np.array([p["bias_h"], p["bias_h"], p["bias_v"]])

    def _draw(self, name: str, part: str) -> np.ndarray:
        return self._sigma(name, part) * self.rng.standard_normal(3)

    def _advance(self, x: np.ndarray, dt: float, name: str, part: str) -> np.ndarray:
        if dt <= 0.0:
            return x
        a = math.exp(-dt / self.profiles[name]["bias_tau"])
        return a * x + math.sqrt(1.0 - a * a) * self._sigma(name, part) * self.rng.standard_normal(3)

    def error(self, i: int, t: float, dt: float):
        """Receiver i's position error (ENU, m), velocity error (ENU, m/s) and profile at simulated time t, dt after
        its previous fix. The common bias of a fix advances once per instant, whichever receiver asks first."""
        name = self.fix[i]
        p = self.profiles[name]
        if t > self.common_t[name]:
            self.common[name] = self._advance(self.common[name], t - self.common_t[name], name, "common")
            self.common_t[name] = t
        self.own[i] = self._advance(self.own[i], dt, name, "own")
        white = np.array([p["sigma_h"], p["sigma_h"], p["sigma_v"]]) * self.rng.standard_normal(3)
        return self.common[name] + self.own[i] + white, p["vel_sigma"] * self.rng.standard_normal(3), p

    def set(self, name: str, drones=None) -> list:
        """Put the listed drones (1-based; all when empty) into fix `name`. Returns [(index, old fix)] that changed."""
        if name not in self.profiles:
            raise ValueError(f"unknown fix {name!r}: one of {', '.join(self.profiles)}")
        if drones and any(not 1 <= d <= self.n for d in drones):
            raise ValueError(f"drones are 1..{self.n}")
        changed = []
        for i in ([d - 1 for d in drones] if drones else range(self.n)):
            if self.fix[i] != name:
                changed.append((i, self.fix[i]))
                self.fix[i] = name
                self.own[i] = self._draw(name, "own")  # the jump of a receiver that loses or regains RTK
        return changed

    def status(self) -> str:
        return " ".join(f"drone{i + 1}={f}" for i, f in enumerate(self.fix))

    def command(self, line: str, t: float) -> str:
        words = line.split()
        if words and words[0] in self.handlers:
            return self.handlers[words[0]](words[1:], t)
        if not words or words[0] != "rtk":
            return "error: expected `rtk [<fix> [drone ...]]`" + "".join(f" or `{w} ...`" for w in self.handlers)
        if len(words) > 1:
            try:
                changed = self.set(words[1], [int(w) for w in words[2:]])
            except ValueError as e:
                return f"error: {e}"
            p = self.profiles[words[1]]
            for i, old in changed:
                print(f"[gnss] drone{i + 1}: {old} -> {words[1]} at t={t:.2f} s (fix_type {p['fix_type']}, "
                      f"eph {p['eph']} m)", flush=True)
        return "ok " + self.status()

    def poll(self, t: float):
        """Answer the commands waiting on the port. Call from the stepping loop; it never blocks."""
        while self.sock is not None:
            try:
                data, addr = self.sock.recvfrom(512)
            except (BlockingIOError, InterruptedError):
                return
            self.sock.sendto(self.command(data.decode(errors="replace"), t).encode(), addr)

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


def send(line: str, port: int = PORT, timeout: float = 2.0) -> str:
    """Send one command to a running simulator and return its answer."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        s.sendto(line.encode(), ("127.0.0.1", port))
        try:
            return s.recvfrom(512)[0].decode()
        except (socket.timeout, ConnectionRefusedError):
            return f"error: no answer on udp {port}: is stack_sim_pegasus.py running on this machine?"


if __name__ == "__main__":
    answer = send(" ".join(sys.argv[1:]) or "rtk")
    print(answer)
    sys.exit(0 if answer.startswith("ok") else 1)
