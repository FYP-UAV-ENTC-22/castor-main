"""Setups: one folder per configuration of the team (setups/README.md in castor-main).

In the repo, setups/<name>/ holds setup.yaml (team, airframe, rig, training, runner settings) and policies/, one
package per training run (model.yaml + one ONNX file per team slot) with an ACTIVE file naming the one in use.
setups/ACTIVE names the setup in use.

In a container there is one setup, already resolved, at /opt/castor/setup: a volume that the compose service `setup`
fills from the castor-setup image. /var/lib/castor/setup, mounted read-only, overrides it when it holds a setup.yaml;
stack_sim mounts the chosen setup there.

    castor-setup check [--setups DIR]                  every setup in the repo: schema, team, rig, policies, hashes
    castor-setup list [--setups DIR]
    castor-setup show [SETUP[/POLICY]] [--setups DIR]
    castor-setup activate SETUP [--policy ID] [--setups DIR]
    castor-setup export SETUP[/POLICY] --out DIR [--setups DIR] [--all-policies]

A policy is named <setup>/<policy>, e.g. s500-disc-3m/v1. Without a policy, the setup's policies/ACTIVE is used.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import sys
from dataclasses import dataclass

import yaml

from castor_common import models

MOUNTED = "/var/lib/castor/setup"
BAKED = "/opt/castor/setup"
ROOTS = (MOUNTED, BAKED)
SCHEMA = 1
STATUS = ("planned", "trained", "legacy")
MAX_DRONES = 8
LFS_POINTER = b"version https://git-lfs.github.com/spec"

# Runner settings a setup may set (setup.yaml `runner:`). They override the policy's model.yaml and the runner's
# built-in defaults, and a launch argument overrides them. Names are castor_policy's ROS parameters.
RUNNER_KEYS = {
    "rate_hz": float,
    "setpoint_step_scale": float, "setpoint_leash": float, "setpoint_max_speed": float,
    "velocity_filter_s": float, "velocity_gain": float,
    "drone_speed_soft": float, "drone_speed_limit": float,
    "leg_box_fraction": float,
    "goal_position_tolerance": float, "goal_orientation_tolerance": float,
    "command_timeout_s": float, "state_timeout_s": float,
    "handover_taut_tolerance": float, "handover_min_clearance": float,
    "lift_height": float, "lift_speed": float, "lift_accel": float, "lift_max_climb": float,
}

KEYS = {
    "": {"schema", "name", "status", "description", "team", "airframe", "rig", "training", "runner"},
    "team": {"drones", "ids", "payload_fc_id"},
    "rig": {"config", "latch_points"},
    "training": {"task", "repo"},
}


class SetupError(Exception):
    pass


@dataclass
class Setup:
    name: str
    path: str
    data: dict

    @property
    def policies_dir(self) -> str:
        return os.path.join(self.path, "policies")

    @property
    def drones(self) -> int:
        return int(self.data["team"]["drones"])

    def policy_ids(self) -> list[str]:
        d = self.policies_dir
        if not os.path.isdir(d):
            return []
        return sorted(p for p in os.listdir(d) if os.path.isfile(os.path.join(d, p, "model.yaml")))

    def active_policy(self) -> str | None:
        return _read_line(os.path.join(self.policies_dir, "ACTIVE"))

    def policy(self, policy_id: str | None = None) -> models.Model:
        """The policy package `policy_id` of this setup, else its ACTIVE one."""
        pid = policy_id or self.active_policy()
        if not pid:
            raise SetupError(f"setup {self.name} has no policies/ACTIVE and no policy was asked for")
        path = os.path.join(self.policies_dir, pid)
        if not os.path.isfile(os.path.join(path, "model.yaml")):
            have = ", ".join(self.policy_ids()) or "none"
            raise SetupError(f"setup {self.name} has no policy {pid} (it has: {have})")
        try:
            return models.load(path, f"{self.name}/{pid}")
        except models.ModelError as e:
            raise SetupError(str(e)) from e

    def runner_overrides(self) -> dict:
        return {k: RUNNER_KEYS[k](v) for k, v in (self.data.get("runner") or {}).items()}

    def runner_parameters(self, team_size: int, team_index: int, policy_id: str | None = None) -> dict:
        """castor_policy parameters: the policy's, then this setup's runner settings on top."""
        if team_size != self.drones:
            raise SetupError(f"setup {self.name} is for {self.drones} drones, this team has {team_size}")
        model = self.policy(policy_id)
        try:
            params = model.runner_parameters(team_size, team_index)
        except models.ModelError as e:
            raise SetupError(str(e)) from e
        params.update(self.runner_overrides())
        return params


def _read_line(path: str) -> str | None:
    try:
        with open(path) as f:
            text = f.read().strip()
    except OSError:
        return None
    return text or None


def _keys(where: str, d, allowed: set) -> list[str]:
    if not isinstance(d, dict):
        return [f"{where or 'setup.yaml'} must be a mapping"]
    return [f"unknown key {where + '.' if where else ''}{k}" for k in d if k not in allowed]


def validate(data, name: str | None = None) -> list[str]:
    """Schema problems of one setup.yaml (empty list: fine). `name` is the folder name it must carry."""
    if not isinstance(data, dict):
        return ["setup.yaml is empty or not a mapping"]
    errs = _keys("", data, KEYS[""])
    if data.get("schema") != SCHEMA:
        errs.append(f"schema must be {SCHEMA}")
    if not data.get("name"):
        errs.append("name is missing")
    elif name and data["name"] != name:
        errs.append(f"name {data['name']!r} differs from its folder {name!r}")
    if data.get("status") not in STATUS:
        errs.append(f"status must be one of {', '.join(STATUS)}")
    team = data.get("team")
    errs += _keys("team", team, KEYS["team"])
    if isinstance(team, dict):
        n, ids, pfc = team.get("drones"), team.get("ids"), team.get("payload_fc_id")
        if not isinstance(n, int) or not 1 <= n <= MAX_DRONES:
            errs.append(f"team.drones must be 1 to {MAX_DRONES}")
        elif not isinstance(ids, list) or len(ids) != n or len(set(ids)) != n \
                or not all(isinstance(i, int) and 1 <= i <= MAX_DRONES for i in ids):
            errs.append(f"team.ids must be {n} different numbers from 1 to {MAX_DRONES}")
        if not isinstance(pfc, int) or not 1 <= pfc <= 255 or (isinstance(ids, list) and pfc in ids):
            errs.append("team.payload_fc_id must be 1 to 255 and not a drone's id")
    if not isinstance(data.get("airframe"), str):
        errs.append("airframe must name a vehicle file in components/simulation/assets/config")
    rig = data.get("rig")
    errs += _keys("rig", rig, KEYS["rig"])
    if isinstance(rig, dict):
        if not isinstance(rig.get("config"), str):
            errs.append("rig.config must name a rig file in components/simulation/assets/config")
        lp = rig.get("latch_points")
        if lp is not None and (not isinstance(lp, list) or not all(isinstance(i, int) and 0 <= i < 8 for i in lp)):
            errs.append("rig.latch_points must be castor-cad rib numbers, 0 to 7")
    errs += _keys("training", data.get("training"), KEYS["training"])
    runner = data.get("runner")
    if runner is not None:
        errs += [e.replace("unknown key", "unknown runner setting") for e in _keys("runner", runner, set(RUNNER_KEYS))]
        if isinstance(runner, dict):
            errs += [f"runner.{k} must be a number" for k, v in runner.items()
                     if k in RUNNER_KEYS and (isinstance(v, bool) or not isinstance(v, (int, float)))]
    return errs


def load(path: str) -> Setup:
    """The setup in directory `path` (its setup.yaml), validated."""
    f = os.path.join(path, "setup.yaml")
    try:
        with open(f) as fh:
            data = yaml.safe_load(fh)
    except OSError as e:
        raise SetupError(f"no setup at {f}: {e.strerror}") from e
    except yaml.YAMLError as e:
        raise SetupError(f"{f}: {e}") from e
    errs = validate(data)
    if errs:
        raise SetupError(f"{f}: " + "; ".join(errs))
    return Setup(data["name"], path, data)


# ---------------------------------------------------------------- in a container

def find(roots=ROOTS) -> Setup:
    """The setup of this host: the mounted override when it holds one, else the one the setup service copied."""
    for root in roots:
        if os.path.isfile(os.path.join(root, "setup.yaml")):
            return load(root)
    raise SetupError(f"no setup.yaml in {', '.join(roots)}")


# ---------------------------------------------------------------- in the repo

def repo_setups_dir(start: str | None = None) -> str:
    """$CASTOR_SETUPS, else the setups/ folder of the castor-main checkout that holds `start` (default: here)."""
    env = os.environ.get("CASTOR_SETUPS")
    if env:
        return env
    d = os.path.abspath(start or os.getcwd())
    while True:
        if os.path.isfile(os.path.join(d, "setups", "ACTIVE")):
            return os.path.join(d, "setups")
        parent = os.path.dirname(d)
        if parent == d:
            raise SetupError("no setups/ACTIVE above this folder: run inside castor-main or set CASTOR_SETUPS")
        d = parent


def names(setups_dir: str) -> list[str]:
    return sorted(n for n in os.listdir(setups_dir) if os.path.isfile(os.path.join(setups_dir, n, "setup.yaml")))


def active_name(setups_dir: str) -> str:
    n = _read_line(os.path.join(setups_dir, "ACTIVE"))
    if not n:
        raise SetupError(f"{setups_dir}/ACTIVE is missing or empty")
    return n


def get(setups_dir: str, name: str | None = None) -> Setup:
    name = name or active_name(setups_dir)
    path = os.path.join(setups_dir, name)
    if not os.path.isfile(os.path.join(path, "setup.yaml")):
        raise SetupError(f"no setup {name} in {setups_dir} (there are: {', '.join(names(setups_dir)) or 'none'})")
    return load(path)


def resolve(spec: str | None, setups_dir: str) -> tuple[Setup, str | None]:
    """'<setup>/<policy>', '<setup>' (its ACTIVE policy) or nothing (setups/ACTIVE): (setup, policy id or None)."""
    if not spec:
        return get(setups_dir), None
    name, _, pid = spec.partition("/")
    return get(setups_dir, name), (pid or None)


def check(setups_dir: str, assets_config: str | None = None) -> list[str]:
    """Every problem in the repo's setups (empty list: all fine). With `assets_config` (the folder of the rig and
    vehicle files), the rig file of every setup is checked too."""
    problems = []
    try:
        active = active_name(setups_dir)
        if active not in names(setups_dir):
            problems.append(f"setups/ACTIVE names {active!r}, which is not a setup")
    except SetupError as e:
        problems.append(str(e))
    for n in names(setups_dir):
        try:
            s = load(os.path.join(setups_dir, n))
        except SetupError as e:
            problems.append(str(e))
            continue
        problems += [f"{n}: {e}" for e in validate(s.data, n)]
        problems += [f"{n}: {e}" for e in _check_rig(s, assets_config)]
        problems += [f"{n}: {e}" for e in _check_policies(s)]
    return problems


def check_dir(path: str) -> list[str]:
    """Every problem in one setup in the container layout (an `export`, or /opt/castor/setup): its setup.yaml, its
    policies/ACTIVE and every slot file of its policies (sha256 against model.yaml, no Git LFS pointer)."""
    try:
        s = load(path)
    except SetupError as e:
        return [str(e)]
    return [f"{s.name}: {e}" for e in _check_policies(s)]


def _check_rig(s: Setup, assets_config: str | None) -> list[str]:
    if not assets_config:
        return []
    f = os.path.join(assets_config, s.data["rig"]["config"])
    try:
        with open(f) as fh:
            rig = yaml.safe_load(fh) or {}
    except OSError:
        return [f"rig file {s.data['rig']['config']} not found in {assets_config}"]
    errs = []
    if rig.get("num_drones") is not None and rig["num_drones"] != s.drones:
        errs.append(f"rig file has num_drones {rig['num_drones']}, the setup {s.drones}")
    if rig.get("vehicle_config") and rig["vehicle_config"] != s.data["airframe"]:
        errs.append(f"rig file flies {rig['vehicle_config']}, the setup names airframe {s.data['airframe']}")
    if not os.path.isfile(os.path.join(assets_config, s.data["airframe"])):
        errs.append(f"airframe file {s.data['airframe']} not found in {assets_config}")
    return errs


def _check_policies(s: Setup) -> list[str]:
    ids = s.policy_ids()
    active = s.active_policy()
    errs = []
    if ids and not active:
        errs.append("has policies but no policies/ACTIVE")
    if active and active not in ids:
        errs.append(f"policies/ACTIVE names {active!r}, which is not a policy here")
    if s.data["status"] == "planned" and ids:
        errs.append("status is planned but it has policies")
    for pid in ids:
        try:
            m = s.policy(pid)
        except SetupError as e:
            errs.append(str(e))
            continue
        p, rig = m.manifest["policy"], m.manifest["rig"]
        if p.get("team_size") != s.drones:
            errs.append(f"{pid}: trained for {p.get('team_size')} drones, the setup has {s.drones}")
        if rig.get("config") and rig["config"] != s.data["rig"]["config"]:
            errs.append(f"{pid}: trained on rig {rig['config']}, the setup's rig is {s.data['rig']['config']}")
        slots = p.get("slots") or []
        if len(slots) != s.drones:
            errs.append(f"{pid}: {len(slots)} slot files for {s.drones} drones")
        for slot in slots:
            errs += [f"{pid}: {e}" for e in _check_file(os.path.join(m.path, slot["file"]), slot.get("sha256"))]
    return errs


def _check_file(path: str, sha256: str | None) -> list[str]:
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError:
        return [f"{os.path.basename(path)} is missing"]
    if data.startswith(LFS_POINTER):
        return [f"{os.path.basename(path)} is a Git LFS pointer, not the file: run git lfs pull"]
    if sha256 and hashlib.sha256(data).hexdigest() != sha256:
        return [f"{os.path.basename(path)}: sha256 differs from model.yaml"]
    return []


def activate(setups_dir: str, name: str, policy_id: str | None = None) -> None:
    s = get(setups_dir, name)
    if policy_id:
        s.policy(policy_id)  # it must exist
        with open(os.path.join(s.policies_dir, "ACTIVE"), "w") as f:
            f.write(policy_id + "\n")
    with open(os.path.join(setups_dir, "ACTIVE"), "w") as f:
        f.write(name + "\n")


def export(setups_dir: str, spec: str | None, out: str, all_policies: bool = False) -> str:
    """Write the container layout of one setup to `out`: setup.yaml, policies/ACTIVE and the active policy (or every
    policy). Returns '<setup>/<policy>'."""
    s, pid = resolve(spec, setups_dir)
    pid = pid or s.active_policy()
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(os.path.join(out, "policies"))
    shutil.copy2(os.path.join(s.path, "setup.yaml"), os.path.join(out, "setup.yaml"))
    if pid:
        s.policy(pid)
        for p in (s.policy_ids() if all_policies else [pid]):
            shutil.copytree(os.path.join(s.policies_dir, p), os.path.join(out, "policies", p))
        with open(os.path.join(out, "policies", "ACTIVE"), "w") as f:
            f.write(pid + "\n")
    return f"{s.name}/{pid}" if pid else s.name


# ---------------------------------------------------------------- command line

def _assets_config(setups_dir: str) -> str | None:
    d = os.path.join(os.path.dirname(os.path.abspath(setups_dir)), "components", "simulation", "assets", "config")
    return d if os.path.isdir(d) else None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="castor-setup", description=__doc__.split("\n\n")[0])
    ap.add_argument("--setups", help="the setups folder (default: $CASTOR_SETUPS, else castor-main's setups/)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check", help="check every setup")
    p = sub.add_parser("check-dir", help="check one setup in the container layout (an export, /opt/castor/setup)")
    p.add_argument("dir")
    sub.add_parser("list", help="every setup and its policies")
    p = sub.add_parser("show", help="one setup and the parameters its policy gives the runner")
    p.add_argument("spec", nargs="?")
    p = sub.add_parser("activate", help="write setups/ACTIVE (and policies/ACTIVE with --policy)")
    p.add_argument("name")
    p.add_argument("--policy")
    p = sub.add_parser("export", help="write the container layout of a setup")
    p.add_argument("spec", nargs="?")
    p.add_argument("--out", required=True)
    p.add_argument("--all-policies", action="store_true")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "check-dir":
            problems = check_dir(a.dir)
            for msg in problems:
                print(f"castor-setup: {msg}", file=sys.stderr)
            print(f"{a.dir}: {len(problems)} problems")
            return 1 if problems else 0
        d = a.setups or repo_setups_dir()
        if a.cmd == "check":
            problems = check(d, _assets_config(d))
            for msg in problems:
                print(f"castor-setup: {msg}", file=sys.stderr)
            print(f"{len(names(d))} setups, {len(problems)} problems")
            return 1 if problems else 0
        if a.cmd == "list":
            active = active_name(d)
            for n in names(d):
                s = load(os.path.join(d, n))
                pa = s.active_policy()
                pols = " ".join(f"{p}*" if p == pa else p for p in s.policy_ids()) or "-"
                print(f"{'*' if n == active else ' '} {n:24} {s.data['status']:8} {s.drones} drones  "
                      f"rig {s.data['rig']['config']:28} policies {pols}")
            return 0
        if a.cmd == "show":
            s, pid = resolve(a.spec, d)
            print(yaml.safe_dump({"setup": s.name, "path": s.path, **{k: s.data[k] for k in ("status", "team", "rig")}},
                                 sort_keys=False).rstrip())
            if s.policy_ids():
                params = s.runner_parameters(s.drones, 0, pid)
                print(yaml.safe_dump({"policy": params["model_id"], "runner parameters (slot 0)": params},
                                     sort_keys=False).rstrip())
            return 0
        if a.cmd == "activate":
            activate(d, a.name, a.policy)
            print(f"setups/ACTIVE = {a.name}" + (f", policies/ACTIVE = {a.policy}" if a.policy else ""))
            return 0
        if a.cmd == "export":
            print(export(d, a.spec, a.out, a.all_policies))
            return 0
    except (SetupError, models.ModelError) as e:
        print(f"castor-setup: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
