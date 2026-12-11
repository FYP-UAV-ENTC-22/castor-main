"""The rig a policy flies, from the assets: which rig file, whether it is the rig the model was trained on, how high
PX4 takes off, and every PX4 SITL setting. Plain Python + numpy + PyYAML, so it runs on the host (stack_sim.sh) and in
Isaac Sim's Python (stack_sim_pegasus.py) alike.

    python3 components/simulation/stack_sim/rig_check.py [--policy SETUP[/POLICY]|DIR] [--rig FILE] [--shell]

Sources of truth:
  - the rig: --rig for one run, else px4_sitl.yaml's `rig` (the rig the simulator builds, payload rig v0.2 since
    2026-12-10), else the rig the model was trained on;
  - the policy package (setups/<setup>/policies/<id>/model.yaml, setups/README.md) names the rig it was trained on
    (rig.config); its other rig
    numbers are checked against the rig file. On the training rig a mismatch is an error, because the onboard runner
    flies with the model's numbers. On another rig the mismatches are warnings (UNTRAINED RIG): the policy is
    retrained for a new rig, and until then it flies it with its training rig's numbers;
  - components/simulation/assets/config: the rig file, its vehicle file, px4_sitl.yaml for PX4's SIL settings and the
    world's datum, and payload_link.yaml for the payload pose the drones are given;
  - take-off height: the height above home where the cables go taut (from the rig geometry) minus px4_sitl.yaml's
    takeoff.taut_margin is the floor; the model's rig.takeoff_height is used when it is above that floor.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from dataclasses import dataclass, field

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CASTOR_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SETUPS_ROOT = os.path.join(CASTOR_ROOT, "setups")
sys.path.insert(0, os.path.join(CASTOR_ROOT, "components", "simulation", "assets"))
sys.path.insert(0, os.path.join(CASTOR_ROOT, "components", "common", "castor_common"))

from castor_assets import config as C  # noqa: E402
from castor_assets import geometry as G  # noqa: E402
from castor_common import setups as S  # noqa: E402

PX4_SITL = "px4_sitl.yaml"
PAYLOAD_LINK = "payload_link.yaml"
TOLERANCE_M = 1e-3
TOLERANCE_DEG = 0.1


class RigError(ValueError):
    pass


def resolve_model(spec: str | None = None, setups_root: str = SETUPS_ROOT) -> tuple[str, str]:
    """(id, directory) of a policy package: <setup>/<policy> or <setup> (its policies/ACTIVE) under setups/, a package
    directory, or the ACTIVE policy of setups/ACTIVE."""
    if spec and os.path.isfile(os.path.join(spec, "model.yaml")):
        path = os.path.realpath(spec)
        return f"stack_sim/{os.path.basename(path)}", path
    try:
        setup, pid = S.resolve(spec, setups_root)
        model = setup.policy(pid)
    except S.SetupError as e:
        raise RigError(f"policy '{spec or 'setups/ACTIVE'}': {e}") from e
    return model.id, model.path


@dataclass
class RigPlan:
    model_id: str
    model_dir: str
    rig_file: str
    rig: C.RigCfg
    vehicle: C.VehicleCfg
    sitl: dict
    mount_local: list
    anchors_local: list
    drone_yaw_deg: list
    home_height: float          # body origin above the ground, standing on the skids
    taut_height: float          # m above home where every cable is just taut (drones straight above their spot)
    takeoff_floor: float        # taut_height - margin
    takeoff_config: float | None
    takeoff_height: float       # what PX4 is asked for
    datum: tuple | None = None  # latitude, longitude [deg], altitude [m] of the simulated world's origin
    mismatches: list = field(default_factory=list)
    notes: list = field(default_factory=list)
    untrained: bool = False     # the rig is not the model's training rig: mismatches are warnings, retrain for it

    @property
    def refused(self) -> bool:
        """True when the run must stop: the model's own training rig disagrees with the model."""
        return bool(self.mismatches) and not self.untrained


def _close(a, b, tol):
    return len(a) == len(b) and all(abs(float(x) - float(y)) <= tol for x, y in zip(a, b))


def _same_turn(model_deg, asset_deg):
    """Each model angle moved by whole turns to the nearest equivalent of the asset's angle in the same slot."""
    if not model_deg or len(model_deg) != len(asset_deg) or None in model_deg:
        return model_deg
    return [a + ((float(m) - a + 180.0) % 360.0 - 180.0) for m, a in zip(model_deg, asset_deg)]


def plan(model: str | None = None, rig_override: str | None = None, rig_overrides=(), vehicle_overrides=(),
         takeoff_override: float | None = None) -> RigPlan:
    model_id, model_dir = resolve_model(model)
    with open(os.path.join(model_dir, "model.yaml")) as f:
        manifest = yaml.safe_load(f) or {}
    mrig = manifest.get("rig") or {}
    sitl = C.load_yaml(PX4_SITL)
    # --rig for one run, else the simulator's rig (px4_sitl.yaml rig), else the rig the model was trained on.
    rig_file = rig_override or sitl.get("rig") or mrig.get("config")
    if not rig_file:
        raise RigError(f"{model_id}: model.yaml names no rig (rig.config) and no --rig was given")
    # Another rig than the training one: its numbers differ from the model's on purpose (the policy is retrained for
    # it), so they are warnings. The training rig itself disagreeing with the model is still an error: then the
    # asset file changed after training, and the onboard runner would fly with numbers that are not the rig's.
    untrained = bool(mrig.get("config")) and os.path.basename(rig_file) != mrig["config"]
    rig = C.load_rig(rig_file, list(rig_overrides))
    vehicle = C.load_vehicle(rig.vehicle_config, list(vehicle_overrides))
    if rig.vehicle != "s500":
        raise RigError(f"{rig_file}: vehicle {rig.vehicle!r}; stack_sim derives PX4 and the take-off from the S500 "
                       f"vehicle file only")

    geo = G.S500Geometry(vehicle)
    mount = geo.mount_point(rig.mount.height)
    mass = G.vehicle_mass_properties(vehicle).total_mass
    layout = G.rig_layout(rig, mount, geo.rotor_envelope_radius, mass, 4 * vehicle.propulsion.max_thrust_per_motor)
    anchors = [[float(x) for x in a] for a in layout.anchors_local]
    yaw_deg = [math.degrees(y) for y in layout.drone_yaw]

    mismatches = []
    if untrained:
        mismatches.append(f"rig file {rig_file}, but the model was trained on {mrig['config']}")
    checks = [
        ("cable_length", [mrig.get("cable_length")], [rig.cable.length], TOLERANCE_M),
        ("payload_height", [mrig.get("payload_height")], [rig.payload.height], TOLERANCE_M),
        ("mount_local", mrig.get("mount_local"), list(mount), TOLERANCE_M),
        ("anchors_local", sum(mrig.get("anchors_local") or [], []), sum(anchors, []), TOLERANCE_M),
        # headings are angles: 358.2 deg and -1.8 deg are the same heading
        ("drone_yaw_deg", _same_turn(mrig.get("drone_yaw_deg"), yaw_deg), yaw_deg, TOLERANCE_DEG),
    ]
    for key, model_value, asset_value, tol in checks:
        if model_value is None or (isinstance(model_value, list) and None in model_value):
            continue  # the manifest does not give it
        if not _close(model_value, asset_value, tol):
            mismatches.append(f"rig.{key}: model {model_value}, assets {[round(v, 4) for v in asset_value]}")
    if len(mrig.get("anchors_local") or []) not in (0, rig.num_drones):
        mismatches.append(f"model has {len(mrig['anchors_local'])} cables, the rig {rig.num_drones} drones")

    # The cables go taut when the mount, straight above where the drone stood, is one cable length from its anchor on
    # the resting payload. Heights from the ground; PX4's take-off height is above home (the body origin on the skids).
    home = geo.spawn_height_on_ground
    anchor_z = G.resting_height(rig) + max(a[2] for a in anchors)
    reach = rig.cable.length ** 2 - (layout.horizontal_distance - layout.anchor_radius) ** 2
    taut = anchor_z + math.sqrt(max(reach, 0.0)) - mount[2] - home
    margin = float((sitl.get("takeoff") or {}).get("taut_margin", 0.3))
    floor = taut - margin
    config = takeoff_override if takeoff_override is not None else mrig.get("takeoff_height")
    notes = []
    if config is None:
        height = floor
        notes.append(f"no take-off height configured: {height:.2f} m (cables taut at {taut:.2f} m, margin {margin} m)")
    elif config < floor:
        height = floor
        notes.append(f"configured take-off height {config:.2f} m is below the floor {floor:.2f} m (cables taut at "
                     f"{taut:.2f} m above home, margin {margin} m): taking off to {height:.2f} m")
    else:
        height = float(config)
        notes.append(f"take-off height {height:.2f} m as configured (floor {floor:.2f} m, cables taut at {taut:.2f} m)"
                     + ("; above the taut height, PX4's take-off lifts the payload" if height > taut else ""))
    datum = sitl.get("datum")
    if datum is not None:
        try:
            datum = tuple(float(datum[k]) for k in ("latitude", "longitude", "altitude"))
        except (KeyError, TypeError, ValueError) as e:
            raise RigError(f"{PX4_SITL}: datum needs latitude, longitude and altitude ({e})") from e
    return RigPlan(model_id, model_dir, rig_file, rig, vehicle, sitl, [float(x) for x in mount], anchors, yaw_deg, home,
                   taut, floor, config, height, datum, mismatches, notes, untrained)


def px4_parameters(p: RigPlan, build: str, physics_hz: float, drone_mass: float | None = None,
                   payload: bool = True) -> dict:
    """PX4_PARAM_* for every SITL instance: px4_sitl.yaml plus what the vehicle file decides."""
    params = dict(p.sitl.get("params") or {})
    # Lockstep: PX4 answers a sensor message only once its estimator has run on it, and the estimator runs once per
    # integrated IMU sample. At another rate than the physics' (PX4's SITL default is 250) the two wait on each other.
    params["IMU_INTEG_RATE"] = int(physics_hz)
    if build == "px4_sitl_raptor":
        params.update(p.sitl.get("raptor_params") or {})
        params["IMU_GYRO_RATEMAX"] = int(physics_hz)  # mc_raptor leaves its mode on gyro samples older than 10 ms
    gps = p.sitl.get("gps") or {}
    if gps.get("model") == "rtk":
        params.update(gps.get("rtk_params") or {})
    geo = G.S500Geometry(p.vehicle)
    prop = p.vehicle.propulsion
    # PX4 quad-X order matches the vehicle file's rotor order; PX4's frame is FRD (y to the right), the body's FLU.
    # KM: yaw moment per thrust, positive for a counter-clockwise rotor (spin_directions: -1 = CCW, Pegasus' sign).
    for i, ((x, y), spin) in enumerate(zip(geo.rotor_xy, prop.spin_directions)):
        params.update({f"CA_ROTOR{i}_PX": round(x, 4), f"CA_ROTOR{i}_PY": round(-y, 4),
                       f"CA_ROTOR{i}_KM": round(prop.torque_to_thrust * (1.0 if spin < 0 else -1.0), 4)})
    mass = drone_mass if drone_mass is not None else G.vehicle_mass_properties(p.vehicle).total_mass
    share = p.rig.payload.mass / p.rig.num_drones if payload else 0.0
    hover = (mass + share) * G.GRAVITY / (4 * prop.max_thrust_per_motor)
    # Thrust goes with rotor speed squared, and the simulated motors map a command u to (max - 100) u + 100 rad/s.
    w_max = prop.max_rotor_velocity
    params["MPC_THR_HOVER"] = round((w_max * math.sqrt(hover) - 100.0) / (w_max - 100.0), 3)
    return {f"PX4_PARAM_{k}": str(v) for k, v in params.items()}


def payload_link(p: RigPlan) -> dict | None:
    """Settings of the payload pose each drone is given (payload_link.py), or None for the exact pose."""
    cfg = C.load_yaml(PAYLOAD_LINK)
    return cfg if cfg.get("enabled", True) else None


def gps_receiver(p: RigPlan) -> dict | None:
    """The rtk model's receiver: {update_rate, start, profiles} checked by gnss.py, or None for Pegasus' default
    receiver. Raises gnss.GnssConfigError on a bad profile."""
    import gnss

    gps = p.sitl.get("gps") or {}
    if gps.get("model") != "rtk":
        return None
    rx = dict(gps.get("receiver") or {})
    start = str(rx.get("start", "fixed"))
    return {"update_rate": float(rx.get("update_rate", 5.0)), "start": start,
            "profiles": gnss.check_profiles(gps.get("profiles"), start)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--policy", "--model", dest="policy", default=None,
                    help="<setup>/<policy> or <setup> under setups/, or a package dir; default setups/ACTIVE's")
    ap.add_argument("--rig", default=None, help="another rig file; default px4_sitl.yaml's rig, else the model's")
    ap.add_argument("--takeoff-height", type=float, default=None, help="instead of the model's rig.takeoff_height")
    ap.add_argument("--shell", action="store_true", help="KEY=value lines for a shell; notes go to stderr")
    a = ap.parse_args()
    try:
        p = plan(a.policy, a.rig, takeoff_override=a.takeoff_height)
    except (RigError, C.ConfigError, OSError) as e:
        print(f"rig_check: {e}", file=sys.stderr)
        sys.exit(2)
    out = sys.stderr if a.shell else sys.stdout
    print(f"policy {p.model_id}: rig {p.rig_file}, {p.rig.num_drones} x {p.rig.vehicle}, cables {p.rig.cable.length} m",
          file=out)
    for n in p.notes:
        print(f"  {n}", file=out)
    for m in p.mismatches:
        print(f"  {'UNTRAINED RIG' if p.untrained else 'MISMATCH'} {m}", file=out)
    if a.shell:
        print(f"MODEL_ID={p.model_id}\nMODEL_DIR={p.model_dir}\nRIG={p.rig_file}\nDRONES={p.rig.num_drones}\n"
              f"TAKEOFF_HEIGHT={p.takeoff_height:.2f}\nTAUT_HEIGHT={p.taut_height:.2f}\n"
              f"DATUM={','.join(repr(x) for x in p.datum) if p.datum else ''}")
    if p.untrained:
        print(f"rig_check: WARNING: {p.model_id} was not trained on {p.rig_file}; it flies it with its training rig's "
              f"numbers until it is retrained for this rig", file=sys.stderr)
    elif p.mismatches:
        print("rig_check: the rig in the assets is not the rig this model was trained on (see MISMATCH)",
              file=sys.stderr)
        sys.exit(3)


if __name__ == "__main__":
    main()
