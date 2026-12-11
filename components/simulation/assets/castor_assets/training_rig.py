"""The training articulation of a rig: N S500s carrying a payload on cables that can go slack, as one URDF.

castor-training (Isaac Lab) needs the whole rig as one articulation rooted at the payload; stack_sim builds the same rig
from the same config with separate bodies and distance-joint cables (usd_build.py). Both read the rig file, its vehicle
file and, when the rig file names one, the castor-cad physics file, so there is one source for every number.

    load_link                              the payload (with its rig, as one body)
      rope_<i>_ball_0_{x,y,z}              ball joint at the payload anchor
        rope_<i>_lower                     lower half of the cable, drawn from the anchor up
          rope_<i>_slide                   prismatic, along the cable: 0 at full length, negative when shorter
            rope_<i>_upper                 upper half of the cable, drawn from the drone's end down
              rope_<i>_ball_1_{x,y,z}      ball joint at the drone's cable mount
                Falcon<i>/mount_link       the tie point, on the rod between the landing gear's feet
                  Falcon<i>/base_link      the S500 body (fixed to the mount)
                    Falcon<i>/rotor_0..3   PX4 quad-X order

The cable is castor-main's `distance` cable: it has a maximum length and nothing else. PhysX's distance joint cannot
sit inside an articulation, so the same constraint is a telescoping link here: the slide joint's upper limit is the
cable's length, below it the link shortens freely. Taut, the slide sits on its limit and the joint's reaction force is
the cable tension; slack, the slide reads how much.

Links keep the ``Falcon<i>`` prefix the training task matches on. A ball joint made of three hinges (x, then y, then z)
locks up when its y hinge reaches 90 degrees, which is when the cable lies along the joint frame's x axis. Each anchor
frame is therefore yawed so that x is tangential to the payload: a cable only lies along it when it is flat and wrapped
around the rim, which flight does not produce. The spawn pose is two joint angles per cable, both on x hinges:
``+spawn_angle`` at the anchor tilts the cable outward, ``-spawn_angle`` at the mount levels the drone.

Ported from castor-training's scripts/tools/gen_s500_rig_urdf.py (the MARL extension's), which read hand copies of
these numbers. That generator's output is kept frozen in castor-training as the rig of every policy trained before
castor-training (setup s500-disc-3m); this one builds every rig since. Plain Python + numpy + PyYAML::

    python build_assets.py --rig payload_rig_v0_2.yaml --training-rig OUT_DIR
"""

from __future__ import annotations

import hashlib
import math
import os
import shutil
from dataclasses import dataclass

import numpy as np
import yaml

from . import config as C
from . import geometry as G

# The articulation's cable links: their halves' joints, never reached in flight. Not physical quantities.
CABLE_MIN_LENGTH = 0.3  # m, how short the telescoping link can get
BALL_LINK_MASS = 0.0002  # kg, each of the two links inside a ball joint
BALL_LINK_INERTIA = 1.0e-5  # kg m^2
MOUNT_LINK_MASS = 1.0e-4
MOUNT_LINK_INERTIA = 1.0e-6

# castor-main's colours (usd_build.py), plus a heading mark for the payload
LOOKS = {
    "payload": "0.95 0.70 0.12 1",
    "mark": "0.1 0.1 0.1 1",
    "cable": "0.92 0.92 0.88 1",
    "carbon": "0.035 0.035 0.04 1",
    "nylon": "0.07 0.07 0.075 1",
    "pcb": "0.04 0.04 0.04 1",
    "motor": "0.06 0.06 0.065 1",
    "motor_cap": "0.75 0.06 0.06 1",
    "prop_ccw": "0.82 0.82 0.80 1",
    "prop_cw": "0.16 0.16 0.17 1",
    "foam": "0.03 0.03 0.03 1",
    "foam_ring": "0.70 0.05 0.05 1",
    "battery": "0.13 0.22 0.50 1",
    "avionics": "0.08 0.32 0.18 1",
    "gps_mast": "0.85 0.85 0.85 1",
    "rod": "0.55 0.55 0.58 1",
}
# the mass-budget boxes that are drawn (each has a look of its own name)
DRAWN_BOXES = ("battery", "avionics", "gps_mast")
# URDF cylinders lie along z; these turn one onto another axis.
ALONG = {"z": (0, 0, 0), "x": (0, math.pi / 2, 0), "y": (math.pi / 2, 0, 0)}


def fmt(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def inertial(mass: float, inertia, xyz=(0, 0, 0)) -> str:
    """inertia: [ixx, iyy, izz] or a 3 x 3 matrix, about the centre of mass `xyz`, link axes."""
    i = np.asarray(inertia, dtype=float)
    if i.shape == (3,):
        i = np.diag(i)
    return (
        f'    <inertial>\n      <origin rpy="0 0 0" xyz="{fmt(xyz)}"/>\n      <mass value="{mass:.6g}"/>\n'
        f'      <inertia ixx="{i[0, 0]:.6g}" ixy="{i[0, 1]:.6g}" ixz="{i[0, 2]:.6g}" iyy="{i[1, 1]:.6g}" '
        f'iyz="{i[1, 2]:.6g}" izz="{i[2, 2]:.6g}"/>\n'
        "    </inertial>\n"
    )


def shape(tag: str, geometry: str, xyz=(0, 0, 0), rpy=(0, 0, 0), look: str | None = None) -> str:
    material = f'      <material name="{look}"/>\n' if look else ""
    return (
        f'    <{tag}>\n      <origin rpy="{fmt(rpy)}" xyz="{fmt(xyz)}"/>\n'
        f"      <geometry>{geometry}</geometry>\n{material}    </{tag}>\n"
    )


def box(size) -> str:
    return f'<box size="{fmt(size)}"/>'


def cylinder(radius: float, length: float) -> str:
    return f'<cylinder radius="{radius:.6g}" length="{length:.6g}"/>'


def link(name: str, body: str) -> str:
    return f'  <link name="{name}">\n{body}  </link>\n'


def joint(name, kind, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0), axis=None, limit=None) -> str:
    out = f'  <joint name="{name}" type="{kind}">\n    <origin rpy="{fmt(rpy)}" xyz="{fmt(xyz)}"/>\n'
    out += f'    <parent link="{parent}"/>\n    <child link="{child}"/>\n'
    if axis is not None:
        out += f'    <axis xyz="{fmt(axis)}"/>\n'
    if limit is not None:
        out += f'    <limit lower="{limit[0]:.6g}" upper="{limit[1]:.6g}" effort="1000" velocity="100"/>\n'
    return out + "  </joint>\n"


def ball_joint(prefix: str, parent: str, child: str, xyz=(0, 0, 0), rpy=(0, 0, 0)) -> str:
    """Three revolute axes with two near-massless links between them: URDF has no spherical joint."""
    tiny = inertial(BALL_LINK_MASS, [BALL_LINK_INERTIA] * 3)
    return (
        link(f"{prefix}_a", tiny)
        + link(f"{prefix}_b", tiny)
        + joint(f"{prefix}_x", "continuous", parent, f"{prefix}_a", xyz, rpy, (1, 0, 0))
        + joint(f"{prefix}_y", "continuous", f"{prefix}_a", f"{prefix}_b", axis=(0, 1, 0))
        + joint(f"{prefix}_z", "continuous", f"{prefix}_b", child, axis=(0, 0, 1))
    )


def payload_block(rig: C.RigCfg, meshes: list) -> str:
    """The payload with its rig, one body. Drawn from castor-cad's meshes when the rig has them (files under meshes/
    next to the URDF, looks cad_<k>), else as the disc with a heading stripe; it collides as the disc."""
    p = rig.payload
    geometry = cylinder(p.radius, p.height)
    body = inertial(p.mass, G.payload_inertia_tensor(rig), p.com_offset)
    if meshes:
        for k, m in enumerate(meshes):
            body += shape("visual", f'<mesh filename="meshes/{os.path.basename(m["path"])}"/>', xyz=p.rig_origin,
                          look=f"cad_{k}")
    else:
        body += shape("visual", geometry, look="payload")
        # a stripe along +x, so the payload's heading is visible
        body += shape("visual", box((p.radius, 0.02, 0.004)), xyz=(p.radius / 2, 0, p.height / 2 + 0.002), look="mark")
    body += shape("collision", geometry)
    return link("load_link", body)


def cable_block(i: int, cable: C.CableCfg, anchor_xyz, anchor_yaw: float) -> str:
    length, half = cable.length, cable.length / 2
    mass = cable.mass / 2
    transverse = mass * half**2 / 12.0
    # Each half is drawn from its own end, so the two meet when the cable is taut and overlap when it is not.
    lower = inertial(mass, (transverse, transverse, 1e-6), xyz=(0, 0, half / 2)) + shape(
        "visual", cylinder(cable.radius, half), xyz=(0, 0, half / 2), look="cable"
    )
    upper = inertial(mass, (transverse, transverse, 1e-6), xyz=(0, 0, -half / 2)) + shape(
        "visual", cylinder(cable.radius, half), xyz=(0, 0, -half / 2), look="cable"
    )
    out = link(f"rope_{i}_lower", lower) + link(f"rope_{i}_upper", upper)
    out += ball_joint(f"rope_{i}_ball_0", "load_link", f"rope_{i}_lower", anchor_xyz, (0, 0, anchor_yaw))
    out += joint(
        f"rope_{i}_slide", "prismatic", f"rope_{i}_lower", f"rope_{i}_upper", (0, 0, length), axis=(0, 0, 1),
        limit=(CABLE_MIN_LENGTH - length, 0.0),
    )
    out += ball_joint(f"rope_{i}_ball_1", f"rope_{i}_upper", f"Falcon{i}/mount_link")
    return out


@dataclass
class Drone:
    """One S500 as the URDF draws and weighs it (from the vehicle file and castor_assets.geometry)."""

    vehicle: C.VehicleCfg
    geo: G.S500Geometry
    mass: G.MassProperties
    mount: np.ndarray  # cable tie point, body frame
    rod_diameter: float


def drone_block(i: int, d: Drone, anchor_azimuth: float, outward: bool) -> str:
    """One S500, drawn shape for shape the way castor_assets.usd_build draws it."""
    v, geo = d.vehicle, d.geo
    f, mo, lg, bm = v.frame, v.motor, v.landing_gear, v.battery_mount
    parts: list[str] = []

    def vis(look: str, geometry: str, xyz, rpy=(0, 0, 0)):
        parts.append(shape("visual", geometry, xyz, rpy, look))

    def col(geometry: str, xyz, rpy=(0, 0, 0)):
        parts.append(shape("collision", geometry, xyz, rpy))

    z_top_plate, z_bottom_plate, z_underside = geo.z_top_plate, geo.z_bottom_plate, geo.z_plate_underside
    tee_x, tee_y, tee_z = lg.tee_size

    # centre plates and arms
    px, py = f.plate_size
    vis("carbon", box((px, py, f.plate_thickness)), (0, 0, z_top_plate))
    vis("pcb", box((px, py, f.plate_thickness)), (0, 0, z_bottom_plate))
    col(box((px, py, z_top_plate - z_bottom_plate + f.plate_thickness)), (0, 0, 0))
    arm_len = geo.arm_radius - f.arm_root_radius
    mid = (f.arm_root_radius + geo.arm_radius) / 2
    for (x, y), ang in zip(geo.rotor_xy, geo.arm_angles):
        arm_xyz = (mid * math.cos(ang), mid * math.sin(ang), 0)
        vis("nylon", box((arm_len, f.arm_width, f.arm_height)), arm_xyz, (0, 0, ang))
        col(box((arm_len, f.arm_width, f.arm_height)), arm_xyz, (0, 0, ang))
        vis("nylon", cylinder(f.arm_width * 0.65, f.arm_height), (x, y, 0))
        vis("motor", cylinder(mo.diameter / 2, mo.height), (x, y, geo.z_motor_centre))
        vis("motor_cap", cylinder(mo.diameter / 2 * 0.7, 0.003), (x, y, geo.z_motor_top + 0.0015))

    # landing gear: top mount, pole, tee, skid with foam, per side
    z_pole = (geo.z_pole_top + geo.z_pole_bottom) / 2
    foam_len = (lg.skid_length - tee_x) / 2 - 0.02
    for y in geo.pole_y:
        x = lg.pole_x
        vis("nylon", box((0.032, 0.030, lg.top_mount_height)), (x, y, z_underside - lg.top_mount_height / 2))
        vis("carbon", cylinder(lg.pole_diameter / 2, lg.pole_length), (x, y, z_pole))
        vis("nylon", box(lg.tee_size), (x, y, geo.z_tee_centre))
        vis("carbon", cylinder(lg.skid_diameter / 2, lg.skid_length), (x, y, geo.z_skid), ALONG["x"])
        for sx in (-1, 1):
            cx = x + sx * (tee_x / 2 + 0.005 + foam_len / 2)
            vis("foam", cylinder(lg.foam_diameter / 2, foam_len), (cx, y, geo.z_skid), ALONG["x"])
            for j in range(3):
                ring_xyz = (cx + (j - 1) * foam_len / 3, y, geo.z_skid)
                vis("foam_ring", cylinder(lg.foam_diameter / 2 + 0.0005, 0.004), ring_xyz, ALONG["x"])
        col(cylinder(lg.pole_diameter / 2, lg.pole_length), (x, y, z_pole))
        skid_radius = max(lg.foam_diameter, lg.skid_diameter) / 2
        col(cylinder(skid_radius, lg.skid_length), (x, y, geo.z_skid), ALONG["x"])

    # battery mount: two rails under the frame, on four brackets
    if bm.enabled:
        z_rail = z_underside - bm.drop
        bracket_h = bm.drop + bm.rail_diameter / 2
        for y in (bm.rail_spacing / 2, -bm.rail_spacing / 2):
            vis("carbon", cylinder(bm.rail_diameter / 2, bm.rail_length), (0, y, z_rail), ALONG["x"])
            for sx in (-1, 1):
                vis("nylon", box((0.012, 0.016, bracket_h)), (sx * 0.055, y, z_underside - bracket_h / 2))

    # battery, avionics, GPS on its mast
    boxes = {item.name: item for item in v.mass.items if item.kind == "box"}
    for name in DRAWN_BOXES:
        if name in boxes:
            vis(name, box(boxes[name].size), boxes[name].pos)
    if "battery" in boxes:
        col(box(boxes["battery"].size), boxes["battery"].pos)
    if "gps_mast" in boxes:
        gps = boxes["gps_mast"]
        mast_h = gps.pos[2] - gps.size[2] / 2 - z_top_plate
        vis("carbon", cylinder(0.005, mast_h), (gps.pos[0], gps.pos[1], z_top_plate + mast_h / 2))

    # the cross rod the cable ties to
    rod_length = lg.pole_spacing + lg.pole_diameter
    vis("rod", cylinder(d.rod_diameter / 2, rod_length), tuple(d.mount), ALONG["y"])

    body = inertial(d.mass.body_mass, d.mass.inertia, d.mass.com) + "".join(parts)
    mount = inertial(MOUNT_LINK_MASS, [MOUNT_LINK_INERTIA] * 3)

    name = f"Falcon{i}"
    out = link(f"{name}/mount_link", mount) + link(f"{name}/base_link", body)
    # The mount frame has the anchor frame's yaw, a quarter turn past the anchor's azimuth: turn it back to face
    # outward, or all the way back to the payload's +x.
    yaw = -math.pi / 2 if outward else -math.pi / 2 - anchor_azimuth
    out += joint(f"{name}/mount_joint", "fixed", f"{name}/mount_link", f"{name}/base_link", tuple(-d.mount), (0, 0, yaw))

    # rotors: a hub and two blades, pitched 10 degrees the way the propeller turns. The propeller's inertia is that of
    # its blade as a rod about x and y, twice that about the spin axis, as the earlier training rig had it.
    prop = v.propeller
    blade_len = prop.diameter / 2 - 0.008
    i_blade = prop.mass * prop.diameter**2 / 12.0
    for k, pos in enumerate(geo.rotor_positions):
        ccw = v.propulsion.spin_directions[k] < 0
        look = "prop_ccw" if ccw else "prop_cw"
        twist = math.radians(10.0) * (1 if ccw else -1)
        body = inertial(prop.mass, (i_blade, i_blade, 2 * i_blade))
        body += shape("visual", cylinder(0.008, 0.010), look="motor")
        for sx, blade_yaw in ((1, 0.0), (-1, math.pi)):
            blade_xyz = (sx * (0.008 + blade_len / 2), 0, 0)
            body += shape("visual", box((blade_len, 0.022, 0.003)), blade_xyz, (twist, 0, blade_yaw), look)
        out += link(f"{name}/rotor_{k}", body)
        out += joint(f"{name}/rotor_{k}_joint", "continuous", f"{name}/base_link", f"{name}/rotor_{k}", tuple(pos),
                     axis=(0, 0, 1))
    return out


@dataclass
class TrainingRig:
    urdf: str
    joint_pos: dict  # spawn pose: joint name -> angle
    summary: dict  # what the task and the policy package read (rig.yaml)
    meshes: list  # castor-cad mesh files the URDF draws, copied into meshes/ next to it


def build(rig: C.RigCfg, vehicle: C.VehicleCfg, rig_config: str = "", sources: dict | None = None) -> TrainingRig:
    """The training URDF, its spawn pose and its summary for `rig` flown by `vehicle`."""
    if rig.vehicle != "s500":
        raise C.ConfigError(f"the training rig draws an S500; the rig flies {rig.vehicle}")
    if rig.cable.model != "distance":
        raise C.ConfigError("the training rig's cables are distance cables (a maximum length): set cable.model distance")
    n = rig.num_drones
    geo = G.S500Geometry(vehicle)
    mass = G.vehicle_mass_properties(vehicle)
    drone = Drone(vehicle, geo, mass, geo.mount_point(rig.mount.height), rig.mount.rod_diameter)
    anchors, azimuths = G.payload_anchors(rig)
    theta = math.radians(rig.formation.cable_angle_deg)
    outward = rig.formation.drone_yaw == "outward"

    urdf = '<?xml version="1.0" ?>\n<!-- Generated by castor_assets.training_rig. Do not edit by hand. -->\n'
    meshes = C.load_meshes(rig.payload)
    urdf += '<robot name="castor_rig">\n'
    for look, rgba in LOOKS.items():
        urdf += f'  <material name="{look}"><color rgba="{rgba}"/></material>\n'
    for k, m in enumerate(meshes):
        urdf += f'  <material name="cad_{k}"><color rgba="{fmt(m["colour"])} 1"/></material>\n'
    urdf += payload_block(rig, meshes)
    joint_pos = {}
    for i in range(1, n + 1):
        anchor, phi = anchors[i - 1], azimuths[i - 1]
        urdf += cable_block(i, rig.cable, tuple(anchor), phi + math.pi / 2) + drone_block(i, drone, phi, outward)
        joint_pos[f"rope_{i}_ball_0_x"] = round(theta, 6)
        joint_pos[f"rope_{i}_ball_1_x"] = round(-theta, 6)
    urdf += "</robot>\n"

    g = G.GRAVITY
    drone_total = mass.body_mass + 4 * vehicle.propeller.mass
    hover_per_motor = (drone_total + (rig.payload.mass + n * rig.cable.mass) / n) * g / 4
    summary = {
        "num_drones": n,
        "config": rig_config,
        "sources": sources or {},
        "payload": {
            "mass": float(rig.payload.mass),
            "com": [float(x) for x in rig.payload.com_offset],
            "inertia": np.round(G.payload_inertia_tensor(rig), 8).tolist(),
            "radius": float(rig.payload.radius),
            "height": float(rig.payload.height),
        },
        "drone": {
            "mass": round(float(drone_total), 6),
            "com": np.round(mass.com, 6).tolist(),
            "inertia": np.round(mass.inertia, 8).tolist(),
        },
        # the policy package's rig block (castor_common models.py): slot i flies cable i
        "cable_length": float(rig.cable.length),
        "payload_height": float(rig.payload.height),
        "mount_local": [round(float(x), 6) for x in drone.mount],
        "anchors_local": [[round(float(x), 6) for x in a] for a in anchors],
        "drone_yaw_deg": [round(math.degrees(phi) % 360.0, 6) if outward else 0.0 for phi in azimuths],
        "spawn_cable_angle_deg": float(rig.formation.cable_angle_deg),
        "hover_thrust_per_motor": round(float(hover_per_motor), 6),
        "max_thrust_per_motor": float(vehicle.propulsion.max_thrust_per_motor),
        "links": urdf.count("<link "),
        "joints": urdf.count("<joint "),
    }
    return TrainingRig(urdf, joint_pos, summary, [m["path"] for m in meshes])


def _sha256(path: str) -> str:
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def write(rig_config: str, out_dir: str, overrides=None, vehicle_config=None, vehicle_overrides=None) -> dict:
    """Build the training rig of the rig file `rig_config` (a name in config/, or a path) into `out_dir`: rig.urdf,
    spawn.yaml (the joint angles of the spawn pose), rig.yaml (the summary) and, for a rig with castor-cad's meshes,
    meshes/. Returns the summary."""
    rig = C.load_rig(rig_config, overrides)
    vehicle_config = vehicle_config or rig.vehicle_config
    vehicle = C.load_vehicle(vehicle_config, vehicle_overrides)
    sources = {
        "rig": {"file": os.path.basename(rig_config), "sha256": _sha256(C.resolve_config_path(rig_config))},
        "vehicle": {"file": os.path.basename(vehicle_config), "sha256": _sha256(C.resolve_config_path(vehicle_config))},
    }
    if rig.payload.physics:
        sources["physics"] = {"file": rig.payload.physics,
                              "sha256": _sha256(C.resolve_repo_path(rig.payload.physics))}
    if overrides:
        sources["overrides"] = list(overrides)
    if vehicle_overrides:
        sources["vehicle_overrides"] = list(vehicle_overrides)
    built = build(rig, vehicle, os.path.basename(rig_config), sources)
    if rig.payload.parts:
        # The rig without its payload, in the payload body's frame (whose origin is the centre of mass of the rig with
        # its payload): what the body becomes when the payload is dropped (castor-training payload drop).
        part = rig.payload.parts["rig"]
        built.summary["payload_drop"] = {"mass": part["mass"], "com": [round(x, 6) for x in part["com"]],
                                         "inertia": part["inertia"]}
    os.makedirs(out_dir, exist_ok=True)
    if built.meshes:
        os.makedirs(os.path.join(out_dir, "meshes"), exist_ok=True)
        for path in built.meshes:
            shutil.copyfile(path, os.path.join(out_dir, "meshes", os.path.basename(path)))
        sources["meshes"] = {"folder": rig.payload.meshes, "files": len(built.meshes)}
    with open(os.path.join(out_dir, "rig.urdf"), "w") as f:
        f.write(built.urdf)
    with open(os.path.join(out_dir, "spawn.yaml"), "w") as f:
        f.write("# Generated by castor_assets.training_rig: joint angles that put the rig in its spawn pose.\n")
        yaml.safe_dump({"joint_pos": built.joint_pos}, f, sort_keys=True)
    with open(os.path.join(out_dir, "rig.yaml"), "w") as f:
        f.write("# Generated by castor_assets.training_rig: the training rig in rig.urdf. Do not edit by hand.\n")
        yaml.safe_dump(built.summary, f, sort_keys=False, default_flow_style=None, width=120)
    return built.summary
