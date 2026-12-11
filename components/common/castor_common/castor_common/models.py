"""Policy packages: one folder per trained policy, inside a setup's policies/ (castor_common/setups.py finds them).

A package is model.yaml plus the files it lists: one ONNX file per team slot. This module reads a package and turns
it into castor_policy's parameters; which package flies is the setup's business.
"""

from __future__ import annotations

import os
from dataclasses import dataclass

import yaml

class ModelError(Exception):
    pass


@dataclass
class Model:
    id: str
    path: str
    manifest: dict

    def slot_file(self, team_index: int) -> str:
        slots = self.manifest["policy"]["slots"]
        if not 0 <= team_index < len(slots):
            raise ModelError(f"{self.id} has {len(slots)} slots, this drone is team slot {team_index}")
        return os.path.join(self.path, slots[team_index]["file"])

    def runner_parameters(self, team_size: int, team_index: int) -> dict:
        """castor_policy parameters for the drone in `team_index` of a team of `team_size`."""
        p, rig, flight = self.manifest["policy"], self.manifest["rig"], self.manifest["flight"]
        if p["team_size"] != team_size:
            raise ModelError(f"{self.id} was trained for {p['team_size']} drones, this team has {team_size}")
        params = {
            "model_id": self.id,
            "model_path": self.slot_file(team_index),
            "rate_hz": float(p["rate_hz"]),
            "history": int(p["history"]),
            "obs_frame_base": int(p["frame_dim"]) - team_size,
            "setpoint_step_scale": float(flight["setpoint_step_scale"]),
            "setpoint_leash": float(flight["setpoint_leash"]),
            # ROS parameters cannot be None: 0 means no cap / no filter
            "setpoint_max_speed": float(flight.get("setpoint_max_speed") or 0.0),
            "action_clip": float(flight.get("action_clip") or 0.0),
            "velocity_filter_s": float(flight.get("velocity_filter_s") or 0.0),
            "velocity_gain": float(flight.get("velocity_gain", 1.0)),
            "drone_speed_soft": float(flight.get("drone_speed_soft") or 0.0),
            "drone_speed_limit": float(flight.get("drone_speed_limit") or 0.0),
            "policy_point_local": [float(x) for x in p.get("point_local", (0.0, 0.0, 0.0))],
            # the rig, for the lift and the hand-over check
            "rig_mount_local": [float(x) for x in rig["mount_local"]],
            "rig_anchor_local": [float(x) for x in rig["anchors_local"][team_index]],
            "rig_cable_length": float(rig["cable_length"]),
            "rig_payload_height": float(rig["payload_height"]),
            "lift_height": float(rig["lift_height"]),
        }
        box = flight.get("goal_box")
        if box:
            params["goal_box_min"] = [float(x) for x in box["min"]]
            params["goal_box_max"] = [float(x) for x in box["max"]]
        return params


def load(path: str, model_id: str | None = None) -> Model:
    manifest_path = os.path.join(path, "model.yaml")
    try:
        with open(manifest_path) as f:
            manifest = yaml.safe_load(f)
    except OSError as e:
        raise ModelError(f"no manifest at {manifest_path}: {e.strerror}") from e
    for key in ("policy", "flight", "rig"):
        if not isinstance(manifest.get(key), dict):
            raise ModelError(f"{manifest_path} has no '{key}' section")
    return Model(model_id or f"{manifest.get('name')}/{manifest.get('version')}", path, manifest)
