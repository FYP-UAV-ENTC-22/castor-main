import hashlib
import os

import pytest
import yaml

from castor_common import setups

REPO_SETUPS = os.path.normpath(os.path.join(os.path.dirname(__file__), "../../../../setups"))
REPO_ASSETS = os.path.normpath(os.path.join(os.path.dirname(__file__), "../../../simulation/assets/config"))
ONNX = b"not really onnx, but bytes with a hash"

SETUP = {
    "schema": 1, "name": "demo-3", "status": "trained", "description": "test",
    "team": {"drones": 3, "ids": [1, 2, 3], "payload_fc_id": 9},
    "airframe": "s500.yaml",
    "rig": {"config": "rig.yaml"},
    "training": {"task": "Isaac-demo-v0", "repo": "org/castor-training"},
}


def manifest(team=3):
    sha = hashlib.sha256(ONNX).hexdigest()
    return {
        "name": "demo", "version": "v1",
        "policy": {"team_size": team, "frame_dim": 42 + team, "history": 3, "action_dim": 3, "rate_hz": 50,
                   "slots": [{"file": f"policy_{i}.onnx", "sha256": sha} for i in range(team)]},
        "flight": {"setpoint_step_scale": 0.02, "setpoint_leash": 1.5},
        "rig": {"config": "rig.yaml", "cable_length": 3.0, "payload_height": 0.03, "mount_local": [0, 0, -0.18],
                "lift_height": 1.0, "anchors_local": [[0.3, 0, 0]] * team},
    }


def make_setup(root, name="demo-3", data=None, policies=("v1",), active="v1"):
    d = root / name
    (d / "policies").mkdir(parents=True)
    data = dict(data or SETUP, name=name)
    (d / "setup.yaml").write_text(yaml.safe_dump(data))
    for pid in policies:
        p = d / "policies" / pid
        p.mkdir()
        m = manifest(data["team"]["drones"])
        (p / "model.yaml").write_text(yaml.safe_dump(m))
        for slot in m["policy"]["slots"]:
            (p / slot["file"]).write_bytes(ONNX)
    if active:
        (d / "policies" / "ACTIVE").write_text(active + "\n")
    return d


def repo(tmp_path, **kw):
    root = tmp_path / "setups"
    root.mkdir()
    make_setup(root, **kw)
    (root / "ACTIVE").write_text("demo-3\n")
    return root


def test_schema_refuses_unknown_keys_and_bad_teams():
    bad = dict(SETUP, colour="red", team={"drones": 3, "ids": [1, 1, 2], "payload_fc_id": 2})
    errs = setups.validate(bad, "demo-3")
    assert "unknown key colour" in errs
    assert any("team.ids" in e for e in errs)
    assert any("payload_fc_id" in e for e in errs)
    assert any("differs from its folder" in e for e in setups.validate(SETUP, "other"))
    assert setups.validate(SETUP, "demo-3") == []


def test_runner_settings_are_checked_and_override_the_policy(tmp_path):
    assert setups.validate(dict(SETUP, runner={"goal_tolerance": 1}), "demo-3") == ["unknown runner setting runner.goal_tolerance"]
    assert setups.validate(dict(SETUP, runner={"lift_speed": "fast"}), "demo-3") == ["runner.lift_speed must be a number"]
    d = make_setup(tmp_path, data=dict(SETUP, runner={"goal_position_tolerance": 0.2, "setpoint_step_scale": 0.03}))
    p = setups.load(str(d)).runner_parameters(3, 1)
    assert p["goal_position_tolerance"] == 0.2 and p["setpoint_step_scale"] == 0.03  # the setup wins
    assert p["setpoint_leash"] == 1.5 and p["model_id"] == "demo-3/v1"
    assert p["model_path"].endswith("policies/v1/policy_1.onnx")


def test_the_mounted_setup_wins_over_the_baked_one(tmp_path):
    mounted, baked = tmp_path / "mounted", tmp_path / "baked"
    mounted.mkdir()
    make_setup(tmp_path, "baked")
    assert setups.find((str(mounted), str(baked))).name == "baked"
    make_setup(tmp_path, "mounted")
    assert setups.find((str(mounted), str(baked))).name == "mounted"
    with pytest.raises(setups.SetupError, match="no setup.yaml"):
        setups.find((str(tmp_path / "none"),))


def test_team_and_policy_mismatches_are_refused(tmp_path):
    s = setups.load(str(make_setup(tmp_path, policies=("v1", "v2"))))
    with pytest.raises(setups.SetupError, match="for 3 drones, this team has 4"):
        s.runner_parameters(4, 0)
    assert s.policy().id == "demo-3/v1" and s.policy("v2").id == "demo-3/v2"
    with pytest.raises(setups.SetupError, match="no policy v9"):
        s.policy("v9")


def test_check_finds_what_is_wrong(tmp_path):
    root = repo(tmp_path)
    assert setups.check(str(root)) == []
    (root / "demo-3" / "policies" / "v1" / "policy_2.onnx").write_bytes(b"version https://git-lfs.github.com/spec/v1\n")
    (root / "demo-3" / "policies" / "v1" / "policy_1.onnx").write_bytes(b"changed")
    (root / "ACTIVE").write_text("gone\n")
    problems = "\n".join(setups.check(str(root)))
    assert "Git LFS pointer" in problems and "sha256 differs" in problems and "'gone'" in problems


def test_export_writes_the_container_layout_and_activate_moves_the_pointers(tmp_path):
    root = repo(tmp_path, policies=("v1", "v2"))
    out = tmp_path / "out"
    assert setups.export(str(root), "demo-3/v2", str(out)) == "demo-3/v2"
    assert (out / "setup.yaml").is_file() and (out / "policies" / "ACTIVE").read_text() == "v2\n"
    assert sorted(os.listdir(out / "policies")) == ["ACTIVE", "v2"]
    s = setups.find((str(out),))
    assert s.policy().id == "demo-3/v2" and s.policy().path == str(out / "policies" / "v2")
    setups.activate(str(root), "demo-3", "v2")
    assert setups.get(str(root)).active_policy() == "v2"


def test_check_dir_checks_one_exported_setup(tmp_path):
    root = repo(tmp_path, policies=("v1", "v2"))
    out = tmp_path / "out"
    setups.export(str(root), "demo-3/v2", str(out))
    assert setups.check_dir(str(out)) == []
    (out / "policies" / "v2" / "policy_1.onnx").write_bytes(b"version https://git-lfs.github.com/spec/v1\n")
    assert setups.check_dir(str(out)) == ["demo-3: v2: policy_1.onnx is a Git LFS pointer, not the file: run git lfs pull"]
    (out / "policies" / "ACTIVE").write_text("v9\n")
    assert any("policies/ACTIVE names 'v9'" in e for e in setups.check_dir(str(out)))
    assert setups.check_dir(str(tmp_path / "nothing"))[0].startswith("no setup at")


@pytest.mark.skipif(not os.path.isfile(os.path.join(REPO_SETUPS, "ACTIVE")), reason="no castor-main setups/ here")
def test_the_repo_setups_are_consistent():
    assert setups.check(REPO_SETUPS, REPO_ASSETS if os.path.isdir(REPO_ASSETS) else None) == []
