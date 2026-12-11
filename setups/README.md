# Setups

A setup is one configuration of the team: how many drones, which airframe, which payload rig and cables, how to
train for it, and the policies trained for it. Simulation, training and the onboard stack all read the setup, so one
change here reaches all of them.

```
setups/
├── ACTIVE                         the setup in use (one name)
└── <name>/
    ├── setup.yaml                 the numbers of this configuration (schema below)
    └── policies/
        ├── ACTIVE                 the policy in use (one id)
        └── <id>/                  one package per training run
            ├── model.yaml         where it came from, what it expects, how to fly it
            ├── policy_<agent>.onnx    one exported actor per team slot, input scaler inside (Git LFS)
            ├── policy_<agent>_test.npz test vectors from the export (Git LFS, not in the image)
            └── policy_trace.npz   a trace recorded in the training env (Git LFS, not in the image)
```

A policy is named `<setup>/<id>`, for example `s500-disc-3m/v1`. A committed package never changes: a re-export or a
retrain is a new id, and `policies/ACTIVE` moves to it in its own commit.

The ONNX and NPZ files are Git LFS objects. Once per machine run `git lfs install`; after a clone run
`git lfs pull`. A build with LFS pointers in place of the files stops with a message saying so.

## setup.yaml

```yaml
schema: 1
name: s500-disc-3m                  # the folder name
status: legacy                      # planned (no policy yet), trained, or legacy
description: >-
  Three S500s carrying the training disc on 3 m cables.
team:
  drones: 3                         # 1 to 8
  ids: [1, 2, 3]                    # robot ids (MAV_SYS_ID), one per drone
  payload_fc_id: 9                  # the payload flight controller's MAV_SYS_ID
airframe: s500.yaml                 # components/simulation/assets/config
rig:
  config: payload_rig_marl_s500.yaml   # components/simulation/assets/config
  latch_points: [0, 3, 5]           # optional: castor-cad ribs that carry a latch
training:
  task: Isaac-castor-s500-px4-payload-decentralized-hovering-v0
  repo: FYP-UAV-ENTC-22/MARL_cooperative_aerial_manipulation_ext
runner:                             # optional: castor_policy parameters, on top of the policy's model.yaml
  goal_position_tolerance: 0.3
```

Unknown keys are errors. `runner:` takes only castor_policy's tunable parameters (`castor_common/setups.py`,
`RUNNER_KEYS`). Precedence, lowest first: the runner's built-in default, the policy's `model.yaml`, the setup's
`runner:`, a launch argument.

## The castor-setup tool

```bash
castor-setup check                       # every setup: schema, team, rig files, policies, sha256, LFS pointers
castor-setup list                        # setups and their policies; * marks the active ones
castor-setup show [SETUP[/POLICY]]       # a setup and the parameters its policy gives the runner
castor-setup activate SETUP [--policy ID]
castor-setup export SETUP[/POLICY] --out DIR    # the layout a drone sees (below)
```

Outside a container: `PYTHONPATH=components/common/castor_common python3 -m castor_common.setups <command>`.

## How a setup reaches the runner

A drone sees one setup at `/opt/castor/setup`: `setup.yaml`, `policies/ACTIVE` and that policy. The image
`castor-setup` carries the active setup with only its active policy; its version is `setups/VERSION`, raised with
every change in `setups/` like a component's (`make versions`). On a Pi, the compose service `setup` copies it into a
volume that every component mounts read-only at `/opt/castor/setup`, then exits; planning starts after the copy, and
again when a release brings a new setup. A release from the dashboard pins `castor-setup` by digest like the four
component images.

Build it with `docker/build_runtime.sh setup` (or `make images`). The build checks what it ships
(`castor-setup check-dir`): every slot file must match its `sha256` in `model.yaml`, and a Git LFS pointer stops it
(run `git lfs pull`).

`/var/lib/castor/setup` (`CASTOR_SETUP_DIR`, mounted read-only) wins when it holds a `setup.yaml`. To fly another
setup or policy without a new image, export it there (`castor-setup export SETUP/ID --out /var/lib/castor/setup`), or
launch planning with `policy:=<id>`, and restart the planning container.

- **stack_sim**: `stack_sim.sh up [--policy SETUP[/ID]]` exports the chosen policy into each simulated drone's setup
  folder, so stack_sim always flies the repo's copy, with no image rebuild. `make sim-pegasus-ros2 POLICY=...` builds
  the same policy's rig.
- **Pi**: the release's `castor-setup` flies by default.
- **`make stack-up`** (the stack on this laptop): `castor-setup:local`, like a Pi.

## What reads model.yaml

| Field | Used by |
|---|---|
| `policy.slots[i]` | `castor_policy` on the drone with `team.index = i` |
| `policy.frame_dim`, `history`, `rate_hz`, `point_local` | `castor_policy`: observation width, loop rate, the point given to the policy as the drone's position |
| `flight.*` | `castor_policy`: step scale, speed cap, leash, velocity filter, drone speed limits, goal clamp |
| `rig.*` | `castor_policy`: cable span for the hand-over check, lift height; stack_sim: the training rig and the take-off height |
| `training.*` | reference, and the parity check in `components/planning/tools/check_model.py` |

## Adding a policy

castor-training writes a run's policy package into the setup it trained (`train.py --setup NAME`, then
`scripts/package.py <run>` in the simulation container): one ONNX file per drone checked against PyTorch, their test
vectors, `policy_trace.npz` recorded with the run's rig and settings, and `model.yaml` from the run's saved config and
rig. A package from elsewhere: export the checkpoint into a new id folder, copy the previous `model.yaml` and update
`source`, `policy.slots` (with `sha256sum`) and `rig`/`flight` if they changed. Then check the export against its
trace and the setup:

```bash
python components/planning/tools/check_model.py SETUP/ID     # needs numpy, pyyaml, onnxruntime
castor-setup check
```
