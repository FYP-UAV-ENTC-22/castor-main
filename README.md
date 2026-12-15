# CASTOR

**C**ooperative **A**erial **S**uspended-load **T**ransport with **O**nboard
**R**einforcement learning.

Three quadrotors cooperatively carry a cable-suspended payload, a *flycrane*.
Each drone runs the multi-agent reinforcement learning policy on its onboard
computer, a Raspberry Pi, and sends setpoints to RAPTOR, a neural inner-loop
controller running on the PX4 flight controller. The payload broadcasts its own
pose to the drones over Wi-Fi, so the system needs no external motion-capture rig.

ENTC Batch 22, Group 25 final year project.

---

## Quick start

```bash
git clone git@github.com:FYP-UAV-ENTC-22/castor-main.git
cd castor-main
./setup.sh
```

`setup.sh` is safe to re-run, and re-running it is how you catch up. It
fast-forwards `main` to `origin/main` (only on a clean `main`; other branches are
left alone), updates every submodule to the pinned commit, reports checkouts left
over from older layouts, and pulls the private developer docs if you are an org
member. Then it asks whether to pull the onboard stack images and the simulation
image. Nothing is installed on the host: Isaac Sim, Isaac Lab, Pegasus, PX4 SITL
and training all come from the simulation image (private, so `docker login
ghcr.io` first).

Flags: `--images`, `--sim`, `--all`, `--no-images`, `--no-pull`, `--recursive`,
`--skip-docs`, `--help`.

Then, in every new shell:

```bash
source env/env.sh
isaac-python <script.py>      # any script that needs Isaac Sim, from anywhere in the repo
```

`env.sh` uses the simulation container (`make sim-image`, see
[docker/README.md](docker/README.md)) when its image exists, and starts it;
otherwise a native Isaac Sim linked by `setup.sh`; otherwise it stops with an
error. `CASTOR_ISAAC=container|native` forces one. Neither an external Isaac
install nor NVIDIA's asset pack is needed with the container.

## Layout

Every piece of source lives under the component that owns it. Each component
becomes one container; submodules sit inside the component that uses them. The
ground station app is not a component: it never runs on a vehicle, so it sits
at the top.

```
castor-main/
├── setup.sh                  one-command workspace setup
├── env/env.sh                Isaac for this shell: the simulation container, else the native `castor` env
├── setups/                   one folder per team configuration and its trained policies (setups/README.md)
├── components/
│   ├── vehicle/              flight controller and sensor interfacing
│   │   ├── PX4-Autopilot/    (fork) flight firmware; the RAPTOR neural-policy module
│   │   └── tools/            MAVLink sniffer, RAPTOR goto
│   ├── localization/         state estimation (empty for now)
│   ├── planning/             the MARL policy's onboard runtime
│   │   ├── MARL_cooperative_aerial_manipulation_ext/   (fork) the former training repo, until castor-training replaces it
│   │   └── skrl/             (fork) RL algorithms (MAPPO / IPPO)
│   ├── system/               state machine, behaviour trees, safety, MRM
│   └── simulation/           Isaac Sim based simulation
│       └── castor-training/  the CASTOR task and its training (Isaac Lab)
│       ├── IsaacLab/         (fork) v2.3.0, patched for Isaac Sim 5.1
│       ├── pegasus_simulator/  (fork) PX4 + ROS 2 bridge for Isaac Sim
│       ├── assets/           S500 and payload rig generator, PX4 SITL settings
│       └── stack_sim/        the onboard stacks of a simulated team, on Pegasus + PX4 SITL
├── castor-payload/           (castor-payload) the payload's ESP32-S3 firmware: Wi-Fi access point, payload pose to the drones, LoRa status
├── castor-cad/               (castor-cad) hardware CAD, one folder per assembly: payload rig, drone-side cable mount
└── castor-dashboard/         (castor-dashboard) ground station app: every drone's telemetry, RTK corrections; runs on a laptop, never on a Pi
```

Two rules hold across the workspace:

- **Forked repositories keep their upstream names.** IsaacLab, skrl,
  PX4-Autopilot, pegasus_simulator and MARL_cooperative_aerial_manipulation_ext
  are somebody else's projects that we track and patch; renaming them would hide
  that. Only CASTOR's own repositories carry the `castor-` prefix.
- **Each subproject has its own conventions.** Different languages, build
  systems and safety constraints — read the subproject before assuming anything
  carries over.

`vehicle`, `localization`, `planning` and `system` run on every drone's
Raspberry Pi. The payload has no Raspberry Pi, only the ESP32. All five, simulation included, run on a laptop or GPU workstation
during simulation and training.

### Moving from the old `external/` layout

The submodules used to live under `external/`, and their names changed with the
move. In an existing clone, after pulling:

```bash
# external/ now holds only stale checkouts. Check them for unpushed work first:
for d in external/*/; do git -C "$d" status --short --branch; done
rm -rf external                 # only once nothing above needs saving
git submodule sync
git submodule update --init     # fetches each submodule at its new path
./setup.sh                      # catches up with main and reports leftovers
```

A fresh clone plus `./setup.sh` gets the same result.

## Containers

Each onboard component runs in its own ROS 2 Jazzy container, all on the host
network and one ROS graph (Fast DDS, domain 20), with a zenoh bridge carrying
selected topics between drones and the ground station. Images are multi-arch
(amd64 and arm64), so the same tag runs on a laptop, a Pi 4 or a Pi 5:
`ghcr.io/fyp-uav-entc-22/castor-{vehicle,localization,planning,system}`.

Robot identity (id, ROS namespace, the policy's team slot, device paths) comes
from one mounted file, `/etc/castor/robot.yaml`; see
[components/common/config/](components/common/config/README.md).

```bash
make help                 # every target
make images-test          # build and test the four images and castor-setup locally
make stack-up             # run them here, against docker/robot.laptop.yaml
make versions             # which components your branch changes, and which VERSION files to raise
```

Every component has its own version in `components/<component>/VERSION`. Raise it
in the PR that changes the component (1.0.1 bug fix, 1.1.0 feature, 2.0.0 major);
CI builds only the components that changed.

- [docker/README.md](docker/README.md): images, dev containers, adding dependencies.
- [components/common/config/README.md](components/common/config/README.md): robot.yaml, Pi models, the bridge roles, FC settings.
- [castor-dashboard](castor-dashboard/README.md): setting up a Pi, releases and deploying them (always manual).

## Running a training smoke test

```bash
make sim-train-smoke      # castor-training's S500 task with setups/ACTIVE's thresholds, 3 iterations
```

It runs `components/simulation/castor-training/scripts/train.py --setup active` in the simulation container; see
that repo's README for training runs and `scripts/package.py`, which writes a run's policy into its setup.

There is no test suite. Verification means a short headless run and reading the
log.

## Hardware status

**No flight-ready aircraft currently exists.** The earlier ArduCopter rig is
retired; its repo, castor-drone-ops, is kept as a historical record. Three Holybro Pixhawk 6C mini units are on
order. Anything that arms a vehicle or spins motors is props-off until a written
bench procedure exists for the new hardware.

## Developer docs

Design notes, per-repository developer guides, reports and design material live
in a separate private repository, `castor-dev-docs`, readable by org members
only. `setup.sh` clones it into `dev-docs/` when you have access and skips it
silently when you do not — a public clone is complete without it.
