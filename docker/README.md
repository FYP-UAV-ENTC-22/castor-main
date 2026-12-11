# CASTOR containers

One image per component, all built from [Dockerfile](Dockerfile) with a
`COMPONENT` build argument. Every container runs ROS 2 Jazzy on the host
network, Fast DDS, `ROS_DOMAIN_ID=20`. DDS never leaves the host: the default
Fast DDS profile [fastdds_localhost.xml](fastdds_localhost.xml) allows only
shared memory and UDP on 127.0.0.1, for the ROS nodes and the XRCE agent alike,
and the bridge's Cyclone DDS is pinned to 127.0.0.1 in the compose file. The
zenoh bridge is the only path between hosts, and it carries only allow-listed
topics.

Don't set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in these containers. In that
mode Fast DDS and the bridge each advertise a non-loopback address, and the
bridge never discovers a node that starts after it (the XML has the detail).

For the ROS CLI use `docker compose exec <service> bash`, a `docker run` of any
CASTOR image, or a ROS 2 install on the host itself (Humble or Jazzy, Fast DDS)
after `source docker/host_ros_env.sh`. Measured 2026-10-04, host Humble against
the Jazzy containers and the simulator:

| Host settings | Discovery | Data |
|---|---|---|
| ROS defaults | no | no |
| `fastdds_localhost.xml` (the containers' profile) | yes | no: Fast DDS picks shared memory, and the root-owned segments are closed to you |
| `fastdds_host.xml` (what `host_ros_env.sh` sets) | yes | yes, both ways |

With host networking the host and every container share the `ros2` daemon's
port, so a daemon started by another distro or other settings answers with
`!rclpy.ok()` faults; `host_ros_env.sh` stops it. Containers that are killed
rather than stopped leave their shared-memory segments in `/dev/shm` (277 had
piled up by 2026-10-04); `make dds-shm-clean` removes the ones nothing uses.

Restarts need care because of how the bridge works. It tracks the publishers on
its host by node name, so a node that comes back under the same name before its
crashed predecessor's DDS lease runs out loses its route when that lease expires,
and its topics silently stop crossing to other hosts. Hence:

- Containers stop with **SIGINT** (`STOPSIGNAL` in the image, `stop_signal` in
  compose), the only signal on which `ros2 launch` shuts its nodes down cleanly.
- The Fast DDS lease is 5 s.
- Respawning nodes wait `RESPAWN_DELAY_S` (6 s, `castor_common/launch_helpers.py`).
- A container that Docker restarts waits 6 s before starting ROS.

Keep those numbers in step if you change one.

| Image | Contains | Runs |
|---|---|---|
| `castor-vehicle` | Micro XRCE-DDS Agent v2.4.3, `px4_msgs` from the PX4 submodule, `castor_vehicle_interface`, mavlink-router | `vehicle_launch vehicle.launch.py` |
| `castor-localization` | `castor_localization`: places PX4's estimate in the team's world frame | `localization_launch localization.launch.py` |
| `castor-planning` | `castor_policy` + ONNX Runtime 1.30.0 | `planning_launch planning.launch.py` |
| `castor-system` | `castor_supervisor` (YASMIN 6 + BehaviorTree.CPP 4), rosbag2 + MCAP | `system_launch system.launch.py` |
| `castor-setup` | the active setup and its policy ([setups/README.md](../setups/README.md)); not a ROS component | the compose service `setup`: copies it into the volume mounted at `/opt/castor/setup`, then exits |

Each is published for `linux/amd64` and `linux/arm64` under one tag:
`ghcr.io/fyp-uav-entc-22/castor-<component>:<version>` (and `:main`, the newest). An amd64
image does not run on a Pi (`exec format error`); the multi-arch tag makes
each machine pull its own variant.

## Layout (follows ~/rad_autonomy)

```
Makefile                      make <component>-<target>, from the repo root
make/component_colcon.mk      colcon targets shared by every component
docker/
  Dockerfile                  <component>-dev, <component>-final, component-test
  docker-compose.prod.yml     the onboard stack (Pis, or a laptop next to the simulator)
  docker-compose.dev.yml      dev containers with the repo mounted at /home/ws
  build_runtime.sh            build/test/push the -final images (local and CI)
  changed_components.sh       which images a branch changes, which VERSION to raise (make versions)
  build_dev.sh                build the -dev images
  castor_env.sh               sourced by every entrypoint: ROS + robot.yaml
.devcontainer/<component>/
  devcontainer.json           VS Code attaches to that compose service
  deps/apt-dependencies.txt   build/dev apt packages rosdep can't express
  deps/apt-runtime-dependencies.txt   runtime apt packages rosdep can't express
  deps/pip-requirements.txt
  deps/install-source-deps.sh source/binary installs into /opt/castor/third_party
  deps/apt-source-dependencies.txt    apt packages that script needs to build
components/common/            castor_interfaces, castor_common (in every image)
components/<component>/       entrypoint.sh, Makefile, <component>_launch/, packages, submodules
```

ROS dependencies are never listed by hand. rosdep reads them from each
`package.xml`: all of them for the dev and build stages, only the exec
dependencies for the runtime image (`resolve_runtime_deps.sh`). Submodules are
never part of a build context ([../.dockerignore](../.dockerignore)) or a colcon
workspace ([list_component_packages.sh](list_component_packages.sh)).

## Developing

```bash
make vehicle-dev-image          # castor-vehicle:dev, with your uid
make vehicle-dev-up
make vehicle-dev-shell
# inside, at /home/ws:
make vehicle-build              # -> .component_workspaces/vehicle/install
make vehicle-test
source .component_workspaces/vehicle/install/setup.bash
ros2 launch vehicle_launch vehicle.launch.py
```

Or open `.devcontainer/<component>/` in VS Code ("Reopen in Container").
Dev containers mount `docker/robot.laptop.yaml` unless `CASTOR_ROBOT_CONFIG`
points elsewhere.

## Running the stack on a laptop

```bash
make images                     # castor-<component>:local for this machine's arch
make images-test                # the same, after running every component's colcon tests
make stack-up                   # docker-compose.prod.yml with :local and robot.laptop.yaml
docker compose -f docker/docker-compose.prod.yml exec system bash
ros2 topic echo /drone1/system/state
make stack-down
```

## Building for the Pis

CI does this on every merge to `main` (see
[../.github/workflows/images.yml](../.github/workflows/images.yml)): native
amd64 and arm64 runners, colcon tests first, then a multi-arch tag. To build
arm64 on an x86 machine yourself you need QEMU (`docker run --privileged --rm
tonistiigi/binfmt --install arm64`); expect C++ builds to be several times
slower than native.

```bash
docker/build_runtime.sh --platform linux/arm64 --push --tag test-mine vehicle   # after docker login ghcr.io
```

## Versions

Each component has its own version in `components/<component>/VERSION`, three
numbers you raise by hand in the same PR as the change:

| Change | From 1.0.1 to |
|---|---|
| bug fix | 1.0.2 |
| feature | 1.1.0 |
| major | 2.0.0 |

CI builds a component only when something inside its image changed, and fails the
PR if its `VERSION` was not raised. `make versions` tells you the same before you
push. What counts:

- `components/<component>/`, `.devcontainer/<component>/deps/`: that component
  alone. The `PX4-Autopilot` pin counts for vehicle (`px4_msgs` is made from it).
- `setups/`, the setup section of the Dockerfile, and castor_common's `setups.py`
  and `models.py`: castor-setup, whose version is `setups/VERSION`. A new policy or
  a promotion raises only that one.
- `components/common/castor_common`, `castor_interfaces`, the onboard part of the
  Dockerfile and the few files it copies: all four, because all four images
  contain them. Raise all four.
- Docs, tests, `robot.yaml` examples, compose files, build scripts, the
  simulation: none.

The exact list is `castor_image_inputs` in [buildx_common.sh](buildx_common.sh),
used by CI and by local builds. A merge to `main` publishes every version that is
not on GHCR yet; a published version is never overwritten. The image carries its
version and an id of the ROS messages it was built with (labels
`org.opencontainers.image.version` and `org.castor.interfaces`), so the dashboard
can show one and refuse to mix the other.

## Which containers run where

Every drone's Pi runs all of `docker-compose.prod.yml`: vehicle, localization,
planning, system and the zenoh bridge. `make stack-up` runs the same on a laptop.
The payload runs no containers: its computer is an ESP32 with its own firmware,
[castor-payload](../castor-payload).

## Images are always tagged

No build leaves an untagged image behind. Onboard images are built by the
`castor` buildx builder, so base images stay in its cache, not in Docker's image
list; a rebuilt `:local` or `:dev` removes the image it replaced, by ID, once
that image is dangling; `castor-update` on a Pi does the same for what it
replaced. The zenoh bridge comes from our mirror,
`ghcr.io/fyp-uav-entc-22/zenoh-bridge-ros2dds:1.10.1` (the upstream image,
unchanged, under a tag). CI pushes per-arch `sha-<rev>-<arch>` tags and the
multi-arch `<version>` / `main` / `sha-<rev>`, with no attestations. Its build cache lives in
the GitHub Actions cache; CI also reuses the layers of the published `:main` image, so a
layer whose inputs did not change keeps its digest and no Pi copies it again.

Containers share the host's PID namespace (`pid: host`), so `pkill -f` on the
host matches processes in every container. Stop things by exact PID.

The runtime images still carry about 135 MB of `-dev` packages. They don't come
from our rosdep keys: `ros-core` itself depends on 19 of them, and the system
image adds 18 through upstream Debian `Depends` of behaviortree-cpp, yasmin and
the rosbag2 vendor packages (libzmq3-dev pulls libicu-dev, 49 MB). Removing them
means force-removing packages apt considers required, so they stay.

## Simulation image

One image for everything that needs the GPU: Isaac Sim 5.1, Isaac Lab, Pegasus,
PX4 SITL, ROS 2 Jazzy and training (`simulation` target). It has exactly one
name, `ghcr.io/fyp-uav-entc-22/castor-simulation:latest`, whether you built it
or pulled it; a rebuild replaces it and removes the image it replaced. The GHCR
package is **private** (team members only) and must stay that way: the image
contains NVIDIA's Isaac Sim layers, and NVIDIA's licence does not allow
redistributing them. A build pulls `nvcr.io/nvidia/isaac-sim:5.1.0` itself (the
build script checks its digest).

```bash
make sim-pull                   # fetch the team's image (docker login ghcr.io first), or:
make sim-image                  # docker/build_simulation.sh
make sim-push                   # publish your build to the private package (token with write:packages)
make sim-up                     # headless container, repo at /home/ws, GPU, host network
make sim-shell
make sim-train-smoke            # 3 MAPPO iterations of castor-training's S500 task (setups/ACTIVE)
make sim-px4                    # builds px4_sitl_default and px4_sitl_raptor into the PX4 checkout
make sim-pegasus-ros2           # the configured rig, one disarmed PX4 SITL per drone (see below)
make sim-gui                    # Isaac Sim on your display
make sim-own                    # give files the container wrote into the repo back to you
make sim-down
```

- The container runs as root, like the onboard ones (Fast DDS shared memory
  between them needs the same uid). The `sim-*` targets that write into the
  repo (training logs, PX4 builds) end with `sim-own`.
- Python packages from the repo (Isaac Lab, Pegasus, skrl, castor-training, the MARL ext) are not
  in the image: a `.pth` file points Isaac's Python at `/home/ws`, so a code
  change needs no rebuild. Their dependencies are baked in, resolved from their
  metadata files only, so a source edit doesn't invalidate those layers either:
  one layer for Isaac Lab's, one after it for skrl's and the MARL ext's. pip
  downloads are kept in a BuildKit cache mount, so a rebuild fetches only what
  changed. After switching branches, run `git submodule update` before
  `make sim-image`: a submodule left on another commit changes the metadata and
  rebuilds those layers.
- Isaac's own processes (`/isaac-sim/python.sh`, `isaac-sim.sh`) use the ROS 2
  Jazzy that ships with the Isaac ROS bridge (Python 3.11). It is added to
  `LD_LIBRARY_PATH` only for them, by `setup_python_env.sh`; set globally, its
  libcrypto breaks apt and curl. `ros2` in the container is the system Jazzy
  (Python 3.12). Both are Fast DDS 2.14 on domain 20 with the localhost profile,
  so the simulator and the onboard containers share one graph.
- CASTOR's own assets come from `components/simulation/assets`. NVIDIA's
  asset pack is optional, tried in order: (1) a local pack, mounted when
  `make` finds `CASTOR_ASSET_PACK` (default `/mnt/isaac/isaacsim_assets`)
  readable, otherwise an empty folder is mounted; (2) NVIDIA's S3, which serves
  only the files a scene references (cached in the `sim-ov-cache` volume);
  (3) neither reachable: Pegasus leaves out its NVIDIA environment presets
  and CASTOR's own scenes still run.
- `source env/env.sh` starts this container when the image exists and gives
  you `isaac-python` (runs `/isaac-sim/python.sh` in the container, in the same
  repo directory) and `isaac-shell`. Paths outside the repo are not visible in
  the container.
- `ACCEPT_EULA=Y` is set in the compose file, so starting the container means
  you accept NVIDIA's EULA. `PRIVACY_CONSENT` is not set.

### stack_sim: the onboard stacks of a simulated team

```bash
make sim-px4                                             # once: PX4 SITL builds
components/simulation/stack_sim/stack_sim.sh up          # one onboard stack per drone + a ground-station bridge
                                                         #   --policy <setup>[/<id>]: another policy
make sim-pegasus-ros2                                    # the simulator: GUI, until the window closes (same POLICY=)
make sim-pegasus-ros2 HEADLESS=1 DURATION=120            # or headless; PX4_BUILD=px4_sitl_default for stock PX4
components/simulation/stack_sim/stack_sim.sh status | down
```

Everything follows the setup's policy package and the assets. The rig is the one
named by `rig` in `assets/config/px4_sitl.yaml` (the payload rig being built),
or, without that key, the rig the policy (the active policy of `setups/ACTIVE`
unless `--policy` / `POLICY=`) was trained on (`model.yaml` `rig.config`). Both `stack_sim.sh` and the
simulator load that rig and its vehicle file from
`components/simulation/assets/config` (`stack_sim/rig_check.py`); `--rig` /
`RIG=` pick another one for a run. The model's rig numbers (cable length, tie
point, anchors, headings) are checked against the rig. On the model's own
training rig a mismatch stops the run: the onboard runner flies with the
model's numbers. On another rig the differences are printed as `UNTRAINED RIG`
warnings and the run goes on: the policy flies with its training rig's numbers
until it is retrained for the new rig. The number of drones
is the rig's. PX4's SITL settings are `assets/config/px4_sitl.yaml` plus what the
vehicle file decides (rotor positions and yaw moments, hover throttle).

The mission, from the ground station (each command goes to every drone's
mission node through zenoh):

```bash
components/simulation/stack_sim/stack_sim.sh takeoff            # waits for every drone to be IDLE, then take-off
components/simulation/stack_sim/stack_sim.sh watch              # every drone's mission state changes
components/simulation/stack_sim/stack_sim.sh goal 0.5 0 1.0 30  # payload goal x y z [yaw deg], world frame ENU
components/simulation/stack_sim/stack_sim.sh mission | planning # mission state | planning status, once
components/simulation/stack_sim/stack_sim.sh land
```

`takeoff` waits until every drone's mission node is IDLE (its vehicle connected
to PX4), printing which drones are not, and only then sends the command: a
mission node refuses a take-off that arrives before its vehicle is connected
(and says so in its log), rather than keeping it for later. It then follows each
drone until the team is in RAPTOR, or reports the drone that stopped. Each
mission node switches PX4 to Takeoff mode, arms, climbs to the take-off height
and switches PX4 to RAPTOR; once the whole team is there the planning
components lift the payload together, run the hand-over check and wait for a
goal; with the team ready the policy flies the payload to it, and keeps holding
it there until the next goal or `land`.

The take-off height is the model's `rig.takeoff_height`, but never below the
height where the cables go taut minus `px4_sitl.yaml`'s `takeoff.taut_margin`,
so the drones do not hang low over slack cable; `CASTOR_TAKEOFF_HEIGHT`
replaces the model's value, with the same floor. `stack_sim.sh up` prints which
one it uses.

`docker/docker-compose.stack_sim.yml` is everything that differs from a Pi: the
vehicle component forwards commands and setpoints to PX4, the mission node times
its states on the simulator's `/clock`, the planning policy steps once per
payload sample, which the simulator sends every 1/rate of simulated time (so the
policy runs on the time PX4 and the physics live in, however fast the simulation
runs), and localization is given the simulated world's origin as its datum.

Each drone flies on what it would have on the aircraft. Its own state is PX4's
estimate, which the localization component places in the world frame
(`<ns>/localization/odom`; see
[components/localization](../components/localization/README.md)). The payload
pose is the payload's own estimate over a Wi-Fi link per drone
(`stack_sim/payload_link.py`, numbers in `assets/config/payload_link.yaml`, the
same model the policy is trained against). To compare against exact inputs:
`stack_sim.sh up --own-state sim` flies on the simulator's ground truth for the
drone, and `stack_sim_pegasus.py --exact-payload` gives every drone the exact
payload pose.

Each drone's stack is the Pi's compose file under its own project
(`castor-stack-sim-drone<i>`), on its own ROS domain (20 + i), with its own XRCE
agent port (8887 + i) and zenoh bridge (127.0.0.1:7447 + i) connected to the
ground station's (domain 20). Robots never share a DDS domain, so everything
between them crosses zenoh with the flight allow-lists.

`make sim-pegasus-ros2` runs `components/simulation/stack_sim/stack_sim_pegasus.py`.
It builds the model's rig with everything on the ground: each drone on its skids
at its formation position and yaw, the payload resting on the ground, the cables
slack (this needs `cable.model: distance`). Every drone gets its own PX4 SITL
instance over Pegasus' MAVLink HIL link (TCP 4560 + i, lockstep), pointed at its
stack's domain and agent port (`castor_px4.py`, from `.stack_sim/px4.env`, or the
same scheme when `stack_sim.sh up` has not run yet). PX4 boots disarmed and
nothing takes off until a stack commands it. PX4 runs the RAPTOR build by
default. The simulation never runs ahead of real time (with three drones it runs
behind it, see the printed real-time factor). The drones are
`stack_sim/castor_multirotor.py`'s: within a physics step the sensors are read,
PX4 is exchanged with and the rotor forces applied, in that order, so a
measurement reaches the rotors one step later (Pegasus' own order takes three),
and the rotors follow their command with the vehicle file's
`propulsion.motor_time_constant`. Isaac ground truth goes to domain
20 at 50 Hz: `sim/drone<i>/state/{pose,twist,twist_inertial,accel}` and
`sim/payload/state/{pose,twist_inertial}` (ENU, frame `map`). Each robot's own
domain gets `/clock` and, stamped with simulated time, `/sim/payload/state/pose`
(the pose that drone has received, see above) and
`/sim/drone<i>/state/{pose,twist,twist_inertial}` (ground truth, used only with
`--own-state sim`). The XRCE agent binds
UDP on all interfaces (v2.4.3 has no bind option), so on a shared network
firewall ports 8888-8899.

Cable cuts, a fault injected from the simulator window (GUI only): with the
Isaac window focused, `1`..`9` cut drone *k*'s cable at the drone end (it stays
on the payload), `Shift+1`..`9` at the payload end. It works on any rig,
whatever its `release.location`. The simulator disables that cable's joint
between two physics steps and prints the cut with its simulated time. A cut is
permanent for the run, and nothing in the stacks detects it.

`components/simulation/tests/pegasus_ros2.py` is the bare plumbing check that
target used to run: S500s publishing Pegasus' ROS topics, no PX4, no rig.

### The dashboard on a simulated team

castor-dashboard can fly the simulated team in place of the real one. Its
Real/Simulator selector, set to Simulator with this machine's address, opens
three TCP ports here instead of the USB radios. Start them, each in its own
terminal, once `stack_sim.sh up` and the simulator run:

```bash
components/simulation/stack_sim/stack_sim.sh radio   # base radio (7510) and base station RTCM (7512)
components/simulation/stack_sim/stack_sim.sh lora    # the payload's LoRa link (7511)
```

`radio` runs `stack_sim/ground_link.py` in the simulation container (it needs
pymavlink): it latches onto every PX4 SITL instance's ground-station port,
passes their telemetry through a model of the shared radio channel as MAVLink 1,
and replays recorded RTCM so the dashboard's corrections take their share of the
radio, as in the field (PX4 SITL has no receiver to give them to). `lora` runs `stack_sim/payload_esp.py` in the
system image on the ground station's domain: it builds the payload's status
frames from the drones' own topics, and passes the dashboard's RAPTOR switches
and the Control page's team commands (take off, goal, land) to the team. The
dashboard offers those team commands for the simulator only. If the dashboard
runs on another computer, the three ports must be reachable through this
machine's firewall.

### GNSS faults

Each simulated drone has its own GNSS receiver (`stack_sim/gnss.py`). Its fix can
be changed while the simulator runs, for every drone or for the drones listed:

```bash
components/simulation/stack_sim/stack_sim.sh rtk float 2   # drone2 to RTK float
components/simulation/stack_sim/stack_sim.sh rtk 3d        # every drone to a standalone 3D fix
components/simulation/stack_sim/stack_sim.sh rtk fixed     # back to RTK fixed
components/simulation/stack_sim/stack_sim.sh rtk           # each drone's fix
```

The fixes are `fixed`, `float`, `dgps`, `3d` and `none`, one profile each in
`components/simulation/assets/config/px4_sitl.yaml` (`gps.profiles`): the fix
type, the accuracy the receiver reports, and the error it really has. PX4 gets
all three, so its estimator, the stacks and the dashboard react as they would to
a real receiver. Corrections are not simulated: the command sets the fix. The
`radio` program's `rtk` command does the same.

## Adding things

- **A ROS package:** put it under `components/<component>/` with a
  `package.xml`; it is picked up automatically. Add it to that component's
  launch file.
- **A ROS dependency:** add it to `package.xml`. Nothing else.
- **A system library or tool:** `.devcontainer/<component>/deps/apt-dependencies.txt`
  (build) and, if needed at run time, `apt-runtime-dependencies.txt`.
- **Something built from source:** `.devcontainer/<component>/deps/install-source-deps.sh`,
  installing under `/opt/castor/third_party`; the apt packages it needs to build go in
  `apt-source-dependencies.txt` next to it. Put PATH or library settings in
  `/opt/castor/third_party/env.d/<name>.sh`.
- **A topic other drones or the ground station need:** add it to the allow-list
  in `components/common/castor_common/castor_common/bridge_config.py`.
