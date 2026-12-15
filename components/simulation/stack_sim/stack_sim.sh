#!/bin/bash
# stack_sim: the onboard stacks of a simulated team on one machine, one per simulated flight controller, exactly as
# each drone's Pi would run them, plus a ground station. The simulator (make sim-pegasus-ros2) flies the drones.
#
#   components/simulation/stack_sim/stack_sim.sh up [--policy SETUP[/POLICY]|DIR] [--tag TAG] [--own-state sim]
#   components/simulation/stack_sim/stack_sim.sh status | down
#
# Mission (the system layer's mission node, from the ground station's domain 20):
#   stack_sim.sh takeoff                waits until every drone is IDLE (printing who is not), sends take-off, then
#                                       follows each drone through PX4 Takeoff and the hand-over to RAPTOR
#   stack_sim.sh goal X Y Z [YAW_DEG]   payload goal, world frame (ENU, m), once the team is READY (payload lifted)
#   stack_sim.sh land                   stop the policy, PX4 Land
#   stack_sim.sh mission | watch        every drone's mission state, once | every change until Ctrl-C
#   stack_sim.sh planning               every drone's planning mode, lift and hand-over check
#
# Faults, while the simulator runs:
#   stack_sim.sh rtk [FIX [DRONE...]]   every drone's (or the listed drones') GNSS receiver to FIX: fixed, float,
#                                       dgps, 3d, none (px4_sitl.yaml gps.profiles; PX4 gets the fix and its error);
#                                       no FIX: list each drone's fix
#   stack_sim.sh drop                   drop the payload off the rig (the payload latch: rig release.payload_drop)
#   stack_sim.sh cut K [drone|payload]  cut drone K's cable at that end (a fault; the GUI's keys 1..9 do the same)
#
# The dashboard's links to the simulated team (castor-dashboard, Real/Simulator set to Simulator and this machine's
# address), each in its own terminal, after `up` and the simulator; type their commands, Ctrl-C stops:
#   stack_sim.sh radio [ground_link.py options]   the base radio (TCP 7510, PX4 SITL's MAVLink) and the base station's
#                                                 RTCM (TCP 7512); in the simulation container, which has pymavlink
#   stack_sim.sh lora [payload_esp.py options]    the payload ESP and its LoRa receiver (TCP 7511): status frames from
#                                                 the drones' topics, the RAPTOR switches and the Control page's team
#                                                 commands back; on the ground station's domain, system image
#
# Everything comes from the setup's policy package and the assets (rig_check.py): the rig is px4_sitl.yaml's `rig` (the
# payload rig being built), else the rig the policy (--policy, default the ACTIVE policy of setups/ACTIVE) was trained on; a model flies a rig it was
# not trained on with UNTRAINED RIG warnings. components/simulation/assets/config holds the rig and its vehicle; the
# number of drones is the rig's; the take-off height is the model's rig.takeoff_height, but never below the height where the
# cables go taut minus px4_sitl.yaml's takeoff.taut_margin (CASTOR_TAKEOFF_HEIGHT replaces the model's, same floor).
# Start the simulator with the same policy (make sim-pegasus-ros2 POLICY=...; both default to setups/ACTIVE).
# Each drone flies on PX4's own estimate, which its localization places in the world frame from the datum in
# px4_sitl.yaml (the simulated world's origin); --own-state sim flies on the simulator's ground truth instead.
#
# What makes it faithful to N separate Pis on one host:
#   - every robot gets its own ROS 2 domain (drone i: 20+i), so no DDS traffic passes
#     between robots inside the host;
#   - every robot has its own zenoh bridge on 127.0.0.1:7447+i, connected to the ground station's bridge (domain 20,
#     127.0.0.1:7447): inter-robot traffic crosses zenoh with the same allow-lists as in flight;
#   - every robot's vehicle container runs its own XRCE agent on UDP 8888+i-1, and PX4 SITL instance i-1 is pointed at
#     it (and at the robot's domain) through environment variables PX4's rcS already reads (written to <state>/px4.env
#     for the simulator to use);
#   - the same images and docker-compose.prod.yml as a Pi, one compose project per robot (castor-stack-sim-<ns>), each
#     with its own run/log/setup dirs, the chosen setup and policy exported into every drone's setup dir (mounted at
#     /var/lib/castor/setup, so it overrides the image's copy, no rebuild).
# docker-compose.stack_sim.yml is all that differs from a Pi: the vehicle component forwards setpoints and commands to
# its PX4 SITL, the mission node runs on the simulator's /clock, and the policy steps once per payload sample.
#
# State lives in $CASTOR_STACK_SIM_DIR (default .stack_sim/ in the repo, gitignored).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
setup_py() { PYTHONPATH="$ROOT/components/common/castor_common" python3 -m castor_common.setups --setups "$ROOT/setups" "$@"; }
STATE="${CASTOR_STACK_SIM_DIR:-$ROOT/.stack_sim}"
COMPOSE=(docker compose -f "$ROOT/docker/docker-compose.prod.yml" -f "$ROOT/docker/docker-compose.stack_sim.yml")
TAG="${CASTOR_TAG:-}" MODEL="" OWN_STATE=localization

cmd="${1:-}"; shift || true
if [ "$cmd" != goal ] && [ "$cmd" != radio ] && [ "$cmd" != lora ] && [ "$cmd" != rtk ] && [ "$cmd" != cut ]; then   # those pass theirs on
    while [ $# -gt 0 ]; do
        case "$1" in
            --tag) TAG="$2"; shift 2 ;;
            --policy | --model) MODEL="$2"; shift 2 ;;
            --own-state) OWN_STATE="$2"; shift 2 ;;
            *) echo "unknown option '$1'" >&2; exit 2 ;;
        esac
    done
fi
# The image tag: --tag, else CASTOR_TAG, else the one `up` used (so `lora`, `takeoff` and the rest run the stacks'
# own system image), else local.
if [ -z "$TAG" ] && [ "$cmd" != up ] && [ -f "$STATE/model.env" ]; then TAG=$(sed -n 's/^TAG=//p' "$STATE/model.env"); fi
TAG="${TAG:-local}"

# A command on the ground station's domain, from the system image, with this directory at /stack_sim.
gcs_run() {
    docker run --rm --network host --ipc host -e ROS_DOMAIN_ID=20 \
        -v "$STATE/gcs/robot.yaml:/etc/castor/robot.yaml:ro" -v "$HERE:/stack_sim:ro" \
        "${CASTOR_REGISTRY:-ghcr.io/fyp-uav-entc-22}/castor-system:$TAG" "$@"
}

# An earlier `lora` must leave the DDS graph before the next one joins. Killed (SIGKILL) it is noticed seconds later,
# after the new one has declared the same node: the ground station's zenoh bridge then drops the routes they share,
# and the new one's subscriptions stay silent (seen 2026-12-10). SIGINT lets rclpy say goodbye; then wait for it to go.
stop_lora() {
    docker inspect castor-stack-sim-lora >/dev/null 2>&1 || return 0
    docker kill -s INT castor-stack-sim-lora >/dev/null 2>&1 || true
    for _ in $(seq 1 20); do docker inspect castor-stack-sim-lora >/dev/null 2>&1 || break; sleep 0.5; done
    docker rm -f castor-stack-sim-lora >/dev/null 2>&1 || true
    sleep 3                             # the bridge's undeclare, before anything new declares
}

robots() { find "$STATE" -mindepth 2 -maxdepth 2 -name stack.env -printf '%h\n' 2>/dev/null | sort; }
drones() { for d in $(robots); do basename "$d"; done; }
team() {
    [ -f "$STATE/gcs/robot.yaml" ] || { echo "no stacks: run stack_sim.sh up first" >&2; exit 2; }
    gcs_run python3 /stack_sim/team.py "$@"
}

# robot <namespace> <id> <domain> <bridge port> <agent port> <team index>
# fc.control: the compose file forwards setpoints and commands to PX4 anyway (enable_*:=true); control: true also
# lets the system nodes that check it (raptor8, flight_test on feat/flight-tests) act.
write_robot() {
    local ns=$1 id=$2 dom=$3 zport=$4 aport=$5 idx=$6 dir="$STATE/$1"
    mkdir -p "$dir/run" "$dir/log"
    cat > "$dir/robot.yaml" <<EOF
# generated by stack_sim.sh: simulated drone $ns, PX4 SITL over UDP $aport
robot: {id: $id, namespace: $ns, hardware: sim}
team: {size: $DRONES, index: $idx}
ros: {domain_id: $dom}
fc: {enabled: true, control: true, transport: udp, udp_port: $aport, px4_namespace: ""}
zenoh: {role: drone, connect: ["tcp/127.0.0.1:7447"], listen_address: 127.0.0.1, listen_port: $zport, multicast_scouting: false}
EOF
    cat > "$dir/stack.env" <<EOF
COMPOSE_PROJECT_NAME=castor-stack-sim-$ns
CASTOR_TAG=$TAG
CASTOR_ROBOT_CONFIG=$dir/robot.yaml
CASTOR_RUN_DIR=$dir/run
CASTOR_LOG_DIR=$dir/log
CASTOR_SETUP_DIR=$dir/setup
CASTOR_TAKEOFF_HEIGHT=$TAKEOFF_HEIGHT
CASTOR_DATUM=$DATUM
CASTOR_OWN_STATE=$OWN_STATE
EOF
    # PX4 SITL instance (id-1): same domain, own agent port, no namespace (/fmu/... as on hardware)
    printf '%s ROS_DOMAIN_ID=%s PX4_UXRCE_DDS_PORT=%s PX4_UXRCE_DDS_NS=\n' "$((id - 1))" "$dom" "$aport" >> "$STATE/px4.env"
}

case "$cmd" in
up)
    # The policy, its rig from the assets (checked), the drone count and the take-off height.
    check=(python3 "$HERE/rig_check.py" --shell)
    [ -n "$MODEL" ] && check+=(--policy "$MODEL")
    [ -n "${CASTOR_TAKEOFF_HEIGHT:-}" ] && check+=(--takeoff-height "$CASTOR_TAKEOFF_HEIGHT")
    plan="$("${check[@]}")" || exit 2
    MODEL_ID=$(sed -n 's/^MODEL_ID=//p' <<<"$plan"); MODEL_DIR=$(sed -n 's/^MODEL_DIR=//p' <<<"$plan")
    RIG=$(sed -n 's/^RIG=//p' <<<"$plan"); DRONES=$(sed -n 's/^DRONES=//p' <<<"$plan")
    TAKEOFF_HEIGHT=$(sed -n 's/^TAKEOFF_HEIGHT=//p' <<<"$plan"); DATUM=$(sed -n 's/^DATUM=//p' <<<"$plan")
    case "$OWN_STATE" in localization | sim) ;; *) echo "--own-state must be localization or sim" >&2; exit 2 ;; esac
    echo "==> policy $MODEL_ID ($MODEL_DIR), rig $RIG, $DRONES drones, take-off height $TAKEOFF_HEIGHT m"
    echo "==> world datum $DATUM, drone state from $OWN_STATE"
    # Each robot's stack runs the setup service as on a Pi (its copy is overridden by the setup exported below), so
    # its image must exist: a local tag is never on GHCR.
    if [ "$TAG" = local ] && ! docker image inspect "${CASTOR_REGISTRY:-ghcr.io/fyp-uav-entc-22}/castor-setup:local" >/dev/null 2>&1; then
        echo "no castor-setup:local image: run docker/build_runtime.sh setup (seconds), or make images" >&2; exit 2
    fi
    # Stacks from an earlier run (their bridges mount run/ directories that are about to be replaced).
    [ -d "$STATE" ] && "$0" down >/dev/null 2>&1 || true
    rm -rf "$STATE"; mkdir -p "$STATE/gcs/run"
    : > "$STATE/px4.env"
    printf 'MODEL_ID=%s\nRIG=%s\nDRONES=%s\nTAKEOFF_HEIGHT=%s\nTAG=%s\n' "$MODEL_ID" "$RIG" "$DRONES" "$TAKEOFF_HEIGHT" "$TAG" \
        > "$STATE/model.env"
    # The setup as a drone sees it (setup.yaml, policies/ACTIVE and the policy), the same layout the image carries.
    if [ "${MODEL_ID%%/*}" = stack_sim ]; then   # a bare package directory: flown under the active setup's setup.yaml
        setup_py export --out "$STATE/setup" >/dev/null || exit 2
        rm -rf "$STATE/setup/policies"/*; mkdir -p "$STATE/setup/policies/custom"
        cp -r "$MODEL_DIR/." "$STATE/setup/policies/custom/"; echo custom > "$STATE/setup/policies/ACTIVE"
    else
        setup_py export "$MODEL_ID" --out "$STATE/setup" >/dev/null || exit 2
    fi
    for i in $(seq 1 "$DRONES"); do
        write_robot "drone$i" "$i" $((20 + i)) $((7447 + i)) $((8887 + i)) $((i - 1))
        cp -r "$STATE/setup" "$STATE/drone$i/setup"
    done
    cat > "$STATE/gcs/robot.yaml" <<EOF
robot: {id: 100, namespace: gcs, hardware: laptop}
team: {size: 1, index: 0}
ros: {domain_id: 20}
fc: {enabled: false}
zenoh: {role: ground_station, listen_address: 127.0.0.1, listen_port: 7447, multicast_scouting: false}
EOF
    echo "==> ground station (domain 20, zenoh 127.0.0.1:7447)"
    CASTOR_TAG=$TAG CASTOR_ROBOT_CONFIG="$STATE/gcs/robot.yaml" CASTOR_RUN_DIR="$STATE/gcs/run" CASTOR_TAKEOFF_HEIGHT=$TAKEOFF_HEIGHT \
        "${COMPOSE[@]}" -p castor-stack-sim-gcs up -d --force-recreate zenoh-bridge
    for d in $(robots); do
        ns=$(basename "$d")
        echo "==> $ns ($(sed -n 's/^ros: //p' "$d/robot.yaml"), $(grep -o 'udp_port: [0-9]*' "$d/robot.yaml"))"
        "${COMPOSE[@]}" --env-file "$d/stack.env" up -d --force-recreate
    done
    echo "PX4 SITL environment per instance: $STATE/px4.env"
    echo "Simulator: make sim-pegasus-ros2$([ -n "$MODEL" ] && echo " POLICY=$MODEL")   (same policy: rig $RIG)"
    echo "Dashboard links, each in its own terminal once the simulator runs: $0 radio | $0 lora"
    ;;
takeoff | land | mission | watch | planning)
    team "$cmd" $(drones)
    ;;
goal)
    [ $# -ge 3 ] || { echo "usage: stack_sim.sh goal X Y Z [YAW_DEG]" >&2; exit 2; }
    team goal "$1" "$2" "$3" "${4:-0}" $(drones)
    ;;
rtk)
    exec python3 "$HERE/gnss.py" rtk "$@"     # the simulator has the host's network: its UDP 7513 is ours
    ;;
drop | cut)
    exec python3 "$HERE/gnss.py" "$cmd" "$@"  # the rig's releases, on the simulator's same command port
    ;;
radio)
    # PX4 SITL runs in the simulation container (host network), so its GCS ports are on this machine's 127.0.0.1.
    SIM=(docker compose -f "$ROOT/docker/docker-compose.sim.yml")
    [ -n "$("${SIM[@]}" ps -q simulation 2>/dev/null)" ] || { echo "the simulation container is not up: make sim-up" >&2; exit 2; }
    notty=(); [ -t 0 ] || notty=(-T)        # commands may come from a pipe or a file, not a terminal
    exec "${SIM[@]}" exec "${notty[@]}" -e PYTHONUNBUFFERED=1 simulation /isaac-sim/python.sh \
        /home/ws/components/simulation/stack_sim/ground_link.py "$@"
    ;;
lora)
    [ -f "$STATE/gcs/robot.yaml" ] || { echo "no stacks: run stack_sim.sh up first" >&2; exit 2; }
    stop_lora
    tty=(); [ -t 0 ] && tty=(-t)
    exec docker run --rm -i "${tty[@]}" --name castor-stack-sim-lora --network host --ipc host -e ROS_DOMAIN_ID=20 \
        -e PYTHONUNBUFFERED=1 -v "$STATE/gcs/robot.yaml:/etc/castor/robot.yaml:ro" -v "$HERE:/stack_sim:ro" \
        "${CASTOR_REGISTRY:-ghcr.io/fyp-uav-entc-22}/castor-system:$TAG" python3 /stack_sim/payload_esp.py \
        --drones "$(drones | wc -l)" "$@"
    ;;
status)
    [ -f "$STATE/model.env" ] && tr '\n' ' ' < "$STATE/model.env" && echo
    docker ps --filter "label=com.docker.compose.project" --format '{{.Label "com.docker.compose.project"}}\t{{.Names}}\t{{.Status}}' \
        | grep '^castor-stack-sim-' | sort
    ;;
down)
    stop_lora
    for d in $(robots); do "${COMPOSE[@]}" --env-file "$d/stack.env" down; done
    CASTOR_TAKEOFF_HEIGHT=0 "${COMPOSE[@]}" -p castor-stack-sim-gcs down
    ;;
*) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 2 ;;
esac
