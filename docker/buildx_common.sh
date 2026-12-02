# Shared settings for the build scripts. Source it; don't run it.
# shellcheck shell=bash

CASTOR_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Images are ghcr.io/<org>/castor-<component>. GHCR scopes images to the GitHub
# account that owns them, so the namespace is the org; override for a fork.
CASTOR_REGISTRY="${CASTOR_REGISTRY:-ghcr.io/fyp-uav-entc-22}"
CASTOR_COMPONENTS=(vehicle localization planning system)
CASTOR_BUILDER="${CASTOR_BUILDER:-castor}"

die()  { printf '\033[31merror: %s\033[0m\n' "$*" >&2; exit 1; }
say()  { printf '\n\033[1m==> %s\033[0m\n' "$*"; }

castor_image() { echo "$CASTOR_REGISTRY/castor-$1"; }

# What goes into a component's runtime image, one git pathspec per line. The only list of it:
# CI builds a component when one of these changed (docker/changed_components.sh), its VERSION
# must be raised then, and a local build is "-dirty" when one is uncommitted. Docs, tests, dev
# container files, the robot.yaml examples and the simulation never rebuild an onboard image.
castor_image_inputs() {
    printf '%s\n' components/common/castor_common components/common/castor_interfaces \
        .devcontainer/common/deps docker/install_component_deps.sh docker/resolve_runtime_deps.sh \
        docker/fastdds_localhost.xml docker/castor_env.sh .dockerignore \
        "components/$1" ".devcontainer/$1/deps"
    case "$1" in
        vehicle) echo docker/sync_px4_msgs.sh ;;      # px4_msgs comes from the PX4-Autopilot pin, in components/vehicle
        planning) echo models ;;
    esac
    printf '%s\n' ':(exclude,glob)**/*.md' ':(exclude,glob)**/test/**' ':(exclude,glob)models/**/*.npz' \
        ':(exclude)components/*/Makefile' ':(exclude)components/*/tools' ':(exclude)components/vehicle/uwb_firmware' \
        ':(exclude)components/planning/skrl' ':(exclude)components/planning/MARL_cooperative_aerial_manipulation_ext'
}

# The Dockerfile without the simulation stage at its end (that image is built by hand).
castor_runtime_dockerfile() { sed '/^# =* simulation$/,$d'; }

# Git revision baked into an image (and published in each heartbeat); "-dirty" if an input of
# the component (default: of any component) is not committed.
castor_revision() {
    local rev c specs=()
    rev=$(git -C "$CASTOR_ROOT" rev-parse --short=12 HEAD 2>/dev/null || echo unknown)
    for c in "${@:-${CASTOR_COMPONENTS[@]}}"; do
        mapfile -t specs < <(castor_image_inputs "$c")
        if ! git -C "$CASTOR_ROOT" diff --quiet --ignore-submodules=all HEAD -- "${specs[@]}" docker/Dockerfile 2>/dev/null; then
            rev="$rev-dirty"
            break
        fi
    done
    echo "$rev"
}

# A component's version: components/<c>/VERSION, three numbers, raised by hand with every change.
castor_version() {
    local v
    v=$(tr -d '[:space:]' < "$CASTOR_ROOT/components/$1/VERSION") || die "no components/$1/VERSION"
    [[ "$v" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "components/$1/VERSION must be three numbers like 1.0.1; got '$v'"
    echo "$v"
}

# Identifies the ROS messages an image was built with (castor_interfaces): containers with
# different ones do not understand each other, so the dashboard refuses to mix them on a Pi.
castor_interfaces_id() {
    (cd "$CASTOR_ROOT/components/common/castor_interfaces/msg" && LC_ALL=C sha256sum -- *.msg | sha256sum | cut -c1-12)
}

# After a rebuild re-tags an image, remove the one it replaced if nothing else
# refers to it. By ID only: never a blanket prune on a shared machine.
castor_remove_if_dangling() {
    local old="$1"
    [ -n "$old" ] || return 0
    [ -z "$(docker image inspect --format '{{join .RepoTags " "}}' "$old" 2>/dev/null)" ] || return 0
    [ -z "$(docker ps -aq --filter "ancestor=$old")" ] || return 0
    docker image rm "$old" >/dev/null 2>&1 && echo "    removed the replaced image ${old:7:12}" || true
}

castor_check_component() {
    local c
    for c in "${CASTOR_COMPONENTS[@]}"; do [ "$c" = "$1" ] && return 0; done
    die "unknown component '$1' (expected: ${CASTOR_COMPONENTS[*]})"
}

# Generated inputs a component needs before docker sees its context.
castor_prepare_component() {
    case "$1" in
        vehicle) "$CASTOR_ROOT/docker/sync_px4_msgs.sh" ;;
    esac
}

castor_local_platform() {
    case "$(uname -m)" in
        x86_64) echo linux/amd64 ;;
        aarch64|arm64) echo linux/arm64 ;;
        *) die "unsupported host architecture $(uname -m)" ;;
    esac
}
