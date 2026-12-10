#!/usr/bin/env bash
#
# CASTOR workspace setup. Safe to re-run: it brings a clone that has fallen
# behind up to the current main, and fetches the images you ask for.
#
#   ./setup.sh                 sync with origin/main, submodules, developer docs,
#                              then ask which images to pull
#   ./setup.sh --images        also pull the onboard stack images (no prompt)
#   ./setup.sh --sim           also pull the simulation image (no prompt, ~20+ GB)
#   ./setup.sh --all           both of the above
#   ./setup.sh --no-images     pull no images, ask nothing
#   ./setup.sh --no-pull       leave the castor-main checkout where it is
#   ./setup.sh --recursive     also fetch nested submodules (PX4 pulls ~35, several GB)
#   ./setup.sh --skip-docs     skip the developer-docs step
#   ./setup.sh --help
#
# Isaac Sim, Isaac Lab, Pegasus, PX4 SITL and the training stack all live in the
# simulation image (ghcr.io/fyp-uav-entc-22/castor-simulation, private: run
# `docker login ghcr.io` first). Nothing is installed on the host.

set -euo pipefail

# ---------------------------------------------------------------- configuration

REGISTRY="${CASTOR_REGISTRY:-ghcr.io/fyp-uav-entc-22}"
SIM_IMAGE="${CASTOR_SIM_IMAGE:-$REGISTRY/castor-simulation:latest}"
ONBOARD_TAG="${CASTOR_TAG:-main}"
ONBOARD_COMPONENTS="vehicle localization planning system"
DEV_DOCS_REPO="git@github.com:FYP-UAV-ENTC-22/castor-dev-docs.git"

# --------------------------------------------------------------------- plumbing

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARGS=("$@")

PULL=1 RECURSIVE=0 SKIP_DOCS=0
WANT_IMAGES=ask WANT_SIM=ask

while [ $# -gt 0 ]; do
    case "$1" in
        --images)    WANT_IMAGES=1 ;;
        --sim)       WANT_SIM=1 ;;
        --all)       WANT_IMAGES=1; WANT_SIM=1 ;;
        --no-images) WANT_IMAGES=0; WANT_SIM=0 ;;
        --no-pull)   PULL=0 ;;
        --recursive) RECURSIVE=1 ;;
        --skip-docs) SKIP_DOCS=1 ;;
        --skip-env)  echo "setup.sh: --skip-env is gone (there is no conda env any more); ignoring" >&2 ;;
        --help|-h)   sed -n '3,19p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
        *)           echo "setup.sh: unknown option '$1' (try --help)" >&2; exit 2 ;;
    esac
    shift
done

say()  { printf '\n\033[1m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[33m    %s\033[0m\n' "$*"; }
die()  { printf '\033[31merror: %s\033[0m\n' "$*" >&2; exit 1; }

# ask "question" -> 0 for yes. Without a terminal the answer is no.
ask() {
    [ -t 0 ] || return 1
    local a; read -r -p "    $1 [y/N] " a
    case "$a" in y|Y|yes|YES) return 0 ;; *) return 1 ;; esac
}

# ------------------------------------------------------- 1. castor-main itself

if [ "$PULL" -eq 0 ]; then
    say "Leaving castor-main as it is (--no-pull)"
else
    say "Syncing castor-main with origin/main"
    git -C "$ROOT" fetch --quiet origin
    branch=$(git -C "$ROOT" symbolic-ref --quiet --short HEAD || echo DETACHED)
    behind=$(git -C "$ROOT" rev-list --count HEAD..origin/main)
    if [ "$behind" -eq 0 ]; then
        warn "already contains origin/main"
    elif [ "$branch" != main ]; then
        warn "on '$branch', $behind commit(s) behind origin/main; not touching your branch."
        warn "Rebase or merge it yourself, or 'git switch main' and re-run."
    elif [ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]; then
        warn "main is $behind commit(s) behind, but you have uncommitted changes; not pulling."
        warn "Commit or stash them and re-run."
    elif git -C "$ROOT" merge --ff-only --quiet origin/main; then
        warn "fast-forwarded main by $behind commit(s)"
        # This script may itself have changed; run the new one.
        exec "$ROOT/setup.sh" --no-pull "${ARGS[@]}"
    else
        warn "main has diverged from origin/main; resolve it by hand."
    fi
fi

# ------------------------------------------------------- 2. submodules

# Top level only by default. PX4-Autopilot alone carries ~35 nested submodules
# and several GB; `make px4_sitl` in that repo fetches them on demand anyway.
say "Updating submodules to the commits main pins"
git -C "$ROOT" submodule sync --quiet
if [ "$RECURSIVE" -eq 1 ]; then
    git -C "$ROOT" submodule update --init --recursive
else
    git -C "$ROOT" submodule update --init
fi
warn "$(git -C "$ROOT" submodule status | wc -l) submodules checked out"
[ "$RECURSIVE" -eq 1 ] || warn "nested submodules skipped; pass --recursive if you need PX4 firmware builds"

# The policy files in setups/ (ONNX, traces) are Git LFS objects. Without git-lfs a clone holds
# small pointer files in their place; castor-setup check and the planning image build refuse them.
say "Fetching the policy files (Git LFS)"
if git lfs version >/dev/null 2>&1; then
    git -C "$ROOT" lfs install --local >/dev/null
    git -C "$ROOT" lfs pull
else
    warn "git-lfs is not installed, so setups/**/*.onnx are pointers. sudo apt install git-lfs, then rerun."
fi

# ------------------------------------------------------- 3. leftovers of the old layout

# Things an older clone still carries. Reported, never deleted: they may hold
# unpushed work.
say "Checking for leftovers of older layouts"
stale=0
# Former submodules (external/, castor-drone-ops, uwb_firmware, ...): a
# directory with its own .git that git no longer tracks.
while IFS= read -r d; do
    d=${d%/}
    [ -e "$ROOT/$d/.git" ] || continue
    warn "$d is a checkout main no longer tracks. Check it for unpushed work:"
    warn "    git -C $d status --short --branch     then: rm -rf $d"
    stale=1
done < <(git -C "$ROOT" ls-files --others --directory --exclude-standard)
[ -d "$ROOT/external" ] && { warn "external/ is the pre-components layout; check it, then rm -rf external"; stale=1; }
# The native Isaac Sim link setup.sh used to make. The container does not use it.
if [ -L "$ROOT/components/simulation/IsaacLab/_isaac_sim" ]; then
    rm -f "$ROOT/components/simulation/IsaacLab/_isaac_sim"
    warn "removed the old IsaacLab/_isaac_sim link (Isaac now comes from the simulation image)"
fi
if command -v conda >/dev/null 2>&1 && conda env list 2>/dev/null | grep -q '^castor '; then
    warn "the old 'castor' conda env is unused now; remove it with: conda env remove -n castor"
fi
[ "$stale" -eq 1 ] || warn "nothing found"

# ------------------------------------------------------- 4. developer docs

if [ "$SKIP_DOCS" -eq 1 ]; then
    say "Skipping developer docs (--skip-docs)"
elif [ -d "$ROOT/dev-docs/.git" ]; then
    say "Updating developer docs"
    git -C "$ROOT/dev-docs" pull --quiet --ff-only || warn "could not fast-forward dev-docs; leaving as-is"
    [ -x "$ROOT/dev-docs/scripts/link-docs.sh" ] && "$ROOT/dev-docs/scripts/link-docs.sh"
else
    say "Fetching developer docs"
    if git clone --quiet "$DEV_DOCS_REPO" "$ROOT/dev-docs" 2>/dev/null; then
        [ -x "$ROOT/dev-docs/scripts/link-docs.sh" ] && "$ROOT/dev-docs/scripts/link-docs.sh"
        warn "developer docs installed in dev-docs/"
    else
        rm -rf "$ROOT/dev-docs"
        warn "no access to castor-dev-docs, skipping."
        warn "This is expected unless you are a member of the FYP-UAV-ENTC-22 org."
    fi
fi

# ------------------------------------------------------- 5. images

if [ "$WANT_IMAGES" = 0 ] && [ "$WANT_SIM" = 0 ]; then
    say "Skipping images (--no-images)"
elif ! command -v docker >/dev/null 2>&1; then
    say "Skipping images"
    warn "docker not found; install Docker Engine and re-run with --images or --sim"
else
    say "Images"
    if [ "$WANT_IMAGES" = ask ]; then
        ask "Pull the onboard stack images (castor-{vehicle,localization,planning,system}:$ONBOARD_TAG, zenoh bridge)?" \
            && WANT_IMAGES=1 || WANT_IMAGES=0
    fi
    if [ "$WANT_SIM" = ask ]; then
        ask "Pull the simulation image ($SIM_IMAGE; large, needs 'docker login ghcr.io' and an NVIDIA GPU)?" \
            && WANT_SIM=1 || WANT_SIM=0
    fi

    if [ "$WANT_IMAGES" = 1 ]; then
        for c in $ONBOARD_COMPONENTS; do
            docker pull "$REGISTRY/castor-$c:$ONBOARD_TAG" || warn "could not pull castor-$c:$ONBOARD_TAG"
        done
        CASTOR_TAG="$ONBOARD_TAG" docker compose -f "$ROOT/docker/docker-compose.prod.yml" pull --quiet --ignore-buildable 2>/dev/null \
            || warn "compose pull of the remaining services (zenoh bridge) failed"
    fi
    if [ "$WANT_SIM" = 1 ]; then
        docker pull "$SIM_IMAGE" || warn "could not pull $SIM_IMAGE; it is private, so run 'docker login ghcr.io' with a token that has read:packages"
    fi
    if [ "$WANT_IMAGES" = 1 ] || [ "$WANT_SIM" = 1 ]; then
        warn "old image layers stay on disk; 'docker image prune' frees them"
    fi
fi

# ------------------------------------------------------- done

say "Setup complete"
cat <<EOF
    Simulation and training run in the simulation image:

        make sim-up && make sim-train-smoke       # training smoke test, about a minute
        source env/env.sh && isaac-python <script.py>

    Onboard stack on this machine:  make stack-up   (docker/README.md)
    Re-run ./setup.sh any time to catch up with main.
EOF
