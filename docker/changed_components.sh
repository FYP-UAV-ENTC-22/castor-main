#!/bin/bash
# Which components' images change between two commits, and are their versions raised?
#
#   docker/changed_components.sh [--tests] [--check] [BASE [HEAD]]
#
#   BASE      default origin/main
#   HEAD      default: the files as they are now, uncommitted edits included
#   --tests   also name components whose tests changed (their image does not)
#   --check   for a person: say which VERSION files to raise; fails if one is missing
#
# An image changes when one of its inputs does (castor_image_inputs in buildx_common.sh).
# castor_common, castor_interfaces and the Dockerfile are inside all four component images, so a
# change there names all four; everything else names only its own component. The fifth image,
# setup (castor-setup, version in setups/VERSION), changes with setups/, its section of the
# Dockerfile and castor_common's setups.py and models.py. CI builds from this.
set -euo pipefail
# shellcheck source=docker/buildx_common.sh
source "$(dirname "${BASH_SOURCE[0]}")/buildx_common.sh"

tests=0 check=0 args=()
for a in "$@"; do
    case "$a" in
        --tests) tests=1 ;;
        --check) check=1 ;;
        -h|--help) sed -n '2,14p' "$0" | sed 's/^# \?//'; exit 0 ;;
        -*) die "unknown option '$a' (try --help)" ;;
        *) args+=("$a") ;;
    esac
done
base="${args[0]:-origin/main}" head="${args[1]:-}"
cd "$CASTOR_ROOT"
git rev-parse -q --verify "$base^{commit}" >/dev/null || die "no commit '$base' here (git fetch?)"

differs() { ! git diff --quiet --ignore-submodules=dirty "$base" ${head:+"$head"} -- "$@"; }
show() { if [ -n "$1" ]; then git show "$1:$2" 2>/dev/null || true; else cat "$2" 2>/dev/null || true; fi; }

# 1 if the part of the Dockerfile in that image changed: castor_runtime_dockerfile for the components,
# castor_setup_dockerfile for castor-setup.
dockerfile_changed() {
    local part=castor_runtime_dockerfile
    [ "$1" != setup ] || part=castor_setup_dockerfile
    [ "$(show "$base" docker/Dockerfile | $part)" != "$(show "$head" docker/Dockerfile | $part)" ]
}

missing=0
for c in "${CASTOR_IMAGES[@]}"; do
    mapfile -t specs < <(castor_image_inputs "$c")
    vf=$(castor_version_file "$c")
    dockerfile=0; dockerfile_changed "$c" && dockerfile=1
    if [ "$dockerfile" -eq 1 ] || differs "${specs[@]}"; then
        if [ "$check" -eq 0 ]; then echo "$c"; continue; fi
        old=$(show "$base" "$vf" | tr -d '[:space:]')
        new=$(show "$head" "$vf" | tr -d '[:space:]')
        [[ "$new" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "$c: $vf must be three numbers like 1.0.1; got '$new'"; missing=1; continue; }
        if [ "$old" != "$new" ] && [ "$(printf '%s\n' "${old:-0.0.0}" "$new" | sort -V | tail -1)" = "$new" ]; then
            echo "$c: ${old:-new} -> $new"
        else
            IFS=. read -r x y z <<< "$old"
            echo "$c: changed but still $new. Raise $vf: $x.$y.$((z + 1)) bug fix, $x.$((y + 1)).0 feature, $((x + 1)).0.0 major"
            { git diff --name-only --ignore-submodules=dirty "$base" ${head:+"$head"} -- "${specs[@]}"
              [ "$dockerfile" -eq 0 ] || echo docker/Dockerfile; } | head -5 | sed 's/^/    /'
            missing=1
        fi
    elif [ "$tests" -eq 1 ] && [ "$c" != setup ] && differs "components/$c" components/common ':(exclude,glob)**/*.md' ':(exclude)components/common/config' \
            ':(exclude)components/*/tools' ':(exclude)components/*/Makefile' \
            ':(exclude)components/planning/skrl' ':(exclude)components/planning/MARL_cooperative_aerial_manipulation_ext'; then
        echo "$c"
    fi
done
exit "$missing"
