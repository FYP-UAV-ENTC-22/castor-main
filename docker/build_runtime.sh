#!/bin/bash
# Build the runtime (<component>-final) images and castor-setup (setup-final). Used locally and by CI.
#
#   docker/build_runtime.sh [options] [image...]     (default: the four components and setup)
#
#   --platform P          linux/amd64, linux/arm64, or both comma-separated.
#                         Default: this machine's. Another architecture needs
#                         QEMU (docker run --privileged --rm tonistiigi/binfmt --install arm64)
#                         or a native machine; CI builds arm64 on arm64 runners.
#   --tag T               tag to apply (repeatable). Default: local
#   --push                push the tags to $CASTOR_REGISTRY instead of loading locally
#   --push-arch TAG       CI: push one platform as <image>:TAG-<arch> (a tagged
#                         per-arch image that the publish job joins into one index)
#   --cache               CI: read/write the GitHub Actions build cache, and reuse the layers
#                         of the published :main image
#   --test                run the component's colcon tests (component-test) first; setup has none
#                         (its build checks the setup and its policy files itself)
#
# Every build goes through the docker-container builder ($CASTOR_BUILDER), so
# base images stay in BuildKit's cache and never show up as untagged images, and
# nothing carries provenance/SBOM attestations (those are untagged manifests on
# GHCR). A local rebuild removes the image it replaced, by ID.
#
# Examples:
#   docker/build_runtime.sh vehicle                       # load ghcr.io/.../castor-vehicle:local
#   docker/build_runtime.sh --test                        # test and build all five
#   docker/build_runtime.sh setup                         # castor-setup:local from setups/ACTIVE
#   docker/build_runtime.sh --push --tag main system      # needs `docker login ghcr.io`
set -euo pipefail
# shellcheck source=docker/buildx_common.sh
source "$(dirname "${BASH_SOURCE[0]}")/buildx_common.sh"

platform="$(castor_local_platform)"
tags=()
push=0
arch_tag=""
cache=0
test=0
components=()

while [ $# -gt 0 ]; do
    case "$1" in
        --platform) platform="$2"; shift 2 ;;
        --tag) tags+=("$2"); shift 2 ;;
        --push) push=1; shift ;;
        --push-arch) arch_tag="$2"; shift 2 ;;
        --cache) cache=1; shift ;;
        --test) test=1; shift ;;
        -h|--help) sed -n '2,26p' "$0" | sed 's/^# \?//'; exit 0 ;;
        -*) die "unknown option '$1' (try --help)" ;;
        *) castor_check_image "$1"; components+=("$1"); shift ;;
    esac
done
[ ${#components[@]} -gt 0 ] || components=("${CASTOR_IMAGES[@]}")
[ ${#tags[@]} -gt 0 ] || tags=(local)
if [ "$push" -eq 0 ] && [ -z "$arch_tag" ] && [[ "$platform" == *,* ]]; then
    die "a multi-platform build can't be loaded locally; add --push"
fi
if [ -n "$arch_tag" ] && [[ "$platform" == *,* ]]; then
    die "--push-arch takes a single platform"
fi

interfaces="$(castor_interfaces_id)"
builder="$("$CASTOR_ROOT/docker/ensure_builder.sh")"
arch="${platform//linux\//}"; arch="${arch//,/-}"; arch="${arch//\//}"

for c in "${components[@]}"; do
    image="$(castor_image "$c")"
    castor_prepare_component "$c"
    revision="$(castor_revision "$c")"
    version="$(castor_version "$c")"
    [[ "$revision" != *-dirty ]] || version="$version-dirty"
    common=(-f "$CASTOR_ROOT/docker/Dockerfile" --platform "$platform" --builder "$builder"
            --provenance=false --sbom=false
            --build-arg "CASTOR_REVISION=$revision" --build-arg "CASTOR_VERSION=$version")
    if [ "$c" = setup ]; then
        # Labels that name what the image carries, so the dashboard can show it without unpacking it.
        name=$(tr -d '[:space:]' < "$CASTOR_ROOT/setups/ACTIVE")
        policy=$(tr -d '[:space:]' < "$CASTOR_ROOT/setups/$name/policies/ACTIVE" 2>/dev/null || true)
        common+=(--build-arg "CASTOR_SETUP=$name" --build-arg "CASTOR_POLICY=${policy:-none}")
    else
        common+=(--build-arg "COMPONENT=$c" --build-arg "CASTOR_INTERFACES=$interfaces")
    fi

    if [ "$cache" -eq 1 ]; then
        # GitHub evicts the Actions cache above 10 GB. A step that is then run again gives the same
        # files a new digest, and every Pi copies them again. So the published image is a cache too
        # (type=inline below writes it into the image): the Pis have its layers already.
        common+=(--cache-from "type=gha,scope=$c-$arch" --cache-to "type=gha,scope=$c-$arch,mode=max"
                 --cache-from "type=registry,ref=$image:main")
    fi

    if [ "$test" -eq 1 ] && [ "$c" != setup ]; then
        say "Testing $c ($platform)"
        docker buildx build "${common[@]}" --target component-test --output type=cacheonly "$CASTOR_ROOT"
    fi

    say "Building $c-final $version ($platform, revision $revision)"
    if [ -n "$arch_tag" ]; then
        docker buildx build "${common[@]}" --cache-to type=inline --target "$c-final" -t "$image:$arch_tag-$arch" --push "$CASTOR_ROOT"
    elif [ "$push" -eq 1 ]; then
        tag_args=()
        for t in "${tags[@]}"; do tag_args+=(-t "$image:$t"); done
        docker buildx build "${common[@]}" --target "$c-final" "${tag_args[@]}" --push "$CASTOR_ROOT"
    else
        old="$(docker image inspect --format '{{.Id}}' "$image:${tags[0]}" 2>/dev/null || true)"
        tag_args=()
        for t in "${tags[@]}"; do tag_args+=(-t "$image:$t"); done
        docker buildx build "${common[@]}" --target "$c-final" "${tag_args[@]}" --load "$CASTOR_ROOT"
        castor_remove_if_dangling "$old"
        docker image ls "$image:${tags[0]}" --format '    {{.Repository}}:{{.Tag}}  {{.Size}}'
    fi
done
