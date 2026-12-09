#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
asset="$root/artifacts/ai_sapiens"
revision=30631037c58b9bfdb20044bfb5670f1c754c600e
hash=(shasum -a 256)
if command -v sha256sum >/dev/null; then
    hash=(sha256sum)
fi
if [[ ! -d "$asset/.git" ]]; then
    if [[ -e "$asset" ]]; then
        printf 'Move the existing asset path before setup: %s\n' "$asset" >&2
        exit 1
    fi
    mkdir -p "$root/artifacts"
    checkout=$(mktemp -d "$root/artifacts/.k1-setup-XXXXXXXX")
    trap 'rm -rf "$checkout"' EXIT
    git -C "$checkout" init -q
    git -C "$checkout" remote add origin https://github.com/ROBOTIS-GIT/ai_sapiens.git
    git -C "$checkout" config remote.origin.promisor true
    git -C "$checkout" fetch --depth 1 --filter=blob:none --no-tags origin "$revision"
    git -C "$checkout" sparse-checkout set --cone ai_sapiens_description/mujoco/k1_rev2 ai_sapiens_description/meshes/k1_rev2
    git -C "$checkout" checkout --detach FETCH_HEAD
    (cd "$checkout" && "${hash[@]}" -c "$root/docs/k1-rev2.sha256" >/dev/null)
    python3 -c 'import os, sys; os.rename(*sys.argv[1:])' "$checkout" "$asset"
    trap - EXIT
fi
if [[ $(git -C "$asset" rev-parse HEAD) != "$revision" ]]; then
    printf 'Asset checkout must be at %s: %s\n' "$revision" "$asset" >&2
    exit 1
fi
(cd "$asset" && "${hash[@]}" -c "$root/docs/k1-rev2.sha256" >/dev/null)
printf 'Verified K1 assets at %s\n' "$asset/ai_sapiens_description/mujoco/k1_rev2/k1.xml"
