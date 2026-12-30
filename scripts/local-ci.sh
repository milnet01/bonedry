#!/usr/bin/env bash
# Fork-only: the checks .github/workflows/ci.yml runs, for the pre-push hook.
# Keep it in step with ci.yml; ci.yml is upstream's and does not call this script.
#
#   scripts/local-ci.sh              every step
#   scripts/local-ci.sh --step NAME  one step: test, nofeat, build, npm, budget, oracle, parity
#   scripts/local-ci.sh --docs       documentation-only push: nothing CI runs reads those files
#
# Off CI it re-runs itself under quiet-machine, unless it is already inside a
# quiet-machine run (QUIET_MACHINE_RUN), and builds with 4 jobs unless
# CARGO_BUILD_JOBS says otherwise. The test and oracle steps need uv; it fetches
# the Python packages ci.yml installs on first run.
set -Eeuo pipefail

cd "$(dirname "$0")/.."

if [[ -z ${CI:-} && ${1:-} != --docs ]]; then
    if [[ -z ${BONEDRY_GATE_INNER:-}${QUIET_MACHINE_RUN:-} ]] && command -v quiet-machine >/dev/null 2>&1; then
        exec env BONEDRY_GATE_INNER=1 quiet-machine run "bonedry local CI" -- "$PWD/scripts/local-ci.sh" "$@"
    fi
    export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-4}
fi

# Absolute: bonedry eval resolves a relative --out against the script's folder.
OUT=$PWD/target/local-ci
REMAP="--remap-path-prefix=$HOME=/home --remap-path-prefix=$PWD=/src"

# The test and oracle steps run under uv, so the python3 the oracle tests call has
# ci.yml's packages; without them those tests skip instead of failing.
PYDEPS=(--python 3.12 --with pygltflib --with trimesh --with tiktoken --with numpy --with scipy)

# panic = "abort" in the release profile makes cargo build every dependency twice
# for a test run (tests need unwind). bonedry-puffer is also a cdylib, so its two
# builds share one file name and the wrong one can be linked (BONEDRY-0003).
# Tests unwind anyway, so building everything that way changes no test.
step_test() {
    CARGO_PROFILE_RELEASE_PANIC=unwind uv run "${PYDEPS[@]}" cargo test --workspace --release
}

step_nofeat() {
    cargo check --release -p bonedry-cli --no-default-features
}

# Copying the wasm build over the tracked npm/wasm/bonedry.wasm would leave the tree
# dirty, so the build goes to target/ and the npm steps use a copy of npm/.
step_build() {
    BONEDRY_NO_UNWIND_TABLES=1 RUSTFLAGS="$REMAP" cargo build --release -p bonedry-cli -p bonedry-puffer
    RUSTFLAGS="$REMAP" cargo build --release --target wasm32-unknown-unknown -p bonedry-wasm
    rm -rf "$OUT/npm"
    mkdir -p "$OUT"
    cp -r npm "$OUT/npm"
    # One of the npm tests runs the playground page.
    rm -rf "$OUT/web"; cp -r web "$OUT/web"
    cp target/wasm32-unknown-unknown/release/bonedry_wasm.wasm "$OUT/npm/wasm/bonedry.wasm"
    built=1
}

# Steps run alone rebuild too, so they never test a stale copy; cargo makes it quick.
built=
need_build() {
    [[ -n $built ]] || step_build
}

step_npm() {
    need_build
    (cd "$OUT/npm" && npm test)
}

step_budget() {
    need_build
    local native wasm gz
    native=$(stat -c%s target/release/bonedry)
    wasm=$(stat -c%s "$OUT/npm/wasm/bonedry.wasm")
    gz=$(gzip -c "$OUT/npm/wasm/bonedry.wasm" | wc -c)
    echo "native $native bytes, wasm $wasm bytes ($gz gzipped)"
    test "$native" -le 2621440
    test "$wasm" -le 2359296
    test "$gz" -le 819200
}

step_oracle() {
    uv run "${PYDEPS[@]}" python -m unittest bench/test_graders.py
    uv run "${PYDEPS[@]}" python bench/verify_external.py
}

examples=(examples/*.bd)
step_parity() {
    need_build
    local nat="$OUT/parity/native" was="$OUT/parity/wasm" f ex
    rm -rf "$OUT/parity"
    mkdir -p "$nat" "$was"
    for f in "${examples[@]}"; do
        ex=$(basename "$f" .bd)
        ./target/release/bonedry eval --strict --deny-warnings "$f" --out "$nat/$ex.png" > "$nat/$ex.json"
        node "$OUT/npm/bin/bonedry.mjs" eval --strict --deny-warnings "$f" --out "$was/$ex.png" > "$was/$ex.json"
        python3 - "$nat/$ex.json" "$was/$ex.json" "$ex" <<'PY'
import json, sys
a = json.load(open(sys.argv[1]))
b = json.load(open(sys.argv[2]))
for k in ("links", "joints", "clip_frames"):
    assert a.get(k) == b.get(k), f"{sys.argv[3]} mismatch on {k}: {a.get(k)} != {b.get(k)}"
assert a.get("lint") is None and b.get("lint") is None, f"{sys.argv[3]} expected clean lint"
PY
        tasks +1
    done
    # The PNG set ci.yml compares byte for byte.
    for ex in four_bar ik_robot_arm biped_walk rootcause_oak_wind 3d_biped_cloth_cape gamedev_3d_combat_hero gamedev_3d_knight_equipped gamedev_3d_quadruped_gallop gamedev_3d_clean_knight gamedev_3d_duel_pair mocap_bvh_cleanup stylized_combat_3d vfx_groom_cfx_usd; do
        cmp -s "$nat/$ex.png" "$was/$ex.png" || { echo "PNG differs: $ex" >&2; return 1; }
    done
}

# How far the run is, for `quiet-machine queue`; does nothing where it is not installed.
tasks() {
    if command -v quiet-machine >/dev/null; then quiet-machine tasks "$1" || true; fi
}

ALL=(test nofeat build npm budget oracle parity)
steps=("${ALL[@]}")
case ${1:-} in
    "") ;;
    --docs) steps=() ;;
    --step)
        if [[ -z ${2:-} ]] || ! declare -F "step_$2" >/dev/null; then
            echo "local-ci: unknown step '${2:-}' (one of: ${ALL[*]})" >&2; exit 2
        fi
        steps=("$2") ;;
    *) echo "usage: $0 [--docs | --step NAME]" >&2; exit 2 ;;
esac

# One task a step, and one more for each example the parity step compares.
total=${#steps[@]}
[[ " ${steps[*]} " != *" parity "* ]] || total=$((total + ${#examples[@]}))
[[ $total -eq 0 ]] || tasks "$total"
for s in "${steps[@]}"; do
    echo "== local-ci: $s" >&2
    "step_$s"
    tasks +1
done
echo "== local-ci: passed (${steps[*]:-nothing to run})" >&2
