#!/bin/bash
# Launch-contract checks for scripts/run.sh (config-driven) and the
# single-tool debug entries. Docker is replaced by a stub that records every
# argument on its own line.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
CFG="$TMP/cfg"
mkdir -p "$CFG"

cat >"$TMP/docker" <<'EOF'
#!/bin/bash
if [ "${1:-}" = "run" ] && [ -n "${DOCKER_STUB_SLEEP:-}" ]; then
    sleep "$DOCKER_STUB_SLEEP"
fi
for arg in "$@"; do
    printf '<%s>\n' "$arg" >>"$DOCKER_LOG"
done
exit 0
EOF
chmod +x "$TMP/docker"
export PATH="$TMP:$PATH"
export DOCKER_LOG="$TMP/docker.log"

assert_absent() {
    if grep -F -- "$1" "$DOCKER_LOG"; then
        echo "unexpected docker argument: $1" >&2
        exit 1
    fi
}

CONFIG="$TMP/my bridge.yaml"
printf 'version: 1\nstreams: []\n' >"$CONFIG"

# --- standalone rerun bridge launcher still works (single-tool debug path) ---
bash "$ROOT/scripts/runtime/run_rerun_bridge.sh" --config "$CONFIG" --name test-rerun -d
grep -F -- "<-v>" "$DOCKER_LOG"
grep -F -- "<$CONFIG:/opt/rerun-bridge/config/_user.yaml:ro>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=_user.yaml>" "$DOCKER_LOG"
assert_absent "<$ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro>"

: >"$DOCKER_LOG"
bash "$ROOT/scripts/runtime/run_rerun_bridge.sh" --config example --name test-rerun -d
assert_absent "<$ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro>"
grep -F -- "<ROBOKIT_RERUN_CONFIG=example>" "$DOCKER_LOG"
assert_absent "_user.yaml:"

if bash "$ROOT/scripts/runtime/run_rerun_bridge.sh" --config /no/such.yaml -d 2>/dev/null; then
    echo "missing config should fail" >&2
    exit 1
fi

# --- run.sh must be source-safe: defines main, launches nothing ---
: >"$DOCKER_LOG"
out=$(bash -c 'source "$1"; type main >/dev/null && echo sourced' _ \
    "$ROOT/scripts/run.sh" 2>/dev/null || true)
[ "$out" = "sourced" ] || { echo "run.sh is not source-safe" >&2; exit 1; }
[ ! -s "$DOCKER_LOG" ]

# --- run.sh: default tools (gsplat + lidar + rerun) in ONE container ---
printf 'version: 1\nstreams: []\n' >"$CFG/my bridge.yaml"
cat >"$CFG/default.yaml" <<EOF
name: rb-default
profile: robokit
gsplat:
  ply: ./my scene.ply
lidar:
  pcd: ./my scene.pcd
rerun:
  config: example
EOF
touch "$CFG/my scene.ply" "$CFG/my scene.pcd"

: >"$DOCKER_LOG"
bash "$ROOT/scripts/run.sh" --config "$CFG/default.yaml" >/dev/null
runs=$(grep -cx -- "<run>" "$DOCKER_LOG" || true)
[ "$runs" -eq 1 ] || { echo "expected one docker run, got $runs" >&2; cat "$DOCKER_LOG" >&2; exit 1; }
grep -Fx -- "<rb-default>" "$DOCKER_LOG"
grep -Fx -- "<both>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN=1>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=example>" "$DOCKER_LOG"
grep -F -- "<$CFG/my scene.ply:/data/scene.ply:ro>" "$DOCKER_LOG"
grep -F -- "<$CFG/my scene.pcd:/data/scene.pcd:ro>" "$DOCKER_LOG"
grep -Fx -- "<--gpus>" "$DOCKER_LOG"
grep -Fx -- "<--rm>" "$DOCKER_LOG"
assert_absent "<-d>"
[ "$(grep -cx -- "<--name>" "$DOCKER_LOG")" -eq 1 ]
[ "$(grep -cF -- ":/data/scene.ply:ro>" "$DOCKER_LOG")" -eq 1 ]
[ "$(grep -cF -- ":/data/scene.pcd:ro>" "$DOCKER_LOG")" -eq 1 ]
[ "$(grep -cx -- "<ROBOKIT_RERUN=1>" "$DOCKER_LOG")" -eq 1 ]

# --- no DISPLAY means the lidar container gets LIDAR_USE_XVFB=1 ---
cat >"$CFG/lidar-only.yaml" <<EOF
name: rb-lidar
profile: robokit
tools: [lidar]
lidar:
  pcd: "./my scene.pcd"
EOF
: >"$DOCKER_LOG"
env -u DISPLAY bash "$ROOT/scripts/run.sh" --config "$CFG/lidar-only.yaml" >/dev/null
grep -F -- "<LIDAR_USE_XVFB=1>" "$DOCKER_LOG"
assert_absent "<DISPLAY="

# --- tools subset + detach + custom topic ---
cat >"$CFG/single.yaml" <<EOF
name: rb-single
profile: robokit
detach: true
tools: [gsplat]
gsplat:
  ply: "./my scene.ply"
  odom_topic: /odom/custom
EOF
: >"$DOCKER_LOG"
bash "$ROOT/scripts/run.sh" --config "$CFG/single.yaml" >/dev/null
[ "$(grep -cx -- "<run>" "$DOCKER_LOG")" -eq 1 ]
grep -Fx -- "<-d>" "$DOCKER_LOG"
grep -Fx -- "<rb-single>" "$DOCKER_LOG"
grep -Fx -- "<gsplat>" "$DOCKER_LOG"
grep -F -- "<GSPLAT_ODOM_TOPIC=/odom/custom>" "$DOCKER_LOG"
assert_absent "<ROBOKIT_RERUN=1>"
assert_absent "LIDAR_"

cat >"$CFG/rerun-only.yaml" <<EOF
name: rb-rerun
profile: robokit
tools: [rerun]
rerun:
  config: ./my bridge.yaml
EOF
: >"$DOCKER_LOG"
bash "$ROOT/scripts/run.sh" --config "$CFG/rerun-only.yaml" >/dev/null
[ "$(grep -cx -- "<run>" "$DOCKER_LOG")" -eq 1 ]
grep -Fx -- "<rerun>" "$DOCKER_LOG"
grep -F -- "<$CFG/my bridge.yaml:/opt/rerun-bridge/config/_user.yaml:ro>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=_user.yaml>" "$DOCKER_LOG"
assert_absent "<--gpus>"

# --- validation: missing required path / unknown tool ---
cat >"$CFG/missing.yaml" <<EOF
name: rb-bad
profile: robokit
tools: [gsplat, lidar]
lidar:
  pcd: ./my scene.pcd
EOF
: >"$DOCKER_LOG"
if bash "$ROOT/scripts/run.sh" --config "$CFG/missing.yaml" 2>"$TMP/err"; then
    echo "missing gsplat.ply should fail" >&2
    exit 1
fi
grep -qi "ply" "$TMP/err"
[ ! -s "$DOCKER_LOG" ]

cat >"$CFG/unknown.yaml" <<EOF
profile: robokit
tools: [gsplat, radar]
gsplat:
  ply: ./my scene.ply
EOF
if bash "$ROOT/scripts/run.sh" --config "$CFG/unknown.yaml" 2>"$TMP/err"; then
    echo "unknown tool should fail" >&2
    exit 1
fi
grep -qi "radar" "$TMP/err"

# --- ports shift off occupied defaults; Rerun's 19084 is never a renderer port ---
python3 -m http.server 19080 --bind 127.0.0.1 >/dev/null 2>&1 & p1=$!
python3 -m http.server 19081 --bind 127.0.0.1 >/dev/null 2>&1 & p2=$!
sleep 0.5
: >"$DOCKER_LOG"
bash "$ROOT/scripts/run.sh" --config "$CFG/default.yaml" >/dev/null
grep -F -- "<GSPLAT_POSE_PORT=19082>" "$DOCKER_LOG"
grep -F -- "<GSPLAT_FRAME_PORT=19083>" "$DOCKER_LOG"
grep -F -- "<LIDAR_POSE_PORT=19085>" "$DOCKER_LOG"
grep -F -- "<LIDAR_CLOUD_PORT=19086>" "$DOCKER_LOG"
assert_absent "<LIDAR_POSE_PORT=19084>"
kill "$p1" "$p2" 2>/dev/null || true
wait "$p1" "$p2" 2>/dev/null || true

# --- sourcing run_* defines builders but must not launch anything ---
: >"$DOCKER_LOG"
out=$(bash -c 'source "$1"; type gsplat_prepare_args >/dev/null && echo sourced' _ \
    "$ROOT/scripts/runtime/run_gsplat.sh" 2>/dev/null || true)
[ "$out" = "sourced" ] || { echo "run_gsplat.sh is not source-safe" >&2; exit 1; }
[ ! -s "$DOCKER_LOG" ]

out=$(bash -c 'source "$1"; type lidar_prepare_args >/dev/null && echo sourced' _ \
    "$ROOT/scripts/runtime/run_lidar.sh" 2>/dev/null || true)
[ "$out" = "sourced" ] || { echo "run_lidar.sh is not source-safe" >&2; exit 1; }
[ ! -s "$DOCKER_LOG" ]

out=$(bash -c 'source "$1"; type rerun_prepare_args >/dev/null && echo sourced' _ \
    "$ROOT/scripts/runtime/run_rerun_bridge.sh" 2>/dev/null || true)
[ "$out" = "sourced" ] || { echo "run_rerun_bridge.sh is not source-safe" >&2; exit 1; }
[ ! -s "$DOCKER_LOG" ]

out=$(bash -c 'source "$1"; type main >/dev/null && echo sourced' _ \
    "$ROOT/scripts/runtime/run_3d_toolbox.sh" 2>/dev/null || true)
[ "$out" = "sourced" ] || { echo "run_3d_toolbox.sh is not source-safe" >&2; exit 1; }

# rerun_prepare_args reserves 19084: a second reservation in the same shell fails.
if bash -c 'source "$1"; source "$2"; rerun_prepare_args example; \
            robokit_reserve_ports 19084' _ \
        "$ROOT/scripts/runtime/run_common.sh" "$ROOT/scripts/runtime/run_rerun_bridge.sh" 2>/dev/null; then
    echo "19084 should stay locked to the rerun bridge" >&2
    exit 1
fi

# --- single-tool debug entries still launch their own container ---
: >"$DOCKER_LOG"
bash "$ROOT/scripts/runtime/run_gsplat.sh" --ply "$CFG/my scene.ply" --name dbg-gsplat -d >/dev/null
grep -F -- "<--entrypoint>" "$DOCKER_LOG"
grep -F -- "</opt/robokit/docker/entrypoint.sh>" "$DOCKER_LOG"

: >"$DOCKER_LOG"
bash "$ROOT/scripts/runtime/run_lidar.sh" --pcd "$CFG/my scene.pcd" --name dbg-lidar -d >/dev/null
grep -F -- "</opt/robokit/docker/entrypoint.sh>" "$DOCKER_LOG"

# --- toolbox + log_dir must not leak the host bun process on exit ---
TOOLBOX_MODULES="$ROOT/tools/3D-Toolbox/node_modules"
created_modules=0
if [ ! -d "$TOOLBOX_MODULES" ]; then
    mkdir -p "$TOOLBOX_MODULES"
    created_modules=1
fi
cat >"$TMP/bun" <<'EOF'
#!/bin/bash
while :; do sleep 1; done
EOF
chmod +x "$TMP/bun"

cat >"$CFG/toolbox.yaml" <<EOF
name: rb-toolbox
profile: robokit
tools: [rerun]
rerun:
  config: example
toolbox: true
log_dir: $TMP/tlogs
EOF
: >"$DOCKER_LOG"
DOCKER_STUB_SLEEP=1.5 bash "$ROOT/scripts/run.sh" --config "$CFG/toolbox.yaml" >/dev/null 2>&1
sleep 1
if pgrep -f "$TMP/bun" >/dev/null; then
    echo "toolbox child leaked after run.sh exit" >&2
    pkill -f "$TMP/bun" 2>/dev/null || true
    exit 1
fi

cat >"$CFG/toolbox-only.yaml" <<EOF
name: rb-toolbox-only
profile: robokit
tools: []
toolbox: true
log_dir: $TMP/tlogs
EOF
bash "$ROOT/scripts/run.sh" --config "$CFG/toolbox-only.yaml" >/dev/null 2>&1 & tpid=$!
sleep 1.5
kill -TERM "$tpid" 2>/dev/null || true
wait "$tpid" 2>/dev/null || true
sleep 1
if pgrep -f "$TMP/bun" >/dev/null; then
    echo "toolbox child leaked after toolbox-only run" >&2
    pkill -f "$TMP/bun" 2>/dev/null || true
    exit 1
fi
[ "$created_modules" -eq 1 ] && rmdir "$TOOLBOX_MODULES" 2>/dev/null || true

echo "launch tests ok"
