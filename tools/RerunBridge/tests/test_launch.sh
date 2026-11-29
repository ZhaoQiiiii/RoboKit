#!/bin/bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

cat >"$TMP/docker" <<'EOF'
#!/bin/bash
for arg in "$@"; do
    printf '<%s>\n' "$arg" >>"$DOCKER_LOG"
done
exit 0
EOF
chmod +x "$TMP/docker"
export PATH="$TMP:$PATH"
export DOCKER_LOG="$TMP/docker.log"

CONFIG="$TMP/my bridge.yaml"
printf 'version: 1\nstreams: []\n' >"$CONFIG"

bash "$ROOT/scripts/runtime/rerun_bridge.sh" --config "$CONFIG" --name test-rerun -d
grep -F -- "<-v>" "$DOCKER_LOG"
grep -F -- "<$CONFIG:/opt/rerun-bridge/config/_user.yaml:ro>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=_user.yaml>" "$DOCKER_LOG"
! grep -F -- "<$ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro>" "$DOCKER_LOG"

: >"$DOCKER_LOG"
bash "$ROOT/scripts/runtime/rerun_bridge.sh" --config example --name test-rerun -d
grep -F -- "<$ROOT/tools/RerunBridge/config:/opt/rerun-bridge/config:ro>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=example>" "$DOCKER_LOG"
! grep -F -- "_user.yaml:" "$DOCKER_LOG"

if bash "$ROOT/scripts/runtime/rerun_bridge.sh" --config /no/such.yaml -d 2>/dev/null; then
    echo "missing config should fail" >&2
    exit 1
fi

: >"$DOCKER_LOG"
bash "$ROOT/scripts/run.sh" --rerun-config example -d
for _ in $(seq 1 50); do
    grep -q -- "<--name>" "$DOCKER_LOG" && break
    sleep 0.1
done
grep -F -- "<--name>" "$DOCKER_LOG"
grep -F -- "<robokit-rerun>" "$DOCKER_LOG"
grep -F -- "<ROBOKIT_RERUN_CONFIG=example>" "$DOCKER_LOG"

echo "launch tests ok"
