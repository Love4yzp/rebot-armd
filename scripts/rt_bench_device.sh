#!/usr/bin/env bash
# SG2002 on-device RT workspace budget benchmark runner (V5 / Fable §5).
#
# Usage:
#   scripts/rt_bench_device.sh <device> [--iters N] [--period-ms MS] [--rt-fifo] [--strict-5ms] [--out FILE]
#
# Defaults (unattended safe mode per V5):
#   - Cross-builds tools/rt-bench for riscv64gc-unknown-linux-musl (--release).
#   - Pushes binary to /userdata/rt-bench via ~/.rpty/bin/fleet push and deletes it on EXIT.
#   - Verifies armd is running and torque is OFF before benchmarking.
#   - Runs at normal priority (nice -n 0) with --iters 1000 --period-ms 20 (50 Hz release pacing).
#   - `--rt-fifo` runs under `chrt -f 79`: ONLY use during a joint session with the user present.
#   - Fails on any RT allocation/free, or if non-sweep workspace work p99 > 5.0 ms.
#   - Per V5, total composite p99 > 5.0 ms is recorded as a known 1.6.2 V3 parity-sweep overrun
#     unless `--strict-5ms` is passed (1.6.3 gate).

set -euo pipefail

FLEET="${FLEET:-$HOME/.rpty/bin/fleet}"
TARGET="riscv64gc-unknown-linux-musl"
REMOTE_BIN="/userdata/rt-bench"
ITERS=1000
WARMUP=50
PERIOD_MS=20
RT_FIFO=0
STRICT_5MS=0
OUT_FILE=""
ARMD_URL="http://127.0.0.1:8080"

usage() {
    cat <<'EOF'
Usage: scripts/rt_bench_device.sh <device> [options]

Options:
  --iters N         Measured iterations per case (default: 1000)
  --warmup N        Warmup iterations per case (default: 50)
  --period-ms MS    Release pacing period in ms for composites (default: 20)
  --rt-fifo         Run with `chrt -f 79` (joint session with user present ONLY)
  --strict-5ms      Fail if total composite p99 > 5.0 ms (incl. parity sweep; 1.6.3 gate)
  --armd-url URL    On-device armd HTTP base URL for torque/diag checks (default: http://127.0.0.1:8080)
  --out FILE        Save raw JSONL output to FILE (default: temporary file)
  -h, --help        Show this help
EOF
}

if [[ $# -lt 1 ]] || [[ "${1:-}" == "-h" ]] || [[ "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

DEVICE="$1"
shift

while [[ $# -gt 0 ]]; do
    case "$1" in
        --iters)
            ITERS="$2"
            shift 2
            ;;
        --warmup)
            WARMUP="$2"
            shift 2
            ;;
        --period-ms)
            PERIOD_MS="$2"
            shift 2
            ;;
        --rt-fifo)
            RT_FIFO=1
            shift
            ;;
        --strict-5ms)
            STRICT_5MS=1
            shift
            ;;
        --armd-url)
            ARMD_URL="$2"
            shift 2
            ;;
        --out)
            OUT_FILE="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "error: unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [[ ! -x "$FLEET" ]]; then
    echo "error: fleet CLI not found or not executable at $FLEET" >&2
    exit 1
fi

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MANIFEST="$REPO_ROOT/tools/rt-bench/Cargo.toml"
LOCAL_BIN="$REPO_ROOT/tools/rt-bench/target/$TARGET/release/rt-bench"

TMP_OUT=""
if [[ -z "$OUT_FILE" ]]; then
    TMP_OUT="$(mktemp /tmp/rt-bench-XXXXXX.jsonl)"
    OUT_FILE="$TMP_OUT"
fi

PUSHED=0
cleanup() {
    if [[ "$PUSHED" -eq 1 ]]; then
        "$FLEET" --timeout 30 exec "$DEVICE" "rm -f $REMOTE_BIN" >/dev/null 2>&1 || true
    fi
    if [[ -n "$TMP_OUT" && -f "$TMP_OUT" ]]; then
        rm -f "$TMP_OUT"
    fi
}
trap cleanup EXIT

GIT_SHA="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"
echo "[rt-bench] git_sha=$GIT_SHA device=$DEVICE target=$TARGET iters=$ITERS period_ms=$PERIOD_MS rt_fifo=$RT_FIFO"

echo "[rt-bench] building standalone tools/rt-bench ($TARGET --release)..."
cargo build --manifest-path "$MANIFEST" --target "$TARGET" --release

if [[ ! -f "$LOCAL_BIN" ]]; then
    echo "error: built binary missing at $LOCAL_BIN" >&2
    exit 1
fi
BIN_MD5="$(md5sum "$LOCAL_BIN" | awk '{print $1}')"
echo "[rt-bench] binary=$LOCAL_BIN md5=$BIN_MD5"

echo "[rt-bench] pre-flight: checking armd process, torque OFF, /userdata space, and loadavg..."
PRE_INFO="$("$FLEET" --timeout 30 exec "$DEVICE" "
set -e
ARMD_PID=\$(pidof armd || true)
if [ -z \"\$ARMD_PID\" ]; then
    echo 'ERROR: armd is not running on device' >&2
    exit 1
fi
echo \"armd_pid_before=\$ARMD_PID\"
echo \"loadavg_before=\$(cat /proc/loadavg)\"
df -h /userdata | tail -n 1
STATE_JSON=\$(curl -fsS --max-time 3 '$ARMD_URL/api/v1/state' || true)
if [ -z \"\$STATE_JSON\" ]; then
    echo 'ERROR: failed to query armd state at $ARMD_URL/api/v1/state' >&2
    exit 1
fi
echo \"state_json=\$STATE_JSON\"
DIAG_JSON=\$(curl -fsS --max-time 3 '$ARMD_URL/api/v1/diagnostics/tick')
echo \"diag_json=\$DIAG_JSON\"
if pidof rebot-vision >/dev/null; then echo 'vision_running_before=true'; else echo 'vision_running_before=false'; fi
")"
echo "$PRE_INFO"

ARMD_PID_BEFORE="$(printf '%s\n' "$PRE_INFO" | sed -n 's/^armd_pid_before=//p' | head -n 1)"
STATE_JSON="$(printf '%s\n' "$PRE_INFO" | sed -n 's/^state_json=//p' | head -n 1)"

DIAG_BEFORE="$(printf '%s\n' "$PRE_INFO" | sed -n 's/^diag_json=//p' | head -n 1)"

python3 - "$STATE_JSON" "$DIAG_BEFORE" <<'PY'
import json
import sys

state = json.loads(sys.argv[1])
if "is_torqued" not in state and isinstance(state.get("arm"), dict):
    state = state["arm"]
if state.get("is_torqued") is not False:
    sys.exit("ERROR: device state must report an explicit boolean is_torqued=false")

diag = json.loads(sys.argv[2])
for key in ("skipped_releases", "releases_over_20ms", "releases_total"):
    if type(diag.get(key)) is not int or diag[key] < 0:
        sys.exit(f"ERROR: missing or invalid pre-flight RT counter {key}")
if not isinstance(diag.get("instance_id"), str) or not diag["instance_id"]:
    sys.exit("ERROR: RT diagnostics must identify the daemon instance")
print("[rt-bench] torque check passed (is_torqued=false)")
PY

echo "[rt-bench] pushing binary to $DEVICE:$REMOTE_BIN..."
"$FLEET" --timeout 60 push "$LOCAL_BIN" "$DEVICE:$REMOTE_BIN"
PUSHED=1

if [[ "$RT_FIFO" -eq 1 ]]; then
    echo "[rt-bench] WARNING: --rt-fifo enabled (chrt -f 79); use only with user present"
    RUN_CMD="chmod +x $REMOTE_BIN && chrt -f 79 $REMOTE_BIN --iters $ITERS --warmup $WARMUP --period-ms $PERIOD_MS"
    SCHED_DESC="SCHED_FIFO prio 79"
else
    RUN_CMD="chmod +x $REMOTE_BIN && nice -n 0 $REMOTE_BIN --iters $ITERS --warmup $WARMUP --period-ms $PERIOD_MS"
    SCHED_DESC="SCHED_OTHER nice 0"
fi

echo "[rt-bench] running on $DEVICE ($SCHED_DESC)..."
if [[ "$RT_FIFO" -eq 1 ]]; then
    "$FLEET" --sudo --timeout 600 exec "$DEVICE" "$RUN_CMD" | tee "$OUT_FILE"
else
    "$FLEET" --timeout 600 exec "$DEVICE" "$RUN_CMD" | tee "$OUT_FILE"
fi

echo "[rt-bench] post-flight: checking armd pid, loadavg, and tick diagnostics..."
POST_INFO="$("$FLEET" --timeout 30 exec "$DEVICE" "
echo \"armd_pid_after=\$(pidof armd || true)\"
echo \"loadavg_after=\$(cat /proc/loadavg)\"
set -e
DIAG_JSON=\$(curl -fsS --max-time 3 '$ARMD_URL/api/v1/diagnostics/tick')
echo \"diag_json=\$DIAG_JSON\"
if pidof rebot-vision >/dev/null; then echo 'vision_running_after=true'; else echo 'vision_running_after=false'; fi
")"
echo "$POST_INFO"

ARMD_PID_AFTER="$(printf '%s\n' "$POST_INFO" | sed -n 's/^armd_pid_after=//p' | head -n 1)"
if [[ "$ARMD_PID_BEFORE" != "$ARMD_PID_AFTER" ]]; then
    echo "error: armd PID changed during benchmark ($ARMD_PID_BEFORE -> $ARMD_PID_AFTER)" >&2
    exit 1
fi

DIAG_AFTER="$(printf '%s\n' "$POST_INFO" | sed -n 's/^diag_json=//p' | head -n 1)"

python3 - "$DIAG_BEFORE" "$DIAG_AFTER" <<'PY'
import json
import sys

before, after = (json.loads(raw) for raw in sys.argv[1:])
if after.get("instance_id") != before["instance_id"]:
    sys.exit("ERROR: RT diagnostics instance changed during the benchmark")
for key in ("skipped_releases", "releases_over_20ms", "releases_total"):
    if type(after.get(key)) is not int or after[key] < before[key]:
        sys.exit(f"ERROR: missing, invalid or reset post-flight RT counter {key}")
    print(f"[rt-bench] {key} {before[key]} -> {after[key]}")
if after["releases_total"] == before["releases_total"]:
    sys.exit("ERROR: RT diagnostics show no completed releases during the benchmark")
if any(after[key] > before[key] for key in ("skipped_releases", "releases_over_20ms")):
    sys.exit("ERROR: control deadline misses increased during the benchmark")
PY

echo "[rt-bench] evaluating gate criteria..."
python3 - "$OUT_FILE" "$STRICT_5MS" <<'PY'
import json, sys

path = sys.argv[1]
strict_5ms = sys.argv[2] == "1"

records = []
with open(path, "r", encoding="utf-8") as fh:
    for line in fh:
        line = line.strip()
        if not line.startswith("{"):
            continue
        records.append(json.loads(line))

if not records:
    print("FAIL: no JSON benchmark records captured", file=sys.stderr)
    sys.exit(1)

failures = []
overruns = []

print("\n=== rt-bench summary ===")
for r in records:
    allocs = r.get("allocs", 0)
    frees = r.get("frees", 0)
    if allocs != 0 or frees != 0:
        failures.append(f"{r['fixture']}/{r['case']}: non-zero RT allocs/frees ({allocs}, {frees})")
    if r.get("kind") == "unit":
        print(
            f"  UNIT {r['fixture']:18s} {r['case']:22s} "
            f"p50={r['p50_us']:7.1f}us p99={r['p99_us']:7.1f}us max={r['max_us']:7.1f}us "
            f"allocs=({allocs},{frees})"
        )
    else:
        ns = r.get("non_sweep") or {}
        c50 = r.get("components_p50_us") or {}
        c99 = r.get("components_p99_us") or {}
        wl = r.get("wake_late") or {}
        ns_p99 = float(ns.get("p99_us", 0.0))
        tot_p99 = float(r["p99_us"])
        release = r.get("production_release") or {}
        release_p99 = float(release.get("p99_us", 0.0))
        status = "PASS"
        if not release:
            status = "FAIL_MISSING_RELEASE"
            failures.append(f"{r['case']}: missing production release measurements")
        elif release_p99 > 5000.0:
            status = "FAIL_RELEASE"
            failures.append(f"{r['case']}: production release p99={release_p99:.1f}us > 5000.0us")
        elif ns_p99 > 5000.0:
            status = "FAIL_NON_SWEEP"
            failures.append(f"{r['case']}: non_sweep p99={ns_p99:.1f}us > 5000.0us")
        elif tot_p99 > 5000.0:
            if strict_5ms:
                status = "FAIL_5MS"
                failures.append(f"{r['case']}: total p99={tot_p99:.1f}us > 5000.0us (--strict-5ms)")
            else:
                status = "KNOWN_OVERRUN_V3_SWEEP"
                overruns.append(
                    f"{r['case']}: total p99={tot_p99:.1f}us > 5000.0us (non_sweep p99={ns_p99:.1f}us <= 5000.0us; sweep p99={c99.get('parity_sweep_us', 0.0):.1f}us)"
                )
        print(
            f"  COMP {r['case']:28s} [{status}] "
            f"tot p50={r['p50_us']:7.1f}us p99={tot_p99:7.1f}us | "
            f"release p99={release_p99:7.1f}us | non_sweep p99={ns_p99:7.1f}us | wake_p99={wl.get('p99_us', 0.0):6.1f}us | "
            f"p50(us): bridge={c50.get('bridge_us', 0):.1f} lead={c50.get('lead_cert_us', 0):.1f} "
            f"fb={c50.get('fallback_cert_us', 0):.1f} sweep={c50.get('parity_sweep_us', 0):.1f} "
            f"meas4={c50.get('point_evals_us', 0):.1f} detail={c50.get('detail_write_us', 0):.1f} | "
            f"cells={r['cert_cells_used']}/{r['cert_cells_cap']} "
            f"bisections={r['sweep_fks_used']}/{r['sweep_fks_cap']} + {r.get('fallback_reserve_fks', 0)} reserve"
        )

if overruns:
    print("\nKnown 1.6.2 V3 parity-sweep overruns (non-sweep <= 5.0 ms):")
    for o in overruns:
        print(f"  - {o}")

if failures:
    print("\nFAILURES:", file=sys.stderr)
    for f in failures:
        print(f"  - {f}", file=sys.stderr)
    sys.exit(1)

print("\nPASS: rt-bench device gate succeeded")
PY
