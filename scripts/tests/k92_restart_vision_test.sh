#!/bin/sh
# K92rebot-teleop restart-vision / lifecycle lock / credential scrub, against fakes in a temp root.
#   sh scripts/tests/k92_restart_vision_test.sh
# Needs start-stop-daemon and netstat (Linux). The fake rebot-vision is a copy of sleep, so
# /proc/<pid>/exe names it as on the device.
set -u
ROOT_DIR=$(cd "$(dirname "$0")/../.." && pwd)
K92_SRC="${K92_SRC:-$ROOT_DIR/kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop}"
T=$(mktemp -d)
FAIL=0
cleanup() {
    for p in $(cat "$T"/pids 2>/dev/null); do kill -KILL "$p" 2>/dev/null; done
    for d in /proc/[0-9]*; do
        exe=$(readlink "$d/exe" 2>/dev/null) || continue
        case "$exe" in "$T"/*) kill -KILL "${d#/proc/}" 2>/dev/null ;; esac
    done
    rm -rf "$T"
}
trap cleanup EXIT
check() { if eval "$2"; then echo "ok   $1"; else echo "FAIL $1"; FAIL=1; fi; }

for d in etc/init.d userdata/local/apps userdata/rebot-teleop usr/bin usr/local/bin usr/share/rebot-teleop var/run var/log; do
    mkdir -p "$T/$d"
done
sed -e "s#/etc/init.d/#$T/etc/init.d/#g" -e "s#/userdata/#$T/userdata/#g" -e "s#/usr/share/#$T/usr/share/#g" \
    -e "s#/usr/bin/#$T/usr/bin/#g" -e "s#/usr/local/bin/#$T/usr/local/bin/#g" -e "s#/var/run/#$T/var/run/#g" \
    -e "s#/var/log/#$T/var/log/#g" "$K92_SRC" > "$T/etc/init.d/K92rebot-teleop}"
chmod +x "$T/etc/init.d/K92rebot-teleop}"
cp "$(command -v sleep)" "$T/usr/bin/rebot-vision"
# Fake runner: starts rebot-vision (records its environment), forwards SIGTERM, exits after it.
# IGNORE_TERM=1 in the runner's environment file makes rebot-vision ignore SIGTERM.
cat > "$T/usr/share/rebot-teleop/rebot-vision-run" <<EOF
#!/bin/sh
env > "$T/vision.env.\$\$"
if [ -f "$T/ignore_term" ]; then (trap '' TERM; exec "$T/usr/bin/rebot-vision" 1000) & else "$T/usr/bin/rebot-vision" 1000 & fi
child=\$!
echo \$child >> "$T/pids"
trap 'kill -TERM \$child 2>/dev/null; exit 0' TERM
wait \$child
EOF
export VISION_STOP_TICKS=4 VISION_RESTART_SETTLE_S=0 LOCK_TRIES=2
K92="$T/etc/init.d/K92rebot-teleop}"
holders() {
    for d in /proc/[0-9]*; do
        [ "$(readlink "$d/exe" 2>/dev/null)" = "$T/usr/bin/rebot-vision" ] || continue
        grep -qs "^State:[[:space:]]*Z" "$d/status" || echo "${d#/proc/}"
    done
}

if ! command -v start-stop-daemon >/dev/null 2>&1; then echo "skip: no start-stop-daemon"; exit 0; fi
for port in 8001 8090; do
    if netstat -ltn 2>/dev/null | grep -q "[:.]$port "; then echo "skip: port $port in use on this host"; exit 0; fi
done

"$K92" start-vision >/dev/null 2>&1
sleep 0.5
OLD=$(holders)
check "start-vision starts one camera holder" '[ "$(echo "$OLD" | wc -w)" -eq 1 ]'

ARMD_OPERATOR_PIN=4321 REBOT_OPERATOR_TOKEN=tok "$K92" restart-vision > "$T/restart.out" 2>&1
RC=$?
sleep 0.5
NEW=$(holders)
check "restart-vision exits 0" '[ "$RC" -eq 0 ]'
check "the old holder exited before the new one started" '[ -n "$NEW" ] && [ "$NEW" != "$OLD" ] && ! echo "$NEW" | grep -qw "$OLD"'
LAST_ENV=$(ls -t "$T"/vision.env.* | head -n 1)
check "no operator PIN or token reaches rebot-vision" '! grep -q "OPERATOR" "$LAST_ENV"'

# a holder that does not exit: restart-vision fails and starts nothing new
touch "$T/ignore_term"
"$K92" restart-vision >/dev/null 2>&1   # the new holder ignores SIGTERM from here on
sleep 0.5
STUCK=$(holders)
"$K92" restart-vision > "$T/stuck.out" 2>&1
RC=$?
check "restart-vision exits 1 when the old holder does not exit" '[ "$RC" -eq 1 ]'
check "no second holder is started next to it" '[ "$(holders)" = "$STUCK" ]'
check "the failure names the holder" 'grep -q "did not exit" "$T/stuck.out"'
rm -f "$T/ignore_term"
for p in $STUCK; do kill -KILL "$p" 2>/dev/null; done
sleep 0.3

# lifecycle lock: start/stop/restart-vision wait for a live lock holder (LOCK_TRIES=2: ~1 s)
sleep 30 & LOCKER=$!
echo $LOCKER >> "$T/pids"
mkdir "$T/var/run/rebot-teleop.lock" && echo $LOCKER > "$T/var/run/rebot-teleop.lock/pid"
for cmd in restart-vision start-vision stop-vision; do
    "$K92" $cmd > "$T/lock.out" 2>&1
    RC=$?
    check "$cmd refuses while another lifecycle command holds the lock" '[ "$RC" -eq 1 ] && grep -q "still running" "$T/lock.out"'
done
kill $LOCKER 2>/dev/null
rm -rf "$T/var/run/rebot-teleop.lock"
"$K92" stop-vision >/dev/null 2>&1
check "stop-vision stops the camera holder" '[ -z "$(holders)" ]'

[ "$FAIL" -eq 0 ] && echo "k92_restart_vision_test: all passed"
exit "$FAIL"
