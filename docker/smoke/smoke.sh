#!/usr/bin/env bash
# Smoke tier of the Ouster driver image (TESTING.md). Needs Docker, python3 and sudo (loopback
# addresses and the fake sensor's HTTP port 80). Usage: docker/smoke/smoke.sh IMAGE [OLD_IMAGE]
#
#   1. Image facts: entrypoint, command and user are what the fleets run today; only the os_pcap
#      component links libpcap and libtins (BUILD_PCAP=ON leaves the live driver as it was).
#   2. Legacy mode: the fleet environments of tests/legacy/cases never reach the contract; the
#      image's own command (ros2 launch ... driver.launch.py sensor_hostname:=192.168.1.201)
#      publishes /ouster/points from the fake sensor's recorded packets, pixel for pixel and with
#      each point's time t; what the vendor's defaults write to the sensor is listed and checked.
#      With OLD_IMAGE (the released ouster-ros-driver:v1.0.0) the same run is compared with it.
#   3. Contract checks and refusals: stdout/stderr byte-identical to tests/regression/golden.
#   4. Contract runs as the product does it (uid 97000, read-only root, tmpfs /tmp, cap-drop ALL,
#      no-new-privileges, host network and IPC) against the fake sensor: PointCloud2 on the
#      contract's topic and frame, stamps, organized size, every pixel, the sensor configured
#      with the contract's ports, time mode and destination and nothing else changed on it; clean
#      stop on SIGTERM (exit 0). During run 4a another program sends 504-byte datagrams to
#      127.0.0.1:7502 and 7503 (as Fast DDS discovery does on a product unit): none is read. The fake sensor reports firmware 2.5.3 (the SDK's pre-3.1 HTTP
#      API), 3.1.0 (the staged-configuration API) or 3.2.0 (scans with the WINDOW field), and
#      2.3.0 for the firmware floor (5).
#   6. sensor-tool (docs/sensor-tool.md) is in the image and runs with the host's own container
#      options: a usage error is its one JSON object, and it reads the fake sensor (firmware
#      2.5.3) over HTTP without writing to it. No real sensor is contacted.
#   7. Recording playback (RECORDING_FILE; docs/METROLLA_DRIVER_CONTRACT.md): the container has no
#      network (--network none; the cloud check joins its network namespace, which has only lo):
#      a 10-frame recording made from the SDK's frame, looped, gives PointCloud2 on the contract's
#      topic and frame past the end of the file, every pixel and point time, IMU, with host-clock
#      stamps that keep increasing across the loop (RECORDING_STAMPS=now) or the recorded time
#      (recorded); the SDK's one-frame recording as it is keeps running (its clouds, at most
#      one since the SDK drops the repeated frame id, are counted for the record only); RECORDING_LOOP=0 ends
#      with exit 0 after one pass; a pcapng file and a missing RECORDING_METADATA are refused
#      (exit 1); docker stop ends playback with exit 0. 7f: an old sensor's capture (LEGACY profile,
#      IP-fragmented, metadata without ports): the ports are inferred, the derived metadata is
#      used, the mounted file is unchanged, and the clouds are exact.
set -euo pipefail

IMAGE=${1:?usage: smoke.sh IMAGE [OLD_IMAGE]}
OLD_IMAGE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SENSOR_IP=192.168.1.201
HOST_ALIAS=192.168.1.100
WORK=$(mktemp -d)
NAME=ouster-smoke-$$
FAKE=
FAILED=0
RECORDING=/repo/docker/smoke/recording/OS-2-128-U1_v2.3.0_1024x10
# Firmware the fake sensor reports to this image's SDK (0.16 refuses firmware before 2.4.0).
FW_OLD_API=2.5.3
FW_NEW_API=3.1.0
FW_WINDOW=3.2.0  # the first firmware whose scans carry the WINDOW field
LEGACY_CMD='["ros2","launch","ouster_ros","driver.launch.py","sensor_hostname:=192.168.1.201","viz:=false"]'

fail() { echo "SMOKE FAIL: $*" >&2; FAILED=1; }
ok() { echo "ok: $*"; }
# expect MESSAGE COMMAND...: ok when the command succeeds, a failure otherwise.
expect() { local msg=$1; shift; if "$@"; then ok "$msg"; else fail "$msg"; fi; }
stop_fake() {
    if [[ -n "$FAKE" ]]; then
        sudo kill -TERM "$FAKE" 2>/dev/null || true
        wait "$FAKE" 2>/dev/null || true
        FAKE=
    fi
}
cleanup() {
    stop_fake
    if [[ -n "${FOREIGN:-}" ]]; then kill "$FOREIGN" 2>/dev/null || true; fi
    docker rm -f "$NAME" "$NAME-count" "$NAME-net" >/dev/null 2>&1 || true
    sudo ip addr del "$SENSOR_IP/32" dev lo >/dev/null 2>&1 || true
    sudo ip addr del "$HOST_ALIAS/32" dev lo >/dev/null 2>&1 || true
    rm -rf "$WORK"
}
trap cleanup EXIT

# Read KEY=VALUE lines of a case file into docker -e arguments (skips comments and "argv:").
env_args() {
    local line
    ENV_ARGS=()
    while IFS= read -r line; do
        [[ -z "$line" || "$line" == \#* || "$line" == argv:* ]] && continue
        ENV_ARGS+=(-e "$line")
    done < "$1"
}

start_fake() {  # LABEL [FIRMWARE]: empty firmware = the recording's own (2.3.0)
    # shellcheck disable=SC2024  # the log is the runner's file, written by the shell
    sudo python3 "$HERE/fake_sensor.py" --sensor-ip "$SENSOR_IP" --seconds 120 \
        --firmware "${2:-}" --summary "$WORK/$1.fake.json" > "$WORK/$1.fake.log" 2>&1 &
    FAKE=$!
    for _ in $(seq 50); do
        curl -sf "http://$SENSOR_IP/api/v1/system/firmware" > /dev/null && return 0
        sleep 0.2
    done
    fail "fake sensor did not start"; cat "$WORK/$1.fake.log"
}

# check_cloud LABEL TOPIC FRAME [extra check_cloud.py args...]: run the cloud check in the image.
check_cloud() {
    local label=$1 topic=$2 frame=$3; shift 3
    set +e
    # CHECK_USER: the checker runs as the driver's uid. Fast DDS's shared-memory transport (host
    # IPC) only delivers between processes that can open each other's segments.
    docker run --rm --network host --ipc host -e ROS_LOCALHOST_ONLY=1 ${CHECK_USER:+--user "$CHECK_USER"} \
        --tmpfs /tmp -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log \
        -v "$REPO:/repo:ro" --entrypoint bash "$IMAGE" -c \
        'source /opt/ros/jazzy/setup.bash && python3 /repo/docker/smoke/check_cloud.py "$@"' \
        check "$topic" "$frame" --recording "$RECORDING" "$@" > "$WORK/$label.check.json"
    local code=$?
    set -e
    cat "$WORK/$label.check.json"
    return $code
}

diagnose() {  # NODE: lifecycle state and topics, as the driver's uid (after a failed check)
    docker run --rm --network host --ipc host -e ROS_LOCALHOST_ONLY=1 --user 97000:97000 \
        --tmpfs /tmp -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log --entrypoint bash "$IMAGE" -c \
        'source /opt/ros/jazzy/setup.bash && echo "lifecycle $1: $(ros2 lifecycle get "$1" 2>&1)"; ros2 topic list -t 2>&1 | head -20' \
        diag "$1" || true
}

# sensor_writes LABEL [--exact] ALLOWED...: what the driver changed on the fake sensor (its
# configuration before and after); fails when a setting outside ALLOWED changed (with --exact:
# unless exactly ALLOWED changed), nothing was configured or something was persisted.
sensor_writes() {
    python3 - "$WORK/$1.fake.json" "$@" <<'PY'
import json, sys
s = json.load(open(sys.argv[1])); label, rest = sys.argv[2], sys.argv[3:]
exact = rest[:1] == ["--exact"]
allowed = set(rest[1:] if exact else rest)
before, after = s["initial"], s["active"]
changed = {k: [before.get(k), after.get(k)] for k in sorted(set(before) | set(after))
           if before.get(k) != after.get(k)}
print(f"{label}: firmware {s['firmware']}, sensor settings changed by the driver: "
      f"{json.dumps(changed, sort_keys=True)}, reinitialized {s['reinits']}x, persisted {s['persisted']}x")
fits = set(changed) == allowed if exact else set(changed) <= allowed
sys.exit(0 if s["reinits"] and fits and not s["persisted"] else 1)
PY
}

stop_and_expect_zero() {  # LABEL
    docker stop -t 15 "$NAME" > /dev/null
    local code
    code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
    docker logs "$NAME" > "$WORK/$1.driver.log" 2>&1 || true
    expect "$1: stopped by SIGTERM with exit 0 (exit $code)" test "$code" = 0
    docker rm -f "$NAME" > /dev/null 2>&1 || true
}

sudo ip addr add "$SENSOR_IP/32" dev lo
sudo ip addr add "$HOST_ALIAS/32" dev lo

# ---------------------------------------------------------------------------------------------
echo "== 1. image facts"
facts=$(docker image inspect "$IMAGE" --format '{{json .Config.Entrypoint}} {{json .Config.Cmd}} user={{.Config.User}} workdir={{.Config.WorkingDir}}')
echo "$facts"
[[ "$facts" == "[\"/entrypoint.sh\"] $LEGACY_CMD user= workdir=/opt/ros2_ws" ]] \
    || fail "entrypoint, command, user or working directory changed: $facts"
docker image inspect "$IMAGE" --format '{{range .Config.Env}}{{println .}}{{end}}' | grep -qx 'ROS2_WS=/opt/ros2_ws' \
    || fail "ROS2_WS is not /opt/ros2_ws"

# BUILD_PCAP=ON adds the pcap reader to the os_pcap component only (docs/VENDOR_DIFF.md): the
# libraries each one needs directly (readelf NEEDED, not ldd's transitive list).
links=$(docker run --rm --entrypoint bash "$IMAGE" -c 'cd /opt/ros2_ws/install/ouster_ros/lib && for f in libouster_ros_library.so libos_driver_component.so libos_pcap_component.so; do echo "$f: $(readelf -d "$f" | grep NEEDED | grep -oE "lib(pcap|tins)[^]]*" | sort -u | tr "\n" " ")"; done')
echo "$links"
expect "the live driver's libraries do not link libpcap or libtins" \
    test -z "$(echo "$links" | grep -E '^lib(ouster_ros_library|os_driver_component)\.so: .*lib(pcap|tins)')"
expect "the os_pcap component links libpcap and libtins" \
    grep -qE '^libos_pcap_component\.so: .*libpcap.*libtins|^libos_pcap_component\.so: .*libtins.*libpcap' <<< "$links"

# ---------------------------------------------------------------------------------------------
echo "== 2. legacy mode"
for case in "$REPO"/tests/legacy/cases/*.env; do
    stem=$(basename "$case" .env)
    env_args "$case"
    set +e
    # A command the contract would refuse: in legacy mode the v1.0.0 entrypoint runs it.
    docker run --rm "${ENV_ARGS[@]}" "$IMAGE" bash -c 'echo "legacy: $ROS_DISTRO $AMENT_PREFIX_PATH"' \
        > "$WORK/$stem.out" 2> "$WORK/$stem.err"
    code=$?
    set -e
    if [[ $code == 0 && ! -s "$WORK/$stem.err" ]] && grep -q "^legacy: jazzy .*/opt/ros2_ws/install/ouster_ros" "$WORK/$stem.out"; then
        ok "legacy $stem: the v1.0.0 entrypoint ran the command with ROS and the workspace sourced"
    else
        fail "legacy $stem: exit $code, stdout $(cat "$WORK/$stem.out"), stderr $(cat "$WORK/$stem.err")"
    fi
done

legacy_run() {  # LABEL IMAGE FIRMWARE [check_cloud args]: the fleet compose (no command: the image's CMD)
    local label=$1 image=$2 firmware=$3; shift 3
    start_fake "$label" "$firmware"
    env_args "$REPO/tests/legacy/cases/fleet-compose-default-cmd.env"
    docker run -d --name "$NAME" --network host --ipc host "${ENV_ARGS[@]}" "$image" > /dev/null
    if check_cloud "$label" /ouster/points os_lidar --clouds 5 --timeout 90 "$@"; then
        ok "$label: /ouster/points in frame os_lidar from the recorded packets, every pixel ($*)"
    else
        fail "$label: cloud check failed"
        docker logs "$NAME" 2>&1 | grep -v -E 'fake-sensor' | tail -n 40 || true
    fi
    docker stop -t 15 "$NAME" > /dev/null || true
    docker logs "$NAME" > "$WORK/$label.driver.log" 2>&1 || true
    docker rm -f "$NAME" > /dev/null 2>&1 || true
    stop_fake
    grep -v -E 'fake-sensor: (GET|POST)' "$WORK/$label.fake.log" || true
}
legacy_run legacy "$IMAGE" "$FW_OLD_API" --check-t --imu-topic /ouster/imu --imu-frame os_imu
# The vendor's parameter file (0.15) writes its time-sync defaults to the sensor at every start;
# on a sensor with the factory settings (the fake sensor's) that changes sync_pulse_out_polarity
# (ACTIVE_HIGH -> ACTIVE_LOW). docs/VENDOR_DIFF.md.
expect "legacy: the driver changed only the destination, the ports and sync_pulse_out_polarity on the sensor" \
    sensor_writes legacy --exact udp_dest udp_port_lidar udp_port_imu sync_pulse_out_polarity
grep -E "Will use automatic UDP destination|lidar port set to zero" "$WORK/legacy.driver.log" | head -3 || true
if [[ -n "$OLD_IMAGE" ]]; then
    IMAGE_UNDER_TEST=$IMAGE
    # The released image's SDK (0.11.1) is given the recording's own firmware, 2.3.0.
    legacy_run legacy-old "$OLD_IMAGE" ""
    if python3 - "$WORK/legacy.check.json" "$WORK/legacy-old.check.json" <<'PY'
import json, sys
new, old = (json.load(open(p)) for p in sys.argv[1:3])
# The per-point time t is expected to differ (docs/VENDOR_DIFF.md): compared separately. The
# first clouds may be either driver's start-up scans (check_cloud.py), so the first complete
# cloud's pixel report is the one compared.
T = ("t_measured_column", "t_output_column")
print("t (new, old):", [new.get("pixels", {}).get(k) for k in T], [old.get("pixels", {}).get(k) for k in T])
strip = lambda r: {k: v for k, v in r.items()
                   if k not in ("cloud_list", "pixels", "imu", "start_up_clouds", "later_clouds")} | {
    "pixels": {k: v for k, v in r.get("pixels", {}).items() if k not in T}} | {"shape": [
    {k: c[k] for k in ("frame_id", "width", "height", "fields")} for c in r["cloud_list"]]}
a, b = strip(new), strip(old)
print(json.dumps({"new": a, "old": b}, indent=1)[:3000])
sys.exit(0 if a == b else 1)
PY
    then ok "legacy: same clouds as $OLD_IMAGE"; else fail "legacy: clouds differ from $OLD_IMAGE"; fi
    IMAGE=$IMAGE_UNDER_TEST
fi

# ---------------------------------------------------------------------------------------------
echo "== 3. contract: check and refusals in the image equal the host-side goldens"
for case in "$REPO"/tests/regression/cases/*.env; do
    stem=$(basename "$case" .env)
    env_args "$case"
    set +e
    docker run --rm -v "$REPO/tests/regression/recordings:/var/lib/metrolla/recordings:ro" \
        "${ENV_ARGS[@]}" "$IMAGE" check > "$WORK/$stem.out" 2> "$WORK/$stem.err"
    code=$?
    set -e
    {
        printf 'exit %s\n--- stdout\n' "$code"
        cat "$WORK/$stem.out"
        printf -- '--- stderr\n'
        cat "$WORK/$stem.err"
    } > "$WORK/$stem.golden"
    if diff -u "$REPO/tests/regression/golden/$stem.golden" "$WORK/$stem.golden"; then
        ok "contract $stem (exit $code)"
    else
        fail "contract $stem differs from its golden (diff above)"
    fi
done

set +e
docker run --rm -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" bash -l \
    > /dev/null 2> "$WORK/cmd.err"
code=$?
set -e
expect "unknown command refused (exit $code)" grep -q "unknown command" "$WORK/cmd.err"
expect "unknown command exits 1" test "$code" = 1

set +e
docker run --rm -e METROLLA_DRIVER_CONTRACT=yes -e LIDAR_MODEL=os2-128 -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" \
    > /dev/null 2> "$WORK/switch.err"
code=$?
set -e
expect "METROLLA_DRIVER_CONTRACT=yes refused with exit 1 (exit $code)" test "$code" = 1
expect "METROLLA_DRIVER_CONTRACT=yes refusal names the switch" grep -q "METROLLA_DRIVER_CONTRACT='yes' is not a contract version" "$WORK/switch.err"

set +e
docker run --rm --read-only --user 97000:97000 -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 \
    -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" > /dev/null 2> "$WORK/ro.err"
code=$?
set -e
expect "read-only root without a writable /tmp refused: $(cat "$WORK/ro.err")" grep -q "cannot write" "$WORK/ro.err"
expect "read-only root without a writable /tmp exits 1" test "$code" = 1

# ---------------------------------------------------------------------------------------------
RESTRICT=(--network host --ipc host --user 97000:97000 --read-only --tmpfs /tmp
          --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1)

echo "== 4a. contract run: defaults (TIME_MODE host, automatic destination), SENSOR_ID east"
CONTRACT_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=ouster-os2-128 -e "SENSOR_IP=$SENSOR_IP"
              -e SENSOR_ID=east)
start_fake contract "$FW_NEW_API"
# Another program's datagrams on the data ports for the whole run, the sensor's start included: on
# a product unit Fast DDS discovery sends 504-byte datagrams to 127.0.0.1:7502 (participant 46 of
# domain 0). The node must read none of them (metrolla_sensor_packets_only, docs/VENDOR_DIFF.md).
udp_in_errors() { awk '/^Udp: [0-9]/ {print $4}' /proc/net/snmp; }
ERRORS_BEFORE=$(udp_in_errors)
python3 - > "$WORK/foreign.count" <<'PY' &
import signal, socket, sys, time
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", 0))
sent = 0
try:
    while True:
        for port in (7502, 7503):
            sock.sendto(bytes(504), ("127.0.0.1", port))
            sent += 1
        time.sleep(0.02)
finally:
    print(sent)
PY
FOREIGN=$!
docker run -d --name "$NAME" "${RESTRICT[@]}" "${CONTRACT_ENV[@]}" "$IMAGE" > /dev/null
sleep 3
if [[ "$(docker inspect -f '{{.State.Running}}' "$NAME")" != true ]]; then
    fail "driver not running (exit $(docker inspect -f '{{.State.ExitCode}}' "$NAME"))"
    docker logs "$NAME" 2>&1 | tail -n 60
    echo "SMOKE FAILED"
    exit 1
fi
uid=$(docker exec "$NAME" sh -c 'stat -c %u /proc/1')
expect "driver runs as uid $uid (97000)" test "$uid" = 97000
comm=$(docker exec "$NAME" cat /proc/1/comm)
expect "PID 1 is the driver node ($comm)" test "$comm" = os_driver
docker run --rm "${CONTRACT_ENV[@]}" "$IMAGE" check | sed '$d' > "$WORK/expected.yaml"
docker exec "$NAME" cat /tmp/ouster/driver_params.yaml > "$WORK/actual.yaml"
expect "/tmp/ouster/driver_params.yaml in the container equals check's render" \
    diff -u "$WORK/expected.yaml" "$WORK/actual.yaml"
if CHECK_USER=97000:97000 check_cloud contract /east/points east_os_lidar --clouds 5 --timeout 90 --check-t \
        --imu-topic /east/imu --imu-frame east_os_imu; then
    ok "contract: /east/points in frame east_os_lidar, host-time stamps, every pixel and point time; /east/imu in east_os_imu, every value"
else
    fail "contract: cloud check failed"; diagnose /east/os_driver
fi
expect "contract: metadata written to /tmp/ouster/metadata.json" \
    docker exec "$NAME" test -s /tmp/ouster/metadata.json
stop_and_expect_zero contract
kill "$FOREIGN" 2>/dev/null || true
wait "$FOREIGN" 2>/dev/null || true
FOREIGN_SENT=$(cat "$WORK/foreign.count" 2>/dev/null || true)
FOREIGN_DROPPED=$(( $(udp_in_errors) - ERRORS_BEFORE ))
expect "contract: ${FOREIGN_SENT:-0} foreign datagrams were sent to 127.0.0.1:7502 and 7503 during the run" \
    test "${FOREIGN_SENT:-0}" -ge 200
expect "contract: the kernel dropped them at the data sockets (Udp InErrors +$FOREIGN_DROPPED)" \
    test "$FOREIGN_DROPPED" -ge $(( ${FOREIGN_SENT:-0} / 2 ))
expect "contract: the node says it reads the sensor's datagrams only" \
    grep -q "reading datagrams from $SENSOR_IP only" "$WORK/contract.driver.log"
if grep -E "Unexpected udp packet length|maximum number of allowed errors" "$WORK/contract.driver.log" | head -n 5 | grep .; then
    fail "contract: the node read another program's datagrams (above)"
else
    ok "contract: no foreign datagram was read, and the sensor was not reconfigured over read errors"
fi
stop_fake
grep -v -E 'fake-sensor: (GET|POST)' "$WORK/contract.fake.log" || true
if python3 - "$WORK/contract.fake.json" "$SENSOR_IP" <<'PY'
import json, sys
s = json.load(open(sys.argv[1])); a = s["active"]
print(json.dumps({k: a[k] for k in ("udp_dest", "udp_port_lidar", "udp_port_imu", "timestamp_mode", "operating_mode")}, sort_keys=True), "persisted", s["persisted"], "sent", s["sent"])
sys.exit(0 if (a["udp_port_lidar"], a["udp_port_imu"], a["udp_dest"], a["timestamp_mode"], s["persisted"]) == (7502, 7503, sys.argv[2], "TIME_FROM_INTERNAL_OSC", 0) else 1)
PY
then ok "contract: sensor configured with ports 7502/7503, automatic destination, its own time mode kept, nothing persisted"; else fail "contract: sensor configuration (above)"; fi
expect "contract: nothing but the destination and ports changed on the sensor (time-sync wiring kept)" \
    sensor_writes contract udp_dest udp_port_lidar udp_port_imu

echo "== 4b. contract run: TIME_MODE ptp, HOST_IP, DATA_PORT 7600, absolute POINTCLOUD_TOPIC, FRAME_ID"
CONTRACT_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=OS-2-128 -e "SENSOR_IP=$SENSOR_IP"
              -e "HOST_IP=$HOST_ALIAS/24" -e DATA_PORT=7600 -e TIME_MODE=ptp -e DEVICE_PORT=80
              -e POINTCLOUD_TOPIC=/lidar/ouster_points -e FRAME_ID=ouster_top -e PUBLISH_SCAN=false
              -e DUAL_LIDAR=false)
start_fake contract-ptp "$FW_WINDOW"
docker run -d --name "$NAME" "${RESTRICT[@]}" "${CONTRACT_ENV[@]}" "$IMAGE" > /dev/null
# The fake sensor stamps packets with UTC; with TIME_FROM_PTP_1588 the driver subtracts the
# 37 s TAI-UTC offset (ptp_utc_tai_offset), so stamps are about 37 s behind the clock here.
if CHECK_USER=97000:97000 check_cloud contract-ptp /lidar/ouster_points ouster_top --clouds 5 --timeout 90 --stamp-window 40 --check-t \
        --imu-topic /ouster/imu --imu-frame os_imu; then
    ok "contract ptp: /lidar/ouster_points in frame ouster_top, every pixel and point time; /ouster/imu"
else
    fail "contract ptp: cloud check failed"; diagnose /ouster/os_driver
fi
if python3 - "$WORK/contract-ptp.check.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
d = [c["stamp_minus_receive_s"] for c in r["cloud_list"]]
print("stamp - receive:", d)
sys.exit(0 if d and all(-38.5 < x < -36.5 for x in d) else 1)
PY
then ok "contract ptp: stamps are the packets' time minus 37 s"; else fail "contract ptp: stamps not 37 s behind"; fi
stop_and_expect_zero contract-ptp
stop_fake
if python3 - "$WORK/contract-ptp.fake.json" "$HOST_ALIAS" <<'PY'
import json, sys
s = json.load(open(sys.argv[1])); a = s["active"]
print(json.dumps({k: a[k] for k in ("udp_dest", "udp_port_lidar", "udp_port_imu", "timestamp_mode")}, sort_keys=True), "persisted", s["persisted"])
sys.exit(0 if (a["udp_port_lidar"], a["udp_port_imu"], a["udp_dest"], a["timestamp_mode"], s["persisted"]) == (7600, 7601, sys.argv[2], "TIME_FROM_PTP_1588", 0) else 1)
PY
then ok "contract ptp: sensor set to TIME_FROM_PTP_1588, destination HOST_IP, ports 7600/7601"; else fail "contract ptp: sensor configuration (above)"; fi
expect "contract ptp: nothing but the destination, ports and time mode changed on the sensor" \
    sensor_writes contract-ptp udp_dest udp_port_lidar udp_port_imu timestamp_mode

echo "== 4c. contract: SIGTERM while packets arrive, five times (past bug: exit 139)"
start_fake stops "$FW_OLD_API"
for i in 1 2 3 4 5; do
    docker run -d --name "$NAME" "${RESTRICT[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 \
        -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" > /dev/null
    sleep $((3 + i))
    stop_and_expect_zero "stop-$i"
done
stop_fake

echo "== 5. firmware floor: the SDK (0.16) refuses a sensor on firmware 2.3.0"
start_fake fw-2.3 ""
docker run -d --name "$NAME" "${RESTRICT[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 \
    -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" > /dev/null
sleep 15
running=$(docker inspect -f '{{.State.Running}}' "$NAME")
docker stop -t 15 "$NAME" > /dev/null || true
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
docker logs "$NAME" > "$WORK/fw-2.3.driver.log" 2>&1 || true
docker rm -f "$NAME" > /dev/null 2>&1 || true
stop_fake
grep -m 3 -E "FW 2.4|Attempting to communicate" "$WORK/fw-2.3.driver.log" || true
echo "fw-2.3: driver was running after 15 s: $running; exit code after docker stop: $code"
expect "fw-2.3: the driver says the sensor needs firmware 2.4 or later" \
    grep -q "Please upgrade your sensor to FW 2.4 or later" "$WORK/fw-2.3.driver.log"
expect "fw-2.3: the sensor was not configured and sent nothing" python3 -c '
import json, sys; s = json.load(open(sys.argv[1])); print("reinits", s["reinits"], "sent", s["sent"])
sys.exit(0 if s["reinits"] == 0 and s["sent"]["lidar"] == 0 else 1)' "$WORK/fw-2.3.fake.json"

echo "== 6. sensor-tool is in the image and answers as the host runs it"
# The host's own options (metrolla-edge, sensor.program).
TOOL=(docker run --rm --network host --read-only --cap-drop ALL --security-opt no-new-privileges:true
      --user 65534:65534 --pids-limit 64 --memory 256m --tmpfs /tmp:size=8m --entrypoint sensor-tool "$IMAGE")
tool_out=$("${TOOL[@]}" probe) && tool_code=0 || tool_code=$?
expect "sensor-tool exits 1 for a usage error (exit $tool_code)" test "$tool_code" = 1
expect "sensor-tool prints one JSON object of interface 1: $tool_out" python3 -c '
import json, sys
answer = json.loads(sys.argv[1])
assert (answer["sensor_tool"], answer["vendor"], answer["command"], answer["outcome"], answer["exit_code"]) == (1, "ouster", "probe", "refused", 1)
' "$tool_out"
# Firmware 2.5.3: the tool reads the configuration with the pre-3.1 sensor/cmd API only.
start_fake tool "$FW_OLD_API"
tool_out=$("${TOOL[@]}" get-net --ip "$SENSOR_IP") && tool_code=0 || tool_code=$?
expect "sensor-tool get-net reads the fake sensor without --driver-stopped (exit $tool_code)" test "$tool_code" = 0
expect "sensor-tool get-net reports the fake sensor: $tool_out" python3 -c '
import json, sys
answer = json.loads(sys.argv[1])
assert (answer["outcome"], answer["identity"]["model"], answer["after"]["net"]["ip"]) == ("reported", "OS-2-128", sys.argv[2])
assert answer["after"]["dest"]["data_port"] == 7502 and answer["sessions"]["max_concurrent"] == 1
# A-77: the scan mode as the fake sensor says it (the recording, OS-2-128-U1_v2.3.0_1024x10); metrolla-edge reads it.
assert answer["after"]["scan"] == {"lidar_mode": "1024x10"}, answer["after"].get("scan")
' "$tool_out" "$SENSOR_IP"
tool_out=$("${TOOL[@]}" set-dest --ip "$SENSOR_IP" --dest-ip "$HOST_ALIAS" --data-port 7600) && tool_code=0 || tool_code=$?
expect "sensor-tool refuses a write without --driver-stopped (exit $tool_code)" test "$tool_code" = 1
stop_fake
expect "sensor-tool sent the fake sensor no write" python3 -c '
import json, sys
s = json.load(open(sys.argv[1]))
assert s["reinits"] == 0 and s["persisted"] == 0 and not [r for r in s["requests"] if "set_config_param" in r or r.startswith(("PUT", "POST"))], s["requests"]
' "$WORK/tool.fake.json"

# ---------------------------------------------------------------------------------------------
echo "== 7. recording playback: no network, no sensor"
RECDIR="$WORK/recordings"
mkdir -p "$RECDIR"
cp "$REPO/docker/smoke/recording/OS-2-128-U1_v2.3.0_1024x10.pcap" "$RECDIR/sdk-frame.pcap"
cp "$REPO/docker/smoke/recording/OS-2-128-U1_v2.3.0_1024x10.json" "$RECDIR/sdk-frame.json"
cp "$REPO/tests/regression/recordings/sdk-frame.pcapng" "$RECDIR/sdk-frame.pcapng"
LOOP_FRAMES=10
python3 - "$HERE" "$RECDIR/loop10.pcap" "$LOOP_FRAMES" "$WORK/rates.json" <<'PY'
import json
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
import ouster_packets as op
rec = op.load()
loop = op.looping_recording(rec, int(sys.argv[3]))
op.write_pcap(Path(sys.argv[2]), loop)
# 7g: the same file starting mid-frame (its first frame 46 of 64 packets), as a real capture does.
partial = op.without_first_lidar_packets(loop, 18)
op.write_pcap(Path(sys.argv[2]).with_name("loop10-partial-first.pcap"), partial)
Path(sys.argv[4]).write_text(json.dumps({
    "lidar_per_s": op.pass_rate(loop, op.LIDAR_PORT),
    "frames_per_s": int(sys.argv[3]) / ((loop[-1][0] - loop[0][0]) / 1e9),
    "partial_frames_per_s": int(sys.argv[3]) / ((partial[-1][0] - partial[0][0]) / 1e9),
    "partial_complete_frames_per_s": (int(sys.argv[3]) - 1) / ((partial[-1][0] - partial[0][0]) / 1e9)}))
print("replay rates at real time:", Path(sys.argv[4]).read_text())
print(f"{sys.argv[2]}: {sys.argv[3]} frames of the SDK's recording, frame ids 1-{sys.argv[3]}; "
      f"recorded time from {op.recorded_start_s(rec):.3f} s")
# An old sensor's capture (7f): LEGACY lidar profile, IP-fragmented at MTU 1500, lidar to 49916,
# IMU to 58290, other traffic, legacy metadata with neither ports nor profile keys.
records = op.legacy_fragmented_recording(rec, int(sys.argv[3]))
op.write_pcap(Path(sys.argv[2]).with_name("legacy10.pcap"), records)
Path(sys.argv[2]).with_name("legacy-no-ports.json").write_text(
    json.dumps(op.sample_like_metadata(rec), indent=2) + "\n")
print(f"legacy10.pcap: the same frames as LEGACY packets in {len(records)} records (IP fragments)")
PY
chmod 0755 "$RECDIR"
chmod 0644 "$RECDIR"/*
RECORDED_FROM=$(python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); import ouster_packets as op; print(op.recorded_start_s(op.load()))' "$HERE")
R=/var/lib/metrolla/recordings
REC_RESTRICT=(--ipc host --user 97000:97000 --read-only --tmpfs /tmp --cap-drop ALL
              --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -v "$RECDIR:$R:ro")
REC_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 -e SENSOR_ID=replay
         -e RECORDING_FORMAT=pcap -e "RECORDING_METADATA=$R/sdk-frame.json")
# The cloud check inside a container sharing NET's network namespace (lo only).
REC_CHECK=(--ipc host --user 97000:97000 -e ROS_LOCALHOST_ONLY=1 --tmpfs /tmp -e ROS_HOME=/tmp/ros
           -e ROS_LOG_DIR=/tmp/ros/log -v "$REPO:/repo:ro" --entrypoint bash)
CHECK_CMD='source /opt/ros/jazzy/setup.bash && python3 /repo/docker/smoke/check_cloud.py "$@"'
rec_check() {  # LABEL NETWORK check_cloud args...
    local label=$1 net=$2; shift 2
    set +e
    docker run --rm --network "$net" "${REC_CHECK[@]}" "$IMAGE" -c "$CHECK_CMD" check "$@" \
        --recording "$RECORDING" > "$WORK/$label.check.json"
    local code=$?
    set -e
    cat "$WORK/$label.check.json"
    return $code
}

RATE_ENV=()
RATE_CMD='source /opt/ros/jazzy/setup.bash && source /opt/ros2_ws/install/setup.bash && python3 /repo/docker/smoke/count_rate.py "$@"'
rec_rate() {  # LABEL NETWORK PACKET_TOPIC POINTS_TOPIC: rates as JSON in $WORK/LABEL.rate.json
    # Two counters at once, one per topic and process (count_rate.py).
    # RATE_ENV: extra docker run arguments for both counters (the Fast DDS transport of 7h).
    local label=$1 net=$2 packets=$3 points=$4
    docker run --rm --network "$net" "${REC_CHECK[@]}" "${RATE_ENV[@]}" "$IMAGE" -c "$RATE_CMD" rate \
        --packets "$packets" > "$WORK/$label.packets.json" &
    local pid=$!
    docker run --rm --network "$net" "${REC_CHECK[@]}" "${RATE_ENV[@]}" "$IMAGE" -c "$RATE_CMD" rate \
        --points "$points" > "$WORK/$label.points.json" || true
    wait "$pid" || true
    python3 -c 'import json, sys; print(json.dumps({**json.load(open(sys.argv[1])), **json.load(open(sys.argv[2]))}))' \
        "$WORK/$label.packets.json" "$WORK/$label.points.json" > "$WORK/$label.rate.json" || true
    echo "$label: $(cat "$WORK/$label.rate.json")"
}

echo "== 7a. a looped 10-frame recording, RECORDING_STAMPS now (default), --network none"
docker run -d --name "$NAME" --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" \
    -e "RECORDING_FILE=$R/loop10.pcap" "$IMAGE" > /dev/null
sleep 3
if [[ "$(docker inspect -f '{{.State.Running}}' "$NAME")" != true ]]; then
    fail "recording: driver not running (exit $(docker inspect -f '{{.State.ExitCode}}' "$NAME"))"
    docker logs "$NAME" 2>&1 | tail -n 60
else
    comm=$(docker exec "$NAME" cat /proc/1/comm)
    expect "recording: PID 1 is the playback node ($comm)" test "$comm" = os_pcap_driver
    ifaces=$(docker exec "$NAME" ls /sys/class/net | tr '\n' ' ')
    expect "recording: the container has no network interface but lo ($ifaces)" test "$ifaces" = "lo "
    docker run --rm -v "$RECDIR:$R:ro" "${REC_ENV[@]}" -e "RECORDING_FILE=$R/loop10.pcap" "$IMAGE" check \
        | sed '$d' > "$WORK/rec-expected.yaml"
    docker exec "$NAME" cat /tmp/ouster/driver_params.yaml > "$WORK/rec-actual.yaml"
    expect "recording: /tmp/ouster/driver_params.yaml in the container equals check's render" \
        diff -u "$WORK/rec-expected.yaml" "$WORK/rec-actual.yaml"
    # 25 clouds of a 10-frame file: played past its end at least once; stamps within 5 s of the
    # clock and strictly increasing throughout, so never back at a loop.
    if rec_check rec-now "container:$NAME" /replay/points replay_os_lidar --clouds 25 --timeout 90 \
            --min-complete 15 --max-partial 5 --check-t --imu-topic /replay/imu --imu-frame replay_os_imu; then
        ok "recording: /replay/points in frame replay_os_lidar past the end of a $LOOP_FRAMES-frame file, every pixel and point time, host-clock stamps increasing across the loop; /replay/imu"
    else
        fail "recording: cloud check failed"
    fi
    # Pacing (past bug, docs/VENDOR_DIFF.md "Replay pacing": the vendor's relative sleeps replayed
    # at about 0.92x real time): 20 s of the looped file at >= 97% of its packet rate, with the
    # product's own transport. The clouds counted here are for the record: a separate process
    # loses most 6 MB best-effort clouds on Fast DDS's default transports (7h counts them).
    rec_rate rec-rate "container:$NAME" /replay/lidar_packets /replay/points
    expect "recording: replay paced at real time (lidar packets >= 97% of the file's rate)" \
        python3 -c '
import json, sys
got, want = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
packets, points, rate = got["packets_per_s"], got["points_per_s"], want["lidar_per_s"]
print(f"lidar packets {packets}/s of {rate:.1f}/s ({packets / rate:.3f}x real time); clouds received by another process {points}/s (not required here)")
sys.exit(0 if packets / rate >= 0.97 else 1)' "$WORK/rec-rate.rate.json" "$WORK/rates.json"
    if docker logs "$NAME" 2>&1 | grep -E "Attempting to communicate|sensor_hostname|Failed to connect" ; then
        fail "recording: the driver log mentions a sensor connection"
    else
        ok "recording: no sensor connection in the driver log"
    fi
    stop_and_expect_zero recording
fi
docker rm -f "$NAME" > /dev/null 2>&1 || true

echo "== 7b. RECORDING_STAMPS recorded: the packets' own time"
docker run -d --name "$NAME" --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" \
    -e "RECORDING_FILE=$R/loop10.pcap" -e RECORDING_STAMPS=recorded "$IMAGE" > /dev/null
if rec_check rec-recorded "container:$NAME" /replay/points replay_os_lidar --clouds 8 --timeout 60 \
        --min-complete 4 --max-partial 3 --check-t --stamps recorded --recorded-from "$RECORDED_FROM"; then
    ok "recording: RECORDING_STAMPS=recorded stamps the clouds with the recording's time (from $RECORDED_FROM s)"
else
    fail "recording: RECORDING_STAMPS=recorded cloud check failed"
fi
stop_and_expect_zero recording-recorded

echo "== 7c. the SDK's one-frame recording as it is, looped (for the record, not a requirement)"
# A one-frame recording gives at most one cloud: the SDK's ScanBatcher drops packets of the frame
# id it has just finished, so every later pass of the same frame is dropped, and that one cloud is
# published right after start, before a subscriber may have matched (best effort, no history). CI
# run 46857709134 received none in 60 s with the check subscribed 5 s before the driver started.
# The checks and the driver share the empty network namespace of a holder container.
docker run -d --name "$NAME-net" --network none --entrypoint sleep "$IMAGE" 600 > /dev/null
docker run -d --name "$NAME-count" --network "container:$NAME-net" "${REC_CHECK[@]}" "$IMAGE" \
    -c "$CHECK_CMD" check /replay/points replay_os_lidar --clouds 3 --timeout 25 --min-complete 0 \
    --check-t --recording "$RECORDING" > /dev/null
sleep 5
docker run -d --name "$NAME" --network "container:$NAME-net" "${REC_RESTRICT[@]}" "${REC_ENV[@]}" \
    -e "RECORDING_FILE=$R/sdk-frame.pcap" "$IMAGE" > /dev/null
docker wait "$NAME-count" > /dev/null || true
docker logs "$NAME-count" > "$WORK/rec-one-count.check.json" 2> /dev/null || true
echo "recording: clouds from 25 s of looping the one-frame file (not required): $(python3 -c 'import json,sys; r=json.load(open(sys.argv[1])); print(r["clouds"], "clouds; problems:", r["problems"][:3])' "$WORK/rec-one-count.check.json" 2>/dev/null || echo unknown)"
expect "recording: the one-frame playback is still running after 25 s" \
    test "$(docker inspect -f '{{.State.Running}}' "$NAME")" = true
stop_and_expect_zero recording-one-frame
docker rm -f "$NAME-count" "$NAME-net" > /dev/null 2>&1 || true

echo "== 7d. RECORDING_LOOP=0: one pass, then exit 0"
set +e
timeout 120 docker run --name "$NAME" --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" \
    -e "RECORDING_FILE=$R/loop10.pcap" -e RECORDING_LOOP=0 "$IMAGE" > "$WORK/rec-once.log" 2>&1
code=$?
set -e
docker rm -f "$NAME" > /dev/null 2>&1 || true
tail -n 5 "$WORK/rec-once.log"
expect "recording: RECORDING_LOOP=0 ends by itself with exit 0 (exit $code)" test "$code" = 0

echo "== 7f. an old sensor's capture: no ports in the metadata (inferred), LEGACY profile, IP fragments"
meta_sum=$(sha256sum "$RECDIR/legacy-no-ports.json" | cut -d' ' -f1)
docker run -d --name "$NAME" --network none "${REC_RESTRICT[@]}" -e METROLLA_DRIVER_CONTRACT=1 \
    -e LIDAR_MODEL=os2-128 -e SENSOR_ID=replay -e RECORDING_FORMAT=pcap \
    -e "RECORDING_FILE=$R/legacy10.pcap" -e "RECORDING_METADATA=$R/legacy-no-ports.json" "$IMAGE" > /dev/null
sleep 3
if [[ "$(docker inspect -f '{{.State.Running}}' "$NAME")" != true ]]; then
    fail "recording (inferred ports): driver not running (exit $(docker inspect -f '{{.State.ExitCode}}' "$NAME"))"
    docker logs "$NAME" 2>&1 | tail -n 40
else
    docker logs "$NAME" 2>&1 | grep -m1 "ports inferred" || true
    expect "recording (inferred ports): the derived metadata in the run directory has lidar 49916 and IMU 58290" \
        docker exec "$NAME" python3 -c 'import json; m = json.load(open("/tmp/ouster/metadata.json")); assert (m["udp_port_lidar"], m["udp_port_imu"]) == (49916, 58290), m.get("udp_port_lidar")'
    expect "recording (inferred ports): driver_params.yaml points the node at the derived metadata" \
        docker exec "$NAME" grep -qx '    metadata: "/tmp/ouster/metadata.json"' /tmp/ouster/driver_params.yaml
    if rec_check rec-legacy "container:$NAME" /replay/points replay_os_lidar --clouds 25 --timeout 90 \
            --min-complete 15 --max-partial 5 --check-t --imu-topic /replay/imu --imu-frame replay_os_imu; then
        ok "recording (inferred ports): clouds from fragmented LEGACY packets, every pixel and point time, past the end of the file; /replay/imu"
    else
        fail "recording (inferred ports): cloud check failed"
    fi
    stop_and_expect_zero recording-legacy
fi
docker rm -f "$NAME" > /dev/null 2>&1 || true
expect "recording (inferred ports): the mounted metadata is unchanged" \
    test "$(sha256sum "$RECDIR/legacy-no-ports.json" | cut -d' ' -f1)" = "$meta_sum"

# 7h and 7g count clouds from another process, for the record (not a requirement): a 6 MB
# best-effort cloud is lost whole when the counting process falls behind. CI 46989699632 and
# 46992236206 counted 7.25/s and 0.4/s on the default transport, 46994401769 6.05/s with
# FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA, which ROS_LOCALHOST_ONLY=1 likely overrides (it makes
# rmw_fastrtps set up its own localhost transport). Here: LARGE_DATA with
# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST instead (the container has only lo anyway). os_cloud
# logged no drop or throttling in any run; pacing is asserted on the packets (7a).
LARGE=(-e ROS_LOCALHOST_ONLY=0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
       -e FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA)
echo "== 7h. clouds counted from another process (LARGE_DATA transport; for the record)"
docker run -d --name "$NAME" --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" "${LARGE[@]}" \
    -e "RECORDING_FILE=$R/loop10.pcap" "$IMAGE" > /dev/null
RATE_ENV=("${LARGE[@]}")
rec_rate rec-large "container:$NAME" /replay/lidar_packets /replay/points
python3 -c '
import json, sys
got, want = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
packets, points, rate, frames = got["packets_per_s"], got["points_per_s"], want["lidar_per_s"], want["frames_per_s"]
gaps = got.get("stamp_gaps_s")
print(f"lidar packets {packets}/s of {rate:.1f}/s ({packets / rate:.3f}x), clouds {points}/s of {frames:.2f} frames/s, stamp gaps {gaps}")
sys.exit(0)' "$WORK/rec-large.rate.json" "$WORK/rates.json" || true
expect "recording: cloud stamps strictly increasing (0 non-increasing steps between received clouds)" \
    python3 -c 'import json, sys; r = json.load(open(sys.argv[1])); print(r.get("non_increasing_steps"), r.get("smallest_step_s")); sys.exit(0 if r.get("non_increasing_steps") == 0 and r.get("points_total", 0) > 20 else 1)' "$WORK/rec-large.rate.json"
stop_and_expect_zero recording-large-data
docker rm -f "$NAME" > /dev/null 2>&1 || true

echo "== 7g. a recording that starts mid-frame, looped: stamps strictly increasing; clouds per pass for the record"
docker run -d --name "$NAME" --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" "${LARGE[@]}" \
    -e "RECORDING_FILE=$R/loop10-partial-first.pcap" "$IMAGE" > /dev/null
rec_rate rec-partial "container:$NAME" /replay/lidar_packets /replay/points
python3 -c '
import json, sys
got, want = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
points, every, complete = got.get("points_per_s"), want["partial_frames_per_s"], want["partial_complete_frames_per_s"]
print(f"recording: starting mid-frame: {points} clouds/s; every frame published (the partial first "
      f"one too) would be {every:.2f}/s, complete frames only {complete:.2f}/s")' "$WORK/rec-partial.rate.json" "$WORK/rates.json" || true
# Past bug (docs/VENDOR_DIFF.md, "Monotonic stamps"): with a file starting mid-frame, at every
# loop pass two consecutive stamps were equal or went back (CI 46996431091: smallest step -0.0 s;
# bench3: 2 in 287 clouds). 20 s of a 1 s file: about 20 passes.
expect "recording (mid-frame start): cloud stamps strictly increasing across about 20 loop passes" \
    python3 -c 'import json, sys; r = json.load(open(sys.argv[1])); print("non-increasing steps", r.get("non_increasing_steps"), "smallest step", r.get("smallest_step_s"), "clouds", r.get("points_total")); sys.exit(0 if r.get("non_increasing_steps") == 0 and r.get("points_total", 0) > 60 else 1)' "$WORK/rec-partial.rate.json"
stop_and_expect_zero recording-partial-first
docker rm -f "$NAME" > /dev/null 2>&1 || true
RATE_ENV=()

echo "== 7e. refusals in run mode"
set +e
docker run --rm --network none "${REC_RESTRICT[@]}" "${REC_ENV[@]}" \
    -e "RECORDING_FILE=$R/sdk-frame.pcapng" "$IMAGE" > /dev/null 2> "$WORK/rec-pcapng.err"
code=$?
set -e
cat "$WORK/rec-pcapng.err"
expect "recording: a pcapng file refused with exit 1 (exit $code)" test "$code" = 1
expect "recording: the pcapng refusal names the format and the conversion" grep -q "is a pcapng file.*editcap -F pcap" "$WORK/rec-pcapng.err"
set +e
docker run --rm --network none "${REC_RESTRICT[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=os2-128 \
    -e RECORDING_FORMAT=pcap -e "RECORDING_FILE=$R/sdk-frame.pcap" "$IMAGE" > /dev/null 2> "$WORK/rec-nometa.err"
code=$?
set -e
cat "$WORK/rec-nometa.err"
expect "recording: missing RECORDING_METADATA refused with exit 1 (exit $code)" test "$code" = 1
expect "recording: the refusal names RECORDING_METADATA" grep -q "RECORDING_METADATA is not set" "$WORK/rec-nometa.err"

if [[ $FAILED != 0 ]]; then
    for log in "$WORK"/*.driver.log; do echo "== $log"; tail -n 60 "$log"; done
    echo "SMOKE FAILED"
    exit 1
fi
echo "SMOKE PASSED"
