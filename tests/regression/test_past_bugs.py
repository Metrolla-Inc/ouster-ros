"""Past bugs: each test fails on the code before its fix (git show v1.0.0:<file>)."""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
WORKFLOW = REPO / ".github/workflows/build-and-push.yml"


def load_workflow(text: str) -> dict:
    data = yaml.safe_load(text)
    data["on"] = data.pop(True, data.get("on"))  # YAML 1.1 reads the key `on` as True
    return data


def steps(job: dict) -> list[dict]:
    return job.get("steps", [])


def check_tag_build_uses_the_tagged_commit(data: dict) -> list[str]:
    """Bug (v1.0.0 workflow): every push, tags included, checked out `ref: ros2`, so the image
    tagged vX was built from whatever the ros2 branch held when the job ran, not from tag vX."""
    problems = []
    for name, job in data["jobs"].items():
        for step in steps(job):
            if "actions/checkout" in step.get("uses", "") and "ref" in (step.get("with") or {}):
                problems.append(f"{name}: checkout pins ref {step['with']['ref']!r}")
    return problems


def check_push_only_for_tags(data: dict) -> list[str]:
    """Bug (v1.0.0 workflow): pushes to ros2, main, dev and to any branch named v* pushed an
    image (ouster-ros-driver:<branch>), and an existing tag was overwritten without a check."""
    problems = []
    push = data["on"].get("push") or {}
    if set(push) - {"tags"} or push.get("tags") != ["v*"]:
        problems.append(f"push trigger is {push!r}, expected tags v* only")
    for name, job in data["jobs"].items():
        pushes = any((s.get("with") or {}).get("push") is True for s in steps(job))
        logs_in = any("docker/login-action" in s.get("uses", "") for s in steps(job))
        if pushes or logs_in:
            cond = job.get("if", "")
            if "refs/tags/v" not in cond or "github.event_name == 'push'" not in cond:
                problems.append(f"{name}: pushes or logs in without the tag-push condition")
            if not any("Refuse to overwrite" in s.get("name", "") for s in steps(job)):
                problems.append(f"{name}: no refusal to overwrite an existing tag")
    return problems


def check_actions_pinned(data: dict) -> list[str]:
    return [f"{name}: {s['uses']}" for name, job in data["jobs"].items() for s in steps(job)
            if "uses" in s and not re.search(r"@[0-9a-f]{40}$", s["uses"])]


def old(path: str) -> str | None:
    try:
        return subprocess.run(["git", "show", f"v1.0.0:{path}"], cwd=REPO, capture_output=True,
                              text=True, check=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None


@pytest.mark.parametrize("check", [check_tag_build_uses_the_tagged_commit, check_push_only_for_tags,
                                   check_actions_pinned])
def test_image_workflow(check):
    assert check(load_workflow(WORKFLOW.read_text())) == []


@pytest.mark.parametrize("check", [check_tag_build_uses_the_tagged_commit, check_push_only_for_tags,
                                   check_actions_pinned])
def test_the_checks_fail_on_the_v1_0_0_workflow(check):
    text = old(".github/workflows/build-and-push.yml")
    if text is None:
        pytest.skip("tag v1.0.0 not fetched")
    assert check(load_workflow(text)) != []


def check_sdk_never_fetched_from_a_branch(dockerfile: str) -> list[str]:
    """Bug (v1.0.0 Dockerfile.jazzy): without the SDK submodule the build cloned the SDK's moving
    default branch (ouster_example) and built that, an SDK version nobody tested with this
    driver. Now the build stops when ouster-ros/ouster-sdk is missing (since vendor release
    0.15.1 the vendor keeps the SDK in-tree there)."""
    problems = []
    if re.search(r"git clone", dockerfile):
        problems.append("Dockerfile clones a repository during the build")
    if "ouster-sdk/CMakeLists.txt" not in dockerfile or "exit 1" not in dockerfile:
        problems.append("no check that the SDK (ouster-ros/ouster-sdk) is present")
    return problems


def test_dockerfile_refuses_to_build_without_the_sdk():
    assert check_sdk_never_fetched_from_a_branch((REPO / "Dockerfile.jazzy").read_text()) == []


def test_the_dockerfile_check_fails_on_v1_0_0():
    text = old("Dockerfile.jazzy")
    if text is None:
        pytest.skip("tag v1.0.0 not fetched")
    assert check_sdk_never_fetched_from_a_branch(text) != []


def test_ci_workflows_pin_actions():
    for path in (REPO / ".github/workflows").glob("*.yml"):
        assert check_actions_pinned(load_workflow(path.read_text())) == [], path.name


def check_driver_stops_thread_before_its_members(source: str) -> list[str]:
    """Bug (vendor code at v1.0.0, still in the vendor's ros2 head): ~OusterDriver destroyed its
    packet handlers and publishers while the sensor connection thread (stopped only in
    ~OusterSensor) kept calling them, so SIGTERM while packets arrive crashed the node (exit 139,
    seen in the smoke test). ~OusterDriver must stop the thread first."""
    m = re.search(r"~OusterDriver\(\)\s*override\s*\{(.*?)\n    \}", source, re.S)
    if not m:
        return ["no ~OusterDriver() found"]
    return [] if "stop_sensor_connection_thread();" in m.group(1) else [
        "~OusterDriver does not stop the sensor connection thread"]


def test_driver_destructor_stops_the_connection_thread():
    path = REPO / "ouster-ros/src/os_driver_node.cpp"
    assert check_driver_stops_thread_before_its_members(path.read_text()) == []


def test_the_destructor_check_fails_on_v1_0_0():
    text = old("ouster-ros/src/os_driver_node.cpp")
    if text is None:
        pytest.skip("tag v1.0.0 not fetched")
    assert check_driver_stops_thread_before_its_members(text) != []


def check_scans_have_the_window_field(source: str) -> list[str]:
    """Bug (vendor ouster-ros 0.15.1, found by the smoke test of the jazzy-0.15.1 update): the
    point types' field tables read the WINDOW field for the RNG19/RNG15 profiles, but Ouster SDK
    0.16 leaves WINDOW out of a LidarScan for sensor firmware before 3.2, so LidarScan::field()
    threw in the scan processing thread and the node aborted on its first scan (no point cloud;
    in contract mode the container exited). LidarPacketHandler must give such scans the field."""
    m = re.search(r"lidar_scans\[i\] = std::make_unique<ouster::sdk::core::LidarScan>\(info\);"
                  r"(.*?)mutexes\[i\]", source, re.S)
    if not m:
        return ["no LidarScan construction found in LidarPacketHandler"]
    body = re.sub(r"//[^\n]*", "", m.group(1))
    if "has_field(ChanField::WINDOW)" not in body or "add_field(" not in body:
        return ["LidarPacketHandler does not add a missing WINDOW field"]
    return []


def test_scans_get_a_window_field_before_firmware_3_2():
    path = REPO / "ouster-ros/src/lidar_packet_handler.h"
    assert check_scans_have_the_window_field(path.read_text()) == []


def test_the_window_check_fails_on_the_vendor_0_15_1_code():
    """The vendor's jazzy-0.15.1 file is the current one without the Metrolla block."""
    text = (REPO / "ouster-ros/src/lidar_packet_handler.h").read_text()
    vendor = re.sub(r"\n\s*// Metrolla: the point types' field tables.*?\n            \}\n", "\n",
                    text, flags=re.S)
    assert vendor != text
    assert check_scans_have_the_window_field(vendor) != []


def test_point_tables_still_read_window():
    """If the vendor stops reading WINDOW in the point tables, the fix above can go."""
    tables = (REPO / "ouster-ros/include/ouster_ros/sensor_point_types.h").read_text()
    assert "{ChanField::WINDOW, ChanFieldType::UINT8}" in tables


def check_replay_pacing(source: str) -> list[str]:
    """Bug (vendor os_pcap_node.cpp, read_packets): after each packet the replay slept the gap to
    the next one, sleep_for((curr - prev) - (end - start)); each sleep overslept by tens of
    microseconds and the error added up: an OS2-128 2048x10 recording (1,280 lidar packets/s)
    replayed at about 0.92x real time on bench3 (8.96 clouds/s instead of 10.08). Replay must
    pace against an absolute schedule anchored per pass, and re-anchor after a stall."""
    m = re.search(r"void read_packets\(PcapReader& pcap, const PacketFormat& pf\) \{(.*?)\n    \}\n",
                  source, re.S)
    if not m:
        return ["no read_packets in os_pcap_node.cpp"]
    body = re.sub(r"//[^\n]*", "", m.group(1))
    problems = []
    if "sleep_for(" in body:
        problems.append("read_packets sleeps relative to the previous packet (sleep_for)")
    if "sleep_until(" not in body or "wall0 = steady_clock::now();" not in body:
        problems.append("read_packets does not pace against an absolute schedule")
    if "MAX_BEHIND" not in body:
        problems.append("read_packets does not re-anchor after a stall")
    return problems


def test_replay_paces_against_an_absolute_schedule():
    assert check_replay_pacing((REPO / "ouster-ros/src/os_pcap_node.cpp").read_text()) == []


def test_the_pacing_check_fails_on_the_vendor_code():
    vendor = subprocess.run(["git", "show", "jazzy-0.15.1:ouster-ros/src/os_pcap_node.cpp"],
                            cwd=REPO, capture_output=True, text=True)
    if vendor.returncode != 0:  # CI fetches only tag v1.0.0; the vendor tag is local
        text = (REPO / "ouster-ros/src/os_pcap_node.cpp").read_text()
        assert "vendor: sleep_for((curr - prev) - (end - start))" in text
        pytest.skip("vendor tag jazzy-0.15.1 not fetched")
    assert "std::this_thread::sleep_for(dt);" in vendor.stdout
    assert check_replay_pacing(vendor.stdout) != []


def ros_time_stamps(arrivals: list[tuple[int, list[float]]], columns: int, col_s: float,
                    monotonic: bool) -> list[float]:
    """The vendor's TIME_FROM_ROS_TIME rule (lidar_packet_handler.h, lidar_handler_ros_time),
    modelled: frames of (frame id, packet arrival times), packet i holding columns 16 i .. 16 i +
    15 of a `columns`-wide frame (a partial frame lists its last packets only). A scan ends on its
    own last packet (complete) or on the next frame's first packet; its stamp is the frame time
    set when the previous scan ended, and the next frame time is the ending packet's arrival minus
    its first column's offset."""
    per_packet = 16
    stamps, frame_ts, last = [], None, None
    packets = []
    for fid, times in arrivals:
        first_col = columns - per_packet * len(times)
        packets += [(fid, first_col + per_packet * k, t) for k, t in enumerate(times)]
    current, seen = None, 0
    for fid, col, t in packets:
        if frame_ts is None:
            frame_ts = t - col * col_s
        ended = False
        if current is not None and fid != current:  # the next frame's first packet ends the scan
            ended, seen = True, 0
        current, seen = fid, seen + 1
        if seen == columns // per_packet:  # complete on its own last packet
            ended, seen, current = True, 0, None
        if ended:
            stamp = frame_ts
            if monotonic and last is not None and stamp <= last:
                stamp = last + 1e-6
            stamps.append(stamp)
            last = stamp
            frame_ts = t - col * col_s
    return stamps


def test_ros_time_stamps_repeat_after_a_partial_frame_without_the_guard():
    """Bug (vendor, found on bench3 with a recording starting mid-frame): at every loop pass two
    consecutive cloud stamps were equal or went back. Modelled with exact arrival times: the
    partial frame is ended by the next frame's first packet (that frame's true start), the next
    complete frame by its own last packet (the start of the frame just ended)."""
    col_s, cols = 0.1 / 1024, 1024
    frames, t = [], 0.0
    frames.append((1, [t + (cols - 16 * 46 + 16 * k) * col_s for k in range(46)]))  # partial
    for fid in range(2, 6):
        t = (fid - 1) * 0.1
        frames.append((fid, [t + 16 * k * col_s for k in range(64)]))
    vendor = ros_time_stamps(frames, cols, col_s, monotonic=False)
    steps = [b - a for a, b in zip(vendor, vendor[1:])]
    assert any(step <= 0 for step in steps), steps
    fixed = ros_time_stamps(frames, cols, col_s, monotonic=True)
    assert all(b > a for a, b in zip(fixed, fixed[1:]))


def check_monotonic_guard(source: str) -> list[str]:
    m = re.search(r"bool lidar_handler_ros_time\((.*?)\n    \}\n", source, re.S)
    if not m:
        return ["no lidar_handler_ros_time"]
    body = re.sub(r"//[^\n]*", "", m.group(1))
    if "if (monotonic_stamps_)" not in body or "*last_msg_ts_ + rclcpp::Duration(0, 1000)" not in body:
        return ["lidar_handler_ros_time has no monotonic guard"]
    return []


def test_ros_time_stamps_have_the_monotonic_guard():
    assert check_monotonic_guard((REPO / "ouster-ros/src/lidar_packet_handler.h").read_text()) == []


def test_the_guard_check_fails_on_the_vendor_code():
    text = (REPO / "ouster-ros/src/lidar_packet_handler.h").read_text()
    vendor = re.sub(r"\n        // Metrolla \(docs/VENDOR_DIFF.md, \"Monotonic stamps\".*?\n        \}\n",
                    "\n", text, flags=re.S)
    assert vendor != text
    assert check_monotonic_guard(vendor) != []


def check_data_sockets_take_the_sensor_only(source: str) -> list[str]:
    """Bug (found 8 Dec 2026 with a real OS1-64 on a product unit): the SDK binds the lidar and IMU
    sockets to every address of the host, and Fast DDS discovery on the same host sends 504-byte
    datagrams to 127.0.0.1:7502 (7400 + 10 + 2 x 46: participant 46 of domain 0, inside the 53 the
    product's profile pings). The node read each as a lidar packet of the wrong length: about 12
    warnings a second ("Unexpected udp packet length: 504"), and while the sensor was still
    initializing 60 of them in a row made it reconfigure the sensor again. Fixed with a socket
    filter on both data sockets that passes IPv4 datagrams from the sensor's address only."""
    code = re.sub(r"//[^\n]*", "", source)
    problems = []
    m = re.search(r"bool accept_only_from\(int fd, const std::string& sensor_ipv4\) \{(.*?)\n\}\n", code, re.S)
    if not m:
        return ["no accept_only_from"]
    body = m.group(1)
    for needed in ("inet_pton(AF_INET", "SKF_NET_OFF + 12", "ntohl(addr.s_addr)", "SO_ATTACH_FILTER",
                   "BPF_STMT(BPF_RET | BPF_K, 0)"):
        if needed not in body:
            problems.append(f"accept_only_from: no {needed}")
    if 'declare_parameter("metrolla_sensor_packets_only", false)' not in code:
        problems.append("metrolla_sensor_packets_only is not declared with default false")
    m = re.search(r"OusterSensor::create_sensor_client\((.*?)\n\}\n", code, re.S)
    client = m.group(1) if m else ""
    for needed in ('get_parameter("metrolla_sensor_packets_only").as_bool()',
                   "accept_only_from(ouster::sdk::sensor::get_lidar_socket_fd(*cli), hostname)",
                   "accept_only_from(ouster::sdk::sensor::get_imu_socket_fd(*cli), hostname)"):
        if needed not in client:
            problems.append(f"create_sensor_client: no {needed}")
    return problems


def test_data_sockets_take_the_sensors_datagrams_only():
    assert check_data_sockets_take_the_sensor_only((REPO / "ouster-ros/src/os_sensor_node.cpp").read_text()) == []
    # The two accessors the node declares are the SDK's own (client.cpp, extern, in no header).
    client = (REPO / "ouster-ros/ouster-sdk/ouster_sensor/src/client.cpp").read_text()
    assert "extern SOCKET get_lidar_socket_fd(Client& cli) { return cli.lidar_fd; }" in client
    assert "extern SOCKET get_imu_socket_fd(Client& cli) { return cli.imu_fd; }" in client


def test_the_source_filter_check_fails_on_the_vendor_code():
    """The vendor's node: no filter function, no parameter, no call (each removed from today's file)."""
    text = (REPO / "ouster-ros/src/os_sensor_node.cpp").read_text()
    no_filter = re.sub(r"bool accept_only_from\(int fd.*?\n\}\n", "", text, flags=re.S)
    no_parameter = text.replace('    declare_parameter("metrolla_sensor_packets_only", false);\n', "")
    no_call = re.sub(r'\n    if \(get_parameter\("metrolla_sensor_packets_only"\)\.as_bool\(\)\) \{.*?\n    \}\n', "\n", text, flags=re.S)
    for vendor in (no_filter, no_parameter, no_call):
        assert vendor != text
        assert check_data_sockets_take_the_sensor_only(vendor) != []


def test_dds_discovery_reaches_the_default_lidar_port():
    """The arithmetic of the bug, so the next port chosen as a default is checked against it: Fast DDS
    participant n of domain d listens for discovery on 7400 + 250 d + 10 + 2 n."""
    ports = {7400 + 10 + 2 * n for n in range(53)}  # domain 0, the product profile's maxInitialPeersRange
    assert 7502 in ports and 7503 not in ports and max(ports) == 7514

