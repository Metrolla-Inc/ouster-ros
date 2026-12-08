"""Recording playback (RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP, RECORDING_METADATA,
RECORDING_STAMPS; docs/METROLLA_DRIVER_CONTRACT.md): parsing and refusals of each variable and
their combinations, the pcap and metadata checks on files built here, the rendered parameter file,
the exec line, check --json and run; the build pieces (vendor CMake, Dockerfile, the playback
executable) and the fixtures."""

from __future__ import annotations

import json
import os
import shutil
import struct
import subprocess
from pathlib import Path

import pytest

import ouster_env as oe
import ouster_packets as op
from contract_run import RECORDINGS, REPO, VENDOR_PARAMS, run_main

R = oe.RECORDINGS_DIR
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "os2-128",
        "RECORDING_FILE": R + "sdk-frame.pcap", "RECORDING_FORMAT": "pcap",
        "RECORDING_METADATA": R + "sdk-frame.json"}
SDK_RECORDS = op.read_records(Path(str(op.RECORDING) + ".pcap"))[:6]
SDK_META = json.loads(Path(str(op.RECORDING) + ".json").read_text())


@pytest.fixture
def rdir(tmp_path, monkeypatch):
    """An empty recordings directory seen as /var/lib/metrolla/recordings/."""
    root = tmp_path / "recordings"
    root.mkdir()
    monkeypatch.setattr(oe, "RECORDINGS_FS_ROOT", str(root) + "/")
    return root


@pytest.fixture
def fixtures(monkeypatch):
    monkeypatch.setattr(oe, "RECORDINGS_FS_ROOT", str(RECORDINGS) + "/")


def env(**extra: str) -> dict[str, str]:
    out = dict(BASE)
    out.update(extra)
    return {k: v for k, v in out.items() if v is not None}


def refused(e: dict[str, str]) -> list[str]:
    with pytest.raises(oe.Refused) as info:
        oe.parse(e)
    return info.value.problems


def put(rdir: Path, name: str, records=None, meta=None, **kw) -> str:
    if meta is not None:
        (rdir / name).write_text(meta if isinstance(meta, str) else json.dumps(meta))
    else:
        op.write_pcap(rdir / name, SDK_RECORDS if records is None else records, **kw)
    return R + name


def pair(rdir: Path, records=None, meta=None, **kw) -> dict[str, str]:
    return env(RECORDING_FILE=put(rdir, "r.pcap", records, **kw),
               RECORDING_METADATA=put(rdir, "r.json", meta=SDK_META if meta is None else meta))


# --- accepted --------------------------------------------------------------------------------

def test_minimal_recording(fixtures):
    s = oe.parse(BASE)
    r = s.recording
    assert r is not None and s.sensor_ip is None
    assert (r.file, r.format, r.loop, r.stamps, r.metadata_format) == (
        R + "sdk-frame.pcap", "pcap", True, "now", "legacy")
    assert (r.lidar_port, r.imu_port, s.data_port, s.imu_port, r.prod_line) == (
        7502, 7503, 7502, 7503, "OS-2-128")
    assert (s.node_fqn, s.topic_fqn, s.frame_id) == ("/ouster/os_cloud", "/ouster/points", "os_lidar")
    assert s.timestamp_mode == "TIME_FROM_ROS_TIME" and s.metadata_path == R + "sdk-frame.json"
    assert r.facts["udp_packets_to_lidar_port"] == 5 and r.facts["scanned_whole_file"]


@pytest.mark.parametrize("stamps,mode", [("now", "TIME_FROM_ROS_TIME"),
                                         ("recorded", "TIME_FROM_INTERNAL_OSC")])
def test_recording_stamps(stamps, mode, fixtures):
    s = oe.parse(env(RECORDING_STAMPS=stamps))
    assert s.timestamp_mode == mode
    assert f"    timestamp_mode: \"{mode}\"" in oe.render(s, str(VENDOR_PARAMS))


@pytest.mark.parametrize("value,loop", [("1", True), ("0", False)])
def test_recording_loop(value, loop, fixtures):
    text = oe.render(oe.parse(env(RECORDING_LOOP=value)), str(VENDOR_PARAMS))
    assert f"    loop: {'true' if loop else 'false'}\n" in text


def test_sensor_ip_host_ip_time_mode_host_accepted_and_unused(fixtures):
    s = oe.parse(env(SENSOR_IP="192.168.1.201", HOST_IP="192.168.1.100/24", TIME_MODE="HOST",
                     DATA_PORT="7502", DEVICE_PORT="80"))
    params = oe.contract_params(s)
    assert params["sensor_hostname"] == "192.168.1.201" and params["udp_dest"] == ""
    assert params["timestamp_mode"] == "TIME_FROM_ROS_TIME" and params["lidar_port"] == 7502


def test_current_format_metadata_and_nanosecond_big_endian_pcap(fixtures):
    s = oe.parse(env(RECORDING_FILE=R + "sdk-frame-ns-big-endian.pcap",
                     RECORDING_METADATA=R + "sdk-frame-current.json"))
    assert s.recording.metadata_format == "current" and s.recording.lidar_port == 7502
    assert (s.recording.facts["byte_order"], s.recording.facts["timestamps"]) == (
        "big-endian", "nanosecond")


@pytest.mark.parametrize("order,ns", [("<", False), (">", False), ("<", True), (">", True)])
def test_every_classic_pcap_variant_libpcap_reads(order, ns, rdir):
    assert oe.parse(pair(rdir, byte_order=order, nanosecond=ns)).recording is not None


def test_ports_come_from_the_metadata(rdir):
    meta = dict(SDK_META, udp_port_lidar=7600, udp_port_imu=7601)
    records = [(ts, op.udp_frame(7600, bytes(32))) for ts, _ in SDK_RECORDS]
    s = oe.parse(pair(rdir, records, meta=meta))
    assert (s.data_port, s.imu_port) == (7600, 7601)
    rendered = oe.contract_params(s)
    assert (rendered["lidar_port"], rendered["imu_port"]) == (7600, 7601)
    assert oe.parse(dict(pair(rdir, records, meta=meta), DATA_PORT="7600")).data_port == 7600


def test_imu_port_zero_is_accepted(rdir):
    assert oe.parse(pair(rdir, meta=dict(SDK_META, udp_port_imu=0))).imu_port == 0


# --- refusals of the variables ------------------------------------------------------------------

def test_variables_without_file_refused():
    e = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "os2-128", "SENSOR_IP": "192.168.1.201"}
    for name, value in (("RECORDING_FORMAT", "pcap"), ("RECORDING_LOOP", "1"),
                        ("RECORDING_METADATA", R + "x.json"), ("RECORDING_STAMPS", "now")):
        problems = refused(dict(e, **{name: value}))
        assert problems == [f"{name}='{value}' is set without RECORDING_FILE; accepted: unset, or "
                            "together with RECORDING_FILE"]


def test_sensor_ip_still_required_live():
    assert any(p.startswith("SENSOR_IP is not set") for p in
               refused({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "os2-128"}))


def test_sensor_ip_checked_when_given_in_recording_mode(fixtures):
    assert any("SENSOR_IP='sensor.local' is not an IPv4" in p
               for p in refused(env(SENSOR_IP="sensor.local")))


def test_format_and_metadata_required_with_file(fixtures):
    problems = refused(env(RECORDING_FORMAT=None, RECORDING_METADATA=None))
    assert problems[0] == "RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap"
    assert problems[1].startswith("RECORDING_METADATA is not set; accepted with RECORDING_FILE")


@pytest.mark.parametrize("fmt", ["pcapng", "PCAPNG"])
def test_pcapng_format_refused_by_name(fmt, fixtures):
    assert refused(env(RECORDING_FORMAT=fmt)) == [
        f"RECORDING_FORMAT='{fmt}' is not supported: the driver reads classic pcap only; "
        "accepted: pcap. Convert on the host: editcap -F pcap IN.pcapng OUT.pcap"]


def test_other_format_refused(fixtures):
    assert "not a recording format" in refused(env(RECORDING_FORMAT="bag"))[0]


def test_pcap_any_case_accepted(fixtures):
    assert oe.parse(env(RECORDING_FORMAT="PCAP")).recording.format == "pcap"


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1"])
def test_loop_refused(value, fixtures):
    assert "is not 1 or 0" in refused(env(RECORDING_LOOP=value))[0]


@pytest.mark.parametrize("value", ["sensor", "NOW", "host", "ros"])
def test_stamps_refused(value, fixtures):
    assert "is not a stamp source" in refused(env(RECORDING_STAMPS=value))[0]


@pytest.mark.parametrize("mode", ["ptp", "sensor", "gps", "ntp"])
def test_time_mode_other_than_host_refused_in_recording_mode(mode, fixtures):
    problems = refused(env(TIME_MODE=mode))
    assert problems == [f"TIME_MODE='{mode}' is not used with RECORDING_FILE: a recording's stamps "
                        "are chosen by RECORDING_STAMPS (now: the host clock, the default; "
                        "recorded: the packets' time as recorded); accepted: unset or host"]


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_METADATA"])
@pytest.mark.parametrize("value", ["/var/lib/metrolla/recordings/../x.pcap", "x.pcap",
                                   "/tmp/x.pcap", "/var/lib/metrolla/recordings/",
                                   "/var/lib/metrolla/recordings/./x", "/var/lib/metrolla/recordings/a b",
                                   "/var/lib/metrolla/recordings//x",
                                   "/var/lib/metrolla/recordingsx/a"])
def test_paths_refused(name, value, fixtures):
    assert any(p.startswith(f"{name}=") and "is not a recording path" in p
               for p in refused(env(**{name: value})))


def test_long_path_refused(fixtures):
    value = R + "a" * 250
    assert any("characters long" in p for p in refused(env(RECORDING_FILE=value)))


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_FORMAT", "RECORDING_LOOP",
                                  "RECORDING_METADATA", "RECORDING_STAMPS"])
def test_empty_values_refused(name, fixtures):
    assert any(p.startswith(f"{name} is set but empty") for p in refused(env(**{name: ""})))


def test_unknown_recording_variable_refused(fixtures):
    problems = refused(env(RECORDING_SPEED="2"))
    assert problems[0].startswith("RECORDING_SPEED is not a variable this image knows (did you "
                                  "mean RECORDING_STAMPS?)")


def test_data_port_must_match_the_metadata(fixtures):
    assert refused(env(DATA_PORT="7600")) == [
        "DATA_PORT=7600 is not the recording's lidar port: RECORDING_METADATA="
        "'/var/lib/metrolla/recordings/sdk-frame.json' says udp_port_lidar 7502; accepted: "
        "DATA_PORT=7502 or unset (in recording mode the ports come from the metadata)"]


# --- the recording file --------------------------------------------------------------------------

def test_missing_file(rdir):
    e = pair(rdir)
    (rdir / "r.pcap").unlink()
    assert "does not exist" in refused(e)[0]


def test_directory_refused(rdir):
    e = pair(rdir)
    (rdir / "r.pcap").unlink()
    (rdir / "r.pcap").mkdir()
    assert "is not a regular file" in refused(e)[0]


def test_link_out_of_the_directory_refused(rdir, tmp_path):
    e = pair(rdir)
    outside = tmp_path / "outside.pcap"
    shutil.move(rdir / "r.pcap", outside)
    (rdir / "r.pcap").symlink_to(outside)
    assert "is a link out of" in refused(e)[0]


def test_link_inside_the_directory_accepted(rdir):
    e = pair(rdir)
    shutil.move(rdir / "r.pcap", rdir / "real.pcap")
    (rdir / "r.pcap").symlink_to(rdir / "real.pcap")
    assert oe.parse(e).recording is not None


def test_unreadable_file_refused(rdir):
    e = pair(rdir)
    (rdir / "r.pcap").chmod(0)
    if os.access(rdir / "r.pcap", os.R_OK):
        pytest.skip("root reads anything")
    assert "cannot be read" in refused(e)[0]


def test_pcapng_file_refused_by_name(rdir):
    e = pair(rdir)
    (rdir / "r.pcap").write_bytes((RECORDINGS / "sdk-frame.pcapng").read_bytes())
    assert refused(e) == ["RECORDING_FILE='/var/lib/metrolla/recordings/r.pcap' is a pcapng file; "
                          "the driver takes classic pcap only. Convert on the host: editcap -F "
                          "pcap IN.pcapng OUT.pcap"]


@pytest.mark.parametrize("head", [b"", b"PK\x03\x04", b"\x34\xcd\xb2\xa1" + bytes(20)])
def test_not_a_classic_pcap_refused(head, rdir):
    e = pair(rdir)
    (rdir / "r.pcap").write_bytes(head)
    assert "is not a classic pcap file" in refused(e)[0]


def test_short_header_refused(rdir):
    e = pair(rdir)
    (rdir / "r.pcap").write_bytes(b"\xd4\xc3\xb2\xa1\x02\x00")
    assert "is shorter than a pcap header" in refused(e)[0]


def test_link_type_refused(rdir):
    assert "has link type 276" in refused(pair(rdir, linktype=276))[0]


def test_other_ports_refused_naming_them(rdir):
    records = [(ts, op.udp_frame(2368, bytes(16))) for ts, _ in SDK_RECORDS]
    problem = refused(pair(rdir, records))[0]
    assert "has no UDP packet to the lidar port 7502" in problem and "2368 (6 packets)" in problem


def test_no_udp_at_all_refused(rdir):
    records = [(ts, b"\x00" * 12 + b"\x08\x06" + bytes(28)) for ts, _ in SDK_RECORDS]  # ARP
    assert "it holds no UDP packets at all" in refused(pair(rdir, records))[0]


def test_cut_short_packets_refused(rdir):
    assert "captured cut short" in refused(pair(rdir, caplen=1514, snaplen=1514))[0]


def test_damaged_record_length_refused(rdir):
    e = pair(rdir)
    data = bytearray((rdir / "r.pcap").read_bytes())
    struct.pack_into("<I", data, 24 + 8, 10_000_000)
    (rdir / "r.pcap").write_bytes(bytes(data))
    assert "a damaged file" in refused(e)[0]


def vlan(frame: bytes) -> bytes:
    return frame[:12] + b"\x81\x00\x00\x05" + frame[12:]


def sll(frame: bytes) -> bytes:
    return b"\x00\x00\x00\x01\x00\x06" + frame[6:12] + b"\x00\x00" + frame[12:]


def ipv6_udp(dport: int, payload: bytes) -> bytes:
    udp = struct.pack("!HHHH", 7502, dport, 8 + len(payload), 0) + payload
    ip = struct.pack("!IHBB16s16s", 0x60000000, len(udp), 17, 64, bytes(16), bytes(16))
    return bytes(12) + b"\x86\xdd" + ip + udp


def test_vlan_sll_and_ipv6_frames_are_read(rdir):
    frame = op.udp_frame(7502, bytes(64))
    assert oe.parse(pair(rdir, [(1, vlan(frame))])).recording.facts["udp_packets_to_lidar_port"] == 1
    assert oe.parse(pair(rdir, [(1, sll(frame))], linktype=113)).recording is not None
    assert oe.parse(pair(rdir, [(1, ipv6_udp(7502, bytes(64)))])).recording is not None


def test_later_ip_fragments_carry_no_port(rdir):
    frame = bytearray(op.udp_frame(7502, bytes(64)))
    struct.pack_into("!H", frame, 14 + 6, 0x2000 | 100)  # more fragments, offset 800
    problem = refused(pair(rdir, [(1, bytes(frame))]))[0]
    assert "holds no UDP packets at all" in problem


def test_first_fragment_counts(rdir):
    frame = bytearray(op.udp_frame(7502, bytes(1000)))
    total = struct.unpack_from("!H", frame, 14 + 2)[0]
    struct.pack_into("!H", frame, 14 + 6, 0x2000)  # more fragments, offset 0
    cut = bytes(frame[:14 + total])  # the first fragment is whole in itself
    assert oe.parse(pair(rdir, [(1, cut)])).recording is not None


def test_scan_is_bounded(rdir):
    other = [(ts, op.udp_frame(2368, bytes(1000))) for ts in range(200)]
    lidar = [(1000, op.udp_frame(7502, bytes(16)))]
    put(rdir, "r.pcap", other + lidar)
    problems, facts = oe.inspect_pcap(R + "r.pcap", 7502, limit=50_000)
    assert problems and "in its first 1 MiB" in problems[0] and not facts["scanned_whole_file"]
    problems, facts = oe.inspect_pcap(R + "r.pcap", 7502)
    assert problems == [] and facts["scanned_whole_file"]


def test_scan_stops_after_enough_lidar_packets(rdir):
    put(rdir, "r.pcap", [(ts, op.udp_frame(7502, bytes(16))) for ts in range(100)])
    _, facts = oe.inspect_pcap(R + "r.pcap", 7502)
    assert facts["udp_packets_to_lidar_port"] == oe.ENOUGH_LIDAR_PACKETS
    assert not facts["scanned_whole_file"]


# --- the metadata file ---------------------------------------------------------------------------

def meta_problems(rdir, meta) -> list[str]:
    return refused(pair(rdir, meta=meta))


def test_metadata_not_json(rdir):
    assert "is not JSON" in meta_problems(rdir, "udp_port_lidar: 7502")[0]


def test_metadata_not_utf8(rdir):
    e = pair(rdir)
    (rdir / "r.json").write_bytes(b"\xff\xfe{}")
    assert "is not UTF-8" in refused(e)[0]


def test_metadata_not_an_object(rdir):
    assert "not an object" in meta_problems(rdir, "[1, 2]")[0]


def test_metadata_partial_current_format(rdir):
    assert "some of the current metadata format's sections" in meta_problems(
        rdir, {"sensor_info": {}, "config_params": {}})[0]


@pytest.mark.parametrize("value", [0, -1, 70000, "7502", True])
def test_metadata_bad_lidar_port(value, rdir):
    # an explicit 0 means lidar data was off: refused, not inferred
    assert any("udp_port_lidar is" in p for p in meta_problems(rdir, dict(SDK_META, udp_port_lidar=value)))


def test_metadata_wrong_row_count(rdir):
    meta = dict(SDK_META, beam_altitude_angles=SDK_META["beam_altitude_angles"][:-1])
    assert any("beam_altitude_angles has 127 entries for 128 rows" in p for p in meta_problems(rdir, meta))


def test_metadata_without_data_format(rdir):
    meta = {k: v for k, v in SDK_META.items() if k != "data_format"}
    assert any("has no data_format object" in p for p in meta_problems(rdir, meta))


def test_metadata_bad_data_format_value(rdir):
    meta = dict(SDK_META, data_format=dict(SDK_META["data_format"], columns_per_packet=0))
    assert any("data_format.columns_per_packet is 0" in p for p in meta_problems(rdir, meta))


def test_current_metadata_with_lidar_off(rdir):
    current = json.loads((RECORDINGS / "sdk-frame-current.json").read_text())
    current["config_params"]["udp_dest"] = ""
    assert any("config_params.udp_dest is empty" in p for p in meta_problems(rdir, current))


def test_current_metadata_problems_name_its_sections(rdir):
    current = json.loads((RECORDINGS / "sdk-frame-current.json").read_text())
    current["config_params"]["udp_port_lidar"] = "7502"
    assert any('config_params.udp_port_lidar is "7502"' in p for p in meta_problems(rdir, current))


def test_metadata_too_large(rdir, monkeypatch):
    monkeypatch.setattr(oe, "MAX_METADATA_BYTES", 100)
    assert "is larger than" in meta_problems(rdir, SDK_META)[0]


def test_metadata_checked_before_the_pcap(rdir):
    e = pair(rdir, meta="nope")
    (rdir / "r.pcap").write_bytes(b"junk")
    assert len(refused(e)) == 1 and "RECORDING_METADATA" in refused(e)[0]


# --- render, exec line, check, run --------------------------------------------------------------

def test_render_recording_keys(fixtures):
    s = oe.parse(env(SENSOR_ID="dock", FRAME_ID="dock_lidar", RECORDING_LOOP="0"))
    text = oe.render(s, str(VENDOR_PARAMS))
    assert text.startswith("# Rendered from the environment")
    assert "Recording playback: no sensor is contacted" in text
    for line in ('    pcap_file: "/var/lib/metrolla/recordings/sdk-frame.pcap"', "    loop: false",
                 "    progress_update_freq: 0.01", "    auto_start: true",
                 '    metadata: "/var/lib/metrolla/recordings/sdk-frame.json"',
                 '    sensor_hostname: ""', '    udp_dest: ""', '    lidar_frame: "dock_lidar"',
                 '    sensor_frame: "dock_os_sensor"', '    proc_mask: "PCL|IMU|TLM"'):
        assert line in text.splitlines(), line


def test_vendor_file_must_not_set_the_recording_keys(fixtures):
    s = oe.parse(BASE)
    source = VENDOR_PARAMS.read_text().replace("    auto_start", "    #").rstrip("\n") + "\n    loop: true\n"
    with pytest.raises(oe.BrokenImage, match="already sets loop"):
        oe.render_params(s, source)


def test_argv(fixtures):
    s = oe.parse(BASE)
    assert oe.node_argv(s) == [oe.PCAP_DRIVER_NODE, "--ros-args", "-r", "__ns:=/ouster",
                               "--params-file", "/tmp/ouster/driver_params.yaml"]
    s = oe.parse(env(SENSOR_ID="east", POINTCLOUD_TOPIC="/lidar/x"))
    argv = oe.node_argv(s)
    assert argv[-2:] == ["-r", "points:=/lidar/x"] and "__ns:=/east" in argv
    assert not any(a.startswith("__node:=") for a in argv)  # two nodes keep their own names


def test_live_argv_unchanged():
    s = oe.parse({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "os1", "SENSOR_IP": "10.0.0.2"})
    assert oe.node_argv(s)[0] == oe.DRIVER_NODE and "__node:=os_driver" in oe.node_argv(s)
    assert oe.describe(s)["mode"] == "live" and oe.describe(s)["recording"] is None


def test_check_json(monkeypatch):
    code, out, _ = run_main(["check", "--json"], env(SENSOR_ID="east"), monkeypatch)
    data = json.loads(out)
    assert code == 0 and data["mode"] == "recording" and data["sensor_ip"] is None
    rec = data["recording"]
    assert (rec["file"], rec["format"], rec["loop"], rec["metadata"], rec["stamps"]) == (
        R + "sdk-frame.pcap", "pcap", True, R + "sdk-frame.json", "now")
    assert rec["nodes"] == ["/east/os_cloud", "/east/os_pcap"] and rec["pcap"]["timestamps"] == "microsecond"
    assert data["argv"][0] == oe.PCAP_DRIVER_NODE and data["timestamp_mode"] == "TIME_FROM_ROS_TIME"
    assert data["sources"]["RECORDING_LOOP"] == "default" and data["sources"]["RECORDING_FILE"] == "env"


def test_check_json_refused(monkeypatch):
    code, out, err = run_main(["check", "--json"], env(RECORDING_FORMAT="pcapng"), monkeypatch)
    assert code == 1 and "pcapng" in json.loads(out)["refused"][0] and err.count("\n") == 1


def test_run_execs_the_playback_node(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(oe.os, "execve", lambda *a: calls.append(a) or (_ for _ in ()).throw(SystemExit(0)))
    e = env(OUSTER_RUN_DIR=str(tmp_path / "run"))
    with pytest.raises(SystemExit):
        run_main([], e, monkeypatch)
    path, args, _ = calls[0]
    assert path == oe.PCAP_DRIVER_NODE and args[-1] == str(tmp_path / "run/driver_params.yaml")
    assert "pcap_file:" in (tmp_path / "run/driver_params.yaml").read_text()


def test_run_refused_never_execs(monkeypatch):
    monkeypatch.setattr(oe.os, "execve", lambda *a: pytest.fail("exec'd"))
    code, _, err = run_main([], env(RECORDING_FILE=R + "sdk-frame.pcapng"), monkeypatch)
    assert code == 1 and "is a pcapng file" in err


# --- build pieces ----------------------------------------------------------------------------------

def test_vendor_cmake_links_ouster_pcap_into_the_pcap_component_only():
    text = (REPO / "ouster-ros/CMakeLists.txt").read_text()
    code = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
    assert "list(APPEND OUSTER_TARGET_LINKS ouster_pcap)" not in code
    assert "target_link_libraries(os_pcap_component ouster_pcap)" in code
    block = code.split("create_ros2_component(os_pcap_component")[1].split("endif()")[0]
    assert "target_link_libraries(os_pcap_component ouster_pcap)" in block


def test_dockerfile_builds_pcap():
    text = (REPO / "Dockerfile.jazzy").read_text()
    assert "-DBUILD_PCAP=ON" in text and "libpcap-dev" in text and "libtins-dev" in text


def test_playback_executable_matches_the_contract():
    pkg = REPO / "metrolla_ouster_pcap"
    assert "<name>metrolla_ouster_pcap</name>" in (pkg / "package.xml").read_text()
    cmake = (pkg / "CMakeLists.txt").read_text()
    assert "project(metrolla_ouster_pcap)" in cmake and "add_executable(os_pcap_driver" in cmake
    assert "install(TARGETS os_pcap_driver DESTINATION lib/${PROJECT_NAME})" in cmake
    assert oe.PCAP_DRIVER_NODE == oe.WORKSPACE + "/install/metrolla_ouster_pcap/lib/metrolla_ouster_pcap/os_pcap_driver"
    assert len("os_pcap_driver") <= 15  # /proc/1/comm, checked by the smoke test
    main = (pkg / "src/os_pcap_driver.cpp").read_text()
    vendor = (REPO / "ouster-ros/CMakeLists.txt").read_text()
    # os_cloud first, then os_pcap; the factory names rclcpp_components registers for them
    assert main.index("libos_cloud_component.so") < main.index("libos_pcap_component.so")
    for lib, plugin in (("os_cloud_component", "ouster_ros::OusterCloud"),
                        ("os_pcap_component", "ouster_ros::OusterPcap")):
        assert f"rclcpp_components::NodeFactoryTemplate<{plugin}>" in main
        assert f'rclcpp_components_register_node({lib}\n  PLUGIN "{plugin}"' in vendor
    assert oe.PCAP_COMPONENT_LIB.endswith("/install/ouster_ros/lib/libos_pcap_component.so")
    # the node names the contract reports are the vendor's
    assert 'OusterProcessingNodeBase("os_cloud"' in (REPO / "ouster-ros/src/os_cloud_node.cpp").read_text()
    pcap = (REPO / "ouster-ros/src/os_pcap_node.cpp").read_text()
    assert 'OusterSensorNodeBase("os_pcap"' in pcap
    for param in ("pcap_file", "loop", "progress_update_freq", "metadata"):
        assert f'"{param}"' in pcap


# --- fixtures ----------------------------------------------------------------------------------

def test_fixtures_are_reproducible():
    import importlib.util
    spec = importlib.util.spec_from_file_location("make_fixtures", RECORDINGS / "make_fixtures.py")
    make_fixtures = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(make_fixtures)
    for name, data in make_fixtures.fixtures().items():
        assert (RECORDINGS / name).read_bytes() == data, name


def test_fixtures_are_tracked_by_git():
    if not (REPO / ".git").exists():
        pytest.skip("not a git checkout")
    names = sorted(p.name for p in RECORDINGS.iterdir() if p.is_file() and p.name != "__pycache__")
    out = subprocess.run(["git", "ls-files", "--error-unmatch", *names], cwd=RECORDINGS,
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    ignored = subprocess.run(["git", "check-ignore", "--no-index", *names], cwd=RECORDINGS,
                             capture_output=True, text=True)
    assert ignored.stdout == ""


def test_looping_recording_frames():
    rec = op.load()
    records = op.looping_recording(rec, 3)
    assert len(records) == 3 * 74
    lidar = [f[42:] for _, f in records if struct.unpack_from(">H", f, 36)[0] == op.LIDAR_PORT]
    assert [op.frame_id(p) for p in lidar[::64]] == [1, 2, 3]
    stamps = [ts for ts, _ in records]
    assert stamps == sorted(stamps) and stamps[74] - stamps[0] == 100_000_000
    # pixels as recorded
    assert lidar[0][32 + 12:][:200] == rec.lidar[0][32 + 12:][:200]


# --- ports inferred from the recording (metadata without udp_port_lidar / udp_port_imu) ---------

REC = op.load()
NO_PORTS = op.sample_like_metadata(REC)  # legacy, no ports, no profile keys: LEGACY
LEGACY_BYTES = op.legacy_lidar_packet_bytes(REC)


def legacy_records(lidar_port=49916, imu_port=58290, fragmented=True, extra=()):
    """The first six recorded datagrams as an old sensor's capture (LEGACY lidar)."""
    out, ip_id = [], 1
    for ts, frame in SDK_RECORDS:
        dport = struct.unpack_from(">H", frame, 36)[0]
        payload = frame[42:]
        if dport == op.LIDAR_PORT:
            payload, port = op.legacy_lidar_packet(REC, payload), lidar_port
        else:
            port = imu_port
        if port is None:
            continue
        if fragmented:
            out += [(ts, f) for f in op.fragments(port, payload, ip_id)]
        else:
            out.append((ts, op.udp_frame(port, payload)))
        ip_id += 1
    out += [(1, op.udp_frame(p, bytes(n), sport=p)) for p, n in extra]
    return out


def test_packet_sizes_follow_the_sdk():
    fmt = REC.meta["data_format"]
    assert oe.packet_sizes(fmt)[:2] == (len(REC.lidar[0]), 48)  # RNG19_RFL8_SIG16_NIR16: 24832
    legacy = NO_PORTS["data_format"]
    assert oe.packet_sizes(legacy)[:2] == (LEGACY_BYTES, 48) == (24896, 48)  # 16 x 1556
    assert oe.packet_sizes(dict(legacy, columns_per_frame=2048))[0] == 24896  # an OS2-128 2048x10
    assert oe.packet_sizes(dict(fmt, udp_profile_lidar="RNG15_RFL8_NIR8"))[0] == 32 + 16 * (12 + 128 * 4) + 32
    assert oe.packet_sizes(dict(fmt, udp_profile_imu="ACCEL32_GYRO32_NMEA"))[1] is None
    assert oe.packet_sizes(dict(fmt, udp_profile_lidar="NEW_PROFILE"))[0] is None


def test_legacy_packets_built_here_are_the_legacy_size():
    assert all(len(op.legacy_lidar_packet(REC, p)) == LEGACY_BYTES for p in REC.lidar[:3])


@pytest.mark.parametrize("fragmented", [True, False])
def test_ports_inferred_from_the_recording(fragmented, rdir):
    s = oe.parse(pair(rdir, legacy_records(fragmented=fragmented), meta=NO_PORTS))
    r = s.recording
    assert (r.lidar_port, r.imu_port, r.lidar_packet_bytes) == (49916, 58290, 24896)
    assert r.ports_inferred == ("lidar", "imu") and s.data_port == 49916 and s.imu_port == 58290
    assert s.metadata_path == "/tmp/ouster/metadata.json"
    params = oe.contract_params(s)
    assert (params["metadata"], params["lidar_port"], params["imu_port"]) == (
        "/tmp/ouster/metadata.json", 49916, 58290)
    assert r.facts["ports_inferred"]["lidar"] == 49916 and r.facts["udp_packets_to_lidar_port"] == 5


def test_derived_metadata_adds_only_the_ports(rdir):
    e = pair(rdir, legacy_records(), meta=NO_PORTS)
    before = (rdir / "r.json").read_bytes()
    derived = json.loads(oe.parse(e).recording.derived_json)
    assert derived == dict(NO_PORTS, udp_port_lidar=49916, udp_port_imu=58290)
    assert (rdir / "r.json").read_bytes() == before  # the mounted file is not changed


def test_null_ports_are_inferred_too(rdir):
    meta = dict(NO_PORTS, udp_port_lidar=None, udp_port_imu=None)
    assert oe.parse(pair(rdir, legacy_records(), meta=meta)).recording.lidar_port == 49916


def test_only_the_missing_port_is_inferred(rdir):
    s = oe.parse(pair(rdir, legacy_records(imu_port=7777), meta=dict(NO_PORTS, udp_port_imu=7777)))
    assert s.recording.ports_inferred == ("lidar",) and s.imu_port == 7777
    assert json.loads(s.recording.derived_json)["udp_port_imu"] == 7777


def test_no_imu_packets_means_no_imu_port(rdir):
    s = oe.parse(pair(rdir, legacy_records(imu_port=None), meta=NO_PORTS))
    assert s.imu_port == 0 and json.loads(s.recording.derived_json)["udp_port_imu"] == 0
    assert "IMU none" in oe.render(s, str(VENDOR_PARAMS))


def test_current_format_ports_go_into_config_params(rdir):
    current = json.loads((RECORDINGS / "sdk-frame-current.json").read_text())
    del current["config_params"]["udp_port_lidar"], current["config_params"]["udp_port_imu"]
    s = oe.parse(pair(rdir, meta=current))  # the SDK's RNG19 frame, 7502 / 7503
    assert (s.data_port, s.imu_port) == (7502, 7503)
    derived = json.loads(s.recording.derived_json)
    assert (derived["config_params"]["udp_port_lidar"], derived["config_params"]["udp_port_imu"]) == (7502, 7503)
    assert "udp_port_lidar" not in derived


def test_two_lidar_size_ports_refused(rdir):
    records = legacy_records(fragmented=False, extra=[(50000, LEGACY_BYTES)])
    problem = refused(pair(rdir, records, meta=NO_PORTS))[0]
    assert "2 destination ports (49916, 50000)" in problem and "24896 bytes" in problem
    assert "49916 (5 x 24896 bytes)" in problem


def test_no_lidar_size_port_refused_naming_what_was_found(rdir):
    meta = dict(NO_PORTS, data_format=dict(NO_PORTS["data_format"], columns_per_packet=8))
    problem = refused(pair(rdir, legacy_records(), meta=meta))[0]
    assert "no destination port in the recording carries datagrams of its lidar packet size (12448 bytes)" in problem
    assert "49916 (5 x 24896 bytes)" in problem and "58290 (1 x 48 bytes)" in problem


def test_two_imu_ports_refused(rdir):
    problem = refused(pair(rdir, legacy_records(extra=[(9999, 48)]), meta=NO_PORTS))[0]
    assert "2 destination ports (9999, 58290) carry datagrams of the IMU packet size (48 bytes)" in problem


def test_inferred_data_port_must_match(rdir):
    e = pair(rdir, legacy_records(), meta=NO_PORTS)
    assert "carries the lidar packets (24896 bytes) to port 49916; accepted: DATA_PORT=49916" in \
        refused(dict(e, DATA_PORT="7502"))[0]
    assert oe.parse(dict(e, DATA_PORT="49916")).data_port == 49916


def test_unsized_profile_without_ports_refused(rdir):
    meta = dict(NO_PORTS, data_format=dict(NO_PORTS["data_format"], udp_profile_lidar="NEW_PROFILE"))
    assert "cannot be inferred from the recording" in refused(pair(rdir, legacy_records(), meta=meta))[0]


def test_unsized_profile_with_ports_still_accepted(rdir):
    meta = dict(SDK_META, data_format=dict(SDK_META["data_format"], udp_profile_lidar="NEW_PROFILE"))
    assert oe.parse(pair(rdir, meta=meta)).recording.ports_inferred == ()


def test_check_json_and_run_with_inferred_ports(monkeypatch, tmp_path):
    e = env(RECORDING_FILE=R + "legacy-fragmented.pcap", RECORDING_METADATA=R + "legacy-no-ports.json",
            OUSTER_RUN_DIR=str(tmp_path / "run"))
    code, out, _ = run_main(["check", "--json"], e, monkeypatch)
    rec = json.loads(out)["recording"]
    assert code == 0 and rec["ports_inferred"] == ["lidar", "imu"]
    assert (rec["lidar_port"], rec["imu_port"], rec["lidar_packet_bytes"]) == (49916, 58290, 24896)
    assert rec["derived_metadata"] == str(tmp_path / "run/metadata.json")
    assert not (tmp_path / "run").exists()  # check writes nothing
    calls = []
    monkeypatch.setattr(oe.os, "execve", lambda *a: calls.append(a) or (_ for _ in ()).throw(SystemExit(0)))
    with pytest.raises(SystemExit):
        run_main([], e, monkeypatch)
    derived = json.loads((tmp_path / "run/metadata.json").read_text())
    original = json.loads((RECORDINGS / "legacy-no-ports.json").read_text())
    assert derived == dict(original, udp_port_lidar=49916, udp_port_imu=58290)
    assert f'metadata: "{tmp_path}/run/metadata.json"' in (tmp_path / "run/driver_params.yaml").read_text()


def test_inference_is_bounded(rdir, monkeypatch):
    monkeypatch.setattr(oe, "INFERENCE_DATAGRAMS", 3)
    records = [(1, op.udp_frame(2368, bytes(16)))] * 3 + legacy_records(fragmented=False)
    assert "no destination port" in refused(pair(rdir, records, meta=NO_PORTS))[0]


def test_sdk_reader_reassembles_ip_fragments():
    """The SDK's PcapReader feeds every UDP frame to its IPv4 reassembler and returns a datagram
    only once reassembled (ouster_pcap/src/pcap.cpp, ip_reassembler.cpp): what recording playback
    of a fragmented capture relies on (legacy 16-column packets are 24896 bytes, more than any
    1500-byte MTU). Pinned here; the smoke test replays a fragmented capture."""
    sdk = REPO / "ouster-ros/ouster-sdk/ouster_pcap/src"
    pcap = (sdk / "pcap.cpp").read_text()
    assert "reassm = (impl_->reassembler.process(" in pcap
    assert "IPv4Reassembler2::FRAGMENTED);" in pcap
    assert "while (!reassm) {" in pcap
    assert "info_.dst_port = udp->dport();" in pcap
    assert "ip_reassembler.cpp" in (sdk.parent / "CMakeLists.txt").read_text()
    node = (REPO / "ouster-ros/src/os_pcap_node.cpp").read_text()
    assert "packet_info.dst_port == info.config.udp_port_imu" in node
    assert "packet_info.dst_port == info.config.udp_port_lidar" in node


def test_legacy_packets_carry_the_recorded_pixels():
    """Read back as the SDK reads LEGACY (parsing.cpp LEGACY_FIELD_INFO: range bits 0-19,
    reflectivity bits 32-39, signal 48-63, near-IR 64-79; frame id in the column header at bit
    80; status in the column footer): the same values as the recorded RNG19 packets."""
    image = op.staggered_image(REC)
    col = 16 + REC.height * 12 + 4
    for packet in REC.lidar[:4]:
        legacy = op.legacy_lidar_packet(REC, packet)
        for c in range(REC.columns_per_packet):
            base = c * col
            mid, fid = struct.unpack_from("<HH", legacy, base + 8)
            assert fid == op.frame_id(packet)
            assert struct.unpack_from("<I", legacy, base + col - 4)[0] == 0xFFFFFFFF
            for u in (0, 17, 127):
                word = int.from_bytes(legacy[base + 16 + u * 12:base + 28 + u * 12], "little")
                got = (word & 0xFFFFF, (word >> 32) & 0xFF, (word >> 48) & 0xFFFF, (word >> 64) & 0xFFFF)
                assert got == (image["range"][u][mid], image["reflectivity"][u][mid],
                               image["signal"][u][mid], image["near_ir"][u][mid])


def test_fragments_reassemble_to_the_datagram():
    payload = bytes(range(256)) * 100
    pieces = op.fragments(49916, payload, 7)
    assert len(pieces) == 18 and all(len(p) <= 1514 for p in pieces)
    data = b"".join(p[34:] for p in pieces)
    assert data[8:] == payload and struct.unpack_from("!HH", data, 2) == (49916, 8 + len(payload))
    offsets = [struct.unpack_from("!H", p, 20)[0] for p in pieces]
    assert offsets[0] == 0x2000 and offsets[-1] & 0x2000 == 0


# --- monotonic stamps (metrolla_monotonic_stamps) -----------------------------------------------

@pytest.mark.parametrize("stamps,value", [("now", "true"), ("recorded", "false")])
def test_monotonic_stamps_rendered_in_recording_mode(stamps, value, fixtures):
    text = oe.render(oe.parse(env(RECORDING_STAMPS=stamps)), str(VENDOR_PARAMS))
    assert f"    metrolla_monotonic_stamps: {value}" in text.splitlines()


def test_monotonic_stamps_never_rendered_live():
    s = oe.parse({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "os1", "SENSOR_IP": "10.0.0.2"})
    assert "metrolla_monotonic_stamps" not in oe.render(s, str(VENDOR_PARAMS))
    assert "metrolla_monotonic_stamps" not in VENDOR_PARAMS.read_text()


def test_the_source_filter_is_never_rendered_for_a_recording(fixtures):
    """No socket is opened in recording playback, and os_pcap_driver's nodes do not declare it."""
    assert "metrolla_sensor_packets_only" not in oe.render(oe.parse(BASE), str(VENDOR_PARAMS))


def test_monotonic_stamps_parameter_wiring():
    """os_cloud declares the parameter (default false) and passes it to the handler; the live
    driver and the image node create their handlers without it (false: unchanged)."""
    src = REPO / "ouster-ros/src"
    cloud = (src / "os_cloud_node.cpp").read_text()
    assert 'declare_parameter("metrolla_monotonic_stamps", false);' in cloud
    assert 'get_parameter("metrolla_monotonic_stamps").as_bool());' in cloud
    for name in ("os_driver_node.cpp", "os_image_node.cpp"):
        text = (src / name).read_text()
        assert "metrolla_monotonic_stamps" not in text
        assert "min_scan_valid_columns_ratio);" in text  # create(...) without the new argument
    handler = (src / "lidar_packet_handler.h").read_text()
    assert "float min_scan_valid_columns_ratio, bool monotonic_stamps = false) {" in handler
    assert "bool monotonic_stamps_ = false;" in handler
