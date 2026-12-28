"""sensor-tool (docker/sensor_tool.py) against the fake Ouster sensor's HTTP interface
(docker/smoke/fake_sensor.py) on loopback addresses: the interface's rules, each with its test, and
every outcome of every command. No real sensor is contacted, and nothing leaves this host."""

from __future__ import annotations

import contextlib
import copy
import hashlib
import inspect
import io
import ipaddress
import json
import subprocess
import sys
import threading
import types
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

import fake_sensor
import ouster_packets as op
import sensor_tool

TOOL = Path(__file__).resolve().parents[2] / "docker" / "sensor_tool.py"
# What a real OS1-64 on firmware 2.5.3 answered to the tool's four reads, and what get-net said of it there.
REAL = Path(__file__).resolve().parent / "real" / "os1-64-fw2.5.3.json"
A, B = "127.0.60.1", "127.0.60.2"
MASK = "255.0.0.0"
KEYS = {"sensor_tool", "vendor", "command", "ip", "outcome", "exit_code", "message", "identity", "before", "wanted", "after",
        "changed", "unsupported", "reboot", "verified", "answers_at", "sessions", "warnings"}
NET = ["--new-ip", B, "--netmask", MASK, "--gateway", "0.0.0.0"]
DEST = ["--dest-ip", "127.0.0.77", "--data-port", "2368"]
PTP = ["--transport", "UDPv4", "--domain", "0", "--delay-mechanism", "E2E", "--timescale", "TAI", "--profile", "1588v2", "--clock-source", "ptp"]
TIME = ["--source", "ptp"]
SETS = {"set-net": NET, "set-dest": DEST, "set-ptp": PTP, "set-time": TIME}
STOPPED = ["--driver-stopped", "--verify-timeout", "1.5"]
# What metrolla-edge's hostd accepts (sensor_program.TOOL_OUTCOMES; tests/support/fake_sensor_tool.py EXIT).
HOSTD_EXIT = {"reported": 0, "set": 0, "unchanged": 0, "changes": 2, "refused": 1, "failed": 1, "no-answer": 1, "unsupported": 3, "unverified": 5}
# The interface part is the same text in the four driver repositories (Hesai, LSLiDAR, Ouster, Seyond).
INTERFACE_SHA256 = "a5a54aa59c939cd51e60bef9de6b49de4934e0f8750c52d15cf6d225c6c9ea58"


@pytest.fixture(scope="module")
def recording():
    return op.load()


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(sensor_tool, "PAUSE", 0.05)
    monkeypatch.setattr(sensor_tool, "ALLOW_LOOPBACK", True)


@pytest.fixture
def fake(recording, monkeypatch):
    """A factory of fake sensors: fake(at=A, listen=(A, B), port=None, serial=None, **attributes)."""
    with contextlib.ExitStack() as stack:
        def make(at=A, listen=(A, B), port=None, serial=None, faults=(), **attributes):
            rec = recording
            if serial is not None:
                rec = copy.copy(recording)
                rec.meta = {**recording.meta, "prod_sn": serial}
            sensor = fake_sensor.Sensor(rec)
            sensor.address, sensor.prefix, sensor.override, sensor.faults = at, 8, f"{at}/8", set(faults)
            for name, value in attributes.items():
                setattr(sensor, name, value)
            for address in listen:
                server = ThreadingHTTPServer((address, port or 0), fake_sensor.make_handler(sensor))
                server.daemon_threads = True
                port = server.server_address[1]
                threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True).start()
                stack.callback(server.server_close)
                stack.callback(server.shutdown)
            sensor.port = port
            monkeypatch.setitem(sensor_tool.PORTS, "http", port)
            return sensor
        yield make


def hostd_accepts(status: int, output: str, command: str) -> dict:
    """The checks metrolla-edge's hostd makes of a tool's answer (sensor_program.check_answer)."""
    assert len(output) <= 64 * 1024
    lines = [line for line in output.splitlines() if line.strip()]
    assert len(lines) == 1, lines
    answer = json.loads(lines[0])
    assert isinstance(answer, dict) and answer["sensor_tool"] == 1
    assert answer["outcome"] in HOSTD_EXIT and HOSTD_EXIT[answer["outcome"]] == status == answer["exit_code"]
    assert answer["vendor"] == "ouster" and answer["command"] == command
    assert set(answer) == KEYS and isinstance(answer["message"], str) and answer["message"]
    for key in ("before", "wanted", "after"):
        assert answer[key] is None or isinstance(answer[key], dict)
    for key in ("before", "after"):
        if answer[key] is not None:
            assert set(answer[key]) == {"net", "dest", "ptp", "scan", "channel"} and set(answer[key]["scan"]) == {"lidar_mode"} and answer[key]["channel"] == "http"
            assert {"ip", "netmask", "gateway"} <= set(answer[key]["net"]) and {"ip", "data_port"} <= set(answer[key]["dest"])
            assert {"clock_source", "profile", "transport", "domain", "status"} <= set(answer[key]["ptp"])
    assert answer["identity"] is None or set(answer["identity"]) == {"vendor", "model", "serial", "mac", "firmware"}
    assert all(isinstance(c, str) for c in answer["changed"]) and all(isinstance(w, str) for w in answer["warnings"])
    assert all(set(u) == {"setting", "reason"} for u in answer["unsupported"])
    assert answer["reboot"] == "none" and answer["verified"] in (True, False, None)
    assert answer["answers_at"] is None or ipaddress.IPv4Address(answer["answers_at"])
    assert answer["sessions"]["max_concurrent"] <= 1
    return answer


def run(sensor, *argv, expect=None):
    """One tool run: (answer, exit status). The answer is checked as hostd checks it, every time."""
    printed = io.StringIO()
    status = sensor_tool.main([str(word) for word in argv] + ["--timeout", "1"], stdout=printed)
    answer = hostd_accepts(status, printed.getvalue(), argv[0])
    if sensor is not None:
        assert sensor.max_open <= 1  # never two connections at once
        seen = len(sensor.requests)
        assert answer["sessions"]["http"] >= seen - getattr(sensor, "_seen", 0)  # every connection is counted
        sensor._seen = seen
    if expect is not None:
        assert answer["outcome"] == expect, answer
    return answer, status


def writes(sensor) -> list:
    """The requests the sensor got that are not one of the tool's four reads (the fake logs
    "<method> /<path>[ <body>]")."""
    return [r for r in sensor.requests if r.removeprefix("GET /") not in sensor_tool.READS]


def staged_blob(request: str) -> dict:
    return json.loads(urllib.parse.unquote(request.partition("args=.+")[2]))


@pytest.fixture
def real_sensor(monkeypatch):
    """The recorded answers of a real sensor, served on a loopback address: (the record with its
    address replaced by that one, the requests received). A GET of one of the recorded paths is
    answered as the sensor answered it; anything else is refused and still listed."""
    text = REAL.read_text()
    record = json.loads(text.replace(json.loads(text)["address"], A))
    requests = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def answer(self):
            requests.append(f"{self.command} {self.path}")
            found = record["answers"].get(self.path.lstrip("/")) if self.command == "GET" else None
            body = json.dumps(found if found is not None else {"error_code": "NotFound"}).encode()
            self.send_response(200 if found is not None else 404)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        do_GET = do_PUT = do_POST = do_DELETE = answer  # noqa: N815 (http.server API)

    server = ThreadingHTTPServer((A, 0), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True).start()
    monkeypatch.setitem(sensor_tool.PORTS, "http", server.server_address[1])
    # The host had an address in the sensor's /24 (the test host's loopback is a /8).
    monkeypatch.setattr(sensor_tool, "source_address", lambda _ip: "127.0.60.254")
    yield record, requests
    server.shutdown()
    server.server_close()


# --- reading ----------------------------------------------------------------------------------------


def test_a_real_os1_64_on_firmware_2_5_3_is_read_as_it_was_on_the_sensor(real_sensor):
    """The answers are the sensor's own (tests/unit/real, 8 Dec 2026), so this pins what the fake
    sensor only assumed: the shape of system/network (ipv4.addr, ipv4.override with the prefix,
    ethaddr) and of time/ptp (profile, port_data_set.port_state), and that firmware 2.5.3 answers
    the sensor/cmd configuration call."""
    record, requests = real_sensor
    answer, status = run(None, "get-net", "--ip", A, expect="reported")
    assert status == 0
    for key in ("identity", "sessions", "warnings"):
        assert answer[key] == record["get_net"][key], key
    # The record is what the tool said on that day, before it reported the scan mode (A-77); the sensor's own
    # configuration, recorded with it, has the mode, and the answer is that one.
    mode = record["answers"][sensor_tool.ACTIVE]["lidar_mode"]
    assert mode == "1024x20" and answer["after"] == {**record["get_net"]["after"], "scan": {"lidar_mode": mode}}
    assert answer["identity"]["model"] == "OS-1-64-U02" and answer["identity"]["firmware"].endswith("v2.5.3+20240111055903")
    assert answer["after"]["net"] == {"ip": A, "netmask": "255.255.255.0", "gateway": None, "static": True}
    assert answer["after"]["ptp"]["status"] == "LISTENING"  # no grandmaster on that network
    assert requests == [f"GET /{path}" for path in sensor_tool.READS]
    answer, _ = run(None, "probe", "--ip", A, "--model", "os1-64", expect="reported")
    assert answer["identity"] == record["get_net"]["identity"]
    assert set(requests) == {f"GET /{path}" for path in sensor_tool.READS}


@pytest.mark.parametrize("words,outcome,changed", [
    (["set-dest", "--dest-ip", "192.168.1.1", "--data-port", "7502"], "unchanged", []),
    (["set-dest", "--dest-ip", "192.168.1.1", "--data-port", "17502"], "changes", ["dest.data_port", "dest.imu_port"]),
    (["set-dest", "--dest-ip", "192.168.1.250", "--data-port", "7602"], "changes", ["dest.ip", "dest.data_port", "dest.imu_port"]),
    (["set-ptp", "--transport", "UDPv4", "--domain", "0", "--delay-mechanism", "E2E", "--timescale", "TAI"], "changes", ["ptp.clock_source"]),
    (["set-time", "--source", "internal"], "unchanged", []),
    (["set-net", "--new-ip", A, "--netmask", "255.255.255.0", "--gateway", "0.0.0.0"], "unchanged", []),
    (["set-net", "--new-ip", B, "--netmask", "255.255.255.0", "--gateway", "0.0.0.0"], "changes", ["net.ip"]),
])
def test_dry_runs_on_the_real_sensors_answers_say_what_they_said_there(real_sensor, words, outcome, changed):
    """Each of these was run against the sensor itself with the same result, and the writes they
    announce were then made and read back there (docs/sensor-tool.md, "Proven on a real sensor")."""
    _record, requests = real_sensor
    answer, status = run(None, words[0], "--ip", A, *words[1:], "--dry-run", expect=outcome)
    assert status == (2 if outcome == "changes" else 0)
    assert answer["changed"] == changed and answer["unsupported"] == []
    assert all(r.startswith("GET /") and r.removeprefix("GET /") in sensor_tool.READS for r in requests)




def test_probe_and_get_net_beside_the_running_driver(fake, recording):
    sensor = fake(at=A)
    answer, status = run(sensor, "probe", "--ip", A, expect="reported")  # no --driver-stopped: HTTP only
    assert status == 0
    assert answer["identity"] == {"vendor": "ouster", "model": "OS-2-128", "serial": recording.meta["prod_sn"],
                                  "mac": "bc:0f:a7:00:01:2c", "firmware": recording.meta["image_rev"]}
    answer, _ = run(sensor, "get-net", "--ip", A, "--model", "OS-2-128", "--dev-port", "7502", expect="reported")
    assert answer["after"] == {
        "net": {"ip": A, "netmask": MASK, "gateway": None, "static": True},
        "dest": {"ip": None, "data_port": 7502, "imu_port": 7503},
        "ptp": {"clock_source": "internal", "profile": "1588v2", "transport": "UDPv4", "domain": None, "status": "SLAVE",
                "delay_mechanism": "E2E", "sensor_profile": "default"},
        "scan": {"lidar_mode": recording.meta["lidar_mode"]},
        "channel": "http"}
    assert answer["sessions"] == {"http": 4, "max_concurrent": 1} and answer["warnings"] == []
    assert writes(sensor) == [] and len(sensor.requests) == 8


@pytest.mark.parametrize("said,reported", [
    *((mode, mode) for mode in ("512x10", "512x20", "1024x10", "1024x20", "2048x10", "4096x5")),  # the SDK's six
    (" 1024x20 ", "1024x20"), ("", None), (None, None), (20, None), ({"columns": 1024}, None)])
def test_the_scan_mode_is_reported_and_null_when_the_sensor_does_not_say_it(fake, said, reported):
    """metrolla-edge compares its rate with the perception profile the unit runs and warns when they differ (A-77:
    `sensors add <model>@<ip>`, `metroctl doctor`'s scan-rate check); it reads `after.scan.lidar_mode` and needs the
    sensor's own text."""
    sensor = fake(at=A)
    sensor.active["lidar_mode"] = said
    if said is None:
        del sensor.active["lidar_mode"]
    answer, _ = run(sensor, "get-net", "--ip", A, expect="reported")
    assert answer["after"]["scan"] == {"lidar_mode": reported}
    assert writes(sensor) == []


def test_an_address_that_is_not_static_is_said(fake):
    answer, _ = run(fake(at=A, override=None), "get-net", "--ip", A, expect="reported")
    assert answer["after"]["net"] == {"ip": A, "netmask": MASK, "gateway": None, "static": False}
    assert "not a static one" in answer["warnings"][0]


def test_a_sensor_without_the_manuals_paths_is_read_without_them(fake):
    answer, _ = run(fake(at=A, faults={"no-network", "no-ptp"}), "get-net", "--ip", A, expect="reported")
    assert answer["after"]["net"] == {"ip": A, "netmask": None, "gateway": None, "static": None}
    assert answer["after"]["ptp"] == {"clock_source": "internal", "profile": None, "transport": None, "domain": None, "status": None,
                                      "delay_mechanism": None, "sensor_profile": None}
    assert answer["identity"]["mac"] is None and "network settings were not read" in answer["warnings"][0]


def test_no_answer(fake):
    sensor = fake(at=B)  # listens on A too, and is not there
    for command in ("probe", "get-net"):
        answer, status = run(sensor, command, "--ip", A, expect="no-answer")
        assert status == 1 and answer["identity"] is None and answer["after"] is None
    answer, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="no-answer")
    assert status == 1 and sensor.requests == []


def test_firmware_3_1_is_not_spoken_and_nothing_is_written(fake):
    """The limit docs/sensor-tool.md names: a sensor that answers the configuration only through
    api/v1/sensor/config (the fake on firmware 3.1 and later) is `no-answer` for every command."""
    sensor = fake(at=A, staging_api=True)
    for command, more in (("probe", []), ("get-net", []), *((name, [*SETS[name], *STOPPED]) for name in SETS)):
        answer, status = run(sensor, command, "--ip", A, *more, expect="no-answer")
        assert status == 1 and "did not give its configuration" in answer["message"] and answer["after"] is None
    assert sensor.reinits == 0 and sensor.persisted == 0 and not any(r.startswith(("PUT", "POST", "DELETE")) for r in sensor.requests)
    assert {r.removeprefix("GET /") for r in sensor.requests} == {sensor_tool.SENSOR_INFO, sensor_tool.ACTIVE}


def test_something_else_on_port_80_is_not_an_ouster(fake, monkeypatch):
    sensor = fake(at=A)
    monkeypatch.setattr(sensor.rec, "meta", {**sensor.rec.meta, "prod_sn": "", "prod_line": ""})
    answer, _ = run(sensor, "probe", "--ip", A, expect="no-answer")
    assert "not an Ouster sensor" in answer["message"]


# --- reading and writing are separate -----------------------------------------------------------------


def test_reads_and_dry_runs_send_no_write(fake):
    sensor = fake(at=A)
    for stopped in ([], ["--driver-stopped"]):
        run(sensor, "probe", "--ip", A, *stopped, expect="reported")
        run(sensor, "get-net", "--ip", A, *stopped, expect="reported")
        for command, values in SETS.items():
            answer, status = run(sensor, command, "--ip", A, *values, "--dry-run", *stopped, expect="changes")
            assert status == 2 and answer["changed"] and answer["after"] is None and answer["verified"] is None
    assert writes(sensor) == [] and sensor.reinits == 0 and sensor.persisted == 0 and sensor.address == A


def test_the_read_function_cannot_write(fake):
    sensor = fake(at=A)
    args = types.SimpleNamespace(timeout=1.0, writes=False, driver_stopped=True, dry_run=True)
    a_run = sensor_tool.Run(args, sensor_tool.blank("ouster"), sensor_tool.Sessions(("http",)))
    for path in (*sensor_tool.WRITES, sensor_tool.SET_PARAM + "?args=udp_dest+1.2.3.4", "api/v1/sensor/cmd/set_udp_dest_auto",
                 "api/v1/sensor/cmd/get_config_param?args=staged", "api/v1/system/firmware"):
        with pytest.raises(ValueError, match="not a path this tool reads"):
            sensor_tool.read(a_run, A, path)
    with pytest.raises(sensor_tool.Stop) as refused:  # a dry run cannot have a Writer
        sensor_tool.Writer(a_run)
    assert refused.value.outcome == "refused"
    args.writes, args.driver_stopped = True, False
    with pytest.raises(sensor_tool.Stop):  # nor a run with the driver running
        sensor_tool.Writer(a_run)
    args.driver_stopped = True
    writer = sensor_tool.Writer(a_run)
    for send in (lambda: writer._send(A, "DELETE", "api/v1/system/network/ipv4/override/x"),
                 lambda: writer._send(A, "GET", "api/v1/sensor/cmd/set_udp_dest_auto"),
                 lambda: writer.profile(A, "automotive-slave"),
                 lambda: writer.configure(A, {}, {"lidar_mode": "512x10"})):
        with pytest.raises(ValueError):
            send()
    assert sensor.requests == []
    assert set(sensor_tool.READS).isdisjoint(sensor_tool.WRITES)


@pytest.mark.parametrize("command", list(SETS))
def test_every_write_needs_the_driver_stopped(fake, command):
    sensor = fake(at=A)
    answer, status = run(sensor, command, "--ip", A, *SETS[command], expect="refused")
    assert status == 1 and "--driver-stopped" in answer["message"] and answer["sessions"]["http"] == 0
    assert sensor.requests == []  # nothing was sent, not even a read


# --- set-dest ---------------------------------------------------------------------------------------


def test_set_dest_changes_only_the_destination_and_is_idempotent(fake):
    sensor = fake(at=A)
    sensor.staged["lidar_mode"] = "512x10"  # something staged earlier by someone else: it must not come along
    before = copy.deepcopy(sensor.active)
    answer, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="set")
    assert status == 0 and answer["verified"] is True and answer["answers_at"] == A and answer["unsupported"] == []
    assert answer["changed"] == ["dest.ip", "dest.data_port", "dest.imu_port"]
    assert answer["before"]["dest"] == {"ip": None, "data_port": 7502, "imu_port": 7503}
    assert answer["wanted"] == {"dest": {"ip": "127.0.0.77", "data_port": 2368, "imu_port": 2369}} == {"dest": answer["after"]["dest"]}
    assert answer["before"]["scan"] == answer["after"]["scan"] == {"lidar_mode": before["lidar_mode"]}  # reported, never set (A-77)
    sent = writes(sensor)
    assert [r.partition("?")[0] for r in sent] == ["GET /api/v1/sensor/cmd/set_config_param", "GET /api/v1/sensor/cmd/reinitialize",
                                                  "GET /api/v1/sensor/cmd/save_config_params"]
    assert staged_blob(sent[0]) == {**before, "udp_dest": "127.0.0.77", "udp_port_lidar": 2368, "udp_port_imu": 2369}
    assert sensor.active == {**before, "udp_dest": "127.0.0.77", "udp_port_lidar": 2368, "udp_port_imu": 2369}
    assert sensor.reinits == 1 and sensor.persisted == 1
    again, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="unchanged")
    assert status == 0 and again["changed"] == [] and again["verified"] is True and writes(sensor) == sent
    dry, _ = run(sensor, "set-dest", "--ip", A, *DEST, "--dry-run", expect="unchanged")
    assert dry["exit_code"] == 0


def test_set_dest_of_the_port_alone(fake):
    sensor = fake(at=A)
    sensor.active["udp_dest"] = sensor.staged["udp_dest"] = "127.0.0.77"
    answer, _ = run(sensor, "set-dest", "--ip", A, "--dest-ip", "127.0.0.77", "--data-port", "7600", *STOPPED, expect="set")
    assert answer["changed"] == ["dest.data_port", "dest.imu_port"] and sensor.active["udp_port_imu"] == 7601


def test_set_dest_writes_the_old_udp_ip_too_where_the_sensor_has_it(fake):
    sensor = fake(at=A)
    sensor.active["udp_ip"] = sensor.staged["udp_ip"] = ""
    run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="set")
    assert sensor.active["udp_ip"] == sensor.active["udp_dest"] == "127.0.0.77"


def test_the_last_port_has_no_imu_port(fake):
    sensor = fake(at=A)
    answer, status = run(sensor, "set-dest", "--ip", A, "--dest-ip", "127.0.0.77", "--data-port", "65535", *STOPPED, expect="refused")
    assert status == 1 and sensor.requests == []


def test_a_refused_write_is_failed(fake):
    sensor = fake(at=A, faults={"refuse-config"})
    answer, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="failed")
    assert status == 1 and "the sensor refused" in answer["message"] and "HTTP 400" in answer["message"]
    assert sensor.reinits == 0 and sensor.persisted == 0  # the run stopped at the refusal


def test_a_write_the_sensor_does_not_take_is_unverified(fake):
    sensor = fake(at=A, faults={"ignore-config"})
    answer, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["answers_at"] == A
    assert answer["after"]["dest"]["data_port"] == 7502 and "still different: dest.ip, dest.data_port, dest.imu_port" in answer["message"]


def test_a_sensor_that_goes_silent_after_the_change_is_unverified(fake, monkeypatch):
    sensor = fake(at=A)
    real = sensor_tool.Writer.configure

    def configure(self, ip, active, changes):
        real(self, ip, active, changes)
        sensor.faults.add("silent")  # the change was taken, and the sensor answers no more
    monkeypatch.setattr(sensor_tool.Writer, "configure", configure)
    answer, status = run(sensor, "set-dest", "--ip", A, *DEST, *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["answers_at"] is None and answer["after"] is None


# --- set-ptp ----------------------------------------------------------------------------------------


def test_set_ptp_sets_the_clock_source_and_is_idempotent(fake):
    sensor = fake(at=A)
    before = copy.deepcopy(sensor.active)
    answer, status = run(sensor, "set-ptp", "--ip", A, *PTP, *STOPPED, expect="set")
    assert status == 0 and answer["changed"] == ["ptp.clock_source"] and answer["unsupported"] == [] and answer["warnings"] == []
    assert answer["wanted"] == {"ptp": {"clock_source": "ptp", "transport": "UDPv4", "delay_mechanism": "E2E"}}
    assert answer["before"]["ptp"]["clock_source"] == "internal" and answer["after"]["ptp"]["clock_source"] == "ptp"
    assert sensor.active == {**before, "timestamp_mode": "TIME_FROM_PTP_1588"} and sensor.ptp_profile == "default"
    assert not any(r.startswith("PUT") for r in sensor.requests) and sensor.persisted == 1
    sent = writes(sensor)
    again, status = run(sensor, "set-ptp", "--ip", A, *PTP, *STOPPED, expect="unchanged")
    assert status == 0 and writes(sensor) == sent


def ptp(transport: str, delay: str, domain: int = 0) -> list:
    return ["--transport", transport, "--domain", domain, "--delay-mechanism", delay, "--timescale", "TAI"]


@pytest.mark.parametrize("transport, delay, profile", [("L2", "P2P", "gptp"), ("L2", "E2E", "default-l2-relaxed")])
def test_set_ptp_writes_the_firmware_profile_that_fits(fake, transport, delay, profile):
    sensor = fake(at=A)
    answer, _ = run(sensor, "set-ptp", "--ip", A, *ptp(transport, delay), *STOPPED, expect="set")
    assert sensor.ptp_profile == profile and answer["unsupported"] == []
    assert set(answer["changed"]) == {"ptp.clock_source", "ptp.transport"} | ({"ptp.delay_mechanism"} if delay == "P2P" else set())
    assert (answer["after"]["ptp"]["transport"], answer["after"]["ptp"]["delay_mechanism"], answer["after"]["ptp"]["domain"]) == (transport, delay, None)
    assert f'PUT /api/v1/time/ptp/profile "{profile}"' in sensor.requests
    assert bool(answer["warnings"]) == (profile == "gptp")  # 802.1AS, not the 1588v2 that was asked for
    run(sensor, "set-ptp", "--ip", A, *ptp(transport, delay), *STOPPED, expect="unchanged")
    back, _ = run(sensor, "set-ptp", "--ip", A, *PTP, *STOPPED, expect="set")  # and back to UDPv4: the profile alone
    assert sensor.ptp_profile == "default" and "ptp.clock_source" not in back["changed"] and sensor.reinits == 1


def test_a_profile_that_already_fits_is_kept(fake):
    sensor = fake(at=A, ptp_profile="automotive-slave")
    sensor.active["timestamp_mode"] = "TIME_FROM_PTP_1588"
    answer, _ = run(sensor, "set-ptp", "--ip", A, *ptp("L2", "P2P"), *STOPPED, expect="unchanged")
    assert writes(sensor) == [] and answer["after"]["ptp"]["profile"] == "802.1AS automotive"


def test_peer_to_peer_over_udp_is_said_and_the_rest_is_set(fake):
    sensor = fake(at=A, ptp_profile="gptp")
    answer, status = run(sensor, "set-ptp", "--ip", A, *ptp("UDPv4", "P2P"), *STOPPED, expect="set")
    assert status == 0 and [u["setting"] for u in answer["unsupported"]] == ["ptp.delay_mechanism"]
    assert sensor.ptp_profile == "default" and sensor.active["timestamp_mode"] == "TIME_FROM_PTP_1588"
    again, _ = run(sensor, "set-ptp", "--ip", A, *ptp("UDPv4", "P2P"), *STOPPED, expect="unchanged")
    assert [u["setting"] for u in again["unsupported"]] == ["ptp.delay_mechanism"]  # said every time, never skipped silently


def test_another_domain_is_said(fake):
    sensor = fake(at=A)
    answer, _ = run(sensor, "set-ptp", "--ip", A, *ptp("UDPv4", "E2E", 3), *STOPPED, expect="set")
    assert [u["setting"] for u in answer["unsupported"]] == ["ptp.domain"] and answer["after"]["ptp"]["domain"] is None


@pytest.mark.parametrize("how", ["no-ptp", "unknown"])
def test_a_profile_that_cannot_be_read_is_not_written(fake, how):
    sensor = fake(at=A, faults={"no-ptp"}) if how == "no-ptp" else fake(at=A, ptp_profile="something-new")
    answer, _ = run(sensor, "set-ptp", "--ip", A, *ptp("L2", "P2P"), *STOPPED, expect="set")
    assert [u["setting"] for u in answer["unsupported"]] == ["ptp.transport", "ptp.delay_mechanism"]
    assert answer["changed"] == ["ptp.clock_source"] and not any(r.startswith("PUT") for r in sensor.requests)


def test_a_refused_profile_is_failed_and_one_not_taken_is_unverified(fake):
    sensor = fake(at=A, faults={"refuse-profile"})
    answer, status = run(sensor, "set-ptp", "--ip", A, *ptp("L2", "P2P"), *STOPPED, expect="failed")
    assert status == 1 and "refused the PTP profile gptp" in answer["message"] and sensor.reinits == 0
    sensor = fake(at=A, faults={"ignore-profile"})
    answer, status = run(sensor, "set-ptp", "--ip", A, *ptp("L2", "P2P"), *STOPPED, expect="unverified")
    assert status == 5 and "still different: ptp.transport, ptp.delay_mechanism" in answer["message"]


# --- set-time ---------------------------------------------------------------------------------------

MODES = {"internal": "TIME_FROM_INTERNAL_OSC", "sync-pulse": "TIME_FROM_SYNC_PULSE_IN", "ptp": "TIME_FROM_PTP_1588"}
CONFIGURE = ["GET /api/v1/sensor/cmd/set_config_param", "GET /api/v1/sensor/cmd/reinitialize", "GET /api/v1/sensor/cmd/save_config_params"]


@pytest.mark.parametrize("was, source", [(was, source) for was in MODES for source in MODES if was != source])
def test_set_time_sets_the_clock_source_alone_and_is_idempotent(fake, was, source):
    sensor = fake(at=A, ptp_profile="gptp")
    sensor.active["timestamp_mode"] = sensor.staged["timestamp_mode"] = MODES[was]
    sensor.staged["lidar_mode"] = "512x10"  # something staged earlier by someone else: it must not come along
    before = copy.deepcopy(sensor.active)
    answer, status = run(sensor, "set-time", "--ip", A, "--source", source, "--model", "OS-2-128", *STOPPED, expect="set")
    assert status == 0 and answer["verified"] is True and answer["answers_at"] == A and answer["unsupported"] == []
    assert answer["changed"] == ["ptp.clock_source"] and answer["wanted"] == {"ptp": {"clock_source": source}}
    assert answer["before"]["ptp"]["clock_source"] == was and answer["after"]["ptp"]["clock_source"] == source
    assert {**answer["after"]["ptp"], "clock_source": was} == answer["before"]["ptp"]  # nothing else of PTP moved
    assert (answer["after"]["net"], answer["after"]["dest"]) == (answer["before"]["net"], answer["before"]["dest"])
    assert answer["identity"]["model"] == "OS-2-128"
    sent = writes(sensor)
    assert [r.partition("?")[0] for r in sent] == CONFIGURE  # as set-ptp writes it: staged whole, made active, saved
    assert staged_blob(sent[0]) == {**before, "timestamp_mode": MODES[source]} == sensor.active
    assert sensor.reinits == 1 and sensor.persisted == 1 and sensor.ptp_profile == "gptp"
    assert not any(r.startswith(("PUT", "POST", "DELETE")) for r in sensor.requests)
    assert [("set-ptp's" in w) for w in answer["warnings"]] == ([True] if source == "ptp" else [])
    again, status = run(sensor, "set-time", "--ip", A, "--source", source, *STOPPED, expect="unchanged")
    assert status == 0 and again["changed"] == [] and again["verified"] is True and writes(sensor) == sent
    dry, _ = run(sensor, "set-time", "--ip", A, "--source", source, "--dry-run", expect="unchanged")
    assert dry["exit_code"] == 0 and writes(sensor) == sent


def test_set_time_puts_back_what_set_ptp_changed(fake):
    """The reason for the command: a clock source this unit changed is put back from the unit."""
    sensor = fake(at=A)
    original = copy.deepcopy(sensor.active)
    run(sensor, "set-ptp", "--ip", A, *PTP, *STOPPED, expect="set")
    assert sensor.active["timestamp_mode"] == "TIME_FROM_PTP_1588"
    answer, _ = run(sensor, "set-time", "--ip", A, "--source", "internal", *STOPPED, expect="set")
    assert sensor.active == original and answer["after"]["ptp"]["clock_source"] == "internal"
    assert [r.partition("?")[0] for r in writes(sensor)] == CONFIGURE * 2  # the same three calls, both ways
    assert sensor.reinits == 2 and sensor.persisted == 2


def test_set_time_dry_run_says_what_would_change_and_writes_nothing(fake):
    sensor = fake(at=A)
    for stopped in ([], ["--driver-stopped"]):  # a dry run reads only, beside the running driver too
        answer, status = run(sensor, "set-time", "--ip", A, "--source", "sync-pulse", "--dry-run", *stopped, expect="changes")
        assert status == 2 and answer["changed"] == ["ptp.clock_source"] and answer["wanted"] == {"ptp": {"clock_source": "sync-pulse"}}
        assert answer["before"]["ptp"]["clock_source"] == "internal" and answer["after"] is None and answer["verified"] is None
    assert writes(sensor) == [] and sensor.reinits == 0 and sensor.persisted == 0
    assert sensor.active["timestamp_mode"] == sensor.staged["timestamp_mode"] == "TIME_FROM_INTERNAL_OSC"


def test_set_time_without_the_driver_stopped_is_refused_before_anything_is_sent(fake):
    sensor = fake(at=A)
    for source in MODES:  # also the source the sensor already has: the refusal comes before the read
        answer, status = run(sensor, "set-time", "--ip", A, "--source", source, expect="refused")
        assert status == 1 and "set-time writes to the sensor and needs --driver-stopped" in answer["message"]
        assert answer["sessions"] == {"http": 0, "max_concurrent": 0} and answer["before"] is None
    assert sensor.requests == []


@pytest.mark.parametrize("shown", ["absent", None, 3, ""])
def test_set_time_on_a_sensor_that_shows_no_timestamp_mode_is_unsupported(fake, shown):
    sensor = fake(at=A)
    if shown == "absent":
        del sensor.active["timestamp_mode"]
    else:
        sensor.active["timestamp_mode"] = shown
    for extra in (STOPPED, ["--dry-run"]):
        answer, status = run(sensor, "set-time", "--ip", A, "--source", "internal", *extra, expect="unsupported")
        assert status == 3 and answer["unsupported"] == [{"setting": "ptp.clock_source", "reason": answer["unsupported"][0]["reason"]}]
        assert "no timestamp_mode" in answer["message"] and "nothing was sent" in answer["message"]
        assert answer["changed"] == [] and answer["wanted"] is None and answer["before"]["ptp"]["clock_source"] is None
    assert writes(sensor) == [] and sensor.reinits == 0 and sensor.persisted == 0


def test_set_time_from_a_mode_the_tool_does_not_know_is_set(fake):
    """A timestamp_mode with a name the SDK does not have is shown as it is, and can be replaced."""
    sensor = fake(at=A)
    sensor.active["timestamp_mode"] = "TIME_FROM_SOMETHING_NEW"
    answer, _ = run(sensor, "set-time", "--ip", A, "--source", "internal", *STOPPED, expect="set")
    assert answer["before"]["ptp"]["clock_source"] == "TIME_FROM_SOMETHING_NEW" and sensor.active["timestamp_mode"] == "TIME_FROM_INTERNAL_OSC"


def test_set_time_the_sensor_refuses_is_failed(fake):
    sensor = fake(at=A, faults={"refuse-config"})
    answer, status = run(sensor, "set-time", "--ip", A, "--source", "ptp", *STOPPED, expect="failed")
    assert status == 1 and "the sensor refused" in answer["message"] and "HTTP 400" in answer["message"]
    assert len(writes(sensor)) == 1 and sensor.reinits == 0 and sensor.persisted == 0  # the run stopped at the refusal
    assert sensor.active["timestamp_mode"] == sensor.staged["timestamp_mode"] == "TIME_FROM_INTERNAL_OSC"


def test_set_time_that_does_not_read_back_is_unverified(fake):
    sensor = fake(at=A, faults={"ignore-config"})  # every call is answered, and the mode stays
    answer, status = run(sensor, "set-time", "--ip", A, "--source", "ptp", *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["answers_at"] == A
    assert answer["after"]["ptp"]["clock_source"] == "internal" and "still different: ptp.clock_source" in answer["message"]


def test_set_time_reading_back_another_source_is_unverified(fake, monkeypatch):
    sensor = fake(at=A)
    real = sensor_tool.Writer.configure

    def configure(self, ip, active, changes):
        real(self, ip, active, changes)
        sensor.active["timestamp_mode"] = "TIME_FROM_SYNC_PULSE_IN"  # the sensor ends on a third source
    monkeypatch.setattr(sensor_tool.Writer, "configure", configure)
    answer, status = run(sensor, "set-time", "--ip", A, "--source", "ptp", *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["after"]["ptp"]["clock_source"] == "sync-pulse"


def test_set_time_on_a_sensor_that_goes_silent_after_the_change_is_unverified(fake, monkeypatch):
    sensor = fake(at=A)
    real = sensor_tool.Writer.configure

    def configure(self, ip, active, changes):
        real(self, ip, active, changes)
        sensor.faults.add("silent")
    monkeypatch.setattr(sensor_tool.Writer, "configure", configure)
    answer, status = run(sensor, "set-time", "--ip", A, "--source", "ptp", *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["answers_at"] is None and answer["after"] is None


def test_set_time_answers_no_answer_when_nothing_is_there(fake):
    sensor = fake(at=B)  # listens on A too, and is not there
    answer, status = run(sensor, "set-time", "--ip", A, "--source", "ptp", *STOPPED, expect="no-answer")
    assert status == 1 and answer["identity"] is None and sensor.requests == []


@pytest.mark.parametrize("words", [
    [], ["--source", "ntp"], ["--source", "host"], ["--source", "TIME_FROM_PTP_1588"], ["--source", "ptp", "--source"],
    ["--source", "ptp", "--ntp-server", "127.0.0.1"], ["--source", "ptp", "--verify-timeout", "soon"], ["--source", "ptp", "--help"],
])
def test_set_time_arguments_are_checked_before_anything_is_sent(fake, words):
    sensor = fake(at=A)
    answer, status = run(sensor, "set-time", "--ip", A, *words, "--driver-stopped", expect="refused")
    assert status == 1 and answer["message"].startswith("usage: ") and answer["sessions"] == {"http": 0, "max_concurrent": 0}
    assert sensor.requests == []


def test_set_time_can_write_nothing_but_the_timestamp_mode():
    source = inspect.getsource(sensor_tool.set_time)
    assert source.count("Writer(run).") == 1 and 'Writer(run).configure(ip, state["dest"]["_active"], {"timestamp_mode": MODE[args.source]})' in source
    assert sensor_tool.MODE == MODES and set(sensor_tool.MODE.values()) == set(sensor_tool.CLOCK)
    assert inspect.getsource(sensor_tool.set_ptp).count("writer.configure") == 1  # the one call set-time's is the same as
    assert sensor_tool.HANDLERS.keys() == set(sensor_tool.COMMANDS)  # set-time is beside interface version 1, not in it


# --- set-net ----------------------------------------------------------------------------------------


def test_set_net_moves_the_sensor_and_is_idempotent(fake, recording):
    sensor = fake(at=A)
    answer, status = run(sensor, "set-net", "--ip", A, *NET, "--no-reboot", *STOPPED, expect="set")
    assert status == 0 and answer["changed"] == ["net.ip"] and answer["verified"] is True and answer["answers_at"] == B
    assert answer["before"]["net"]["ip"] == A and answer["after"]["net"] == {"ip": B, "netmask": MASK, "gateway": None, "static": True}
    assert answer["identity"]["serial"] == recording.meta["prod_sn"] and answer["unsupported"] == [] and answer["reboot"] == "none"
    assert writes(sensor) == [f'PUT /api/v1/system/network/ipv4/override "{B}/8"'] and sensor.address == B
    again, status = run(sensor, "set-net", "--ip", B, *NET, *STOPPED, expect="unchanged")
    assert status == 0 and len(writes(sensor)) == 1
    run(sensor, "set-net", "--ip", A, *NET, *STOPPED, expect="no-answer")  # nothing is at the old address now


def test_set_net_of_the_netmask_alone(fake):
    sensor = fake(at=A)
    answer, _ = run(sensor, "set-net", "--ip", A, "--new-ip", A, "--netmask", "255.255.0.0", "--gateway", "0.0.0.0", *STOPPED, expect="set")
    assert answer["changed"] == ["net.netmask"] and sensor.override == f"{A}/16" and answer["answers_at"] == A


def test_an_address_that_is_not_static_is_made_static(fake):
    sensor = fake(at=A, override=None)  # the address it has came from DHCP
    answer, _ = run(sensor, "set-net", "--ip", A, "--new-ip", A, "--netmask", MASK, "--gateway", "0.0.0.0", *STOPPED, expect="set")
    assert answer["changed"] == ["net.static"] and sensor.override == f"{A}/8"


def test_the_gateway_cannot_be_set_and_is_said(fake):
    sensor = fake(at=A)
    answer, status = run(sensor, "set-net", "--ip", A, "--new-ip", B, "--netmask", MASK, "--gateway", "127.0.0.254", *STOPPED, expect="set")
    assert status == 0 and [u["setting"] for u in answer["unsupported"]] == ["net.gateway"] and answer["after"]["net"]["gateway"] is None
    again, _ = run(sensor, "set-net", "--ip", B, "--new-ip", B, "--netmask", MASK, "--gateway", "127.0.0.254", *STOPPED, expect="unchanged")
    assert [u["setting"] for u in again["unsupported"]] == ["net.gateway"]


def test_what_cannot_be_set_at_all_is_unsupported_and_nothing_is_sent(fake):
    sensor = fake(at=A, faults={"no-network"})
    for extra in (STOPPED, ["--dry-run"]):
        answer, status = run(sensor, "set-net", "--ip", A, *NET, *extra, expect="unsupported")
        assert status == 3 and answer["unsupported"][0]["setting"] == "net" and answer["changed"] == [] and answer["before"] is not None
    assert writes(sensor) == []


def test_an_address_the_host_could_not_reach_is_refused_before_anything_is_sent(fake):
    sensor = fake(at=A)
    for extra in (STOPPED, ["--dry-run"]):
        answer, status = run(sensor, "set-net", "--ip", A, "--new-ip", "192.0.2.50", "--netmask", "255.255.255.0", "--gateway", "0.0.0.0",
                             *extra, expect="refused")
        assert status == 1 and "nothing was sent" in answer["message"]
    for new, mask, gateway in ((B, MASK, "10.0.0.1"), ("127.255.255.255", MASK, "0.0.0.0"), ("224.0.0.5", MASK, "0.0.0.0")):
        run(sensor, "set-net", "--ip", A, "--new-ip", new, "--netmask", mask, "--gateway", gateway, *STOPPED, expect="refused")
    assert writes(sensor) == []


def test_a_refused_address_is_failed(fake):
    sensor = fake(at=A, faults={"refuse-override"})
    answer, status = run(sensor, "set-net", "--ip", A, *NET, *STOPPED, expect="failed")
    assert status == 1 and "refused the address" in answer["message"] and sensor.address == A


def test_an_address_the_sensor_does_not_take_is_unverified_and_says_where_it_answers(fake):
    sensor = fake(at=A, faults={"ignore-override"})
    answer, status = run(sensor, "set-net", "--ip", A, *NET, *STOPPED, expect="unverified")
    assert status == 5 and answer["verified"] is False and answer["answers_at"] == A and "power-cycle" in answer["message"]


def test_a_sensor_that_vanishes_after_the_change_is_unverified(fake):
    sensor = fake(at=A, faults={"vanish"})
    answer, status = run(sensor, "set-net", "--ip", A, *NET, *STOPPED, expect="unverified")
    assert status == 5 and answer["answers_at"] is None and answer["after"] is None and "neither address" in answer["message"]


def test_another_sensor_at_the_new_address_fails(fake):
    other = fake(at=B, listen=(B,), serial="992000000002")
    sensor = fake(at=A, listen=(A,), port=other.port)
    answer, status = run(sensor, "set-net", "--ip", A, *NET, *STOPPED, expect="failed")
    assert status == 1 and "another sensor answers at" in answer["message"] and writes(other) == []


# --- the interface ----------------------------------------------------------------------------------


@pytest.mark.parametrize("argv, command", [
    ([], None), (["probe"], "probe"), (["erase", "--ip", A], None), (["probe", "--ip", "sensor.local"], "probe"),
    (["set-net", "--ip", A, "--new-ip", B, "--netmask", "255.0.255.0", "--gateway", "0.0.0.0"], "set-net"),
    (["set-dest", "--ip", A, "--dest-ip", B, "--data-port", "0"], "set-dest"),
    (["set-ptp", "--ip", A, "--transport", "CAN", "--domain", "0", "--delay-mechanism", "E2E", "--timescale", "TAI"], "set-ptp"),
    (["get-net", "--ip", A, "--help"], "get-net"),
    (["set-time"], "set-time"), (["set-time", "--ip", A, "--source", "gps"], "set-time"),
    (["set-time", "--ip", "sensor.local", "--source", "ptp"], "set-time"),
])
def test_it_prints_one_json_object_also_for_a_usage_error(argv, command):
    done = subprocess.run([sys.executable, "-I", str(TOOL), *argv], capture_output=True, text=True, timeout=30)
    answer = json.loads(done.stdout)
    assert done.stdout.count("\n") == 1 and done.stderr == "" and done.returncode == 1
    assert set(answer) == KEYS and (answer["sensor_tool"], answer["vendor"], answer["command"]) == (1, "ouster", command)
    assert (answer["outcome"], answer["exit_code"]) == ("refused", 1) and answer["message"].startswith("usage: ")


def test_the_program_itself_reads_a_sensor(fake):
    """As the host runs it: the file, not the module. Port 80 is the only thing changed, by a wrapper."""
    sensor = fake(at=A)
    wrapper = f"import runpy, sys; sys.argv = ['sensor-tool', 'get-net', '--ip', '{A}', '--timeout', '2']; " \
              f"m = runpy.run_path({str(TOOL)!r}); m['PORTS']['http'] = {sensor.port}; sys.exit(m['main']())"
    done = subprocess.run([sys.executable, "-I", "-c", wrapper], capture_output=True, text=True, timeout=30)
    answer = hostd_accepts(done.returncode, done.stdout, "get-net")
    assert answer["outcome"] == "reported" and answer["after"]["net"]["ip"] == A and done.stderr == ""


def test_a_fault_of_the_tool_is_one_json_object_too(fake, monkeypatch):
    sensor = fake(at=A)
    monkeypatch.setitem(sensor_tool.HANDLERS, "probe", lambda run: 1 / 0)
    answer, status = run(sensor, "probe", "--ip", A, expect="failed")
    assert status == 1 and answer["message"].startswith("ZeroDivisionError")


def test_a_second_connection_while_one_is_open_is_refused_by_the_tool_itself():
    sessions = sensor_tool.Sessions(("http",))
    sessions.opening("http")
    with pytest.raises(RuntimeError, match="second control connection"):
        sessions.opening("http")
    sessions.closed("http")
    sessions.opening("http")
    assert sessions.report() == {"http": 2, "max_concurrent": 1}


def test_outcomes_and_exit_statuses_are_the_ones_hostd_expects():
    assert sensor_tool.EXIT == HOSTD_EXIT and sensor_tool.INTERFACE == 1 and sensor_tool.VENDOR == "ouster"
    assert sensor_tool.COMMANDS == ("probe", "get-net", "set-net", "set-dest", "set-ptp")
    assert set(sensor_tool.blank("ouster")) == KEYS


def test_hostd_arguments_are_accepted(fake):
    """The argument lists metrolla-edge's sensor_program.tool_arguments builds, word for word."""
    sensor = fake(at=A)
    base = ["--ip", A, "--model", "OS-1-64"]
    run(sensor, "probe", *base, expect="reported")
    run(sensor, "get-net", *base, "--driver-stopped", expect="reported")
    run(sensor, "set-ptp", *base, "--driver-stopped", "--transport", "UDPv4", "--domain", "0", "--delay-mechanism", "E2E", "--timescale", "TAI",
        "--profile", "1588v2", "--clock-source", "ptp", "--verify-timeout", "60", expect="set")
    run(sensor, "set-dest", *base, "--driver-stopped", "--dest-ip", "127.0.0.77", "--data-port", "2368", "--verify-timeout", "60", expect="set")
    run(sensor, "set-net", *base, "--new-ip", B, "--netmask", MASK, "--gateway", "0.0.0.0", "--verify-timeout", "60", "--dry-run", expect="changes")
    run(sensor, "set-net", *base, "--driver-stopped", "--new-ip", B, "--netmask", MASK, "--gateway", "0.0.0.0", "--verify-timeout", "60", expect="set")
    run(sensor, "set-time", "--ip", B, "--model", "OS-1-64", "--driver-stopped", "--source", "internal", "--verify-timeout", "60", expect="set")
    run(sensor, "set-time", "--ip", B, "--model", "OS-1-64", "--driver-stopped", "--source", "ptp", "--verify-timeout", "60", expect="set")
    final, _ = run(sensor, "get-net", "--ip", B, "--model", "OS-1-64", "--driver-stopped", expect="reported")
    assert final["after"]["net"]["ip"] == B and final["after"]["dest"]["data_port"] == 2368 and final["after"]["ptp"]["clock_source"] == "ptp"


def test_the_interface_part_is_the_shared_text():
    text = TOOL.read_text()
    start = text.index("# ---- the interface: this part is the same text in every driver repository's sensor-tool")
    end = text.index("# ---- Ouster: HTTP")
    assert hashlib.sha256(text[start:end].encode()).hexdigest() == INTERFACE_SHA256


def test_the_sources_cited_are_where_the_tool_says():
    """The SDK lines the tool cites still say what it took from them (the SDK is in the tree)."""
    sdk = TOOL.parents[1] / "ouster-ros" / "ouster-sdk"
    assert "'0.16.2'" in (sdk / "VERSION").read_text()

    def lines(path: str, first: int, last: int) -> str:
        """Lines `first` to `last` of an SDK file, numbered from 1 as the tool cites them."""
        return "".join((sdk / path).read_text().splitlines()[first - 1:last])

    def api(path: str) -> str:  # the SDK writes "api/v1/" + api_prefix_ + "<the rest>"
        return '"' + path.removeprefix("api/v1/").partition("?")[0]

    http = "ouster_sensor/src/sensor_http_imp.cpp"
    assert api(sensor_tool.SENSOR_INFO) in lines(http, 47, 47)
    assert "MINIMUM_STAGING_VERSION = Version(3, 1, 0)" in lines(http, 19, 19)
    for path, first, last in ((sensor_tool.ACTIVE, 53, 58), (sensor_tool.SET_PARAM, 69, 76), (sensor_tool.REINITIALIZE, 157, 160),
                              (sensor_tool.SAVE, 171, 174)):  # each is what the SDK sends before firmware 3.1 only
        cited = lines(http, first, last)
        assert "firmware_version() < MINIMUM_STAGING_VERSION" in cited and api(path) in cited
    assert '"\\"set_config_param\\""' in lines(http, 75, 75) and '"{}"' in lines(http, 158, 158) and '"{}"' in lines(http, 172, 172)
    assert "get(url, timeout_sec)" in lines(http, 346, 355)  # execute() is a GET
    assert api(sensor_tool.NETWORK) + '"' in lines(http, 152, 152)
    assert "put(" in lines(http, 357, 364) and api(sensor_tool.OVERRIDE) + '"' in lines(http, 362, 362)
    assert 'root["gateway"]' in lines(http, 366, 385) and "MINIMUM_ZM_VERSION" in lines(http, 366, 385)
    assert "in CIDR form" in lines("ouster_sensor/include/ouster/sensor_http.h", 330, 341)
    floor = lines("ouster_sensor/src/sensor_http.cpp", 47, 62)
    assert "sensor/metadata/sensor_info" in floor and "fw.major == 2 && fw.minor <= 3" in floor and '"2.4 or later."' in floor
    assert "curl_easy_escape" in lines("ouster_sensor/src/curl_client.h", 100, 107)
    types_cpp = "ouster_client/src/types.cpp"
    assert all(f'"{name}"' in lines(types_cpp, 46, 50) for name in sensor_tool.CLOCK)
    assert lines(types_cpp, 46, 50).count('"TIME_FROM_') == 3 and '"UNKNOWN"' in lines(types_cpp, 46, 50)  # set-time's three, and no other
    pulse = lines(types_cpp, 539, 559)
    assert 'root["sync_pulse_in_polarity"]' in pulse and 'root["nmea_in_polarity"]' in pulse
    assert all(f'root["{key}"]' in lines(types_cpp, 460, 490) for key in sensor_tool.SETTABLE if key != "udp_ip")
    metadata = "ouster_client/src/metadata.cpp"
    assert all(f"$.config_params.{key}" in lines(metadata, 315, 336) for key in sensor_tool.SETTABLE)
    assert "udp_ip" in lines(metadata, 319, 324)
    # scan.lidar_mode (A-77): the key, the "<columns>x<fps>" form, and the SDK's six modes
    assert 'lidar_mode_string_{"$.config_params.lidar_mode"}' in lines(metadata, 112, 112)
    assert "lidar_mode_string_, config.lidar_mode" in lines(metadata, 204, 208) and "lidar_mode_of_string" in lines(metadata, 204, 208)
    assert 'std::to_string(mode.columns) + "x" + std::to_string(mode.fps)' in lines(types_cpp, 292, 294)
    assert 'root["lidar_mode"] = to_string(config.lidar_mode.value())' in lines(types_cpp, 492, 494)
    modes = lines(types_cpp, 243, 248)
    assert all(f"LidarMode::_{c}x{f} = {{{c}, {f}}}" in modes for c, f in ((512, 10), (512, 20), (1024, 10), (1024, 20), (2048, 10), (4096, 5)))
    client = "ouster_sensor/src/client.cpp"
    assert "bool set_config(" in lines(client, 309, 309) and "return true;" in lines(client, 309, 394)
    assert 'set_config_param(".", config_params_str' in lines(client, 377, 383) and "reinitialize(" in lines(client, 385, 385)
    assert "save_config_params(" in lines(client, 390, 390) and 'config_params["udp_ip"]' in lines(client, 361, 363)
    assert all(f'["{key}"]' in lines("ouster_client/src/sensor_info.cpp", 297, 301) for key in ("image_rev", "prod_line", "prod_sn"))
