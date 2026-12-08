#!/usr/bin/env python3
"""A fake Ouster sensor for the smoke test: the HTTP API the Ouster SDK uses to configure a sensor
and read its metadata, and UDP lidar and IMU data replayed from a real recording.

HTTP (port 80 on --sensor-ip). --firmware sets the version the sensor reports (default: the
recording's own, 2.3.0); the API follows the firmware, as the Ouster SDK expects it:

- every firmware: api/v1/system/firmware, api/v1/sensor/metadata[/<part>], GET api/v1/sensor/config
  (the active configuration; SDK 0.16 reads it first in set_config);
- firmware before 3.1: api/v1/sensor/cmd/get_config_param?args=active|staged, set_config_param,
  set_udp_dest_auto (the requester's address becomes udp_dest), reinitialize (staged becomes
  active), save_config_params;
- firmware 3.1 and later: GET api/v1/sensor/config?staging=true|false, POST api/v1/sensor/config
  with ?staging=true&reinit=false (merge the JSON body into the staged configuration;
  "udp_dest": "@auto" means the requester's address), ?staging=true&reinit=true (staged becomes
  active) and ?persist=true (save);
- firmware 2.5 and later except 3.0: GET api/v1/user/data (empty).

A staged `timestamp_mode` must be one of the SDK's three (TIME_FROM_INTERNAL_OSC,
TIME_FROM_SYNC_PULSE_IN, TIME_FROM_PTP_1588; ouster_client/src/types.cpp:46-50): anything else
is answered 400 and nothing is staged. Every request is logged.

Also what docker/sensor_tool.py uses beyond the SDK's calls, as Ouster's firmware manual describes
them (as recalled): api/v1/system/network, PUT api/v1/system/network/ipv4/override (a JSON string
"<address>/<prefix>"), api/v1/time/ptp and PUT api/v1/time/ptp/profile. A real OS1-64 on firmware
2.5.3 answers the two reads in this shape and takes the override this way (tests/unit/real,
docs/sensor-tool.md); the profile PUT is still unconfirmed. The unit tests of the tool (tests/unit/test_sensor_tool.py) run this
handler on loopback addresses and set `Sensor.address` and `Sensor.faults`; the smoke test sets
neither, and what it gets is unchanged.

UDP: once the active configuration has a udp_dest, the recorded frame (ouster_packets.py) is sent
to udp_dest at udp_port_lidar (and the IMU packets to udp_port_imu) ten times a second, each time
with the next frame id and the column timestamps moved to the current time (nanoseconds since
the epoch, as a PTP-synchronised sensor would send). Pixel data is sent as recorded.

Writes a JSON summary (requests, the configuration before and after, packets sent) to --summary
on exit.
Standard library only. Needs to bind port 80 (run with sudo on the CI runner).
"""

from __future__ import annotations

import argparse
import copy
import json
import signal
import socket
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ouster_packets as op  # noqa: E402

FRAME_PERIOD = 0.1


# SDK ouster_client/src/types.cpp:46-50, TIMESTAMP_MODE_STRINGS without "UNKNOWN"
TIMESTAMP_MODES = ("TIME_FROM_INTERNAL_OSC", "TIME_FROM_SYNC_PULSE_IN", "TIME_FROM_PTP_1588")
BAD_VALUE = json.dumps({"error_code": "BadRequest", "error_msg": "invalid value"})


def bad_timestamp_mode(update: dict) -> bool:
    return "timestamp_mode" in update and update["timestamp_mode"] not in TIMESTAMP_MODES


def version_tuple(text: str) -> tuple[int, int, int]:
    parts = text.split(".")
    if len(parts) != 3 or not all(p.isdigit() for p in parts):
        raise ValueError(f"firmware {text!r}: expected X.Y.Z")
    return int(parts[0]), int(parts[1]), int(parts[2])


class Sensor:
    def __init__(self, rec: op.Recording, firmware: str | None = None):
        self.rec = rec
        self.image_rev = op.with_firmware(rec.meta["image_rev"], firmware) if firmware \
            else rec.meta["image_rev"]
        self.version = version_tuple(self.image_rev.partition("-v")[2].split("+")[0])
        self.staging_api = self.version >= (3, 1, 0)  # SDK: MINIMUM_STAGING_VERSION
        self.user_data_api = self.version >= (2, 5, 0) and self.version[:2] != (3, 0)
        self.lock = threading.Lock()
        self.active = op.config_params(rec, "", op.LIDAR_PORT, op.IMU_PORT,
                                       "TIME_FROM_INTERNAL_OSC")
        self.initial = copy.deepcopy(self.active)
        self.staged = copy.deepcopy(self.active)
        self.requests: list[str] = []
        self.reinits = 0
        self.persisted = 0
        self.sent = {"lidar": 0, "imu": 0, "frames": 0}
        # For the sensor-tool tests. `address`: the one address this sensor answers at (None: any
        # the server listens on); a connection to another address is closed without an answer.
        # `faults`: words that make it misbehave (see the handler). `open_now` and `max_open`
        # count the connections open at once.
        self.address: str | None = None
        self.prefix = 24
        self.override: str | None = None
        self.mac = "bc:0f:a7:00:01:2c"
        self.ptp_profile = "default"
        self.faults: set[str] = set()
        self.open_now = self.max_open = 0
        self.counting = threading.Lock()

    def network(self) -> dict:
        addr = f"{self.address or '192.0.2.123'}/{self.prefix}"
        return {"carrier": True, "duplex": "full", "ethaddr": self.mac, "hostname": "os-fake",
                "ipv4": {"addr": addr, "link_local": "169.254.245.183/16", "override": self.override},
                "ipv6": {"link_local": "fe80::be0f:a7ff:fe00:12c/64"}, "speed": 1000}

    def parts(self) -> dict:
        meta = op.nested_metadata(self.rec)
        meta["sensor_info"]["image_rev"] = self.image_rev
        return meta

    def metadata(self) -> dict:
        with self.lock:
            cfg = copy.deepcopy(self.active)
        meta = self.parts()
        meta["config_params"] = cfg
        return meta

    def reinitialize(self) -> None:
        with self.lock:
            if "ignore-config" not in self.faults:
                self.active = copy.deepcopy(self.staged)
            self.reinits += 1
            shown = {k: self.active.get(k) for k in ("udp_dest", "udp_port_lidar", "udp_port_imu",
                                                     "timestamp_mode", "operating_mode",
                                                     "lidar_mode", "multipurpose_io_mode")}
        print(f"fake-sensor: reinitialized with {json.dumps(shown, sort_keys=True)}", flush=True)


def make_handler(sensor: Sensor):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):  # one line per request on stdout instead
            pass

        def reply(self, code: int, body: str, ctype: str = "application/json") -> None:
            data = body.encode()
            if self.close_connection:
                # The last answer on this connection: for the count it is closed now. The client
                # may open its next connection as soon as it has the answer, before finish() runs.
                self.leave()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def note(self, method: str, body: bytes = b"") -> None:
            line = f"{method} {self.path}" + (f" {body.decode(errors='replace')}" if body else "")
            with sensor.lock:
                sensor.requests.append(line)
            print(f"fake-sensor: {line[:200]}", flush=True)

        def setup(self):
            super().setup()
            with sensor.counting:
                self.counted = True
                sensor.open_now += 1
                sensor.max_open = max(sensor.max_open, sensor.open_now)

        def leave(self):
            with sensor.counting:  # its own lock: reply() is also called with sensor.lock held
                if self.counted:
                    self.counted = False
                    sensor.open_now -= 1

        def finish(self):
            self.leave()
            super().finish()

        def elsewhere(self) -> bool:
            """The sensor is not at the address this connection came to: no answer."""
            if "silent" in sensor.faults or (sensor.address is not None
                                             and self.connection.getsockname()[0] != sensor.address):
                self.close_connection = True
                return True
            return False

        def do_PUT(self):  # noqa: N802 (http.server API)
            if self.elsewhere():
                return None
            path = self.path.lstrip("/")
            body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
            self.note("PUT", body)
            try:
                value = json.loads(body)
            except ValueError:
                value = None
            if path == "api/v1/system/network/ipv4/override":
                address, _, prefix = value.partition("/") if isinstance(value, str) else ("", "", "")
                if "refuse-override" in sensor.faults or not (address and prefix.isdigit()):
                    return self.reply(400, json.dumps({"error_code": "BadRequest", "error_msg": "invalid override"}))
                self.reply(200, json.dumps(value))
                with sensor.lock:
                    if "ignore-override" not in sensor.faults:
                        sensor.override, sensor.prefix = value, int(prefix)
                        if sensor.address is not None:
                            sensor.address = address
                    if "vanish" in sensor.faults:
                        sensor.faults.add("silent")
                return None
            if path == "api/v1/time/ptp/profile":
                known = ("default", "gptp", "automotive-slave", "default-l2-relaxed")
                if "refuse-profile" in sensor.faults or value not in known:
                    return self.reply(400, json.dumps({"error_code": "BadRequest", "error_msg": "invalid profile"}))
                with sensor.lock:
                    if "ignore-profile" not in sensor.faults:
                        sensor.ptp_profile = value
                return self.reply(200, json.dumps(value))
            return self.reply(404, "{}")

        def do_DELETE(self):  # noqa: N802 (http.server API)
            if self.elsewhere():
                return None
            self.note("DELETE")
            if self.path.lstrip("/") == "api/v1/system/network/ipv4/override":
                with sensor.lock:
                    sensor.override = None
                return self.reply(204, "")
            return self.reply(404, "{}")

        def do_GET(self):  # noqa: N802 (http.server API)
            if self.elsewhere():
                return None
            self.note("GET")
            path, _, query = self.path.lstrip("/").partition("?")
            params = urllib.parse.parse_qs(query)
            meta_parts = sensor.parts()
            if path == "api/v1/system/network":
                if "no-network" in sensor.faults:
                    return self.reply(404, "{}")
                with sensor.lock:
                    return self.reply(200, json.dumps(sensor.network()))
            if path == "api/v1/time/ptp":
                if "no-ptp" in sensor.faults:
                    return self.reply(404, "{}")
                with sensor.lock:
                    return self.reply(200, json.dumps({
                        "profile": sensor.ptp_profile,
                        "port_data_set": {"port_state": "SLAVE", "log_min_delay_req_interval": 0},
                        "time_status_np": {"gm_present": True, "master_offset": 12.0}}))
            if path == "api/v1/system/firmware":
                return self.reply(200, json.dumps({"fw": sensor.image_rev}))
            if path == "api/v1/sensor/metadata":
                return self.reply(200, json.dumps(sensor.metadata()))
            if path.startswith("api/v1/sensor/metadata/"):
                part = path.rsplit("/", 1)[1]
                if part == "config_params":
                    return self.reply(200, json.dumps(sensor.metadata()["config_params"]))
                if part in meta_parts:
                    return self.reply(200, json.dumps(meta_parts[part]))
                return self.reply(404, "{}")
            if path == "api/v1/user/data" and sensor.user_data_api:
                return self.reply(200, '""')
            if path == "api/v1/sensor/config":
                staging = params.get("staging", ["false"])[0].lower() == "true"
                if staging and not sensor.staging_api:
                    return self.reply(404, "{}")
                with sensor.lock:
                    return self.reply(200, json.dumps(sensor.staged if staging else sensor.active))
            if sensor.staging_api:
                return self.reply(404, "{}")  # the cmd API is gone on these firmware versions
            if path == "api/v1/sensor/cmd/get_config_param":
                args = urllib.parse.unquote(query.partition("=")[2])
                with sensor.lock:
                    if args == "active":
                        return self.reply(200, json.dumps(sensor.active))
                    if args == "staged":
                        return self.reply(200, json.dumps(sensor.staged))
                    if args in sensor.active:
                        return self.reply(200, json.dumps(sensor.active[args]))
                return self.reply(400, '"unknown parameter"')
            if path == "api/v1/sensor/cmd/set_config_param":
                raw = query.partition("=")[2]
                key, _, value = raw.partition("+")
                value = urllib.parse.unquote(value)
                try:
                    parsed = json.loads(value)
                except ValueError:
                    parsed = value
                if "refuse-config" in sensor.faults:
                    return self.reply(400, BAD_VALUE)
                if bad_timestamp_mode(parsed if key == "." and isinstance(parsed, dict) else {key: parsed}):
                    return self.reply(400, BAD_VALUE)
                with sensor.lock:
                    if key == ".":
                        if not isinstance(parsed, dict):
                            return self.reply(400, '"expected an object"')
                        sensor.staged.update(parsed)
                    else:
                        sensor.staged[key] = parsed
                return self.reply(200, '"set_config_param"')
            if path == "api/v1/sensor/cmd/set_udp_dest_auto":
                with sensor.lock:
                    sensor.staged["udp_dest"] = self.client_address[0]
                return self.reply(200, "{}")
            if path == "api/v1/sensor/cmd/reinitialize":
                sensor.reinitialize()
                return self.reply(200, "{}")
            if path == "api/v1/sensor/cmd/save_config_params":
                with sensor.lock:
                    sensor.persisted += 1
                return self.reply(200, "{}")
            return self.reply(404, "{}")

        def do_POST(self):  # noqa: N802 (http.server API)
            if self.elsewhere():
                return None
            length = int(self.headers.get("Content-Length") or 0)
            body = self.rfile.read(length) if length else b""
            self.note("POST", body)
            path, _, query = self.path.lstrip("/").partition("?")
            params = {k.lower(): v[0].lower() for k, v in urllib.parse.parse_qs(query).items()}
            if path != "api/v1/sensor/config" or not sensor.staging_api:
                return self.reply(404, "{}")
            try:
                update = json.loads(body or b"{}")
            except ValueError:
                return self.reply(400, '"invalid json"')
            if not isinstance(update, dict):
                return self.reply(400, '"expected an object"')
            if bad_timestamp_mode(update):
                return self.reply(400, BAD_VALUE)
            if update.get("udp_dest") == "@auto":
                update["udp_dest"] = self.client_address[0]
            with sensor.lock:
                sensor.staged.update(update)
            if params.get("reinit") == "true":
                sensor.reinitialize()
            if params.get("persist") == "true":
                with sensor.lock:
                    sensor.persisted += 1
            return self.reply(200, "{}")

    return Handler


def sender(sensor: Sensor, sensor_ip: str, stop: threading.Event) -> None:
    rec = sensor.rec
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
    sock.bind((sensor_ip, 0))
    first = op.first_timestamp(rec)
    imu_first = min(int.from_bytes(p[0:8], "little") for p in rec.imu) if rec.imu else 0
    fid = op.frame_id(rec.lidar[0])
    imu_every = max(1, len(rec.lidar) // max(1, len(rec.imu)))
    while not stop.is_set():
        start = time.monotonic()
        with sensor.lock:
            dest = sensor.active.get("udp_dest") or ""
            lport = int(sensor.active.get("udp_port_lidar") or 0)
            iport = int(sensor.active.get("udp_port_imu") or 0)
        if dest and lport:
            base = time.time_ns()
            fid = (fid + 1) & 0xFFFF
            imu_i = 0
            for i, packet in enumerate(rec.lidar):
                sock.sendto(op.restamp_lidar(rec, packet, fid, base, first), (dest, lport))
                sensor.sent["lidar"] += 1
                if iport and i % imu_every == 0 and imu_i < len(rec.imu):
                    sock.sendto(op.restamp_imu(rec.imu[imu_i], base, imu_first), (dest, iport))
                    sensor.sent["imu"] += 1
                    imu_i += 1
                time.sleep(0.0012)
            sensor.sent["frames"] += 1
        stop.wait(max(0.0, FRAME_PERIOD - (time.monotonic() - start)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sensor-ip", required=True)
    ap.add_argument("--http-port", type=int, default=80)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--summary", default="")
    ap.add_argument("--recording", default=str(op.RECORDING))
    ap.add_argument("--firmware", default="",
                    help="firmware version to report, X.Y.Z (default: the recording's, 2.3.0)")
    args = ap.parse_args()

    sensor = Sensor(op.load(Path(args.recording)), args.firmware or None)
    server = ThreadingHTTPServer((args.sensor_ip, args.http_port), make_handler(sensor))
    server.daemon_threads = True
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    threading.Thread(target=server.serve_forever, daemon=True).start()
    tx = threading.Thread(target=sender, args=(sensor, args.sensor_ip, stop), daemon=True)
    tx.start()
    print(f"fake-sensor: OS-2-128 recording at {args.sensor_ip}:{args.http_port}, firmware "
          f"{sensor.image_rev}, for {args.seconds:.0f} s", flush=True)
    stop.wait(args.seconds)
    stop.set()
    tx.join(timeout=5)
    server.shutdown()
    summary = {"firmware": sensor.image_rev, "requests": sensor.requests,
               "initial": sensor.initial, "active": sensor.active, "reinits": sensor.reinits,
               "persisted": sensor.persisted, "sent": sensor.sent}
    print(f"fake-sensor: sent {json.dumps(sensor.sent)}", flush=True)
    if args.summary:
        Path(args.summary).write_text(json.dumps(summary, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
