#!/usr/bin/env python3
"""Environment contract of the Metrolla Ouster driver image (opt-in: METROLLA_DRIVER_CONTRACT=1).

Reads the container's environment, refuses to start on any value it does not understand, renders
the driver's parameter file from the image's own config/driver_params.yaml (the vendor's file, so
every setting the contract does not name keeps the vendor's default) and (subcommand ``run``)
execs the ``os_driver`` node directly, with ``auto_start`` on, so the node is PID 1 and receives
SIGTERM itself (rclcpp ends the node cleanly on SIGINT and SIGTERM).

The legacy image runs ``ros2 launch ouster_ros driver.launch.py``, which drives the node's
lifecycle (configure, activate) from the launch file. The contract uses the node's own
``auto_start`` parameter instead (os_sensor_node.cpp), which requests the same two transitions.

Standard library only: it runs in the image before the driver and in the unit and regression tests
outside the image, where there is no ROS.

Recording playback (RECORDING_FILE): instead of a sensor, the node replays a classic pcap file and
its sensor metadata from /var/lib/metrolla/recordings/ (``os_pcap_driver``: the vendor's os_pcap and
os_cloud components in one process, PID 1 as well). Both files are checked here before anything
starts; no sensor is contacted.

Subcommands:
  run            validate, write the parameter file, exec the driver (the default)
  check [--json] validate and print what ``run`` would write and exec; nothing is started
  selfcheck      for the image build: the vendor parameter file renders, the driver binary exists

Exit codes: 0 ok; 1 refused (a value this image does not understand, nowhere to write, or an
unknown command).
"""

from __future__ import annotations

import difflib
import ipaddress
import json
import os
import re
import stat
import struct
import sys
from collections import Counter
from dataclasses import dataclass, field
from typing import Mapping

PROG = "ouster-driver"
EXIT_OK = 0
EXIT_REFUSED = 1

# Paths inside the image (Dockerfile.jazzy: ROS2_WS=/opt/ros2_ws, COPY . src/, colcon build).
WORKSPACE = "/opt/ros2_ws"
PACKAGE_SHARE = WORKSPACE + "/install/ouster_ros/share/ouster_ros"
VENDOR_PARAMS = PACKAGE_SHARE + "/config/driver_params.yaml"
DRIVER_NODE = WORKSPACE + "/install/ouster_ros/lib/ouster_ros/os_driver"
NODE_NAME = "os_driver"
# Recording playback: a Metrolla executable (metrolla_ouster_pcap/) that loads the vendor's
# os_cloud and os_pcap components (built with BUILD_PCAP=ON) into one process.
PCAP_DRIVER_NODE = WORKSPACE + "/install/metrolla_ouster_pcap/lib/metrolla_ouster_pcap/os_pcap_driver"
PCAP_COMPONENT_LIB = WORKSPACE + "/install/ouster_ros/lib/libos_pcap_component.so"
PCAP_NODE_NAMES = ("os_cloud", "os_pcap")
DEFAULT_NAMESPACE = "ouster"  # driver.launch.py's ouster_ns default: topics /ouster/points ...
DEFAULT_RUN_DIR = "/tmp/ouster"
DEFAULT_ROS_HOME = "/tmp/ros"

# Ouster's factory defaults for the host-side UDP ports (config_params udp_port_lidar 7502 and
# udp_port_imu 7503). The contract always sets both, so the sensor sends to fixed ports a
# firewall can allow; the IMU port is DATA_PORT + 1.
DEFAULT_DATA_PORT = 7502
MIN_PORT = 1024  # the driver runs as a non-root uid with no capability: no port below 1024
MAX_DATA_PORT = 65534  # DATA_PORT + 1 must be a port too
# The SDK reaches the sensor at http://SENSOR_IP/api/v1/... : port 80, fixed in the SDK.
SENSOR_HTTP_PORT = 80

DEFAULT_FRAME_ID = "os_lidar"  # the vendor's lidar_frame and point_cloud_frame
DEFAULT_TOPIC = "points"  # the node's own topic name, relative: /<namespace>/points
PROC_MASK = "PCL|IMU|TLM"  # point clouds, IMU, telemetry; no images, no raw packets, no LaserScan

TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")
# TIME_MODE -> the driver's timestamp_mode parameter.
# host: TIME_FROM_ROS_TIME, the driver stamps with the host's receive time of the first packet of
#       a scan and leaves the sensor's own timestamp_mode as it is.
# sensor/gps/ptp: the driver sets the sensor's timestamp_mode and stamps with the packets' time.
TIME_MODES = {
    "host": "TIME_FROM_ROS_TIME",
    "sensor": "TIME_FROM_INTERNAL_OSC",
    "gps": "TIME_FROM_SYNC_PULSE_IN",
    "ptp": "TIME_FROM_PTP_1588",
}
REFUSED_TIME_MODES = {
    "ntp": "Ouster sensors have no NTP client; use ptp, gps (sync pulse in), sensor or host",
}
DEFAULT_TIME_MODE = "host"

# Recording playback (RECORDING_FILE). The product mounts recordings read-only at this directory.
RECORDINGS_DIR = "/var/lib/metrolla/recordings/"
# Where RECORDINGS_DIR is on this machine's file system: the same path in the image; the tests
# point it at a fixture directory.
RECORDINGS_FS_ROOT = RECORDINGS_DIR
RECORDING_FORMATS = ("pcap",)
MAX_RECORDING_PATH = 255
# RECORDING_STAMPS -> timestamp_mode of the os_cloud component (it stamps; os_pcap only paces the
# packets by their recorded spacing).
# now: TIME_FROM_ROS_TIME, the host clock when the scan's packets arrive (lidar_packet_handler.h:
#      the receive time extrapolated to the scan's first column), so stamps follow the host
#      clock, keep the recorded spacing and never go back, also across a loop.
# recorded: TIME_FROM_INTERNAL_OSC, the packets' own column times as recorded (a loop repeats them).
RECORDING_STAMPS = {"now": "TIME_FROM_ROS_TIME", "recorded": "TIME_FROM_INTERNAL_OSC"}
DEFAULT_RECORDING_STAMPS = "now"
# os_pcap prints a progress line each 1 / progress_update_freq seconds of recording time; once
# every 100 s instead of every second.
PROGRESS_UPDATE_FREQ = 0.01

CONTRACT_SWITCH = "METROLLA_DRIVER_CONTRACT"
CONTRACT_VERSIONS = ("1",)


# --------------------------------------------------------------------------------------------
# Models. The driver reads the model from the sensor itself (sensor_info.prod_line); LIDAR_MODEL
# says which sensor the deployment expects. Ouster's README: OS0, OS1, OS2 and OSDome, firmware
# 2.0 or later.
# --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Model:
    key: str  # normalised name: lowercase letters and digits only
    label: str  # Ouster's name
    family: str
    channels: int | None  # None: any channel count of the family


_FAMILIES = (("os0", "OS0", (32, 64, 128)), ("os1", "OS1", (32, 64, 128)),
             ("os2", "OS2", (32, 64, 128)), ("osdome", "OSDome", (32, 64, 128)))


def normalise_model(value: str) -> str:
    """Lowercase, without an optional 'ouster-' prefix, '-' and '_' removed. Anything else (a
    space, a dot) is kept, so it cannot match a model and the name is refused."""
    key = value.lower()
    if key.startswith("ouster-") or key.startswith("ouster_"):
        key = key[len("ouster-"):]
    return key.replace("-", "").replace("_", "")


def _models() -> dict[str, Model]:
    table: dict[str, Model] = {}
    for key, label, channels in _FAMILIES:
        table[key] = Model(key, label, label, None)
        for n in channels:
            table[f"{key}{n}"] = Model(f"{key}{n}", f"{label}-{n}", label, n)
    return table


MODELS = _models()
# Ouster's product-line spelling (sensor_info.prod_line "OS-1-128", "OS-DOME-128") normalises to
# the same keys, so it is accepted as it is. A beam-configuration suffix ("OS-1-128-U0") is not.


def model_names() -> str:
    names = [m.label.lower() for m in MODELS.values() if m.channels is None]
    with_channels = [m.label.lower() for m in MODELS.values() if m.channels is not None]
    return ", ".join(names) + "; or with the channel count: " + ", ".join(with_channels)


def lookup_model(raw: str) -> Model | str:
    key = normalise_model(raw)
    if key in MODELS:
        return MODELS[key]
    return ("is not an Ouster model this image accepts; accepted (any case, optional 'ouster-' "
            f"prefix, '-' and '_' ignored, no beam-configuration suffix): {model_names()}")


# --------------------------------------------------------------------------------------------
# Environment variables.
# --------------------------------------------------------------------------------------------

REQUIRED = ("LIDAR_MODEL", "SENSOR_IP")
OPTIONAL = ("SENSOR_ID", "DATA_PORT", "DEVICE_PORT", "HOST_IP", "FRAME_ID", "POINTCLOUD_TOPIC",
            "TIME_MODE", "PUBLISH_SCAN", "OUSTER_RUN_DIR", "RECORDING_FILE", "RECORDING_FORMAT",
            "RECORDING_LOOP", "RECORDING_METADATA", "RECORDING_STAMPS")
COMPAT = ("DUAL_LIDAR",)  # only false: one container per sensor
KNOWN = REQUIRED + OPTIONAL + COMPAT
# Names the fleets' .env files and the vendor's launch arguments use. In contract mode they are
# refused with the contract's name, so a compose that switched the contract on but kept an old
# name fails loudly instead of being ignored.
LEGACY = {
    "SENSOR_PORT": "DATA_PORT", "SENSOR_TYPE": "LIDAR_MODEL", "SENSOR_HOSTNAME": "SENSOR_IP",
    "LIDAR_PORT": "DATA_PORT", "IMU_PORT": None, "UDP_DEST": "HOST_IP", "LIDAR_IP": "SENSOR_IP",
    "TIMESTAMP_MODE": "TIME_MODE", "OUSTER_NS": "SENSOR_ID", "LIDAR_MODE": None,
    "UDP_PROFILE_LIDAR": None, "PROC_MASK": None, "PARAMS_FILE": None,
}
LEGACY_WHY = {
    "IMU_PORT": "the IMU port is DATA_PORT + 1 in this contract",
    "LIDAR_MODE": "the contract keeps the sensor's own lidar mode (resolution and rate)",
    "UDP_PROFILE_LIDAR": "the contract keeps the sensor's own packet profile",
    "PROC_MASK": f"the contract publishes {PROC_MASK}",
    "PARAMS_FILE": "the contract renders the parameter file itself",
}
ALIASES = {"SENSOR_MODEL": "LIDAR_MODEL", "LIDAR_TYPE": "LIDAR_MODEL", "FRAME_TOPIC": "POINTCLOUD_TOPIC",
           "TIME_SERVICE": "TIME_MODE", "HOST_ADDRESS": "HOST_IP", "SENSOR_HOST_IP": "HOST_IP",
           "SENSOR_FRAME_ID": "FRAME_ID", "SENSOR_POINTS_TOPIC": "POINTCLOUD_TOPIC",
           "POINT_CLOUD_TOPIC": "POINTCLOUD_TOPIC", "COMPUTER_IP": "HOST_IP"}
STRICT_PREFIXES = ("OUSTER_", "LIDAR_", "SENSOR_", "DATA_", "DEVICE_", "HOST_", "TIME_", "FRAME_",
                   "POINTCLOUD_", "POINT_", "PUBLISH_", "IMU_", "UDP_", "DUAL_", "TIMESTAMP_",
                   "PROC_", "COMPUTER_", "PARAMS_", "RECORDING_")

ACCEPTED = {
    "LIDAR_MODEL": "an Ouster model name such as os1-128, os0 or osdome-128 (the full list is in "
                   "the message when the name is unknown)",
    "SENSOR_IP": "the sensor's own IPv4 address, for example 192.168.1.201",
    "SENSOR_ID": "a lowercase letter then up to 30 lowercase letters, digits or single '_'",
    "DATA_PORT": f"a UDP port {MIN_PORT}-{MAX_DATA_PORT} (default {DEFAULT_DATA_PORT}; the IMU "
                 "port is DATA_PORT + 1)",
    "DEVICE_PORT": f"{SENSOR_HTTP_PORT} (the sensor's HTTP API port, fixed in the Ouster SDK)",
    "HOST_IP": "the host's IPv4 address on the sensor network, optionally with /1-/32",
    "FRAME_ID": "letters, digits and '_', not starting with a digit (default "
                f"{DEFAULT_FRAME_ID}, or <SENSOR_ID>_{DEFAULT_FRAME_ID} with SENSOR_ID)",
    "POINTCLOUD_TOPIC": f"a ROS topic name (default {DEFAULT_TOPIC})",
    "TIME_MODE": f"host, sensor, gps or ptp (default {DEFAULT_TIME_MODE})",
    "PUBLISH_SCAN": "0, false, no or off (the contract publishes no LaserScan)",
    "OUSTER_RUN_DIR": f"an absolute directory path (default {DEFAULT_RUN_DIR})",
    "RECORDING_FILE": f"the absolute path of a classic pcap file under {RECORDINGS_DIR}",
    "RECORDING_FORMAT": "pcap (with RECORDING_FILE)",
    "RECORDING_LOOP": "1 (loop, the default) or 0 (play once), with RECORDING_FILE",
    "RECORDING_METADATA": f"the absolute path of the recording's sensor metadata JSON under "
                          f"{RECORDINGS_DIR}, with RECORDING_FILE",
    "RECORDING_STAMPS": "now (the default) or recorded, with RECORDING_FILE",
}

_PORT_RE = re.compile(r"[1-9][0-9]{0,4}")
_OCTET = r"(?:25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])"
_IPV4_RE = re.compile(rf"{_OCTET}\.{_OCTET}\.{_OCTET}\.{_OCTET}")
_PREFIX_RE = re.compile(r"[1-9]|[12][0-9]|3[0-2]")
_SENSOR_ID_RE = re.compile(r"[a-z][a-z0-9_]{0,30}")  # metrolla-edge deployment schema, sensors[].id
_FRAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,63}")
_TOPIC_RE = re.compile(r"/?[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*")
_RUN_DIR_RE = re.compile(r"/[A-Za-z0-9_./-]*")
_RECORDING_RE = re.compile(re.escape(RECORDINGS_DIR) + r"[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*")


@dataclass
class Recording:
    file: str
    format: str
    loop: bool
    metadata: str
    stamps: str
    lidar_port: int = 0  # from the metadata
    imu_port: int = 0
    metadata_format: str = ""  # legacy (flat) or current
    prod_line: str = ""
    facts: dict = field(default_factory=dict)  # what the pcap check found
    lidar_packet_bytes: int | None = None  # from the metadata's data format and profile
    imu_packet_bytes: int | None = None  # 48 with the LEGACY IMU profile
    # Ports the metadata does not have (absent or null), inferred from the recording; the
    # metadata is then passed to the node as a derived copy with the ports added (derived_json).
    ports_inferred: tuple[str, ...] = ()
    derived_json: str = ""
    _meta: dict = field(default_factory=dict, repr=False)
    _port_section: str = ""  # "" (legacy: top level) or "config_params"

    @property
    def timestamp_mode(self) -> str:
        return RECORDING_STAMPS[self.stamps]


@dataclass
class Settings:
    model: Model
    sensor_ip: str | None  # None only in recording mode
    sensor_id: str | None
    data_port: int
    host_ip: str | None  # as given, maybe with /prefix
    frame_id: str
    topic: str
    time_mode: str
    run_dir: str
    sources: dict[str, str] = field(default_factory=dict)
    recording: Recording | None = None

    @property
    def imu_port(self) -> int:
        return self.recording.imu_port if self.recording else self.data_port + 1

    @property
    def namespace(self) -> str:
        return "/" + (self.sensor_id or DEFAULT_NAMESPACE)

    @property
    def node_fqn(self) -> str:
        """The node that publishes the point cloud."""
        return self.namespace + "/" + (PCAP_NODE_NAMES[0] if self.recording else NODE_NAME)

    @property
    def timestamp_mode(self) -> str:
        return self.recording.timestamp_mode if self.recording else TIME_MODES[self.time_mode]

    @property
    def topic_fqn(self) -> str:
        return self.topic if self.topic.startswith("/") else self.namespace + "/" + self.topic

    @property
    def sensor_frame(self) -> str:
        return f"{self.sensor_id}_os_sensor" if self.sensor_id else "os_sensor"

    @property
    def imu_frame(self) -> str:
        return f"{self.sensor_id}_os_imu" if self.sensor_id else "os_imu"

    @property
    def params_path(self) -> str:
        return self.run_dir.rstrip("/") + "/driver_params.yaml"

    @property
    def metadata_path(self) -> str:
        """Live: where the driver writes the sensor's metadata. Recording: the file it reads, the
        mounted one or, with ports inferred from the recording, the derived copy in the run
        directory."""
        if self.recording and not self.recording.derived_json:
            return self.recording.metadata
        return self.run_dir.rstrip("/") + "/metadata.json"


class Refused(Exception):
    def __init__(self, problems: list[str]):
        super().__init__("\n".join(problems))
        self.problems = problems


class BrokenImage(Exception):
    """The image's own files do not have the shape this script expects (a build problem)."""


def shown(value: str) -> str:
    text = value if len(value) <= 64 else value[:61] + "..."
    if text.isprintable() and text.isascii():
        return "'" + text + "'"
    return ascii(text)


def _ipv4(name: str, value: str, problems: list[str], what: str) -> ipaddress.IPv4Address | None:
    if not _IPV4_RE.fullmatch(value):
        problems.append(f"{name}={shown(value)} is not an IPv4 address; accepted: {what} in dotted "
                        "decimal without leading zeros, for example 192.168.1.201")
        return None
    address = ipaddress.IPv4Address(value)
    if address.is_unspecified or address.is_multicast or address.is_reserved or \
            address == ipaddress.IPv4Address("255.255.255.255"):
        problems.append(f"{name}={shown(value)} is not a unicast address; accepted: {what}, not "
                        "0.0.0.0, multicast (224-239.x.x.x), 240.x.x.x and above or broadcast")
        return None
    return address


def _bool(name: str, value: str, problems: list[str], default_text: str) -> bool | None:
    word = value.lower()
    if word in TRUE_WORDS:
        return True
    if word in FALSE_WORDS:
        return False
    problems.append(f"{name}={shown(value)} is not a boolean; accepted: {', '.join(TRUE_WORDS)} or "
                    f"{', '.join(FALSE_WORDS)}, in any case ({default_text})")
    return None


def parse(env: Mapping[str, str]) -> Settings:
    """Validate the environment. Raises Refused with one line per problem."""
    problems: list[str] = []
    sources: dict[str, str] = {}

    def get(name: str) -> str | None:
        value = env.get(name)
        sources[name] = "default" if value is None else "env"
        return value

    switch = env.get(CONTRACT_SWITCH)
    if switch not in CONTRACT_VERSIONS:
        problems.append(f"{CONTRACT_SWITCH}={shown(switch or '')} is not a contract version this "
                        f"image knows; accepted: {', '.join(CONTRACT_VERSIONS)} (or unset or 0 for "
                        "the legacy entrypoint)")

    for name in REQUIRED + OPTIONAL:  # an empty DUAL_LIDAR means false, as in the other images
        if name in env and env[name] == "":
            problems.append(f"{name} is set but empty; accepted: {ACCEPTED[name]}"
                            + ("" if name in REQUIRED else ", or unset it for the default"))
    present = {k: v for k, v in env.items() if k in KNOWN and v != ""}
    # Recording playback: SENSOR_IP is optional then (accepted and checked, never contacted).
    recording_mode = "RECORDING_FILE" in env

    # LIDAR_MODEL
    model = None
    if "LIDAR_MODEL" not in env:
        problems.append("LIDAR_MODEL is not set; accepted (any case, optional 'ouster-' prefix, "
                        f"'-' and '_' ignored): {model_names()}")
    elif "LIDAR_MODEL" in present:
        found = lookup_model(present["LIDAR_MODEL"])
        if isinstance(found, str):
            problems.append(f"LIDAR_MODEL={shown(present['LIDAR_MODEL'])} {found}")
        else:
            model = found
    get("LIDAR_MODEL")

    # SENSOR_IP
    sensor = None
    if "SENSOR_IP" not in env and not recording_mode:
        problems.append("SENSOR_IP is not set; accepted: the sensor's own IPv4 address, for example "
                        "192.168.1.201 (the driver configures the sensor over HTTP at that "
                        "address and reads its calibration from it)")
    elif "SENSOR_IP" in present:
        sensor = _ipv4("SENSOR_IP", present["SENSOR_IP"], problems, "the sensor's own IPv4 address")
    get("SENSOR_IP")

    # SENSOR_ID
    sensor_id = None
    value = get("SENSOR_ID")
    if value:
        if not _SENSOR_ID_RE.fullmatch(value) or "__" in value:
            problems.append(f"SENSOR_ID={shown(value)} is not a sensor id; accepted: 1-31 characters, "
                            "a lowercase letter then lowercase letters, digits or single '_' (it "
                            "becomes the node's ROS namespace)")
        else:
            sensor_id = value

    # DATA_PORT
    data_port = DEFAULT_DATA_PORT
    data_port_set = None  # DATA_PORT as given and valid
    value = get("DATA_PORT")
    if value:
        if not _PORT_RE.fullmatch(value) or not MIN_PORT <= int(value) <= MAX_DATA_PORT:
            problems.append(f"DATA_PORT={shown(value)} is not a usable port; accepted: a whole "
                            f"number {MIN_PORT}-{MAX_DATA_PORT} without leading zeros (the UDP port "
                            f"the sensor sends lidar data to, default {DEFAULT_DATA_PORT}; IMU data "
                            "goes to DATA_PORT + 1)")
        else:
            data_port = data_port_set = int(value)

    # DEVICE_PORT: only the fixed HTTP port is accepted, so a uniform generator can pass it.
    value = get("DEVICE_PORT")
    if value and value != str(SENSOR_HTTP_PORT):
        problems.append(f"DEVICE_PORT={shown(value)} cannot be changed for Ouster sensors; accepted: "
                        f"{SENSOR_HTTP_PORT} or unset (the driver configures the sensor through its "
                        f"HTTP API, http://SENSOR_IP/api/v1/..., port {SENSOR_HTTP_PORT} fixed in "
                        "the Ouster SDK)")

    # HOST_IP
    host_ip = None
    value = get("HOST_IP")
    if value:
        address, _, prefix = value.partition("/")
        if "/" in value and not _PREFIX_RE.fullmatch(prefix):
            problems.append(f"HOST_IP={shown(value)} has no usable prefix length; accepted: the "
                            "host's IPv4 address on the sensor network, optionally with /1-/32, for "
                            "example 192.168.1.100/24")
        else:
            host = _ipv4("HOST_IP", address, problems,
                         "the host's IPv4 address on the sensor network (optionally with /1-/32)")
            if host is not None:
                host_ip = value
                if sensor is not None and host == sensor:
                    problems.append(f"HOST_IP={shown(value)} is the sensor's own address; accepted: "
                                    "the host's address on the sensor network")
                    host_ip = None
                elif sensor is not None and prefix:
                    network = ipaddress.IPv4Interface(value).network
                    if sensor not in network:
                        problems.append(f"HOST_IP={shown(value)}: the sensor at {sensor} is not in "
                                        f"the host's subnet {network}; accepted: a host address in "
                                        "the sensor's subnet")
                        host_ip = None

    # FRAME_ID. Without SENSOR_ID the vendor's frame names; with it, every frame this node
    # publishes is prefixed with the id, so two sensors never publish the same TF frame.
    frame_id = f"{sensor_id}_{DEFAULT_FRAME_ID}" if sensor_id else DEFAULT_FRAME_ID
    value = get("FRAME_ID")
    if value:
        if not _FRAME_RE.fullmatch(value):
            problems.append(f"FRAME_ID={shown(value)} is not a frame id; accepted: 1-64 characters, "
                            "letters, digits and '_', not starting with a digit (default "
                            f"{DEFAULT_FRAME_ID}, or <SENSOR_ID>_{DEFAULT_FRAME_ID} with SENSOR_ID)")
        else:
            frame_id = value
            derived = {f"{sensor_id}_os_sensor" if sensor_id else "os_sensor",
                       f"{sensor_id}_os_imu" if sensor_id else "os_imu"}
            if value in derived:
                problems.append(f"FRAME_ID={shown(value)} is the name of the sensor's housing or IMU "
                                f"frame in this image ({', '.join(sorted(derived))}); accepted: "
                                "another name")

    # POINTCLOUD_TOPIC
    topic = DEFAULT_TOPIC
    value = get("POINTCLOUD_TOPIC")
    if value:
        if not _TOPIC_RE.fullmatch(value) or "__" in value or len(value) > 200:
            problems.append(f"POINTCLOUD_TOPIC={shown(value)} is not a ROS topic name; accepted: "
                            "'/'-separated tokens of letters, digits and single '_', each starting "
                            "with a letter, absolute (/x) or relative to the node's namespace "
                            f"(default {DEFAULT_TOPIC})")
        else:
            topic = value

    # TIME_MODE
    time_mode = DEFAULT_TIME_MODE
    value = get("TIME_MODE")
    if value:
        word = value.lower()
        if recording_mode and word != DEFAULT_TIME_MODE:
            problems.append(f"TIME_MODE={shown(value)} is not used with RECORDING_FILE: a "
                            "recording's stamps are chosen by RECORDING_STAMPS (now: the host "
                            "clock, the default; recorded: the packets' time as recorded); "
                            f"accepted: unset or {DEFAULT_TIME_MODE}")
        elif word in REFUSED_TIME_MODES:
            problems.append(f"TIME_MODE={shown(value)} is not available: "
                            f"{REFUSED_TIME_MODES[word]}")
        elif word not in TIME_MODES:
            problems.append(f"TIME_MODE={shown(value)} is not a time mode; accepted, any case: host "
                            "(the default: stamp with the host's receive time, the sensor's own "
                            "time source is left as it is), sensor (the sensor's internal clock), "
                            "gps (sync pulse in) or ptp (IEEE 1588); sensor, gps and ptp set the "
                            "sensor's timestamp_mode")
        else:
            time_mode = word

    # PUBLISH_SCAN
    value = get("PUBLISH_SCAN")
    if value:
        flag = _bool("PUBLISH_SCAN", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"PUBLISH_SCAN={shown(value)} is not supported with {CONTRACT_SWITCH}; "
                            "accepted: unset or false. The contract publishes PointCloud2 and IMU "
                            "only")

    # OUSTER_RUN_DIR
    run_dir = DEFAULT_RUN_DIR
    value = get("OUSTER_RUN_DIR")
    if value:
        if not _RUN_DIR_RE.fullmatch(value) or "/../" in value + "/":
            problems.append(f"OUSTER_RUN_DIR={shown(value)} is not an absolute directory path; "
                            "accepted: an absolute path of letters, digits, '_', '.', '-' and '/' "
                            f"(default {DEFAULT_RUN_DIR})")
        else:
            run_dir = value

    # DUAL_LIDAR
    value = env.get("DUAL_LIDAR")
    if value:
        flag = _bool("DUAL_LIDAR", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"DUAL_LIDAR={shown(value)} is not supported with {CONTRACT_SWITCH}; "
                            "accepted: unset or false. Run one container per Ouster sensor")

    recording = parse_recording(env, get, recording_mode, data_port_set, problems)
    if recording is not None:
        data_port = recording.lidar_port

    # Unknown variables under this image's prefixes, and the legacy names.
    for name in sorted(env):
        if name in KNOWN:
            continue
        if name in LEGACY:
            instead = LEGACY[name]
            what = f"use {instead}" if instead else LEGACY_WHY[name] + "; remove it"
            problems.append(f"{name} is a legacy name and is not read with {CONTRACT_SWITCH}=1; "
                            f"{what}")
            continue
        if not name.startswith(STRICT_PREFIXES):
            continue
        close = [ALIASES[name]] if name in ALIASES else difflib.get_close_matches(name, KNOWN, n=1,
                                                                                    cutoff=0.6)
        hint = f" (did you mean {close[0]}?)" if close else ""
        problems.append(f"{name} is not a variable this image knows{hint}; accepted: "
                        f"{', '.join(KNOWN)}")

    if problems:
        raise Refused(problems)
    assert model is not None and (sensor is not None or recording is not None)
    return Settings(model=model, sensor_ip=None if sensor is None else str(sensor),
                    sensor_id=sensor_id, data_port=data_port, host_ip=host_ip, frame_id=frame_id,
                    topic=topic, time_mode=time_mode, run_dir=run_dir, sources=sources,
                    recording=recording)


# --------------------------------------------------------------------------------------------
# Recording playback: RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP, RECORDING_METADATA,
# RECORDING_STAMPS. Both files are checked before the node starts, because the node itself logs a
# file it cannot use and keeps running without data (os_pcap_node.cpp: a metadata parse error is
# logged and ignored; packets to a port the metadata does not name are dropped with a warning).
# --------------------------------------------------------------------------------------------


def parse_recording(env: Mapping[str, str], get, recording_mode: bool, data_port: int | None,
                    problems: list[str]) -> Recording | None:
    rec_file = get("RECORDING_FILE")
    rec_format = get("RECORDING_FORMAT")
    rec_loop = get("RECORDING_LOOP")
    rec_meta = get("RECORDING_METADATA")
    rec_stamps = get("RECORDING_STAMPS")

    def path_ok(name: str, value: str | None, example: str) -> bool:
        if not value:
            return False
        if not _RECORDING_RE.fullmatch(value) or \
                any(part in (".", "..") for part in value.split("/")):
            problems.append(f"{name}={shown(value)} is not a recording path; accepted: an absolute "
                            f"path under {RECORDINGS_DIR} of letters, digits, '_', '.', '-' and "
                            f"'/', without '.' or '..' components, for example "
                            f"{RECORDINGS_DIR}{example}")
            return False
        if len(value) > MAX_RECORDING_PATH:
            problems.append(f"{name}={shown(value)} is {len(value)} characters long; accepted: a "
                            f"path of at most {MAX_RECORDING_PATH} characters")
            return False
        return True

    file_ok = path_ok("RECORDING_FILE", rec_file, "dock_west.pcap")

    def without_file(name: str, value: str | None) -> bool:
        if value and not recording_mode:
            problems.append(f"{name}={shown(value)} is set without RECORDING_FILE; accepted: unset, "
                            "or together with RECORDING_FILE")
            return True
        return False

    fmt = None
    if not without_file("RECORDING_FORMAT", rec_format):
        if rec_format:
            word = rec_format.lower()
            if word == "pcapng":
                problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not supported: the driver "
                                "reads classic pcap only; accepted: pcap. Convert on the host: "
                                "editcap -F pcap IN.pcapng OUT.pcap")
            elif word not in RECORDING_FORMATS:
                problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not a recording format "
                                "this image reads; accepted: pcap (classic pcap; convert pcapng on "
                                "the host with editcap -F pcap)")
            else:
                fmt = word
        elif rec_file:
            problems.append("RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap")

    loop = True
    if not without_file("RECORDING_LOOP", rec_loop) and rec_loop:
        if rec_loop not in ("0", "1"):
            problems.append(f"RECORDING_LOOP={shown(rec_loop)} is not 1 or 0; accepted: 1 (play the "
                            "file in a loop, the default) or 0 (play it once, then the node exits "
                            "with 0)")
        else:
            loop = rec_loop == "1"

    stamps = DEFAULT_RECORDING_STAMPS
    if not without_file("RECORDING_STAMPS", rec_stamps) and rec_stamps:
        if rec_stamps not in RECORDING_STAMPS:
            problems.append(f"RECORDING_STAMPS={shown(rec_stamps)} is not a stamp source; accepted: "
                            "now (the default: the host clock at replay, recorded spacing kept, "
                            "never going back at a loop) or recorded (the packets' time as "
                            "recorded)")
        else:
            stamps = rec_stamps

    meta_ok = False
    if not without_file("RECORDING_METADATA", rec_meta):
        if rec_meta:
            meta_ok = path_ok("RECORDING_METADATA", rec_meta, "dock_west.json")
        elif rec_file:
            problems.append("RECORDING_METADATA is not set; accepted with RECORDING_FILE: the "
                            f"absolute path of the recording's sensor metadata JSON under "
                            f"{RECORDINGS_DIR} (the file the driver wrote or the SDK saved with "
                            "the recording)")

    if not (file_ok and fmt and meta_ok):
        return None
    assert rec_file and rec_meta
    recording = Recording(file=rec_file, format=fmt, loop=loop, metadata=rec_meta, stamps=stamps)
    found = inspect_metadata(rec_meta, recording)
    if found:
        problems += found
        return None
    if recording.ports_inferred:
        found = infer_ports(rec_file, recording)
        if found:
            problems += found
            return None
    if data_port is not None and data_port != recording.lidar_port:
        if "lidar" in recording.ports_inferred:
            problems.append(f"DATA_PORT={data_port} is not the recording's lidar port: "
                            f"RECORDING_METADATA={shown(rec_meta)} has no udp_port_lidar and "
                            f"RECORDING_FILE={shown(rec_file)} carries the lidar packets "
                            f"({recording.lidar_packet_bytes} bytes) to port "
                            f"{recording.lidar_port}; accepted: DATA_PORT={recording.lidar_port} "
                            "or unset")
        else:
            problems.append(f"DATA_PORT={data_port} is not the recording's lidar port: "
                            f"RECORDING_METADATA={shown(rec_meta)} says udp_port_lidar "
                            f"{recording.lidar_port}; accepted: DATA_PORT={recording.lidar_port} "
                            "or unset (in recording mode the ports come from the metadata)")
        return None
    found, facts = inspect_pcap(rec_file, recording.lidar_port)
    recording.facts.update(facts)
    if found:
        problems += found
        return None
    if recording.ports_inferred:
        recording.derived_json = derived_metadata(recording)
    return recording


def _fs_path(path: str) -> str:
    return RECORDINGS_FS_ROOT.rstrip("/") + "/" + path[len(RECORDINGS_DIR):]


def _open_recording(name: str, path: str, what: str):
    """(problems, open binary file) for a path under RECORDINGS_DIR."""
    fs_path = _fs_path(path)
    root = os.path.realpath(RECORDINGS_FS_ROOT)
    real = os.path.realpath(fs_path)
    if not os.path.lexists(fs_path):
        return [f"{name} does not exist; accepted: {what} mounted at {RECORDINGS_DIR} (for "
                "example a read-only bind mount of the host's recordings directory)"], None
    if not real.startswith(root.rstrip("/") + "/"):
        return [f"{name} is a link out of {RECORDINGS_DIR}; accepted: a file inside it"], None
    try:
        info = os.stat(real)
    except OSError as exc:
        return [f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a "
                "regular file readable by the driver's user"], None
    if not stat.S_ISREG(info.st_mode):
        return [f"{name} is not a regular file; accepted: {what}"], None
    try:
        return [], open(real, "rb")
    except OSError as exc:
        return [f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a "
                "regular file readable by the driver's user (for example mode 0644)"], None


# The Ouster SDK's test for the current (non-legacy) metadata format (ouster_client/src/
# metadata.cpp, NONLEGACY_METADATA_FIELDS): all seven sections, or none (legacy, flat). Some but
# not all is a critical parse error there.
CURRENT_METADATA_SECTIONS = ("sensor_info", "beam_intrinsics", "imu_intrinsics",
                             "lidar_intrinsics", "config_params", "lidar_data_format",
                             "calibration_status")
MAX_METADATA_BYTES = 16 * 1024 * 1024


def _int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def inspect_metadata(path: str, rec: Recording) -> list[str]:
    """Problems with the metadata file (one line each, naming RECORDING_METADATA); fills the
    recording's ports, format and product line. Checks what the SDK needs to read the packets:
    the data format, the beam angles and the UDP ports, in the legacy or the current layout."""
    name = f"RECORDING_METADATA={shown(path)}"
    problems, handle = _open_recording(name, path, "the recording's sensor metadata JSON")
    if handle is None:
        return problems
    with handle:
        data = handle.read(MAX_METADATA_BYTES + 1)
    if len(data) > MAX_METADATA_BYTES:
        return [f"{name} is larger than {MAX_METADATA_BYTES // (1024 * 1024)} MiB; accepted: an "
                "Ouster sensor metadata JSON file (a few hundred KiB)"]
    try:
        meta = json.loads(data.decode("utf-8"))
    except UnicodeDecodeError:
        return [f"{name} is not UTF-8 text; accepted: an Ouster sensor metadata JSON file"]
    except json.JSONDecodeError as exc:
        return [f"{name} is not JSON ({exc.msg} at line {exc.lineno} column {exc.colno}); "
                "accepted: an Ouster sensor metadata JSON file"]
    if not isinstance(meta, dict):
        return [f"{name} is JSON but not an object; accepted: an Ouster sensor metadata JSON file"]
    present = [s for s in CURRENT_METADATA_SECTIONS if s in meta]
    if present and len(present) < len(CURRENT_METADATA_SECTIONS):
        missing = [s for s in CURRENT_METADATA_SECTIONS if s not in meta]
        return [f"{name} has some of the current metadata format's sections but not "
                f"{', '.join(missing)}; the Ouster SDK refuses such a file. Accepted: the legacy "
                "(flat) format or the current one with all of "
                + ", ".join(CURRENT_METADATA_SECTIONS)]
    if present:
        rec.metadata_format = "current"
        prefix = {"cfg": "config_params.", "fmt": "lidar_data_format", "beam": "beam_intrinsics.",
                  "info": "sensor_info."}
        cfg, fmt = meta["config_params"], meta["lidar_data_format"]
        beams, info = meta["beam_intrinsics"], meta["sensor_info"]
    else:
        rec.metadata_format = "legacy"
        prefix = {"cfg": "", "fmt": "data_format", "beam": "", "info": ""}
        cfg, fmt, beams, info = meta, meta.get("data_format"), meta, meta
    out = []
    for section, obj in (("config_params", cfg), (prefix["fmt"], fmt), ("beam_intrinsics", beams),
                         ("sensor_info", info)):
        if not isinstance(obj, dict):
            out.append(f"{name} has no {section} object; accepted: an Ouster sensor metadata JSON "
                       f"file ({rec.metadata_format} format)")
    if out:
        return out
    assert isinstance(fmt, dict)
    rows = fmt.get("pixels_per_column")
    for key in ("pixels_per_column", "columns_per_frame", "columns_per_packet"):
        if not _int(fmt.get(key)) or fmt[key] <= 0:
            out.append(f"{name}: {prefix['fmt']}.{key} is {json.dumps(fmt.get(key))}; accepted: a "
                       "positive whole number")
    rows = rows if _int(rows) and rows > 0 else None
    lists = [(fmt, prefix["fmt"] + ".", "pixel_shift_by_row"),
             (beams, prefix["beam"], "beam_altitude_angles"),
             (beams, prefix["beam"], "beam_azimuth_angles")]
    for obj, where, key in lists:
        value = obj.get(key)
        if not isinstance(value, list) or not all(isinstance(v, (int, float)) and
                                                  not isinstance(v, bool) for v in value):
            out.append(f"{name}: {where}{key} is missing or not a list of numbers; accepted: one "
                       "number per row (pixels_per_column)")
        elif rows is not None and len(value) != rows:
            out.append(f"{name}: {where}{key} has {len(value)} entries for {rows} rows "
                       "(pixels_per_column); accepted: one per row")
    # Ports: absent or null ones are inferred from the recording (infer_ports); an explicit 0
    # lidar port means lidar data was off and is refused.
    lidar, imu = cfg.get("udp_port_lidar"), cfg.get("udp_port_imu")
    inferred = []
    if lidar is None:
        inferred.append("lidar")
    elif not _int(lidar) or not 1 <= lidar <= 65535:
        out.append(f"{name}: {prefix['cfg']}udp_port_lidar is {json.dumps(lidar)}; accepted: the "
                   "UDP port 1-65535 the sensor sent lidar data to (the driver replays the packets "
                   "to that port only; 0 means lidar data was off), or no udp_port_lidar (then "
                   "the port is inferred from the recording)")
    if imu is None:
        inferred.append("imu")
    elif not _int(imu) or not 0 <= imu <= 65535:
        out.append(f"{name}: {prefix['cfg']}udp_port_imu is {json.dumps(imu)}; accepted: the UDP "
                   "port 0-65535 the sensor sent IMU data to, or no udp_port_imu")
    if rec.metadata_format == "current" and cfg.get("udp_dest") == "":
        out.append(f"{name}: config_params.udp_dest is empty, which the Ouster SDK reads as lidar "
                   "data switched off (no cloud would be published); accepted: the metadata of a "
                   "sensor that was sending data (udp_dest set)")
    if not out:
        rec.lidar_packet_bytes, rec.imu_packet_bytes, why = packet_sizes(fmt)
        if inferred and rec.lidar_packet_bytes is None:
            out.append(f"{name} has no {prefix['cfg']}udp_port_{inferred[0]} and {why}, so the "
                       "port cannot be inferred from the recording; accepted: metadata with "
                       "udp_port_lidar and udp_port_imu, or a profile this image can size: "
                       + ", ".join(sorted(PROFILE_PIXEL_BYTES)))
    if out:
        return out
    rec.lidar_port = lidar if lidar is not None else 0
    rec.imu_port = imu if imu is not None else 0
    rec.ports_inferred = tuple(inferred)
    rec._meta, rec._port_section = meta, ("config_params" if present else "")
    prod_line = info.get("prod_line")
    rec.prod_line = prod_line if isinstance(prod_line, str) else ""
    return []


# Bytes per pixel of each lidar profile, and the packet layout around them (the SDK's
# ouster_client/src/parsing.cpp: the profile table and PacketFormat::Impl). LEGACY: no packet
# header or footer, 16-byte column header, 4-byte column footer; the others: 32-byte packet
# header and footer, 12-byte column header.
PROFILE_PIXEL_BYTES = {
    "LEGACY": 12, "RNG19_RFL8_SIG16_NIR16_DUAL": 16, "RNG19_RFL8_SIG16_NIR16": 12,
    "RNG15_RFL8_NIR8": 4, "FIVE_WORD_PIXEL": 20, "FUSA_RNG15_RFL8_NIR8_DUAL": 8,
    "RNG15_RFL8_NIR8_DUAL": 8, "RNG15_RFL8_NIR8_ZONE16": 8, "RNG19_RFL8_SIG16_NIR16_ZONE16": 12,
    "RNG15_RFL8_WIN8": 4, "RNG19_RFL8_SIG16_NIR16_RGB16": 16,
    "RNG19_RFL8_SIG16_NIR16_RGB16_DUAL": 20,
}
LEGACY_IMU_PACKET_BYTES = 48
# How many UDP datagrams (unfragmented or first fragments) the port inference reads at most.
INFERENCE_DATAGRAMS = 512


def packet_sizes(fmt: dict) -> tuple[int | None, int | None, str]:
    """(lidar packet bytes, IMU packet bytes or None, why the lidar size is unknown) from a
    metadata data format. Without udp_profile_lidar / udp_profile_imu the SDK takes LEGACY (old
    firmware writes neither)."""
    lidar_profile = fmt.get("udp_profile_lidar", "LEGACY")
    imu_profile = fmt.get("udp_profile_imu", "LEGACY")
    imu = LEGACY_IMU_PACKET_BYTES if imu_profile == "LEGACY" else None
    if lidar_profile not in PROFILE_PIXEL_BYTES:
        return None, imu, f"its lidar profile {json.dumps(lidar_profile)} is not one this image can size"
    rows, cols = fmt["pixels_per_column"], fmt["columns_per_packet"]
    if lidar_profile == "LEGACY":
        return cols * (16 + rows * PROFILE_PIXEL_BYTES["LEGACY"] + 4), imu, ""
    return 32 + cols * (12 + rows * PROFILE_PIXEL_BYTES[lidar_profile]) + 32, imu, ""


def infer_ports(path: str, rec: Recording) -> list[str]:
    """The ports the metadata does not have, from the recording: the lidar port is the one
    destination port whose datagrams are the metadata's lidar packet size; the IMU port the one
    other port with LEGACY IMU packets (48 bytes), or none. Reads at most INFERENCE_DATAGRAMS
    datagrams (sizes from the UDP header, so first fragments count with the whole datagram's
    size) within SCAN_BYTES."""
    name = f"RECORDING_FILE={shown(path)}"
    problems, opened = _open_pcap(name, path)
    if opened is None:
        return problems
    handle, order, linktype, _ = opened
    sizes: Counter[tuple[int, int]] = Counter()
    with handle:
        try:
            for port, length, _short in _udp_datagrams(handle, order, linktype, SCAN_BYTES):
                sizes[(port, length)] += 1
                if sum(sizes.values()) >= INFERENCE_DATAGRAMS:
                    break
        except _Damaged as exc:
            return [f"{name}: record {exc.record} claims {exc.caplen} bytes, more than libpcap "
                    f"reads ({MAX_CAPLEN}); a damaged file"]
    found = ", ".join(f"{p} ({n} x {b} bytes)" for (p, b), n in sizes.most_common(8)) or "none"
    lidar_size, imu_size = rec.lidar_packet_bytes, rec.imu_packet_bytes
    meta = f"RECORDING_METADATA={shown(rec.metadata)}"
    out = []
    lidar_ports = sorted({p for p, b in sizes if b == lidar_size})
    if "lidar" in rec.ports_inferred:
        if len(lidar_ports) != 1:
            what = "no destination port" if not lidar_ports else \
                f"{len(lidar_ports)} destination ports ({', '.join(map(str, lidar_ports))})"
            return [f"{name}: {meta} has no udp_port_lidar, and {what} in the recording carries "
                    f"datagrams of its lidar packet size ({lidar_size} bytes), so the lidar port "
                    f"cannot be inferred; datagrams found (port, count x size): {found}. "
                    "Accepted: a recording with exactly one such port, or metadata with "
                    "udp_port_lidar"]
        rec.lidar_port = lidar_ports[0]
    if "imu" in rec.ports_inferred:
        imu_ports = sorted({p for p, b in sizes if b == imu_size and p != rec.lidar_port}) \
            if imu_size else []
        if len(imu_ports) > 1:
            out.append(f"{name}: {meta} has no udp_port_imu, and {len(imu_ports)} destination "
                       f"ports ({', '.join(map(str, imu_ports))}) carry datagrams of the IMU packet "
                       f"size ({imu_size} bytes), so the IMU port cannot be inferred; datagrams "
                       f"found (port, count x size): {found}. Accepted: one such port or none, or "
                       "metadata with udp_port_imu")
        else:
            rec.imu_port = imu_ports[0] if imu_ports else 0
    rec.facts["ports_inferred"] = {"lidar": rec.lidar_port, "lidar_packet_bytes": lidar_size,
                                   "imu": rec.imu_port or None, "datagrams_read": sum(sizes.values())}
    return out


def derived_metadata(rec: Recording) -> str:
    """The metadata with the inferred ports added in its own format (top level in the legacy
    format, config_params in the current one); everything else as it is."""
    meta = json.loads(json.dumps(rec._meta))
    section = meta[rec._port_section] if rec._port_section else meta
    section["udp_port_lidar"] = rec.lidar_port
    section["udp_port_imu"] = rec.imu_port
    return json.dumps(meta, indent=2) + "\n"


# The pcap reader is the SDK's PcapReader (ouster_pcap/src/pcap.cpp): libtins' FileSniffer over
# libpcap's pcap_open_offline, which reads classic pcap in either byte order and with microsecond
# or nanosecond timestamps (libpcap scales nanoseconds to microseconds), and reassembles IPv4
# fragments. libpcap would read pcapng too; the contract takes classic pcap only (RECORDING_FORMAT).
PCAP_MAGICS = {
    b"\xd4\xc3\xb2\xa1": ("<", "microsecond"),
    b"\xa1\xb2\xc3\xd4": (">", "microsecond"),
    b"\x4d\x3c\xb2\xa1": ("<", "nanosecond"),
    b"\xa1\xb2\x3c\x4d": (">", "nanosecond"),
}
PCAPNG_MAGIC = b"\x0a\x0d\x0d\x0a"
PCAP_HEADER_BYTES = 24
PCAP_RECORD_BYTES = 16
LINKTYPES = {1: "Ethernet", 113: "Linux cooked capture"}  # what the SDK writes and reads back
MAX_CAPLEN = 262144  # libpcap's largest snap length; a longer record means a damaged file
SCAN_BYTES = 64 * 1024 * 1024  # the check reads at most this much of the file
ENOUGH_LIDAR_PACKETS = 16  # the check stops once it has seen this many to the lidar port


def _ip_offset(linktype: int, frame: bytes) -> int | None:
    """Offset of the IPv4 or IPv6 header in a frame, or None."""
    if linktype == 1:
        if len(frame) < 14:
            return None
        ether_type, off = struct.unpack_from("!H", frame, 12)[0], 14
        if ether_type == 0x8100:  # one VLAN tag
            if len(frame) < 18:
                return None
            ether_type, off = struct.unpack_from("!H", frame, 16)[0], 18
    else:  # Linux cooked capture: protocol at bytes 14-15
        if len(frame) < 16:
            return None
        ether_type, off = struct.unpack_from("!H", frame, 14)[0], 16
    return off if ether_type in (0x0800, 0x86DD) else None


def _udp(frame: bytes, ip: int) -> tuple[int, int, bool] | None:
    """(destination port, UDP payload bytes, cut short) of an unfragmented UDP datagram or of a
    first fragment, or None. The payload size is the UDP header's length, so a first fragment
    gives the whole datagram's size; later fragments carry no UDP header (the SDK's reader
    reassembles them, ouster_pcap/src/pcap.cpp with ip_reassembler.cpp)."""
    if len(frame) < ip + 1:
        return None
    version = frame[ip] >> 4
    if version == 4:
        if len(frame) < ip + 20 or frame[ip + 9] != 17:
            return None
        if struct.unpack_from("!H", frame, ip + 6)[0] & 0x1FFF:
            return None  # a later fragment: no UDP header
        udp, total = ip + (frame[ip] & 0x0F) * 4, struct.unpack_from("!H", frame, ip + 2)[0]
        end = ip + total
    elif version == 6:
        if len(frame) < ip + 40 or frame[ip + 6] != 17:
            return None
        udp, end = ip + 40, ip + 40 + struct.unpack_from("!H", frame, ip + 4)[0]
    else:
        return None
    if len(frame) < udp + 6:
        return None
    port, length = struct.unpack_from("!HH", frame, udp + 2)
    return port, max(0, length - 8), len(frame) < end


class _Damaged(Exception):
    def __init__(self, record: int, caplen: int):
        super().__init__(record, caplen)
        self.record, self.caplen = record, caplen


class _ScanState:
    packets = 0
    scanned = PCAP_HEADER_BYTES


def _udp_datagrams(handle, order: str, linktype: int, limit: int, state: _ScanState | None = None):
    """(port, UDP payload bytes, cut short) of each UDP datagram (unfragmented, or first
    fragment) of an open pcap past its header, up to `limit` bytes into the file. Raises
    _Damaged for a record longer than libpcap reads."""
    state = state or _ScanState()
    while state.scanned < limit:
        record = handle.read(PCAP_RECORD_BYTES)
        if len(record) < PCAP_RECORD_BYTES:
            return
        caplen = struct.unpack_from(order + "I", record, 8)[0]
        if caplen > MAX_CAPLEN:
            raise _Damaged(state.packets + 1, caplen)
        frame = handle.read(caplen)
        state.scanned += PCAP_RECORD_BYTES + caplen
        if len(frame) < caplen:
            return  # a cut-off last record: the reader stops there too
        state.packets += 1
        ip = _ip_offset(linktype, frame)
        found = None if ip is None else _udp(frame, ip)
        if found is not None:
            yield found


def _open_pcap(name: str, path: str):
    """(problems, (handle, byte order, link type, timestamp resolution) or None)."""
    problems, handle = _open_recording(name, path, "a classic pcap file")
    if handle is None:
        return problems, None
    header = handle.read(PCAP_HEADER_BYTES)
    magic = header[:4]
    problem = None
    if magic == PCAPNG_MAGIC:
        problem = (f"{name} is a pcapng file; the driver takes classic pcap only. Convert on the "
                   "host: editcap -F pcap IN.pcapng OUT.pcap")
    elif magic not in PCAP_MAGICS:
        problem = (f"{name} is not a classic pcap file (it starts {magic.hex(' ') or 'empty'}); "
                   "accepted: classic pcap (magic d4 c3 b2 a1, a1 b2 c3 d4, or the nanosecond "
                   "4d 3c b2 a1, a1 b2 3c 4d). Rewrite it on the host: editcap -F pcap IN OUT")
    elif len(header) < PCAP_HEADER_BYTES:
        problem = (f"{name} is shorter than a pcap header ({len(header)} of {PCAP_HEADER_BYTES} "
                   "bytes); accepted: a whole classic pcap file")
    if problem:
        handle.close()
        return [problem], None
    order, resolution = PCAP_MAGICS[magic]
    linktype = struct.unpack_from(order + "I", header, 20)[0] & 0x0FFFFFFF
    if linktype not in LINKTYPES:
        handle.close()
        return [f"{name} has link type {linktype}; accepted: Ethernet (1) or Linux cooked "
                "capture (113) recordings. Record on the sensor's Ethernet interface "
                "(tcpdump -i <interface>; newer tcpdump writes type 276 for -i any)"], None
    return [], (handle, order, linktype, resolution)


def inspect_pcap(path: str, lidar_port: int, limit: int = SCAN_BYTES) -> tuple[list[str], dict]:
    """Problems with the pcap (one line each, naming RECORDING_FILE) and what the check found.
    Reads the header and the records up to `limit` bytes into the file, or until it has seen
    ENOUGH_LIDAR_PACKETS UDP datagrams to the lidar port."""
    name = f"RECORDING_FILE={shown(path)}"
    problems, opened = _open_pcap(name, path)
    if opened is None:
        return problems, {}
    handle, order, linktype, resolution = opened
    ports: Counter[int] = Counter()
    to_lidar = truncated = 0
    state = _ScanState()
    damaged = None
    with handle:
        size = os.fstat(handle.fileno()).st_size
        try:
            for port, _length, short in _udp_datagrams(handle, order, linktype, limit, state):
                ports[port] += 1
                if port == lidar_port:
                    to_lidar += 1
                    truncated += short
                    if to_lidar >= ENOUGH_LIDAR_PACKETS:
                        break
        except _Damaged as exc:
            damaged = (exc.record, exc.caplen)
    whole = state.scanned >= size
    facts = {"byte_order": "little-endian" if order == "<" else "big-endian",
             "timestamps": resolution, "linktype": f"{linktype} ({LINKTYPES[linktype]})",
             "scanned_packets": state.packets, "scanned_whole_file": whole,
             "udp_packets_to_lidar_port": to_lidar}
    where = "" if whole or to_lidar else \
        f" in its first {max(1, state.scanned // (1024 * 1024))} MiB"
    if damaged:
        return [f"{name}: record {damaged[0]} claims {damaged[1]} bytes, more than libpcap reads "
                f"({MAX_CAPLEN}); a damaged file"], facts
    if to_lidar == 0:
        common = ", ".join(f"{p} ({n} packets)" for p, n in ports.most_common(5))
        held = f"the UDP destination ports it holds: {common}" if ports else \
            "it holds no UDP packets at all"
        return [f"{name} has no UDP packet to the lidar port {lidar_port} that RECORDING_METADATA "
                f"names{where} ({state.packets} packets read); {held}. Accepted: a recording of "
                "this sensor's data with its own metadata"], facts
    if truncated:
        return [f"{name}: {truncated} of {to_lidar} packets to the lidar port {lidar_port} were "
                "captured cut short (snap length below the packet size). Record with tcpdump -s 0"
                ], facts
    return [], facts


# --------------------------------------------------------------------------------------------
# Rendering: the vendor's driver_params.yaml, line by line, with the contract's keys replaced.
# Each replaced key must be found exactly once, or the image is broken (selfcheck fails the
# build), so a vendor update that renames a parameter cannot slip through.
# --------------------------------------------------------------------------------------------

VENDOR_NODE_KEY = "ouster/os_driver:"
_PARAM_RE = re.compile(r"^(?P<indent>    )(?P<key>[a-z_]+):(?P<rest>.*)$")


def yaml_scalar(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return repr(value)
    if isinstance(value, str):
        return json.dumps(value)  # a JSON string is a YAML double-quoted scalar
    raise TypeError(f"cannot render {value!r}")


# Sensor settings the vendor's driver_params.yaml sets and the contract leaves to the sensor:
# string parameters the node only sends when non-empty (os_sensor_node.cpp, is_arg_set).
SENSOR_OWN_SETTINGS = ("multipurpose_io_mode", "nmea_in_polarity", "nmea_baud_rate",
                       "sync_pulse_in_polarity", "sync_pulse_out_polarity")


def contract_params(s: Settings) -> dict[str, object]:
    # Recording mode: os_pcap and os_cloud read metadata, timestamp_mode, the frames, proc_mask
    # and the QoS; the sensor keys are not declared by either node and are rendered for the record
    # only (no destination, the metadata's ports).
    host = s.host_ip.partition("/")[0] if s.host_ip and not s.recording else ""
    return {
        "sensor_hostname": s.sensor_ip or "",
        "udp_dest": host,  # empty: the sensor sends to the address the driver contacts it from
        "mtp_dest": "",
        "mtp_main": False,
        "timestamp_mode": s.timestamp_mode,
        "metadata": s.metadata_path,
        "lidar_port": s.data_port,
        "imu_port": s.imu_port,
        "sensor_frame": s.sensor_frame,
        "lidar_frame": s.frame_id,
        "imu_frame": s.imu_frame,
        "point_cloud_frame": s.frame_id,
        "pub_static_tf": True,
        "proc_mask": PROC_MASK,
        "persist_config": False,
        # Keep trying while the sensor is unreachable (boot order, power loss) instead of sitting
        # unconfigured; the retries are logged.
        "attempt_reconnect": True,
        "dormant_period_between_reconnects": 5.0,
        # Time-sync wiring stays as the sensor has it (set on its web page by whoever wired the
        # sync pulse or NMEA input). The vendor file (0.15) sets these, so every start would
        # write them to the sensor; the node sends nothing for an empty value.
        **{key: "" for key in SENSOR_OWN_SETTINGS},
    }


RECORDING_KEYS = ("pcap_file", "loop", "progress_update_freq", "metrolla_monotonic_stamps")
# os_driver's Metrolla parameter (live only): a socket filter on the data ports, so that only the
# sensor's own datagrams are read.
SENSOR_PACKETS_ONLY = "metrolla_sensor_packets_only"


def recording_params(r: Recording) -> dict[str, object]:
    # metrolla_monotonic_stamps (os_cloud, a Metrolla parameter; docs/VENDOR_DIFF.md): with
    # RECORDING_STAMPS=now a cloud stamp that is not after the previous one becomes the previous
    # one plus 1 us, so stamps never go back at a loop pass (a file starting mid-frame gave equal
    # or decreasing steps). With recorded the packets' time is kept as it is (it repeats at a
    # loop by definition). Never rendered live (the parameter defaults to false).
    return {"pcap_file": r.file, "loop": r.loop, "progress_update_freq": PROGRESS_UPDATE_FREQ,
            "metrolla_monotonic_stamps": r.stamps == "now"}


def render_params(s: Settings, source: str) -> str:
    lines = source.split("\n")
    wanted = contract_params(s)
    seen: dict[str, int] = {}
    node_keys = 0
    for i, line in enumerate(lines):
        if line.rstrip() == VENDOR_NODE_KEY:
            node_keys += 1
            lines[i] = "/**:"
            continue
        m = _PARAM_RE.match(line)
        if m and m["key"] in wanted:
            seen[m["key"]] = seen.get(m["key"], 0) + 1
            lines[i] = f"{m['indent']}{m['key']}: {yaml_scalar(wanted[m['key']])}"
        elif m and m["key"] in ("auto_start", SENSOR_PACKETS_ONLY) + RECORDING_KEYS:
            raise BrokenImage(f"driver_params.yaml already sets {m['key']}")
    if node_keys != 1:
        raise BrokenImage(f"driver_params.yaml: expected '{VENDOR_NODE_KEY}' exactly once")
    missing = [k for k in wanted if seen.get(k, 0) != 1]
    if missing:
        raise BrokenImage("driver_params.yaml: expected each of these exactly once: "
                          + ", ".join(missing))
    body = "\n".join(lines).rstrip("\n")
    if s.recording:
        return render_recording(s, body)
    header = [
        f"# Rendered from the environment by the {PROG} image ({CONTRACT_SWITCH}=1); do not edit.",
        f"# LIDAR_MODEL {s.model.label}: the driver reads the model and calibration from the "
        "sensor; this is the expected model.",
        f"# TIME_MODE {s.time_mode}: timestamp_mode {TIME_MODES[s.time_mode]}"
        + (" (host receive time; the sensor's time source is not changed)" if s.time_mode == "host"
           else " (set on the sensor; points stamped with the sensor's time)"),
        f"# Ports: lidar {s.data_port}, IMU {s.imu_port} (UDP, host side).",
    ]
    footer = [
        "    # Added by the contract: the node starts itself (configure, activate), no launch file.",
        "    auto_start: true",
        "    # Added by the contract: the data ports take the sensor's own datagrams only (a",
        "    # Metrolla parameter, docs/VENDOR_DIFF.md). Another program's packets to the same",
        "    # port on this host (Fast DDS discovery reaches 7502) are dropped by the kernel.",
        f"    {SENSOR_PACKETS_ONLY}: true",
    ]
    return "\n".join(header) + "\n" + body + "\n" + "\n".join(footer) + "\n"


def render_recording(s: Settings, body: str) -> str:
    r = s.recording
    assert r is not None
    header = [
        f"# Rendered from the environment by the {PROG} image ({CONTRACT_SWITCH}=1); do not edit.",
        f"# Recording playback: no sensor is contacted. LIDAR_MODEL {s.model.label}; the "
        f"recording's metadata says {r.prod_line or 'no prod_line'}.",
        f"# RECORDING_FILE {r.file} ({r.format}, {'in a loop' if r.loop else 'played once'}); "
        f"RECORDING_METADATA {r.metadata} ({r.metadata_format} format).",
        f"# RECORDING_STAMPS {r.stamps}: timestamp_mode {r.timestamp_mode}"
        + (" (the host clock at replay; recorded spacing kept, never going back at a loop)"
           if r.stamps == "now" else " (the packets' time as recorded; repeats at a loop)"),
    ]
    if r.ports_inferred:
        header += [
            f"# Ports inferred from the recording: lidar {r.lidar_port} (size "
            f"{r.lidar_packet_bytes}), IMU {r.imu_port or 'none'} (the metadata has no "
            f"{' or '.join('udp_port_' + p for p in r.ports_inferred)}).",
            f"# Derived metadata with these ports: {s.metadata_path} (the mounted "
            "RECORDING_METADATA is not changed).",
        ]
    else:
        header.append(f"# Ports from the metadata: lidar {r.lidar_port}, IMU {r.imu_port} (the "
                      "packets replayed; no socket is opened).")
    footer = ["    # Added by the contract: the nodes start themselves (configure, activate), no "
              "launch file.",
              "    auto_start: true",
              "    # Added by the contract for os_pcap (the recording) and os_cloud (stamps)."]
    footer += [f"    {k}: {yaml_scalar(v)}" for k, v in recording_params(r).items()]
    return "\n".join(header) + "\n" + body + "\n" + "\n".join(footer) + "\n"


def read_vendor_params(path: str | None = None) -> str:
    with open(path or VENDOR_PARAMS, encoding="utf-8") as handle:
        return handle.read()


def render(s: Settings, params_path: str | None = None) -> str:
    return render_params(s, read_vendor_params(params_path))


def node_argv(s: Settings) -> list[str]:
    if s.recording:
        # Two nodes in one process: their own names (os_cloud, os_pcap), the namespace for both.
        argv = [PCAP_DRIVER_NODE, "--ros-args", "-r", f"__ns:={s.namespace}", "--params-file",
                s.params_path]
        if s.topic != DEFAULT_TOPIC:
            argv += ["-r", f"points:={s.topic}"]
        return argv
    argv = [DRIVER_NODE, "--ros-args", "-r", f"__ns:={s.namespace}", "-r", f"__node:={NODE_NAME}",
            "--params-file", s.params_path]
    if s.topic != DEFAULT_TOPIC:
        argv += ["-r", f"points:={s.topic}"]
    return argv


def describe(s: Settings) -> dict:
    r = s.recording
    recording = None if r is None else {
        "file": r.file, "format": r.format, "loop": r.loop, "metadata": r.metadata,
        "metadata_format": r.metadata_format, "prod_line": r.prod_line, "stamps": r.stamps,
        "lidar_port": r.lidar_port, "imu_port": r.imu_port, "pcap": r.facts,
        "lidar_packet_bytes": r.lidar_packet_bytes,
        "ports_inferred": list(r.ports_inferred),
        "derived_metadata": s.metadata_path if r.derived_json else None,
        "nodes": [s.namespace + "/" + n for n in PCAP_NODE_NAMES],
    }
    return {
        "mode": "recording" if r else "live",
        "recording": recording,
        "model": s.model.label,
        "sensor_ip": s.sensor_ip,
        "data_port": s.data_port,
        "imu_port": s.imu_port,
        "sensor_http_port": SENSOR_HTTP_PORT,
        "host_ip": s.host_ip,
        "udp_dest": contract_params(s)["udp_dest"],
        "frame_id": s.frame_id,
        "sensor_frame": s.sensor_frame,
        "imu_frame": s.imu_frame,
        "pointcloud_topic": s.topic_fqn,
        "time_mode": s.time_mode,
        "timestamp_mode": s.timestamp_mode,
        "node": s.node_fqn,
        "params_path": s.params_path,
        "metadata_path": s.metadata_path,
        "argv": node_argv(s),
        "sources": dict(sorted(s.sources.items())),
    }


# --------------------------------------------------------------------------------------------
# Command line.
# --------------------------------------------------------------------------------------------


def refuse(problems: list[str], as_json: bool = False) -> int:
    if as_json:
        print(json.dumps({"refused": problems}, indent=2))
    for problem in problems:
        print(f"{PROG}: refusing to start: {problem}", file=sys.stderr)
    return EXIT_REFUSED


def broken(message: str) -> int:
    print(f"{PROG}: broken image: {message}", file=sys.stderr)
    return EXIT_REFUSED


def write_params(s: Settings, text: str) -> None:
    os.makedirs(s.run_dir, mode=0o700, exist_ok=True)
    write_file(s.params_path, text)


def write_file(path: str, text: str) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
    os.replace(tmp, path)


def exec_env(env: Mapping[str, str]) -> dict[str, str]:
    out = dict(env)
    out.setdefault("ROS_HOME", DEFAULT_ROS_HOME)
    out.setdefault("ROS_LOG_DIR", out["ROS_HOME"].rstrip("/") + "/log")
    return out


def cmd_run(env: Mapping[str, str]) -> int:
    try:
        s = parse(env)
        text = render(s)
    except Refused as exc:
        return refuse(exc.problems)
    except (BrokenImage, OSError) as exc:
        return broken(str(exc))
    child_env = exec_env(env)
    try:
        write_params(s, text)
        if s.recording and s.recording.derived_json:
            write_file(s.metadata_path, s.recording.derived_json)
        os.makedirs(child_env["ROS_LOG_DIR"], exist_ok=True)
    except OSError as exc:
        return refuse([f"cannot write {exc.filename or s.run_dir} ({exc.strerror}) as uid "
                       f"{os.getuid()}; accepted: a writable /tmp, for example docker run "
                       "--tmpfs /tmp or compose 'tmpfs: [/tmp]' with a read-only root filesystem "
                       "(or point OUSTER_RUN_DIR and ROS_LOG_DIR at a writable volume)"])
    r = s.recording
    if r:
        inferred = (f", ports inferred from the recording: lidar {r.lidar_port} (size "
                    f"{r.lidar_packet_bytes}), IMU {r.imu_port or 'none'}, derived metadata "
                    f"{s.metadata_path}") if r.ports_inferred else ""
        print(f"{PROG}: recording playback of {r.file} ({'loop' if r.loop else 'once'}, metadata "
              f"{r.metadata}{inferred}, {r.prod_line or 'no prod_line'}), expected model {s.model.label}, "
              f"stamps {r.stamps}, nodes {', '.join(s.namespace + '/' + n for n in PCAP_NODE_NAMES)}, "
              f"topic {s.topic_fqn}, frame {s.frame_id}, parameters {s.params_path}; no sensor is "
              "contacted", file=sys.stderr, flush=True)
    else:
        print(f"{PROG}: Ouster {s.model.label} at {s.sensor_ip}, lidar port {s.data_port}, IMU port "
              f"{s.imu_port}, node {s.node_fqn}, topic {s.topic_fqn}, frame {s.frame_id}, time "
              f"{s.time_mode}, parameters {s.params_path}", file=sys.stderr, flush=True)
    argv = node_argv(s)
    try:
        os.execve(argv[0], argv, child_env)
    except OSError as exc:
        print(f"{PROG}: cannot start the driver {argv[0]}: {exc.strerror} (a broken image)",
              file=sys.stderr)
    return EXIT_REFUSED


def cmd_check(env: Mapping[str, str], as_json: bool) -> int:
    try:
        s = parse(env)
        text = render(s)
    except Refused as exc:
        return refuse(exc.problems, as_json)
    except (BrokenImage, OSError) as exc:
        return broken(str(exc))
    if as_json:
        out = describe(s)
        out["params_yaml"] = text
        print(json.dumps(out, indent=2))
    else:
        sys.stdout.write(text)
        print("# exec: " + " ".join(node_argv(s)))
    return EXIT_OK


def cmd_selfcheck(params_path: str | None = None, node: str | None = None,
                  pcap_node: str | None = None, pcap_lib: str | None = None) -> int:
    """Build-time check: every model renders against the vendor file (live, and recording mode),
    the nodes exist."""
    problems = []
    for model in MODELS.values():
        env = {CONTRACT_SWITCH: "1", "LIDAR_MODEL": model.label, "SENSOR_IP": "192.168.1.201"}
        try:
            s = parse(env)
            render(s, params_path)
            # Recording mode without the files (they are mounted at run time).
            s.recording = Recording(file=RECORDINGS_DIR + "selfcheck.pcap", format="pcap",
                                    loop=True, metadata=RECORDINGS_DIR + "selfcheck.json",
                                    stamps=DEFAULT_RECORDING_STAMPS, lidar_port=7502,
                                    imu_port=7503, metadata_format="legacy")
            render(s, params_path)
        except (Refused, BrokenImage, OSError) as exc:
            problems.append(f"{model.label}: {exc}")
    node = node or DRIVER_NODE
    for path in (node, pcap_node or PCAP_DRIVER_NODE):
        if not os.access(path, os.X_OK):
            problems.append(f"driver binary missing or not executable: {path}")
    pcap_lib = pcap_lib or PCAP_COMPONENT_LIB
    if not os.path.isfile(pcap_lib):
        problems.append(f"os_pcap component missing (built without BUILD_PCAP=ON?): {pcap_lib}")
    for p in problems:
        print(f"{PROG}: selfcheck FAILED: {p}", file=sys.stderr)
    if not problems:
        print(f"{PROG}: selfcheck ok: {len(MODELS)} model names render (live and recording), "
              f"{node}, {pcap_node or PCAP_DRIVER_NODE} and {pcap_lib} present")
    return EXIT_REFUSED if problems else EXIT_OK


# The image's default CMD (legacy). With the contract switched on it means "run".
LEGACY_DEFAULT_CMD = ["ros2", "launch", "ouster_ros", "driver.launch.py",
                      "sensor_hostname:=192.168.1.201", "viz:=false"]
USAGE = f"usage: {PROG} [run | check [--json] | selfcheck]  (with {CONTRACT_SWITCH}=1; see docs/METROLLA_DRIVER_CONTRACT.md)"


def main(argv: list[str], env: Mapping[str, str]) -> int:
    if not argv or argv == ["run"] or argv == LEGACY_DEFAULT_CMD:
        return cmd_run(env)
    if argv[0] == "check" and argv[1:] in ([], ["--json"]):
        return cmd_check(env, argv[1:] == ["--json"])
    if argv == ["selfcheck"]:
        return cmd_selfcheck()
    if argv[0] in ("-h", "--help", "help"):
        print(USAGE)
        return EXIT_OK
    print(f"{PROG}: refusing to start: unknown command {shown(' '.join(argv))} with "
          f"{CONTRACT_SWITCH}=1; accepted: run (the default), check, check --json. The contract "
          "renders the parameters from the environment; to run something else, unset "
          f"{CONTRACT_SWITCH} or override the entrypoint", file=sys.stderr)
    return EXIT_REFUSED


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:], os.environ))
