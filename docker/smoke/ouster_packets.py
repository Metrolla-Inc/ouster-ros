"""Recorded Ouster packets for the smoke test: read them, turn them into what a sensor would send,
and say what the driver must publish from them.

The recording is the Ouster SDK's own test data (SDK Release-0.11.1, tests/pcaps), kept in
docker/smoke/recording/OS-2-128-U1_v2.3.0_1024x10.{pcap,json} - one full frame (64 lidar
packets of 16 columns, 1024x10, profile RNG19_RFL8_SIG16_NIR16) and 10 IMU packets from a real
OS-2-128 on firmware 2.3.0, with the sensor's metadata in the legacy (flat) JSON format.

A sensor's HTTP API serves metadata in the newer nested format (api/v1/sensor/metadata), so
``nested_metadata`` converts the recording's file into that shape.

Standard library only (used by the fake sensor on the CI runner and by the cloud check inside
the image).
"""

from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
RECORDING = REPO / "docker/smoke/recording/OS-2-128-U1_v2.3.0_1024x10"
# Pinned: the smoke test's expectations are computed from exactly these bytes.
RECORDING_SHA256 = {
    ".pcap": "66ef581f62f7cec8d8067efff38f46687672c6b39cdaa65095e795268d3362b5",
    ".json": "7e77f644a80e998a9c60ac67309200c2b299fcaf6a140c8bec209af14372334a",
}

PROFILE = "RNG19_RFL8_SIG16_NIR16"
PACKET_HEADER = 32
PACKET_FOOTER = 32
COLUMN_HEADER = 12
PIXEL_BYTES = 12
STANDARD_G = 9.80665  # m/s^2 per g: the SDK's conversion of legacy IMU acceleration
LIDAR_PORT = 7502  # the recording's destination ports
IMU_PORT = 7503


@dataclass
class Recording:
    meta: dict  # legacy (flat) metadata as recorded
    lidar: list[bytes]  # UDP payloads, in order
    imu: list[bytes]

    @property
    def width(self) -> int:
        return self.meta["data_format"]["columns_per_frame"]

    @property
    def height(self) -> int:
        return self.meta["data_format"]["pixels_per_column"]

    @property
    def columns_per_packet(self) -> int:
        return self.meta["data_format"]["columns_per_packet"]

    @property
    def shifts(self) -> list[int]:
        return self.meta["data_format"]["pixel_shift_by_row"]

    @property
    def lidar_packet_size(self) -> int:
        return (PACKET_HEADER + PACKET_FOOTER
                + self.columns_per_packet * (COLUMN_HEADER + self.height * PIXEL_BYTES))


def read_pcap(path: Path) -> list[tuple[int, bytes]]:
    """(destination port, UDP payload) for each IPv4/UDP frame of a classic little-endian pcap."""
    data = path.read_bytes()
    magic, _, _, _, _, _, linktype = struct.unpack_from("<IHHiIII", data, 0)
    if magic != 0xA1B2C3D4 or linktype != 1:
        raise ValueError(f"{path}: not a little-endian Ethernet pcap")
    out = []
    off = 24
    while off < len(data):
        _, _, incl, _ = struct.unpack_from("<IIII", data, off)
        frame = data[off + 16:off + 16 + incl]
        off += 16 + incl
        if struct.unpack_from(">H", frame, 12)[0] != 0x0800:
            continue
        ihl = (frame[14] & 0x0F) * 4
        if frame[14 + 9] != 17:
            continue
        udp = 14 + ihl
        _, dport, length = struct.unpack_from(">HHH", frame, udp)
        out.append((dport, frame[udp + 8:udp + length]))
    return out


def load(base: Path = RECORDING) -> Recording:
    meta = json.loads(Path(str(base) + ".json").read_text())
    packets = read_pcap(Path(str(base) + ".pcap"))
    rec = Recording(meta=meta, lidar=[p for d, p in packets if d == LIDAR_PORT],
                    imu=[p for d, p in packets if d == IMU_PORT])
    if meta["data_format"]["udp_profile_lidar"] != PROFILE:
        raise ValueError(f"expected profile {PROFILE}")
    for p in rec.lidar:
        if len(p) != rec.lidar_packet_size:
            raise ValueError(f"lidar packet of {len(p)} bytes, expected {rec.lidar_packet_size}")
    return rec


def nested_metadata(rec: Recording, udp_dest: str = "", lidar_port: int = 7502,
                    imu_port: int = 7503, timestamp_mode: str = "TIME_FROM_INTERNAL_OSC",
                    firmware: str | None = None) -> dict:
    """The recording's metadata in the format a sensor's api/v1/sensor/metadata returns;
    ``firmware`` (for example "2.5.3") replaces the recording's 2.3.0 in image_rev."""
    m = dict(rec.meta)
    if firmware:
        m["image_rev"] = with_firmware(m["image_rev"], firmware)
    fmt = dict(m["data_format"])
    return {
        "sensor_info": {
            "build_date": m["build_date"], "build_rev": m["build_rev"], "image_rev": m["image_rev"],
            "initialization_id": m["initialization_id"], "prod_line": m["prod_line"],
            "prod_pn": m["prod_pn"], "prod_sn": m["prod_sn"], "status": "RUNNING",
        },
        "beam_intrinsics": {
            "beam_altitude_angles": m["beam_altitude_angles"],
            "beam_azimuth_angles": m["beam_azimuth_angles"],
            "lidar_origin_to_beam_origin_mm": m["lidar_origin_to_beam_origin_mm"],
        },
        "imu_intrinsics": {"imu_to_sensor_transform": m["imu_to_sensor_transform"]},
        "lidar_intrinsics": {"lidar_to_sensor_transform": m["lidar_to_sensor_transform"]},
        "lidar_data_format": fmt,
        "calibration_status": {"reflectivity": {"timestamp": "2022-04-14T21:11:47", "valid": True}},
        "config_params": config_params(rec, udp_dest, lidar_port, imu_port, timestamp_mode),
    }


def config_params(rec: Recording, udp_dest: str, lidar_port: int, imu_port: int,
                  timestamp_mode: str) -> dict:
    fmt = rec.meta["data_format"]
    return {
        "azimuth_window": [0, 360000], "columns_per_packet": fmt["columns_per_packet"],
        "lidar_mode": rec.meta["lidar_mode"], "multipurpose_io_mode": "OFF",
        "nmea_baud_rate": "BAUD_9600", "nmea_ignore_valid_char": 0,
        "nmea_in_polarity": "ACTIVE_HIGH", "nmea_leap_seconds": 0, "operating_mode": "NORMAL",
        "phase_lock_enable": False, "phase_lock_offset": 0, "signal_multiplier": 1,
        "sync_pulse_in_polarity": "ACTIVE_HIGH", "sync_pulse_out_angle": 360,
        "sync_pulse_out_frequency": 1, "sync_pulse_out_polarity": "ACTIVE_HIGH",
        "sync_pulse_out_pulse_width": 10, "timestamp_mode": timestamp_mode, "udp_dest": udp_dest,
        "udp_port_imu": imu_port, "udp_port_lidar": lidar_port,
        "udp_profile_imu": fmt["udp_profile_imu"], "udp_profile_lidar": fmt["udp_profile_lidar"],
    }


# ---------------------------------------------------------------------------------------------
# Packet contents.
# ---------------------------------------------------------------------------------------------


def column_offsets(rec: Recording) -> list[int]:
    step = COLUMN_HEADER + rec.height * PIXEL_BYTES
    return [PACKET_HEADER + i * step for i in range(rec.columns_per_packet)]


def frame_id(packet: bytes) -> int:
    return struct.unpack_from("<H", packet, 2)[0]


def restamp_lidar(rec: Recording, packet: bytes, new_frame_id: int, base_ns: int,
                  first_ts: int) -> bytes:
    """The packet with another frame id and every column timestamp moved to base_ns + (ts -
    first_ts). Pixel data is untouched."""
    out = bytearray(packet)
    struct.pack_into("<H", out, 2, new_frame_id & 0xFFFF)
    for off in column_offsets(rec):
        ts = struct.unpack_from("<Q", packet, off)[0]
        struct.pack_into("<Q", out, off, base_ns + max(0, ts - first_ts))
    return bytes(out)


def imu_reading(packet: bytes) -> tuple[float, ...]:
    """A legacy IMU packet's acceleration (g) and angular velocity (deg/s), x y z each (float32
    at bytes 24-48, after the three 8-byte timestamps)."""
    return struct.unpack_from("<6f", packet, 24)


def restamp_imu(packet: bytes, base_ns: int, first_ts: int) -> bytes:
    out = bytearray(packet)
    for off in (0, 8, 16):
        ts = struct.unpack_from("<Q", packet, off)[0]
        struct.pack_into("<Q", out, off, base_ns + max(0, ts - first_ts))
    return bytes(out)


def column_timestamps(rec: Recording) -> list[int]:
    """The recorded timestamp of each column, indexed by measurement id."""
    ts = [0] * rec.width
    for p in rec.lidar:
        for off in column_offsets(rec):
            mid = struct.unpack_from("<H", p, off + 8)[0]
            if mid < rec.width:
                ts[mid] = struct.unpack_from("<Q", p, off)[0]
    return ts


def point_times(rec: Recording, sign: int, measured_column: bool = True) -> list[int]:
    """The per-point ``t`` (ns since the scan's first column) the driver must publish for an
    organized cloud destaggered with ``sign`` (row-major, height x width).

    measured_column=True: the time of the column the point was measured in, (v - sign *
    shift[u]) mod width - what ouster-ros 0.14+ publishes. False: the time of output column v,
    whatever column the point came from - what the fork's v1.0.0 base (ouster-ros 0.13) published.
    The fake sensor moves every timestamp by the same amount, so these differences are as recorded.
    """
    ts = column_timestamps(rec)
    w = rec.width
    out = []
    for u in range(rec.height):
        for v in range(w):
            col = (v - sign * rec.shifts[u]) % w if measured_column else v
            out.append(max(0, ts[col] - ts[0]))
    return out


def with_firmware(image_rev: str, version: str) -> str:
    """image_rev with its firmware version replaced ("...-v2.3.0+..." -> "...-v2.5.3+...")."""
    head, sep, tail = image_rev.partition("-v")
    if not sep:
        raise ValueError(f"no version in {image_rev!r}")
    rest = tail.split("+", 1)
    return head + "-v" + version + ("+" + rest[1] if len(rest) == 2 else "")


def first_timestamp(rec: Recording) -> int:
    return min(struct.unpack_from("<Q", p, off)[0] for p in rec.lidar for off in column_offsets(rec))


def staggered_image(rec: Recording) -> dict[str, list[list[int]]]:
    """Per channel, a height x width image in the sensor's column order (measurement id)."""
    h, w = rec.height, rec.width
    chans = {c: [[0] * w for _ in range(h)] for c in ("range", "reflectivity", "signal", "near_ir")}
    for p in rec.lidar:
        for off in column_offsets(rec):
            mid, status = struct.unpack_from("<HH", p, off + 8)
            if not status & 1 or mid >= w:
                continue
            for u in range(h):
                px = off + COLUMN_HEADER + u * PIXEL_BYTES
                rng, refl, _, sig, nir = struct.unpack_from("<IBBHH", p, px)
                chans["range"][u][mid] = rng & 0x7FFFF
                chans["reflectivity"][u][mid] = refl
                chans["signal"][u][mid] = sig
                chans["near_ir"][u][mid] = nir
    return chans


def destagger(image: list[list[int]], shifts: list[int], sign: int) -> list[list[int]]:
    """Row u shifted by sign * shifts[u] columns (circular): out[u][v] = img[u][(v - s) % w]."""
    w = len(image[0])
    return [[row[(v - sign * shifts[u]) % w] for v in range(w)] for u, row in enumerate(image)]


# ---------------------------------------------------------------------------------------------
# Writing pcap files: recording playback (RECORDING_FILE) in the smoke test and the contract's
# test fixtures.
# ---------------------------------------------------------------------------------------------

PCAP_MAGIC_US = 0xA1B2C3D4
PCAP_MAGIC_NS = 0xA1B23C4D


def read_records(path: Path) -> list[tuple[int, bytes]]:
    """(timestamp ns, frame) of each record of a classic little-endian microsecond pcap."""
    data = path.read_bytes()
    if struct.unpack_from("<I", data, 0)[0] != PCAP_MAGIC_US:
        raise ValueError(f"{path}: not a little-endian microsecond pcap")
    out = []
    off = 24
    while off < len(data):
        sec, usec, incl, _ = struct.unpack_from("<IIII", data, off)
        out.append((sec * 1_000_000_000 + usec * 1000, data[off + 16:off + 16 + incl]))
        off += 16 + incl
    return out


def write_pcap(path: Path, records: list[tuple[int, bytes]], byte_order: str = "<",
               nanosecond: bool = False, linktype: int = 1, snaplen: int = 65535,
               caplen: int | None = None) -> None:
    """A classic pcap file of (timestamp ns, frame) records. ``caplen`` cuts every frame to that
    many bytes (a capture with a short snap length)."""
    magic = PCAP_MAGIC_NS if nanosecond else PCAP_MAGIC_US
    out = bytearray(struct.pack(byte_order + "IHHiIII", magic, 2, 4, 0, 0, snaplen, linktype))
    for ts, frame in records:
        sec, frac = divmod(ts, 1_000_000_000)
        cut = frame if caplen is None else frame[:caplen]
        out += struct.pack(byte_order + "IIII", sec, frac if nanosecond else frac // 1000,
                           len(cut), len(frame))
        out += cut
    Path(path).write_bytes(bytes(out))


def udp_frame(dport: int, payload: bytes, sport: int = 7502, src: str = "192.168.1.201",
              dst: str = "192.168.1.100") -> bytes:
    """An Ethernet/IPv4/UDP frame (UDP checksum 0: not computed)."""
    def ip4(text: str) -> bytes:
        return bytes(int(x) for x in text.split("."))
    udp = struct.pack("!HHHH", sport, dport, 8 + len(payload), 0) + payload
    head = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 0, 0x4000, 64, 17, 0, ip4(src),
                       ip4(dst))
    words = struct.unpack("!10H", head)
    total = sum(words)
    while total > 0xFFFF:
        total = (total & 0xFFFF) + (total >> 16)
    head = head[:10] + struct.pack("!H", ~total & 0xFFFF) + head[12:]
    return b"\x02\x00\x00\x00\x00\x02" + b"\x02\x00\x00\x00\x00\x01" + b"\x08\x00" + head + udp


def looping_recording(rec: Recording, frames: int, period_ns: int = 100_000_000,
                      base: Path = RECORDING) -> list[tuple[int, bytes]]:
    """The recorded frame repeated ``frames`` times as pcap records: frame ids 1..frames, column,
    IMU and record timestamps moved by period_ns per frame, pixel data as recorded. One frame
    looped gives one cloud only (the SDK's ScanBatcher drops packets of the frame id it has just
    finished), so playback of a loop is tested with several frames."""
    records = read_records(Path(str(base) + ".pcap"))
    first = first_timestamp(rec)
    imu_first = min(struct.unpack_from("<Q", p, off)[0] for p in rec.imu for off in (0, 8, 16))
    out = []
    for k in range(frames):
        shift = k * period_ns
        for ts, frame in records:
            ihl = (frame[14] & 0x0F) * 4
            udp = 14 + ihl
            dport, length = struct.unpack_from(">HH", frame, udp + 2)
            payload = frame[udp + 8:udp + length]
            if dport == LIDAR_PORT:
                payload = restamp_lidar(rec, payload, k + 1, first + shift, first)
            elif dport == IMU_PORT:
                payload = restamp_imu(payload, imu_first + shift, imu_first)
            new = bytearray(frame)
            new[udp + 8:udp + length] = payload
            struct.pack_into(">H", new, udp + 6, 0)  # UDP checksum: not computed
            out.append((ts + shift, bytes(new)))
    return out


def recorded_start_s(rec: Recording) -> float:
    """The recording's first column time, in seconds (the stamps with RECORDING_STAMPS=recorded)."""
    return first_timestamp(rec) / 1e9


# ---------------------------------------------------------------------------------------------
# A recording shaped like an old sensor's capture (recording playback with ports inferred): the
# LEGACY lidar profile, IP-fragmented datagrams (MTU 1500), other ports, and legacy metadata
# without udp_port_lidar / udp_port_imu or the profile keys (an OS2-128 on firmware 1.14 writes
# exactly the SAMPLE_LEGACY_KEYS).
# ---------------------------------------------------------------------------------------------

SAMPLE_LEGACY_KEYS = ("base_pn", "base_sn", "beam_altitude_angles", "beam_azimuth_angles",
                      "build_date", "build_rev", "data_format", "hostname", "image_rev",
                      "imu_to_sensor_transform", "lidar_mode", "lidar_origin_to_beam_origin_mm",
                      "lidar_to_sensor_transform", "prod_line", "prod_pn", "prod_sn", "proto_rev",
                      "status")
LEGACY_COLUMN_HEADER = 16
LEGACY_COLUMN_FOOTER = 4
LEGACY_IMU_BYTES = 48


def legacy_lidar_packet(rec: Recording, packet: bytes) -> bytes:
    """The recorded RNG19_RFL8_SIG16_NIR16 packet in the LEGACY profile: per column timestamp,
    measurement id, frame id, encoder count, then per pixel range (20 bits), reflectivity, signal
    and near-IR, then the column status (0xFFFFFFFF valid). The same pixel values."""
    fid = frame_id(packet)
    ticks = 90112 // rec.width
    out = bytearray()
    for off in column_offsets(rec):
        ts, mid, status = struct.unpack_from("<QHH", packet, off)
        out += struct.pack("<QHHI", ts, mid, fid, (mid * ticks) % 90112)
        for u in range(rec.height):
            px = off + COLUMN_HEADER + u * PIXEL_BYTES
            rng, refl, _, sig, nir = struct.unpack_from("<IBBHH", packet, px)
            out += struct.pack("<IHHHH", rng & 0x7FFFF, refl, sig, nir, 0)
        out += struct.pack("<I", 0xFFFFFFFF if status & 1 else 0)
    return bytes(out)


def legacy_lidar_packet_bytes(rec: Recording) -> int:
    return rec.columns_per_packet * (LEGACY_COLUMN_HEADER + rec.height * PIXEL_BYTES
                                     + LEGACY_COLUMN_FOOTER)


def sample_like_metadata(rec: Recording) -> dict:
    """The recording's metadata with only the keys a firmware 1.14 sensor writes: no UDP ports,
    no profile keys in data_format (the SDK then takes the LEGACY profiles)."""
    meta = {k: rec.meta[k] for k in SAMPLE_LEGACY_KEYS if k in rec.meta}
    for k in SAMPLE_LEGACY_KEYS:
        meta.setdefault(k, "")
    meta["data_format"] = {k: v for k, v in rec.meta["data_format"].items()
                           if k not in ("udp_profile_lidar", "udp_profile_imu")}
    return meta


def fragments(dport: int, payload: bytes, ip_id: int, sport: int = 7502, mtu: int = 1500,
              src: str = "192.168.1.201", dst: str = "192.168.1.100") -> list[bytes]:
    """One UDP datagram as Ethernet/IPv4 frames of at most ``mtu`` bytes of IP: the first carries
    the UDP header (and the whole datagram's UDP length), the rest only data."""
    def ip4(text: str) -> bytes:
        return bytes(int(x) for x in text.split("."))
    data = struct.pack("!HHHH", sport, dport, 8 + len(payload), 0) + payload
    step = (mtu - 20) // 8 * 8
    out = []
    for start in range(0, len(data), step):
        chunk = data[start:start + step]
        more = start + step < len(data)
        flags = (0x2000 if more else 0) | (start // 8)
        head = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(chunk), ip_id & 0xFFFF, flags, 64,
                           17, 0, ip4(src), ip4(dst))
        total = sum(struct.unpack("!10H", head))
        while total > 0xFFFF:
            total = (total & 0xFFFF) + (total >> 16)
        head = head[:10] + struct.pack("!H", ~total & 0xFFFF) + head[12:]
        out.append(b"\x02\x00\x00\x00\x00\x02\x02\x00\x00\x00\x00\x01\x08\x00" + head + chunk)
    return out


def legacy_fragmented_recording(rec: Recording, frames: int, lidar_port: int = 49916,
                                imu_port: int = 58290, period_ns: int = 100_000_000,
                                noise_port: int | None = 5353) -> list[tuple[int, bytes]]:
    """``looping_recording`` turned into an old sensor's capture: LEGACY lidar packets to
    lidar_port and the IMU packets to imu_port, IP-fragmented at MTU 1500, plus one small
    unrelated datagram per frame to noise_port."""
    out = []
    ip_id = 1
    for ts, frame in looping_recording(rec, frames, period_ns):
        ihl = (frame[14] & 0x0F) * 4
        udp = 14 + ihl
        dport, length = struct.unpack_from(">HH", frame, udp + 2)
        payload = frame[udp + 8:udp + length]
        if dport == LIDAR_PORT:
            payload, dport = legacy_lidar_packet(rec, payload), lidar_port
        elif dport == IMU_PORT:
            if noise_port is not None:
                out.append((ts, udp_frame(noise_port, bytes(60), sport=noise_port)))
            dport = imu_port
        for piece in fragments(dport, payload, ip_id):
            out.append((ts, piece))
        ip_id += 1
    return out


def pass_rate(records: list[tuple[int, bytes]], port: int) -> float:
    """Datagrams per second to ``port`` when the records are replayed in a loop at real time: the
    count per pass over the pass's duration (first to last record; the next pass starts at once)."""
    count = 0
    for _ts, frame in records:
        if struct.unpack_from(">H", frame, 12)[0] != 0x0800 or frame[23] != 17:
            continue
        if struct.unpack_from(">H", frame, 20)[0] & 0x1FFF:
            continue  # later fragment
        ihl = (frame[14] & 0x0F) * 4
        if struct.unpack_from(">H", frame, 14 + ihl + 2)[0] == port:
            count += 1
    return count / ((records[-1][0] - records[0][0]) / 1e9)


def without_first_lidar_packets(records: list[tuple[int, bytes]], drop: int) -> list[tuple[int, bytes]]:
    """The records without the first ``drop`` lidar datagrams: a capture that starts mid-frame."""
    out, dropped = [], 0
    for ts, frame in records:
        if dropped < drop and struct.unpack_from(">H", frame, 36)[0] == LIDAR_PORT:
            dropped += 1
            continue
        out.append((ts, frame))
    return out
