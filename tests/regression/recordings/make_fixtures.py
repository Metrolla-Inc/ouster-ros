#!/usr/bin/env python3
"""Writes this directory's recording-playback fixtures (RECORDING_FILE, RECORDING_METADATA) from
the smoke test's recording, docker/smoke/recording/ (the Ouster SDK's own test data, BSD 3-Clause,
LICENSE-ouster-sdk there). tests/unit/test_recording.py checks that running it again writes the
same bytes, and that every fixture is tracked by git.

The goldens (tests/regression/cases/recording-*.env, refused-recording-*.env) and the smoke test's
check step see this directory as /var/lib/metrolla/recordings/.

Usage: python3 tests/regression/recordings/make_fixtures.py
"""

from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "docker/smoke"))
import ouster_packets as op  # noqa: E402

PCAPNG_SECTION_HEADER = bytes.fromhex("0a0d0d0a1c0000004d3c2b1a01000000ffffffffffffffff1c000000")


def fixtures() -> dict[str, bytes]:
    rec = op.load()
    records = op.read_records(Path(str(op.RECORDING) + ".pcap"))[:6]  # 5 lidar, 1 IMU packet
    meta = json.loads(Path(str(op.RECORDING) + ".json").read_text())
    out: dict[str, bytes] = {}

    def pcap(name: str, recs, **kw) -> None:
        path = HERE / ".tmp.pcap"
        op.write_pcap(path, recs, **kw)
        out[name] = path.read_bytes()
        path.unlink()

    pcap("sdk-frame.pcap", records)  # the recording's first six records, unchanged
    pcap("sdk-frame-ns-big-endian.pcap", records, byte_order=">", nanosecond=True)
    pcap("short-snaplen.pcap", records, snaplen=1514, caplen=1514)
    pcap("linux-sll2.pcap", records, linktype=276)
    pcap("other-ports.pcap", [(ts, op.udp_frame(port, bytes(64), sport=port))
                              for ts, _ in records for port in (2368, 2369)])
    out["sdk-frame.pcapng"] = PCAPNG_SECTION_HEADER
    out["sdk-frame.json"] = json.dumps(meta, indent=2).encode() + b"\n"
    out["sdk-frame-current.json"] = json.dumps(
        op.nested_metadata(rec, udp_dest="192.168.1.100", firmware="2.5.3"), indent=2).encode() + b"\n"
    no_ports = {k: v for k, v in meta.items() if k not in ("udp_port_lidar", "udp_port_imu")}
    out["no-ports.json"] = json.dumps(no_ports, indent=2).encode() + b"\n"
    # An old sensor's capture (ports inferred): LEGACY profile, IP-fragmented at MTU 1500, lidar
    # to 49916 and IMU to 58290, one unrelated datagram, legacy metadata without ports.
    legacy, ip_id = [], 1
    for ts, frame in records:
        dport = struct.unpack_from(">H", frame, 36)[0]
        payload = frame[42:]
        if dport == op.LIDAR_PORT:
            payload, dport = op.legacy_lidar_packet(rec, payload), 49916
        else:
            legacy.append((ts, op.udp_frame(5353, bytes(60), sport=5353)))
            dport = 58290
        legacy += [(ts, piece) for piece in op.fragments(dport, payload, ip_id)]
        ip_id += 1
    pcap("legacy-fragmented.pcap", legacy)
    out["legacy-no-ports.json"] = json.dumps(op.sample_like_metadata(rec), indent=2).encode() + b"\n"
    out["partial-current.json"] = json.dumps({"sensor_info": {"prod_line": "OS-2-128"},
                                              "config_params": {"udp_port_lidar": 7502}}).encode()
    out["not-json.json"] = b"udp_port_lidar: 7502\n"
    return out


def main() -> int:
    for name, data in fixtures().items():
        (HERE / name).write_bytes(data)
    return 0


if __name__ == "__main__":
    sys.exit(main())
