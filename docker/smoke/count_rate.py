#!/usr/bin/env python3
"""Smoke check of recording playback pacing, run inside the driver image: counts messages on the
replay's packet topic (ouster_sensor_msgs/PacketMsg, best effort) and on its PointCloud2 topic
over a window after a warm-up, and prints the rates as JSON.

The bug this catches: the vendor's os_pcap slept relative to the previous packet and replayed at
about 0.92x real time (docs/VENDOR_DIFF.md, "Replay pacing").

One topic per process (--packets or --points): one subscriber taking 640 packets/s and 6 MB
clouds at once loses clouds itself (CI run 46989699632: 7.25 clouds/s counted next to the packets).
With --points the clouds' header stamps are kept, and the gaps between consecutive stamps show
whether scans are missing at the source (a gap of two frame periods) or only at this subscriber.

Usage: count_rate.py (--packets TOPIC | --points TOPIC) [--warmup 3] [--seconds 20]
Exit 0 always when it could subscribe; the caller compares the rates.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    which = ap.add_mutually_exclusive_group(required=True)
    which.add_argument("--packets")
    which.add_argument("--points")
    ap.add_argument("--warmup", type=float, default=3.0)
    ap.add_argument("--seconds", type=float, default=20.0)
    args = ap.parse_args()

    import rclpy
    from ouster_sensor_msgs.msg import PacketMsg
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2

    rclpy.init()
    node = rclpy.create_node("metrolla_smoke_rate")
    qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
    arrivals: list[float] = []
    stamps: list[tuple[float, float]] = []  # (arrival, header stamp) of each cloud
    key = "packets" if args.packets else "points"
    if args.packets:
        # raw: the serialized message, not deserialized (only arrivals are counted)
        node.create_subscription(PacketMsg, args.packets,
                                 lambda _m: arrivals.append(time.monotonic()), qos, raw=True)
    else:
        def cloud(raw: bytes) -> None:
            arrivals.append(time.monotonic())
            # CDR: 4-byte encapsulation header, then header.stamp sec (int32), nanosec (uint32)
            sec, nsec = struct.unpack_from("<iI", raw, 4)
            stamps.append((arrivals[-1], sec + nsec * 1e-9))
        node.create_subscription(PointCloud2, args.points, cloud, qos, raw=True)
    start = time.monotonic()
    begin, end = start + args.warmup, start + args.warmup + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    out = {"seconds": args.seconds}
    window = [t for t in arrivals if begin <= t < end]
    out[f"{key}_per_s"] = round(len(window) / args.seconds, 3)
    out[f"{key}_total"] = len(arrivals)
    if stamps:
        s = [stamp for t, stamp in stamps if begin <= t < end]
        gaps = [round(b - a, 3) for a, b in zip(s, s[1:])]
        exact = [b - a for a, b in zip(s, s[1:])]
        out["stamp_gaps_s"] = {"min": min(gaps, default=None), "max": max(gaps, default=None),
                               "over_0.15": sum(g > 0.15 for g in gaps), "count": len(gaps)}
        # Consecutive received stamps (a missed cloud does not hide a step back): steps <= 0.
        out["non_increasing_steps"] = sum(step <= 0 for step in exact)
        out["smallest_step_s"] = min(exact, default=None)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
