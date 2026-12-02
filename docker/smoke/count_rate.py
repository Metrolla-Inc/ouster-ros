#!/usr/bin/env python3
"""Smoke check of recording playback pacing, run inside the driver image: counts messages on the
replay's packet topic (ouster_sensor_msgs/PacketMsg, best effort) and on its PointCloud2 topic
over a window after a warm-up, and prints the rates as JSON.

The bug this catches: the vendor's os_pcap slept relative to the previous packet and replayed at
about 0.92x real time (docs/VENDOR_DIFF.md, "Replay pacing").

Usage: count_rate.py PACKET_TOPIC POINTS_TOPIC [--warmup 3] [--seconds 20]
Exit 0 always when it could subscribe; the caller compares the rates.
"""

from __future__ import annotations

import argparse
import json
import sys
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("packets")
    ap.add_argument("points")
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
    arrivals: dict[str, list[float]] = {"packets": [], "points": []}
    # raw: the serialized message, not deserialized (only arrivals are counted)
    node.create_subscription(PacketMsg, args.packets,
                             lambda _m: arrivals["packets"].append(time.monotonic()), qos, raw=True)
    node.create_subscription(PointCloud2, args.points,
                             lambda _m: arrivals["points"].append(time.monotonic()), qos, raw=True)
    start = time.monotonic()
    begin, end = start + args.warmup, start + args.warmup + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    out = {"seconds": args.seconds}
    for key, times in arrivals.items():
        window = [t for t in times if begin <= t < end]
        out[f"{key}_per_s"] = round(len(window) / args.seconds, 3)
        out[f"{key}_total"] = len(times)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
