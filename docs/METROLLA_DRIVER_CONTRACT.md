# Metrolla driver contract (Ouster image)

The image `ghcr.io/metrolla-inc/ouster-ros-driver` (built from `Dockerfile.jazzy` on the `ros2`
branch; vendor base ouster-ros 0.15.1 `jazzy-0.15.1` with the Ouster SDK 0.16.2 since
`v0.15.1-metrolla.1`, see docs/VENDOR_DIFF.md) takes its settings from the environment the same way as the other Metrolla driver images
(Seyond, Hesai, LSLiDAR, Quanergy), and refuses a value it does not understand.

The contract is **opt-in**. Without `METROLLA_DRIVER_CONTRACT` (or with it empty or `0`) the image
runs the released `v1.0.0` entrypoint that fleets pin: `entrypoint.sh` is the v1.0.0 file with one
block in front of it (tests/legacy pins this byte for byte), and the image's command is unchanged.
What the vendor's driver underneath does changed with the 0.15.1 update (firmware 2.4.0 or later,
settings written to the sensor, per-point times): docs/VENDOR_DIFF.md. The `v1.0.0` image itself
is never rebuilt or moved.

Sensor firmware: **2.4.0 or later** (Ouster SDK 0.16 refuses older firmware before configuring
anything; the driver logs "Please upgrade your sensor to FW 2.4 or later" and keeps retrying).

## Switch

| `METROLLA_DRIVER_CONTRACT` | Behaviour |
|---|---|
| unset, empty, `0` | legacy: the v1.0.0 entrypoint runs the command (default: `ros2 launch ouster_ros driver.launch.py sensor_hostname:=192.168.1.201 viz:=false`) |
| `1` | contract: the environment below is checked, the parameter file rendered, the driver started |
| anything else | refused, exit 1 |

## Variables (with `METROLLA_DRIVER_CONTRACT=1`)

| Variable | Required | Accepted | Default | Becomes |
|---|---|---|---|---|
| `LIDAR_MODEL` | yes | `os0`, `os1`, `os2`, `osdome`, or with the channel count `os0-32`, `os0-64`, `os0-128`, `os1-32`, `os1-64`, `os1-128`, `os2-32`, `os2-64`, `os2-128`, `osdome-32`, `osdome-64`, `osdome-128`; any case, optional `ouster-` prefix, `-` and `_` ignored (so Ouster's own `OS-1-128`, `OS-DOME-128` work) | - | logged and written in the rendered file; the driver reads the actual model and calibration from the sensor |
| `SENSOR_IP` | yes (no with `RECORDING_FILE`) | the sensor's IPv4 address (no hostname) | - | `sensor_hostname` (recording: checked, unused) |
| `SENSOR_ID` | no | `[a-z][a-z0-9_]{0,30}`, no `__` | none | ROS namespace `/<SENSOR_ID>` (default `/ouster`), and the prefix of every frame |
| `DATA_PORT` | no | 1024-65534 | `7502` | `lidar_port`; `imu_port` is `DATA_PORT + 1` (default 7503) |
| `DEVICE_PORT` | no | `80` only | `80` | nothing: the SDK always uses the sensor's HTTP API on port 80 |
| `HOST_IP` | no | IPv4, optional `/1`-`/32`; not the sensor's address; with a prefix the sensor must be in the subnet | none | `udp_dest` (where the sensor sends data). Unset: the sensor sends to the address the driver contacted it from (`set_udp_dest_auto`), as today |
| `FRAME_ID` | no | `[A-Za-z_][A-Za-z0-9_]{0,63}`, not the housing/IMU frame name | `os_lidar`, or `<SENSOR_ID>_os_lidar` | `lidar_frame` and `point_cloud_frame` (the cloud's `header.frame_id`) |
| `POINTCLOUD_TOPIC` | no | a ROS topic name, absolute or relative to the namespace | `points` (`/ouster/points`, or `/<SENSOR_ID>/points`) | a remap of the node's `points` topic |
| `TIME_MODE` | no | `host`, `sensor`, `gps`, `ptp` (any case); `ntp` refused | `host` | `timestamp_mode`: host = `TIME_FROM_ROS_TIME` (host receive time; the sensor's own time source is not changed), sensor = `TIME_FROM_INTERNAL_OSC`, gps = `TIME_FROM_SYNC_PULSE_IN`, ptp = `TIME_FROM_PTP_1588` (stamps = sensor time + `ptp_utc_tai_offset` -37 s). sensor/gps/ptp are written to the sensor |
| `PUBLISH_SCAN` | no | false values only | false | - |
| `OUSTER_RUN_DIR` | no | absolute path | `/tmp/ouster` | where `driver_params.yaml` and `metadata.json` are written |
| `DUAL_LIDAR` | no | false values only (empty = false) | false | - (one container per sensor) |
| `RECORDING_FILE` | no | an absolute path under `/var/lib/metrolla/recordings/` (letters, digits, `_ . - /`, no `.` or `..` components, at most 255 characters), a regular file readable by the driver's uid, classic pcap | unset = live sensor | `pcap_file`; switches to recording playback (below) |
| `RECORDING_FORMAT` | with `RECORDING_FILE` | `pcap` (any case); `pcapng` refused by name ("convert on the host: editcap -F pcap"); refused without `RECORDING_FILE` | - | a check |
| `RECORDING_LOOP` | no | `1` or `0`; refused without `RECORDING_FILE` | `1` | `loop` true / false (`0`: one pass, then the node exits 0) |
| `RECORDING_METADATA` | with `RECORDING_FILE` | an absolute path under the same directory, the recording's sensor metadata JSON (legacy flat or current format, with or without UDP ports); refused without `RECORDING_FILE` | - | `metadata` (read; ports, model, calibration); without ports: a derived copy in `OUSTER_RUN_DIR` |
| `RECORDING_STAMPS` | no | `now` or `recorded`; refused without `RECORDING_FILE` | `now` | `timestamp_mode`: now = `TIME_FROM_ROS_TIME`, recorded = `TIME_FROM_INTERNAL_OSC` |

Fixed in contract mode (the rest of the vendor's `config/driver_params.yaml` is kept as it is):
the sensor's time-sync wiring is left as the sensor has it (`multipurpose_io_mode`,
`nmea_in_polarity`, `nmea_baud_rate`, `sync_pulse_in_polarity`, `sync_pulse_out_polarity` rendered
empty, so the driver does not send them; the vendor's file would reset them at every start; the
node still always writes `signal_multiplier` 1, `phase_lock_enable` false, `phase_lock_offset` 0,
`nmea_ignore_valid_char` false and `nmea_leap_seconds` 0),
`proc_mask: PCL|IMU|TLM` (no images, no raw packet topics, no LaserScan), `persist_config: false`
(nothing is saved on the sensor), `attempt_reconnect: true` every 5 s (the driver keeps trying while
the sensor is unreachable instead of sitting unconfigured), `pub_static_tf: true`
(`<sensor frame>` to lidar and IMU frames), `auto_start: true`, the sensor's own lidar mode and
packet profile (`lidar_mode` and `udp_profile_lidar` empty), `point_type: original`, organized and
destaggered clouds, best-effort (sensor data) QoS, and `metrolla_sensor_packets_only: true` (a
Metrolla parameter of the node, added by the contract next to `auto_start`).

**Another program's datagrams.** The SDK listens for the sensor's data on every address of the
host, so a datagram from any other source to the data port would be read as a broken packet. On
a product unit Fast DDS discovery sends such datagrams to 127.0.0.1:7502, the default lidar
port (participant 46 of domain 0: 7400 + 10 + 2 x 46), about 12 a second on a unit running a product
stack. With `metrolla_sensor_packets_only` the kernel drops every IPv4 datagram on the two
data ports whose source is not `SENSOR_IP`, and the node logs "Data ports 7502/7503: reading
datagrams from 192.168.1.201 only". So `DATA_PORT` needs no change on a product unit; images
before `v0.15.1-metrolla.3` log "Unexpected udp packet length: 504" continuously on 7502 and
reconfigure the sensor a second time at start (docs/VENDOR_DIFF.md, "The sensor's datagrams
only"); for those, a `DATA_PORT` outside 7410-7514 avoids it.

Topics (namespace `/ouster` or `/<SENSOR_ID>`): `points` (PointCloud2, or `POINTCLOUD_TOPIC`),
`points2` (second return, only with a dual-return profile on the sensor; not remapped), `imu`,
`telemetry`, `metadata`; services `get_metadata`, `get_config`, `set_config`, `reset`.

Frames: without `SENSOR_ID` `os_sensor`, `os_lidar` (or `FRAME_ID`), `os_imu` (the vendor's
names); with `SENSOR_ID=east` `east_os_sensor`, `east_os_lidar` (or `FRAME_ID`), `east_os_imu`.

Refusals: every problem is one line on stderr starting `ouster-driver: refusing to start:`, all
problems at once, exit 1. A legacy or vendor name (`SENSOR_PORT`, `SENSOR_TYPE`,
`SENSOR_HOSTNAME`, `LIDAR_PORT`, `IMU_PORT`, `UDP_DEST`, `LIDAR_IP`, `TIMESTAMP_MODE`,
`OUSTER_NS`, `LIDAR_MODE`, `UDP_PROFILE_LIDAR`, `PROC_MASK`, `PARAMS_FILE`) is refused with the
contract's name; an unknown variable under the contract's prefixes is refused with the closest
contract name. Other variables (`ROS_*`, `RMW_*`, ...) pass through to the node.

Commands with the switch on: none (or the image's default command) = run; `check` prints the
rendered file and the exec line; `check --json` the same as JSON; any other command is refused.

## Recording playback

With `RECORDING_FILE` the image replays a recording instead of a sensor: same namespace, topic
(and `POINTCLOUD_TOPIC` remap), frames (`SENSOR_ID`, `FRAME_ID`), `proc_mask`, QoS and parameter
file as live; **no sensor is contacted** (smoke: the container runs with `--network none`).

```yaml
environment:
  METROLLA_DRIVER_CONTRACT: "1"
  LIDAR_MODEL: os1-128
  SENSOR_ID: <sensors[].id>
  RECORDING_FILE: /var/lib/metrolla/recordings/dock_west.pcap
  RECORDING_FORMAT: pcap
  RECORDING_METADATA: /var/lib/metrolla/recordings/dock_west.json
  RECORDING_LOOP: "1"            # optional, default 1
  RECORDING_STAMPS: now          # optional, default now
volumes:
  - /var/lib/metrolla/recordings:/var/lib/metrolla/recordings:ro
# no network needed: network_mode none works (host is fine too: nothing is opened)
```

- **What runs.** `/opt/ros2_ws/install/metrolla_ouster_pcap/lib/metrolla_ouster_pcap/os_pcap_driver`,
  PID 1, with the rendered parameter file and `-r __ns:=/<SENSOR_ID or ouster>` (and the `points`
  remap). It loads the vendor's `os_cloud` and `os_pcap` components (the image is built with
  `BUILD_PCAP=ON`) into one process, as the vendor's `replay_pcap.launch.xml` composes them with a
  launch file. Nodes: `/<ns>/os_cloud` (publishes `points`, `imu`, `telemetry`, the static TF) and
  `/<ns>/os_pcap` (reads the file, publishes `metadata`, serves `get_metadata`, and passes the
  packets to `os_cloud` on `lidar_packets` and `imu_packets`). No `get_config`, `set_config`,
  `reset`. `os_pcap` paces the packets by the recorded spacing at real time, against an absolute
  schedule anchored at the start of each pass (a vendor change: the vendor's relative sleeps ran
  at about 0.92x); after a stall of more than 1 s it re-anchors rather than bursting.
- **Ports** come from the metadata (`udp_port_lidar`/`udp_port_imu`, top level in the legacy format,
  under `config_params` in the current one): `os_pcap` replays only the packets to those ports.
  `DATA_PORT`, if set, must equal the lidar port (refused naming both); `DATA_PORT + 1` is not
  used. `HOST_IP`, `DEVICE_PORT` and `SENSOR_IP` are checked as live and unused. An explicit
  `udp_port_lidar: 0` means lidar data was off and is refused.
- **Metadata without ports** (absent or `null`; old firmware writes legacy metadata without them,
  for example an OS2-128 on 1.14): the missing ports are **inferred from the recording** and the
  node reads a **derived copy** of the metadata, `<OUSTER_RUN_DIR>/metadata.json` (default
  `/tmp/ouster/metadata.json`), with the ports added in the file's own format (top level, or
  `config_params`); everything else is copied as it is and the mounted file is never changed.
  Inference reads up to 512 UDP datagrams (within the first 64 MiB) and counts each destination
  port's datagram sizes from the UDP header, so the first fragment of a fragmented datagram counts
  with its whole size: the lidar port is the one port whose datagrams have the lidar packet size of
  the metadata's data format and profile (the SDK's sizes: LEGACY `columns_per_packet x (16 +
  pixels_per_column x 12 + 4)`, 24896 bytes for 128 x 16; other profiles 32 + `columns_per_packet x
  (12 + pixels_per_column x pixel bytes)` + 32; without `udp_profile_lidar` the SDK takes LEGACY);
  the IMU port is the one other port with 48-byte datagrams (the LEGACY IMU profile), or none
  (`udp_port_imu: 0`). No such lidar port, more than one, or more than one IMU port is refused,
  naming the ports, counts and sizes found; so is a profile this image cannot size. `check` says
  "Ports inferred from the recording: lidar N (size S), IMU M" and the derived path;
  `check --json` has `ports_inferred`, `lidar_packet_bytes` and `derived_metadata`.
- **IP fragments.** A legacy 16-column packet (24896 bytes) is always fragmented at MTU 1500. The
  SDK's pcap reader reassembles IPv4 fragments before matching ports (`ouster_pcap/src/pcap.cpp`
  with `ip_reassembler.cpp`, pinned by `tests/unit/test_recording.py`); the check reads the first
  fragments, which carry the UDP header. Smoke step 7f replays a fragmented LEGACY capture with
  metadata without ports.
- **Stamps.** `TIME_MODE` (the sensor's clock source) means nothing for a file: unset or `host` is
  accepted, anything else is refused with the pointer to `RECORDING_STAMPS`. `RECORDING_STAMPS=now`
  (default) renders `TIME_FROM_ROS_TIME`: `os_cloud` stamps each scan with the host clock when its
  packets arrive (the same rule as live `TIME_MODE=host`), so stamps follow the host clock and keep
  the recorded spacing (the packets are paced by it). They never go back, also at a loop: the
  contract also sets the Metrolla `os_cloud` parameter `metrolla_monotonic_stamps: true`, because
  the vendor's rule gives two equal or decreasing stamps after a partial frame (a recording that
  starts mid-frame, at every pass); such a stamp becomes the previous one plus 1 us
  (docs/VENDOR_DIFF.md). `recorded` renders `TIME_FROM_INTERNAL_OSC`: the packets' own column times as
  recorded (whatever clock the sensor used then: since boot, PTP, ...); they repeat at each loop.
- **Loop.** `RECORDING_LOOP=1` restarts the file at its end. A recording of **one frame** is no
  use for playback: it gives at most **one** cloud, not one per loop, because the SDK's
  `ScanBatcher` drops packets whose frame id equals the frame it has just finished (every later
  pass of a one-frame file is the same frame id), and that cloud is published right after start,
  before a subscriber may have matched (CI: none received). Recordings of three or more frames loop
  normally (smoke: a 10-frame file). With `RECORDING_LOOP=0` the node exits 0 at the end of the
  file (`os_pcap` shuts the process down); a compose `restart: unless-stopped` would then play it
  again.
- **Checked before start** (refused, exit 1, one line per problem, as all refusals): the paths (no
  link out of the directory), the metadata (JSON object; legacy or all seven sections of the
  current format, which is the SDK's own test; `pixels_per_column`, `columns_per_frame`,
  `columns_per_packet`; one `pixel_shift_by_row`, `beam_altitude_angles`, `beam_azimuth_angles`
  entry per row; `udp_port_lidar` 1-65535, `udp_port_imu` 0-65535; in the current format a
  non-empty `udp_dest`, without which the SDK switches lidar data off), then the pcap: classic pcap
  in either byte order with microsecond or nanosecond timestamps (all four are read by the SDK's
  reader, libtins over libpcap, which scales nanoseconds); pcapng (`0a0d0d0a`) refused by name, any
  other start refused; link type Ethernet (1, also with one VLAN tag) or Linux cooked capture (113);
  at least one UDP packet (IPv4 or IPv6, first fragments) to the metadata's lidar port, else refused
  naming the ports found; no such packet cut short by the snap length. The scan reads at most 64 MiB
  and stops after 16 lidar packets. Not checked: that the packets' size fits the metadata's profile,
  the full SDK parse of the metadata (the node logs a parse error and publishes nothing).
- **`check` / `check --json`** show it: the header of the rendered file says recording playback,
  the file, format, loop, metadata (and its format), stamps and ports; `--json` has `"mode":
  "recording"` and a `recording` object (`file`, `format`, `loop`, `metadata`, `metadata_format`,
  `prod_line`, `stamps`, `lidar_port`, `imu_port`, `pcap` facts, `nodes`); the exec line is
  `os_pcap_driver`. Live `--json` has `"mode": "live"`, `"recording": null`.
- The files must be readable by uid 97000 (mode 0644 and a 0755 directory on the host).
- Consumers in other processes: a 1024x128 cloud is about 6 MB and is published best effort, as
  live. On Fast DDS's default transports it crosses processes as UDP fragments and a subscriber
  that falls behind loses whole clouds (seen in CI). Measure cloud rates with
  `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA` (or a tuned profile) on both sides, not on the default.

## How it runs

`/entrypoint.sh` execs `/opt/metrolla/ouster/contract-entrypoint.sh`, which sources ROS 2 Jazzy and
the workspace and execs `python3 -I /opt/metrolla/ouster/ouster_env.py`. That checks the
environment, writes `<OUSTER_RUN_DIR>/driver_params.yaml` (the vendor file with the contract's keys
replaced; each must exist exactly once or the image build fails) and execs
`/opt/ros2_ws/install/ouster_ros/lib/ouster_ros/os_driver` with `--params-file` and
`auto_start: true`. The node is PID 1 and ends cleanly on SIGTERM (rclcpp's handler), exit 0. No
launch file runs: the vendor's `driver.launch.py` only drives the same configure and activate
transitions that `auto_start` requests.

## For the product (metrolla-edge generator)

```yaml
image: ghcr.io/metrolla-inc/ouster-ros-driver:v0.15.1-metrolla.1@sha256:<digest from the tag's workflow run>
user: "97000:97000"
read_only: true
tmpfs: [/tmp]
network_mode: host
ipc: host
cap_drop: [ALL]
security_opt: ["no-new-privileges:true"]
environment:
  METROLLA_DRIVER_CONTRACT: "1"
  LIDAR_MODEL: os1-128            # metrolla-edge model "ouster-os1-128" without the vendor prefix (or with it)
  SENSOR_IP: 192.168.1.201
  SENSOR_ID: <sensors[].id>
  DATA_PORT: "7502"               # IMU on DATA_PORT + 1; two sensors on one host need different ports
  FRAME_ID: <frame>               # optional
  POINTCLOUD_TOPIC: <topic>       # optional
  TIME_MODE: host                 # or ptp when the site has PTP
# no command, no config file mount
```

Same uid for every ROS container on the host: with host IPC, Fast DDS (the image's default RMW)
delivers between processes through shared memory, and a subscriber running as another uid gets
discovery but no data (seen in the smoke test: a root subscriber received nothing from the driver
at uid 97000). The smoke test runs its subscriber as 97000.

Host firewall: allow UDP `DATA_PORT` and `DATA_PORT + 1` in from the sensor, TCP 80 out to the
sensor.

## Vendor code changes

Two, each in its own commit. First (added with the 0.15.1 update): scans from a sensor on
firmware before 3.2 get an empty `WINDOW` field, which the vendor's point tables read and SDK 0.16
leaves out; without it 0.15.1 aborts on the first scan (docs/VENDOR_DIFF.md). Second (kept through
the 0.15.1 update, still needed there): `~OusterDriver` now stops the sensor connection thread before its packet
handlers and publishers are destroyed (`os_driver_node.cpp`; `stop_sensor_connection_thread` moved
to protected in `os_sensor_node.h`). Before, SIGTERM while packets arrived could crash the node
(exit 139 in the smoke test, intermittently). The vendor's `ros2` head has the same destructor;
worth reporting upstream. It affects legacy mode too, only at shutdown.

A third, build only (recording playback): `ouster-ros/CMakeLists.txt` links the SDK's
`ouster_pcap` into `os_pcap_component` only instead of into `ouster_ros_library`, so the image's
`BUILD_PCAP=ON` leaves the live `os_driver` linked as before (docs/VENDOR_DIFF.md). A fourth, for
recording playback only (`os_pcap_node.cpp`): the replay is paced against an absolute schedule per
pass instead of a relative sleep after each packet, which ran at about 0.92x real time. A fifth,
behind the `os_cloud` parameter `metrolla_monotonic_stamps` that only recording playback sets:
cloud stamps never go back after a partial frame. A sixth, behind the `os_driver` parameter
`metrolla_sensor_packets_only` that every live contract run sets: the data sockets take the
sensor's own datagrams only (below, "Another program's datagrams").

## Release tags

`v<vendor version>-metrolla.<n>`: the first from this vendor base is `v0.15.1-metrolla.1`. The
image workflow (`.github/workflows/build-and-push.yml`) pushes only for such a tag, from the tagged
commit, and never over an existing image tag; any other `v*` tag is refused. `v1.0.0` stays the
fleets' image until they are repinned after a bench run with a real sensor.

## Proven on a real sensor

8 Dec 2026, one sensor: an OS1-64 (`prod_line` OS-1-64-U02, part 840-102145-D, firmware v2.5.3;
upgraded from 2.1.1, which the SDK refuses), mode 1024x20, `RNG19_RFL8_SIG16_NIR16`, IMU
`LEGACY`, clock `TIME_FROM_INTERNAL_OSC`, on a 1 Gbit/s USB network port of an amd64 unit that
was running a product stack (about 36 Fast DDS participants in domain 0) beside it. The image was
`v0.15.1-metrolla.2` by its index digest, run alone as the product template runs it (host
network and IPC, read-only root, tmpfs `/tmp`, `cap_drop: ALL`, the product's Fast DDS profile)
in another DDS domain, with `LIDAR_MODEL=os1-64`, `SENSOR_IP`, `HOST_IP` and `DATA_PORT`.

- **Ten minutes, `DATA_PORT=17502`:** 11,995 clouds in 600 s on `/ouster/points` (20.0 Hz by
  their stamps, every gap between 45.8 and 54.3 ms), 1024 x 64, 48-byte points, frame
  `os_lidar`; `/ouster/imu` at 99.99 Hz. On the wire over 611.9 s: 783,268 lidar datagrams
  (1280.0/s, 9 IP fragments each), 12,239 frames with no frame id missing and none incomplete;
  the capture dropped none; the host's `UdpRcvbufErrors` and `IpReasmFails` did not move. The
  driver logged 18 lines, none a warning or an error.
- **What the start wrote:** with the contract's values equal to the sensor's own, the
  configuration read back from the sensor was byte-identical before and after (same sha256);
  with another `DATA_PORT`, only `udp_port_lidar` and `udp_port_imu` changed, and nothing was
  saved on the sensor. The sensor's `initialization_id` goes up at each start (a
  `reinitialize`), and it sends no data for about 15 s after one.
- **`DATA_PORT=7502` (the default) on that unit:** the unit's Fast DDS discovery reaches the
  port; with `v0.15.1-metrolla.2` the clouds still came at the full rate, with a warning about
  12 times a second and a second reconfiguration at start. With `metrolla_sensor_packets_only`
  (`v0.15.1-metrolla.3`): 2,371 clouds in 120 s at 20.0 Hz, no gap, no frame missing, no
  warning (above, "Another program's datagrams").
- **Firmware 2.1.1** (before the upgrade): the driver cannot start, as documented (the SDK
  needs 2.4).
- A product unit's firewall must let the sensor's data in (the unit does that for a sensor in
  its deployment file); a driver run by hand beside it sees no data until it does.

Not done on that sensor: `TIME_MODE` other than `host` (no PTP grandmaster with a hardware clock
on that network, no sync pulse), a power loss while running, arm64, a second sensor, and the
product stack itself reading the clouds.

## Not proven (needs hardware)

Recording playback is proven in CI with the SDK's OS-2-128 recording (legacy metadata, firmware
2.3.0) and a 10-frame file built from it, on amd64 only (the arm64 image is built, not run). Not
proven: recordings from other models, modes and profiles (dual return, FW 3.2 IMU profile, RGB),
current-format metadata written by a real sensor (only the converted SDK file in the unit and
regression tests), pcaps of several GB (the check is bounded; replay speed is the SDK's), and a
real old-firmware capture (the LEGACY, fragmented, no-port case is proven with the SDK's frame
converted to LEGACY packets; the OS2-128 firmware 1.14 2048x10 sample is for the bench). Not
handled: IPv6 fragments (the check reads IPv4 first fragments only).



Beyond the one sensor above, everything is proven in CI only, against a fake sensor that replays a real
OS-2-128 recording (recorded on firmware 2.3.0, from the Ouster SDK's test data), reports firmware
2.5.3 or 3.1.0 to the driver and answers the SDK's HTTP calls: see TESTING.md. Not proven: the
firmware of the fleet sensors (2.4.0 or later needed), a real sensor's HTTP API behaviour on each
firmware (2.4, 2.5, 3.0, 3.1, 3.2), what a real sensor does with the settings written at start
(docs/VENDOR_DIFF.md item 2), `set_udp_dest_auto` on a multi-homed host, PTP and sync-pulse time
on a real sensor (the TAI-UTC offset), `attempt_reconnect` after a real power loss, packet loss at
2048x10 / dual-return profiles, the OSDome, OS0 and OS1 geometry (only OS-2-128 packets are
replayed), the factory network settings (DHCP, link-local, `os-<serial>.local`).
