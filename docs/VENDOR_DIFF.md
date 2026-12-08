# Vendor update: ouster-ros 0.13 base to `jazzy-0.15.1`

Status (23 Nov 2026): **taken on branch `feat/jazzy-0.15.1`** (owner decision, 22 Nov 2026:
Ouster targets the vendor's Jazzy release `jazzy-0.15.1`). This file replaces the plan written
when the update was not yet taken (D3 part A, `docs/VENDOR_UPDATE_PLAN.md`).

## What was merged

| | Commit | Date | Notes |
|---|---|---|---|
| Old vendor base | `a46cda1` | 2025-11-06 | vendor `ros2` (0.13.x line), one commit after the split point `06e7e29` |
| Fleet tag `v1.0.0` | `541d632` | 2026-02-10 | old base + Metrolla's container changes; fleets pin `ouster-ros-driver:v1.0.0` |
| `ros2` before this change | `2bf426d` | 2026-11-22 | `v1.0.0` + the driver contract (ouster-ros #3) |
| **New vendor base** | **`73cf036`** | 2026-08-22 | tag `jazzy-0.15.1` = head of vendor branch `jazzy-devel` (also tagged `0.15.1`, `humble-0.15.1`, `kilted-0.15.1`, `rolling-0.15.1`, `release-0.15.1`); ouster-ros 0.15.1, Ouster SDK 0.16.2 **in-tree** (`ouster-ros/ouster-sdk`, no submodule) |

How: `git merge jazzy-0.15.1` into `ros2` (no rebase of the published branch). The vendor's
jazzy line split from `ros2` at `06e7e29`; the old base `a46cda1` is that commit plus "Add OpenCV
to library dependencys", which 0.15.1 supersedes (it links OpenCV through `OpenCV_LIBS`).

Conflicts and how they were resolved:

- `ouster-ros/package.xml`: kept the vendor's new `curl` and `spdlog` dependencies and Metrolla's
  `<build_depend>libopencv-dev</build_depend>`.
- `ouster-ros/CMakeLists.txt`: took the vendor's file. Metrolla's `cv_bridge` lines (`find_package`
  and in `ouster_ros_library_deps`, commit `7d9df72` "fix: workflow build") were a workaround for
  the old base's `OpenCV` entry in `ament_target_dependencies`; 0.15.1 links `${OpenCV_LIBS}`
  directly, so the workaround is not needed. `cv_bridge` stays a `package.xml` dependency (the
  vendor's) and is still installed by `Dockerfile.jazzy`.
- The `ouster-ros/ouster-sdk` submodule (SDK Release-0.11.1, `483206f`) became the vendor's in-tree
  SDK 0.16.2; `.gitmodules` is gone.

Metrolla's changes, all kept (`git diff jazzy-0.15.1 HEAD`): `Dockerfile.jazzy`, `entrypoint.sh`
(the v1.0.0 file plus the opt-in block), `docker-compose.yml`, `Dockerfile` edits, the
`sensor_hostname` launch argument in `launch/driver.launch.py`, `libopencv-dev` in `package.xml`,
the contract (`docker/`), tests, workflows (`build-and-push.yml`, `ci.yml`; the vendor's
`docker-image.yml` and PR template stay removed), docs, and the vendor code changes below.

Adaptations made for 0.15.1 in this change:

- `Dockerfile.jazzy` installs the in-tree SDK's build dependencies `libzip-dev`, `libssl-dev`,
  `pkg-config`, and its SDK check now looks for the in-tree copy (same past-bug test).
- The smoke test's recording (the SDK's own test data) is not in the in-tree SDK, so it lives in
  `docker/smoke/recording/` (same bytes, same sha256, SDK licence alongside).
- The contract leaves the sensor's time-sync wiring alone (below, item 2).
- The fake sensor speaks both HTTP APIs SDK 0.16 uses and reports a firmware version per run.

**Vendor code changes: two, each in its own commit.**

1. **New with this update: firmware before 3.2 crashed 0.15.1 on its first scan.** The point
   types' field tables (`sensor_point_types.h`) read the `WINDOW` field for the
   `RNG19_RFL8_SIG16_NIR16` (the default single-return profile), `RNG19_RFL8_SIG16_NIR16_DUAL`,
   `RNG15_RFL8_NIR8_DUAL` and `RNG15_RFL8_WIN8` profiles, but SDK 0.16 leaves `WINDOW` out of a
   `LidarScan` for firmware before 3.2 (`get_field_types`: "remove WINDOW if FW is < 3.2").
   `LidarScan::field()` threw in the scan processing thread and the process aborted: no point
   cloud in legacy mode (the launch process stays up, the node is gone after a few IMU messages),
   and the container exits in contract mode. Found by this change's first CI smoke run (fake
   sensor on 2.5.3 and 3.1.0); reproduced locally with the SDK built from this tree ("Field
   'WINDOW' not found in LidarScan" on 2.5.3 and 3.1.0, present on 3.2.0). Fix
   (`lidar_packet_handler.h`): a scan without `WINDOW` gets an empty one (there is no window data
   before FW 3.2), the way the vendor already adds its RGB fields to the same scans. Not fixed in
   the vendor's `ros2` head (`bbe9a89`) either; worth reporting upstream. Proof: past-bug test
   (source check, fails on the vendor's file) and the smoke runs on 2.5.3 and 3.1.0 (no WINDOW)
   and 3.2.0 (WINDOW from the packets).
2. **Kept from #3** (`~OusterDriver` stops the sensor connection thread before the node's
handlers and publishers are destroyed; `stop_sensor_connection_thread` protected) is **still
needed**: 0.15.1's `~OusterDriver` is unchanged and `~OusterSensor` still stops the thread only
after the derived members are gone. It merged without conflict; the past-bug test still checks it
and the smoke test still stops the driver five times under load.

## Recording playback (`BUILD_PCAP=ON`, `v0.15.1-metrolla.2`)

A third vendor change, build only, in its own commit. The contract's recording playback
(docs/METROLLA_DRIVER_CONTRACT.md) needs the vendor's `os_pcap` component, which
`ouster-ros/CMakeLists.txt` builds only with `BUILD_PCAP` (default OFF; the image now passes
`-DBUILD_PCAP=ON`). The vendor's file then also appends `ouster_pcap` to `OUSTER_TARGET_LINKS`,
which is linked into `ouster_ros_library`, the shared library every component, the live
`os_driver` included, links: the live driver would carry the SDK's pcap reader and depend on
libpcap and libtins at run time although it never reads a file. Changed: `ouster_pcap` is no
longer appended to `OUSTER_TARGET_LINKS`; `target_link_libraries(os_pcap_component ouster_pcap)`
inside the `BUILD_PCAP` block links it into the pcap component only (the vendor's lines are kept
as a comment). With this, `ouster_ros_library` and `os_driver` are built and linked exactly as
without `BUILD_PCAP` (the SDK's `ouster_client` does not depend on the option; `ouster_pcap` is a
separate static target). Why not take the vendor's linkage: no reason to change the live binary
for a feature it does not use, and legacy mode (the fleets' path) stays as built before. Worth
offering upstream (the vendor's own `os_pcap_component` is the only user).

No vendor source changes for playback: Metrolla's `metrolla_ouster_pcap` package (its own
directory, not under `ouster-ros/`) adds `os_pcap_driver`, which loads the vendor's `os_cloud` and
`os_pcap` components into one process, as rclcpp_components' generated executables load one.
Found while doing this (vendor behaviour, not changed): a one-frame recording played in a loop
gives at most one cloud, right after start (the SDK's `ScanBatcher` drops packets of the frame id it
has just finished; in CI the subscriber received none);
`os_pcap` starts sending on activation, so the first packets can reach `os_cloud` before it has
subscribed (the first scan can be partial, as live). Proof: unit `test_recording.py` (CMake
linkage), the image build in CI (amd64, arm64), smoke step 7 (playback) and steps 2-6 unchanged
(live and legacy); smoke step 1 checks the direct dependencies (`readelf -d`, NEEDED) that `libouster_ros_library.so` and
`libos_driver_component.so` link neither libpcap nor libtins and `libos_pcap_component.so` links both.

## Replay pacing (`os_pcap_node.cpp`, `v0.15.1-metrolla.2`)

A fourth vendor change, in its own commit: recording playback replayed slower than real time.
The vendor's `read_packets` slept, after each packet, the recorded gap to the next one minus the
time spent publishing: `sleep_for((curr_ts - prev_ts) - (end - start))`. Every sleep overslept by
tens of microseconds (the scheduler's wake-up latency) and nothing made up for it, so the error
added up packet by packet: on bench3 an OS2-128 2048x10 recording (complete capture: 1,280 lidar
datagrams/s, 128 per frame, 10.08 frames/s) replayed at about 0.92x real time
(`/west/lidar_packets` 1,181.8/s, `/west/imu` 92.15/s, the same ratio, so pacing and not drops;
`/west/points` 8.96 Hz). Reproduced on this machine with the two pacing loops alone: 1,400
packets 714 us apart took 1.078 s with the vendor's sleeps (0.93x) and 0.9997 s with the fix.

Changed: each pass of the file is paced against an absolute schedule, anchored at its first
packet (`wall0 = steady_clock::now()`, `file0` = the first packet's time), and each next packet
is published at `sleep_until(wall0 + (ts - file0))`, so oversleeping one packet shortens the wait
for the next. A schedule more than 1 s late (a stall) or a packet time going back re-anchors at the
current packet instead of publishing the backlog in a burst. `read_packets` runs once per loop
pass, so each pass anchors anew. The progress print is unchanged. Proof: past-bug test
`test_replay_paces_against_an_absolute_schedule` (and that its check fails on the vendor's
`jazzy-0.15.1` file, where that tag is fetched); smoke step 7a counts 20 s of the looped 10-frame
file on `/replay/lidar_packets` (at least 97% of the file's packet rate; CI 46989699632: 640.5 of
641.1/s, 0.999x). Worth offering upstream.

Counting clouds from another process: with Fast DDS's default transports a 6 MB best-effort
PointCloud2 crosses processes as UDP fragments, and a subscriber that falls behind loses whole
clouds (CI: 7.25/s and, with two counters at once, 0.4/s counted while the packets ran at 0.999x
and `os_cloud` logged no drop; 6.05/s with `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`, which
`ROS_LOCALHOST_ONLY=1` likely overrides). So the cloud rate is counted for the record only (steps
7h and 7g), not required; a requirement of 9.5 clouds/s needs an in-process count or a transport
that delivers every cloud to the counter. This is not new with playback (the live driver publishes the same
clouds), but a rate measured by an out-of-process subscriber on the default transport (bench3's
8.96 Hz included) can be lower than what the node publishes.

## Monotonic stamps (`lidar_packet_handler.h`, `os_cloud_node.cpp`, `v0.15.1-metrolla.2`)

A fifth vendor change, in its own commit, active only when the new `os_cloud` parameter
`metrolla_monotonic_stamps` is true; the contract sets it for recording playback with
`RECORDING_STAMPS=now` only. Live mode, legacy mode and `RECORDING_STAMPS=recorded` do not set it,
and the live `os_driver` and `os_image` nodes create their handlers without it (default false),
so they are unchanged.

The bug: with `TIME_FROM_ROS_TIME` (`lidar_handler_ros_time`) a cloud's stamp is the frame time
set when the previous scan ended, from the packet that ended it: its arrival minus its first
column's offset. A scan ended by the next frame's first packet (a partial frame) gives that
frame's start; a scan ended by its own last packet (a complete frame) gives the start of the scan
just ended, so stamps run one frame behind. After a partial frame the two rules meet: the frame
after it is stamped with its own start, the one after that with the same start plus the arrival
jitter, which can be zero or negative. A recording that starts mid-frame does this at every loop
pass: bench3 (OS2-128 2048x10, first frame 46 of 128 packets, about 11 s per pass) saw 2
non-increasing steps in 287 clouds; CI saw a smallest step of -0.0 s (46996431091). A live sensor
gives such partial frames only at start-up or after lost packets.

Changed: with the parameter, a stamp that is not after the previous one becomes the previous one
plus 1 us (`lidar_handler_ros_time`). The two clouds concerned are then 1 us apart; every later
stamp is as before. Not changed: the one-frame lag itself (a larger change to the vendor's
timing; live behaviour would move). Proof: past-bug tests (a model of the vendor's rule shows the
repeated stamp after a partial frame and none with the guard; the guard is in the code and the
check fails without it); unit tests (rendered true for `now`, false for `recorded`, never live;
`os_cloud` declares it false; the live nodes do not pass it); smoke step 7g requires 0
non-increasing steps between received clouds over about 20 passes of a 10-frame file starting
mid-frame, and step 7h the same for a file of complete frames.

## The sensor's datagrams only (`os_sensor_node.cpp`, `v0.15.1-metrolla.3`)

A sixth vendor change, in its own commit, active only when the new `os_driver` parameter
`metrolla_sensor_packets_only` is true; the contract sets it for every live run. Legacy mode
(the vendor's parameter file) and recording playback (no socket) do not have it.

The bug, found with a real OS1-64 on a product unit (8 Dec 2026): the SDK binds the lidar and IMU
sockets to every address of the host (`udp_data_socket`, `client.cpp`), so any datagram sent to
the data port from anywhere reaches the node, and `recv_fixed` reads one of another length as a
failed packet ("Unexpected udp packet length: N", a warning each). On a product unit that
"anywhere" is the unit itself: every Fast DDS participant sends discovery datagrams to
127.0.0.1 on the ports 7400 + 250 x domain + 10 + 2 x n for the first 53 participants (the
product profile's `maxInitialPeersRange`), and n = 46 in domain 0 is **7502**, Ouster's default
lidar port. Measured on a unit running a product stack (about 36 Fast DDS participants): about 12 such
504-byte datagrams a second. Two effects: the warning about 12 times a second for as long as the driver runs, and,
because `read_lidar_packet` reactivates the sensor after 60 failed reads in a row with no lidar
packet between them, a second reconfiguration of the sensor at every start (the sensor sends
nothing for about 15 s while it initializes, the discovery datagrams keep coming). Once lidar
packets flow the count resets at each one, so the driver then holds: clouds came at the full
rate, with the warnings.

The fix: after the client is made, `create_sensor_client` attaches a classic BPF socket filter
(`SO_ATTACH_FILTER`) to both data sockets that passes an IPv4 datagram only when its source
address is the sensor's (`sensor_hostname`, which the contract requires to be an IPv4 address),
and passes anything that is not IPv4 as before. The kernel drops the rest before the socket sees
it (counted in `Udp InErrors`), so the SDK is not changed. A host name or a multicast
destination gets no filter, and the node says so in a warning. With the filter on, the node
logs "Data ports L/I: reading datagrams from A only".

Proof: on the real sensor, default port 7502, beside the unit's DDS traffic (1,498 foreign
datagrams to 127.0.0.1:7502 in 125 s): 2,371 clouds in 120 s at 20.0 Hz with no gap, 2,500
frames on the wire with none missing, and a driver log of 19 lines with no warning; the same
image without the change logged the warning 363 times in 30 s and reconfigured the sensor a
second time at start. In CI: smoke step 4a sends 504-byte datagrams to 127.0.0.1:7502 and 7503 for the whole
run, the sensor's start included, and requires that none is read, that the kernel dropped them
and that the node did not reconfigure the sensor over read errors; a past-bug test pins the
filter, the parameter and the two calls, and fails without any of them; unit tests pin the
render (true for every live run, never for a recording, absent from the vendor's file).

Not covered: IPv6 (passed unfiltered, as before); a second sensor behind the same address (NAT);
a sensor addressed by host name. Worth offering upstream as an option.

## Differences that can change output or the sensor

Each item says what changed, who it affects (legacy = the image's own command, `ros2 launch ...
driver.launch.py`, as fleets run `v1.0.0`; contract = `METROLLA_DRIVER_CONTRACT=1`) and what proves
it. Fleets that pin `ouster-ros-driver:v1.0.0` are not affected by any of this: that image is not
rebuilt or moved.

1. **Firmware floor 2.4.0.** SDK 0.16 refuses a sensor whose `sensor_info.image_rev` is older
   than 2.4.0 (`SensorHttp::create`: "Please upgrade your sensor to FW 2.4 or later") before it
   sends anything. Old base: firmware 2.0 and later. Both modes. The driver logs the message and,
   in contract mode, keeps retrying every 5 s; nothing is written to the sensor. Proof: smoke
   step 5 (fake sensor on 2.3.0: the message, no configuration, no packets). **Needs hardware:
   the firmware of every fleet Ouster sensor must be read before any fleet moves to this image.**
2. **Settings written to the sensor at every start.** The old base wrote the UDP ports and
   destination, `operating_mode: NORMAL`, `azimuth_window`, and the lidar/timestamp mode and
   profile when set. 0.15.1 also always writes `signal_multiplier` (1), `phase_lock_enable`
   (false), `phase_lock_offset` (0), `nmea_ignore_valid_char` (false) and `nmea_leap_seconds` (0),
   and from its parameter file `multipurpose_io_mode` (OFF), `nmea_in_polarity` (ACTIVE_HIGH),
   `nmea_baud_rate` (BAUD_9600), `sync_pulse_in_polarity` (ACTIVE_HIGH) and
   `sync_pulse_out_polarity` (**ACTIVE_LOW**). The SDK only sends a configuration that differs
   from the active one, so a sensor already on these values is not touched; a site that set phase
   lock, a signal multiplier, NMEA or sync-pulse wiring on the sensor's web page has it reset.
   - Legacy: all of the above. On a sensor with the factory settings (as the fake sensor models
     them, from Ouster's sample configuration) this changes `sync_pulse_out_polarity` from
     ACTIVE_HIGH to ACTIVE_LOW. Proof: smoke step 2 lists every setting the driver changed and
     requires exactly the destination, the ports and `sync_pulse_out_polarity`.
   - Contract: renders the five string settings empty, which the node does not send
     (`is_arg_set`), so the sensor keeps its own time-sync wiring; the numeric ones above are
     still written (the node always sends them; leaving them alone needs a vendor code change,
     not made). Proof: unit `test_time_sync_wiring_is_left_to_the_sensor`; smoke steps 4a/4b
     require that nothing but the destination, ports (and the time mode with `TIME_MODE=ptp`)
     changed on the sensor.
   - Needs hardware: that factory defaults are as modelled, and what a real sensor on each
     firmware does with these writes.
3. **HTTP API.** SDK 0.16 reads `GET api/v1/sensor/config` first, then uses the
   `sensor/cmd/...` API on firmware before 3.1 and the staged-configuration API (`POST
   api/v1/sensor/config?staging=true&reinit=...`) on 3.1 and later; it reads `api/v1/user/data`
   on 2.5+ (not 2.4, 3.0). No output change; it decides which firmware works. Proof: the fake
   sensor implements both, checked locally with the SDK 0.16 client built from this tree against
   the fake on 2.4.0, 2.5.3, 3.0.1 and 3.1.0 (configure, metadata, full scans, IMU) and 2.3.0
   (refused); smoke runs the image on 2.5.3 (legacy, ptp, stops) and 3.1.0 (contract defaults).
4. **Per-point time `t` (stamps inside the cloud).** Old base: a destaggered point in output
   column `v` got the time of column `v`, not of the column it was measured in. 0.14+ (vendor fix
   "align timestamps"): the time of the measured column, `(v - pixel_shift[u]) mod width`. On the
   OS-2-128 recording 3 of 4 rows are shifted, so 75% of points get a different `t` (by up to 12
   columns, about 1.2 ms at 1024x10). Both modes. Message stamps (`header.stamp`) are unchanged:
   host receive time extrapolated to the scan start (`TIME_FROM_ROS_TIME`), the first column's
   time (sensor/gps), minus 37 s for PTP. Proof: smoke checks `t` of every point of every
   complete cloud it receives (at least two) against the recording (`--check-t`, legacy and contract runs); unit tests show the
   old rule fails that check; stamps checked as before (host within the window, PTP 37 s behind).
5. **Point layouts of other point types (vendor BREAKING).** `native`/`legacy` types narrowed
   fields (`Point_LEGACY` signal/near_ir uint16 to uint8, reflectivity uint32 to uint8;
   `RNG19_RFL8_SIG16_NIR16` reflectivity uint16 to uint8; `RNG15_RFL8_NIR8` reflectivity and
   near_ir to uint8) and fixed the order of FLAGS / PointLEGACY fields; new `xyzrgb`, `xyzrgba`,
   `color_point`. Not used: both modes publish `point_type: original` (`ouster_ros::Point`: x, y,
   z, intensity, t, reflectivity, ring, ambient, range), whose layout is unchanged. Proof: smoke
   decodes every field of every pixel; with the released image available the field list is
   compared with it.
6. **Units.** Range (mm, `range` field), xyz (m), reflectivity, signal (`intensity`), near-IR
   (`ambient`): unchanged, proven pixel by pixel. IMU: now from the SDK's `ImuPacket::accel()`
   (m/s^2, g x 9.80665) and `gyro()` (rad/s) instead of the node's own conversion: the same
   units and constants; covariances unchanged. Proof: smoke checks every IMU message's six
   values against the recorded packets converted (new), frame and stamp; checked locally with
   the SDK client too. New: with the `ACCEL32_GYRO32_NMEA` IMU profile (firmware 3.2) one packet
   gives several IMU messages; the legacy IMU profile gives one, as before.
7. **Frames and topics.** Unchanged: `os_sensor`, `os_lidar`, `os_imu` (or the contract's
   prefixed names), topics `points`, `points2`, `imu`, `telemetry`, `metadata`, `scan`, images,
   packets; static TF from the sensor's metadata. Proof: smoke (frame of clouds and IMU, topic
   names).
8. **Defaults in `driver_params.yaml`.** Every key of the old file keeps its value. New keys:
   `multipurpose_io_mode`, `nmea_*`, `sync_pulse_*` (item 2), `columns_per_packet` (0),
   `udp_profile_imu` (''), `imu_packets_per_frame` (0), `gyro_fsr`/`accel_fsr` (''),
   `operating_mode` (NORMAL), `signal_multiplier` (1.0), `phase_lock_*`,
   `lidar_frame_azimuth_offset` (-1), `return_order` (''), `bloom_reduction_optimization` (''),
   `min_distance` (-1); empty or -1 is not sent. Proof: unit test (every vendor key kept except
   the contract's), the contract goldens (regenerated deliberately in this change: only these
   lines differ).
9. **Metadata.** `/<ns>/metadata` and the metadata file are the JSON SDK 0.16 collects (adds
   `user_data` and an `ouster-sdk` block); a consumer that parses it must accept the extra keys.
   Not checked field by field (the smoke test checks the file is written).
10. **New capabilities, off by default**: FW 3.2/4.0 lidar profiles (`RNG15_RFL8_NIR8_DUAL`,
    `*_ZONE16`, `RNG15_RFL8_WIN8`, RGB16), varying columns per packet, tone-mapped RGB. Only
    reached when the sensor is set to those profiles (the contract keeps the sensor's profile).
11. **Removed launch files**: `sensor.independent.launch.py` and `.xml`. Nothing uses them (the
    image runs `driver.launch.py`; the repo's `docker-compose.yml` names `sensor.launch.xml`,
    which still exists).
12. **Crash on firmware before 3.2** (vendor 0.15.1 with SDK 0.16; fixed here, above). Without the
    fix every sensor on firmware 2.4-3.1 with the default RNG19 profile would publish no cloud.
13. **Build**: SDK built from the in-tree copy with `libzip-dev`, `libssl-dev`, `pkg-config`; the
    `cv_bridge` CMake workaround dropped (above). Proof: the image build in CI (amd64 and arm64).
14. **First clouds after start can be partial (unchanged from the old base).** The node opens its
    UDP socket and points the sensor at it before it starts reading (configure, then activate),
    and the vendor's `min_scan_valid_columns_ratio` is 0.0 in both the old and the new parameter
    file. So the first published scan can hold only what the socket buffer kept, and the next one
    only the part of a later frame that arrived after the driver caught up; missing columns are
    zeroed. In the smoke runs on CI: the first 17 of 64 packets (consistent with a buffer of
    2 x 212992 bytes, the kernel's default `net.core.rmem_max`; the SDK asks for 1 MiB), then the
    last 28 packets of a later frame, then complete scans. In that second scan every point's `t`
    is off, because with sensor time the driver imputes the scan start from the previous scan's
    last column as if no frame had been missed (vendor code, also in v1.0.0); the message stamp
    is affected the same way. A driver started mid-rotation on a real sensor, or one that misses
    whole frames, publishes such scans too. Both modes. Proof: smoke accepts partial clouds only
    before the first complete one (every column exact or empty, at most 3), then requires every
    cloud complete and exact, `t` included, and at least two of them;
    `tests/regression/test_smoke_check.py` reproduces the numbers of the CI runs (ros2 a13960b
    and this fix's first run). A consumer that needs whole scans can set
    `min_scan_valid_columns_ratio` (legacy parameter file; not a contract variable).

## Goldens

- Legacy goldens (`tests/legacy`) are those of the released v1.0.0 entrypoint and are unchanged;
  `entrypoint.sh` is still the v1.0.0 file plus the opt-in block.
- Contract goldens (`tests/regression/golden`): the five rendered-parameter goldens were
  regenerated because the vendor's parameter file gained keys (item 8); the contract's own lines
  differ only by the five empty time-sync settings (item 2). Refusal goldens unchanged.

## Release tag

`v0.15.1-metrolla.1` (pattern `v<vendor version>-metrolla.<n>`, owner 22 Nov 2026; the image
workflow refuses any other `v*` tag). Vendor version `0.15.1` rather than `jazzy-0.15.1`: the
vendor's `jazzy-0.15.1`, `humble-0.15.1`, `kilted-0.15.1`, `rolling-0.15.1`, `release-0.15.1` and
`0.15.1` tags are all the same commit, `package.xml` says 0.15.1, and the image is Jazzy-only by
its Dockerfile; `v0.15.1-metrolla.1` reads like the other driver forks' tags and does not reuse
the vendor's `0.15.1`. Tags are the owner's: none is pushed by this change.

## Weekly comparison (C22)

`.github/vendor-watch.json` lives on the default branch `master` (the schedule only runs there).
After this change merges into `ros2`, update it on `master` (a separate pull request, since this
one targets `ros2`): the `ouster-ros ros2` entry becomes branch `jazzy-devel`, tags `jazzy-*`,
`release-*`, base commit `73cf03684ae3576b40a263ae31bb64a617268aca` with "how" naming this merge;
the `ouster-sdk` entry is removed (the SDK is in-tree and comes with the vendor's branch). Until
then the weekly issue keeps saying the fork is behind its old base, which is no longer the base.

## Not proven (needs hardware)

Proven on one real sensor (8 Dec 2026, an OS1-64 on firmware 2.5.3 at 1024x20,
`RNG19_RFL8_SIG16_NIR16`; docs/METROLLA_DRIVER_CONTRACT.md, "Proven on a real sensor"): the
contract run, what the start writes, and firmware 2.5.3's HTTP behaviour. Still not proven:
real firmware HTTP behaviour on 2.4, 3.0, 3.1, 3.2 (the fake sensor follows the SDK's code,
not a sensor), the sensor's factory values for item 2 and its response to those writes, the
firmware of the fleet sensors (item 1), PTP and sync-pulse time on a real sensor, reconnect after
power loss, other models and modes (only OS-2-128 1024x10 `RNG19_RFL8_SIG16_NIR16` with the
legacy IMU profile is replayed), FW 3.2 IMU profile, dual return, RGB profiles. Certification
needs a real Ouster sensor.
