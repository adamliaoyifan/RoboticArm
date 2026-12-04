# Orin D555 bring-up runbook — jumbo-path fix verification (2026-09-18)

Runbook for the **Orin** (JetPack 6 / Ubuntu 22.04 / ROS 2 Humble, NIC `eno1`).
Continues the 2026-09-17 session recorded in `debug2026`: small DDS payloads
(metadata ~14 Hz, IMU 200 Hz) arrive, full-frame images measured 0 Hz; host
tuning was applied live (rmem 208 KB→16 MiB, ipfrag 4→16 MiB, `eno1` MTU 9000,
camera MTU back to 9000), HARDWARE_CLOCK then appeared in the wrapper log, but
**rates were never re-measured**. This runbook is that check, plus persistence
and stream hygiene.

Goal topics (stock `rs_launch.py`, node `/camera/d555`):

- `/camera/d555/color/image_raw` ≈ 14–15 Hz
- `/camera/d555/aligned_depth_to_color/image_raw` ≈ 14–15 Hz
- `/camera/d555/depth/color/points` ≈ 14–15 Hz (on-host RViz/calib only)

## Hard rules

- Orin ≠ ThinkPad cell host. This host: **`eno1`**, Humble,
  librealsense at **`/home/hku_reconova/librealsense_dds/lib`** (Humble's apt
  librealsense cannot enumerate the PoE D555). Never source Jazzy here; never
  copy `enp0s31f6` / `/lib/x86_64-linux-gnu` instructions from older docs.
- `ROS_DOMAIN_ID=7` for the ROS graph. The camera's native librealsense-DDS
  plane is domain 0 — don't mix measurement shells.
- Camera profile **640,360,15 only**. Never `896x504@30` (saturates 1 GbE and
  de-enumerates the device).
- `depth_module.infra_profile` must equal the depth profile — mismatch is the
  recorded "Conflict profiles with other stream" trap.
- Never subscribe to native `/realsense/*` **image** topics from ROS
  (malformed-packet trap, realdds flexible types). Metadata topic only.
- One wrapper per D555: stop any running driver before relaunching.
- Humble `ros2 topic hz` / `bw` have **no QoS flags** and subscribe
  BEST_EFFORT/VOLATILE; driver image pubs are RELIABLE+TRANSIENT_LOCAL and a
  BEST_EFFORT reader has been observed starving on this cell. Measure with
  matched-QoS `ros2 topic echo` (which does have the flags); plain `hz` is a
  cross-check only.
- D555 firmware supports **only MTU 9000** (realsenseai/librealsense #14339).
  Every hop — camera, switch/injector, `eno1` — must pass jumbo frames. Any
  1500-only hop produces exactly this fault signature (small packets pass,
  frames don't).

## Phase 1 — jumbo path end-to-end (driver stopped)

```bash
ip link show eno1                                  # expect: ... mtu 9000 ...
ping -c 4 -W 2 192.168.11.55                       # sanity: reachable
ping -c 20 -M do -s 8972 192.168.11.55             # DF bit set, 9000-byte IP packets
LD_LIBRARY_PATH=/home/hku_reconova/librealsense_dds/lib rs-dds-config
                                                   # camera must report MTU 9000 (serial 419222302385)
```

- **20/20 received, 0% loss** → path good; continue to Phase 2.
- **"Message too long" / 100% loss**, while `ping -c 4 -M do -s 1472 192.168.11.55`
  passes → a 1500-MTU hop (the unmanaged PoE switch or injector) is dropping
  jumbos. **Stop — hardware fix only**: replace with a jumbo-capable switch /
  injector, or direct-attach the camera. No software step can fix this; D555
  firmware cannot stream non-jumbo today (#14339).
- Re-check `rs-dds-config` after any camera power cycle (camera-side MTU
  persistence across power cycles is unverified).

## Phase 2 — persist host tuning + drop-counter baseline

The 2026-09-17 tuning was applied live and will not survive a reboot. First
dump what is actually running and persist **those** values:

```bash
sysctl net.core.rmem_max net.core.rmem_default net.ipv4.ipfrag_high_thresh net.ipv4.ipfrag_low_thresh
```

Fallback file for a fresh host (expected: all 16 MiB; `ipfrag_low_thresh` may
be 15728640):

```
# /etc/sysctl.d/99-d555-poe.conf
net.core.rmem_max = 16777216
net.core.rmem_default = 16777216
net.ipv4.ipfrag_high_thresh = 16777216
net.ipv4.ipfrag_low_thresh = 15728640
```

```bash
sudo sysctl --system
```

MTU persistence — pick the mechanism this host uses:

```bash
# netplan (renderer networkd): add  mtu: 9000  under ethernets: eno1:  then
sudo netplan apply
# NetworkManager (JetPack default):
nmcli -f NAME,DEVICE con show
nmcli con mod "<connection>" 802-3-ethernet.mtu 9000 && nmcli con up "<connection>"
ip link show eno1                                   # must print mtu 9000
```

Known trap: bouncing the NIC dropped the link once last session — re-check
`ip link` after applying.

**Counter baseline (snapshot A)** — repeat after ≥60 s of streaming (snapshot B):

```bash
sysctl net.core.rmem_max net.core.rmem_default net.ipv4.ipfrag_high_thresh net.ipv4.ipfrag_low_thresh
nstat -az | grep -E "IpFrag|Udp"                    # snapshot A
awk 'NR>1 {d+=$NF} END {print "udp drops:",d}' /proc/net/udp /proc/net/udp6
ethtool -S eno1 | grep -iE "drop|miss|err|fifo|no_buffer"
```

Reading the deltas:

- `IpFragFails` must stay 0; `IpFragCreates/IpFragOKs` rising is normal
  (jumbo sample reassembly).
- `UdpRcvbufErrors` / `UdpInErrors` rising during streaming ⇒ rmem never
  reached the sockets — the driver was started before sysctl. **Socket buffer
  caps bind at socket creation: restart the driver** after applying sysctls.
- NIC drop counters rising ⇒ switch/NIC-level loss ⇒ back to Phase 1.

## Phase 3 — driver up + matched-QoS re-measure (the interrupted check)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7
export LD_LIBRARY_PATH=/home/hku_reconova/librealsense_dds/lib:$LD_LIBRARY_PATH
ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=d555 \
  serial_no:=419222302385 rgb_camera.color_profile:=640,360,15 \
  depth_module.depth_profile:=640,360,15 depth_module.infra_profile:=640,360,15 \
  align_depth.enable:=true initial_reset:=true
```

Wait for the HARDWARE_CLOCK frame path in the log (it appeared after jumbo last
session). `pointcloud.enable:=true` may also be passed but is a **no-op on this
stack** — Phase 4 handles points.

Second shell — **read the publisher QoS first, then mirror it exactly**:

```bash
ros2 topic info -v /camera/d555/color/image_raw
ros2 topic info -v /camera/d555/aligned_depth_to_color/image_raw
```

Expected (HB-1 analog, Jazzy cell): pubs RELIABLE + TRANSIENT_LOCAL. Whatever
is printed, use those values in the flags below.

Rate measurement (matched-QoS echo line counting — Humble `hz` has no QoS
flags):

```bash
timeout 16 ros2 topic echo --qos-reliability reliable --qos-durability transient_local \
  --field header.stamp --csv /camera/d555/color/image_raw sensor_msgs/msg/Image | grep -c .
timeout 16 ros2 topic echo --qos-reliability reliable --qos-durability transient_local \
  --field header.stamp --csv /camera/d555/aligned_depth_to_color/image_raw sensor_msgs/msg/Image | grep -c .
```

**Acceptance: ~210–240 lines per 16 s (≈14–15 Hz) on both.**

Cross-checks (secondary only):

```bash
ros2 topic hz /camera/d555/color/image_raw            # 0 here + healthy echo = tool artifact
ROS_DOMAIN_ID=0 ros2 topic hz /realsense/D555_419222302385_Color/metadata   # ~14 Hz, camera alive
```

Now take counter snapshot B (Phase 2 commands) and compare.

## Phase 4 — pointcloud via the live param

`pointcloud.enable` launch arg is ignored on this D555 stack; the live param is
`pointcloud__neon_.enable` (settable at runtime, proven last session):

```bash
ros2 param set /camera/d555 pointcloud__neon_.enable true
ros2 param get /camera/d555 pointcloud__neon_.enable          # expect True
timeout 16 ros2 topic echo --qos-reliability reliable --qos-durability volatile \
  --field width --csv /camera/d555/depth/color/points sensor_msgs/msg/PointCloud2 | grep -c .
```

Acceptance: ~210–240 lines (HB-1 measured 13.9–15 Hz on points). If silent for
~10 s: toggle `false`→`true` via `ros2 param set`, else relaunch (runtime
stream-param changes may need a re-enable).

Bandwidth contract: `/camera/d555/depth/color/points` is **on-host RViz/calib
only** (~0.5 Gbps at this profile) — never subscribe from another machine,
never record it into site bags.

## Phase 5 — trim the default-on Color1 stream

`enable_color1` is a live node parameter (not an rs_launch arg) and defaults
**on**, doubling the color-plane DDS load:

```bash
ros2 param get /camera/d555 enable_color1            # expect True initially
ros2 param set /camera/d555 enable_color1 false
ros2 topic list | grep color1                        # expect no output
```

If the stream survives the runtime set: restart the launch and re-apply the
param immediately after the node is up; record which ordering worked. Verify
the effect: `ethtool -S eno1 | grep -i rx_bytes` delta over 30 s before/after.

## Evidence to record (bring back to the workstation repo)

Collect into `docs/status/evidence/d555_bringup/20260918_HHMM_orin_jumbo/`
(HB-1 layout: `SUMMARY.md` + raw files):

- Phase 1 ping outputs + `rs-dds-config` output
- Counter snapshots A and B (nstat / /proc/net/udp / ethtool)
- Both `ros2 topic info -v` dumps; all echo line counts
- `ros2 param dump /camera/d555`
- `ip -d link show eno1`; sysctl dump
- `lsb_release -a`; `dpkg -l | grep -E "realsense|librealsense"`;
  `strings /home/hku_reconova/librealsense_dds/lib/librealsense2.so | grep -iE "built with|RS2_API"`

## Traps from the 2026-09-17 session (kept for reference)

- Humble apt librealsense cannot see the PoE D555 — always
  `LD_LIBRARY_PATH=/home/hku_reconova/librealsense_dds/lib`.
- `pointcloud.enable` launch arg ignored on this stack; live param is
  `pointcloud__neon_.enable`.
- `enable_color1` is not an rs_launch arg but the node param exists (HB-1 dump
  line 82).
- Depth opened with mismatched `infra_profile` → "Conflict profiles with other
  stream". Keep it equal to the depth profile.
- `ros2 topic hz` on `*_raw` image topics is QoS-blind on Humble; use matched
  `ros2 topic echo`.
- Sysctl socket caps and NIC MTU do not affect already-running processes —
  restart the driver after applying.

## Sources

- [Support non-Jumbo Frame firmware of D555 · realsenseai/librealsense #14339](https://github.com/realsenseai/librealsense/issues/14339)
- [D555 PoE product page — jumbo 9000 requirement; 1500-MTU switches "very limited"](https://realsenseai.com/products/d555-poe/)
- [Community: Assistance with Setting Up Intel RealSense D555 (PoE)](https://support.realsenseai.com/hc/en-us/community/posts/46198295910931-Assistance-with-Setting-Up-Intel-RealSense-D555-PoE)
- [Husarion: D555 DDS — only some topics stream](https://community.husarion.com/t/panther-robot-integrating-realsense-d555-urdf-and-cyclonedds-communication-issues/2194)
