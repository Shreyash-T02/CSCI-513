# Robot setup answers: pose for hw_adapter, ROS versions, chrony

Answers for the HIL robot (mecanum JetAuto, "Robot Shazam"), checked on the robot on
Nov 11 2026. The code that runs on the robot is copied in [`code/`](code).

## What runs where on the Jetson

| Where | ROS | What |
|---|---|---|
| Robot host (Ubuntu, Hiwonder's software) | **ROS 1 Melodic** (1.14.13) | starts by itself at boot: motor-board driver, EKF odometry, IMU filter, camera, demo apps; **no SLAM**. Sometimes also a lidar driver. |
| Docker container (our tools, `hw_adapter`) | **ROS 2 Humble** | everything we run: relay, SLAM, dashboard, tests |

Hiwonder's ROS 1 stack holds the motor board after every boot and restarts itself if
stopped, so we don't run a second board driver. `ros1_relay.py` uses it instead: its sensors
and TF come into ROS 2, and our drive commands go out to it.

## 1. Robot position for `hw_adapter` (TF `map → base_footprint`)

**Yes, it's available in ROS 2.** Hiwonder's ROS 1 stack has no SLAM, so there's no
`map` frame or pose to forward. It only has `odom → base_footprint` from its EKF. So:

- `ros1_relay.py` forwards Hiwonder's `/tf` and `/tf_static` into ROS 2 with their original
  timestamps: `odom → base_footprint` (EKF, ~30 Hz) and the robot's fixed frames
  (`base_footprint → lidar_frame` etc.). It also forwards the IMU and battery, and the lidar
  when Hiwonder's lidar driver is running.
- `relay_slam.sh` starts the relay and **slam_toolbox** (Hiwonder's own SLAM settings).
  slam_toolbox publishes `map → odom`, which completes the chain
  **`map → odom → base_footprint`**, the exact lookup `hw_adapter_node.py` makes.
- If Hiwonder's stack isn't running its lidar driver (it varies between boots), `relay_slam.sh`
  starts ours.

Start it on the robot (inside the container):

```bash
cd ~/jetauto_toolkit/scripts
./stop_all.sh
./relay_slam.sh
```

Then, in a second terminal, the adapter as documented in `hw_adapter_node.py`:

```bash
ros2 run coord_ros hw_adapter --ros-args -p car_id:=0 -p map_x:=0.0 -p map_y:=0.0 -p map_yaw:=0.0
```

### Measured on the robot (robot standing still)

| Check | Result |
|---|---|
| `/scan` (lidar) | 12.3 Hz |
| `/imu` (Hiwonder's, relayed) | 49.1 Hz |
| `/map` (slam_toolbox) | 5.0 Hz, 91 × 85 cells at 5 cm |
| `odom → base_footprint` | OK (Hiwonder's EKF) |
| `base_footprint → lidar_frame` | OK: x = 0.096 m, yaw = 180° (lidar mounted backwards, as expected) |
| `map → odom` | OK (slam_toolbox) |
| **`map → base_footprint`** | **OK: 4 773 of 4 797 lookups in 25 s** (the misses were while SLAM was starting) |

### Things to know before using the pose

- **The `map` frame starts where the robot is when SLAM starts.** Its origin and axes are the
  robot's start pose, which is what `map_x / map_y / map_yaw` calibrate against.
- **Heading drifts about 3°/min while the robot is parked.** Measured +2.9°/min standing still,
  matching the IMU gyro's offset (+0.001 rad/s). Position stays at 0.000 m. SLAM corrects the
  heading once the robot moves (it matches a new scan every 0.1 m or 0.5 rad of motion). For
  long parked periods, expect the heading to creep.
- **Odometry alone is not a measurement of motion.** Hiwonder's wheel odometry adds up the
  commanded speed (see `HW_MEASUREMENTS.md`), so the position is only trustworthy because SLAM
  matches lidar scans. That's also why `hw_adapter` estimates speed from successive poses.
- **Allow a few seconds after start** before reading the pose (SLAM needs its first scans).

## 2. `echo $ROS_DISTRO` on the Jetson

| Where | Result |
|---|---|
| Container, after `source ~/jetauto_toolkit/scripts/env.sh` | **`humble`** |
| Container, fresh terminal without sourcing | empty (source `env.sh` first) |
| Hiwonder's stack on the host | **`melodic`**, ROS 1.14.13 (read from its ROS master parameter `/rosdistro`) |

```bash
source ~/jetauto_toolkit/scripts/env.sh && echo $ROS_DISTRO      # -> humble
```

## 3. chrony, without the clock jumping mid-run

**Done (Nov 11 2026, 11:28 PST): chrony with `makestep 1.0 3` runs on the robot's host and
`systemd-timesyncd` is off.** The robot's clock is now **within about 1 ms of true time**
(0.05–3.4 ms over six checks) instead of 11–15 ms, and it can no longer jump mid-run.

| | Before (timesyncd) | After (chrony, `makestep 1.0 3`) |
|---|---|---|
| Offset from true time (ε) | 11–15 ms | **0.05–3.4 ms** (median 1.2 ms) |
| Clock may jump | any time it is off by > 0.4 s | only in chrony's first 3 updates after start, and only if off by > 1 s |
| Followed source | (timesyncd default) | `time1.google.com` (stratum 1), plus 4 pool servers as backup |


### Before the switch (measured Nov 11 2026, 19:17–19:19 UTC)

| Check | Result |
|---|---|
| Was the clock synced at all? | **Yes**: the kernel reports `TIME_OK` with an active frequency correction of +15.9 ppm. Something on the host syncs it, almost certainly Ubuntu's default **`systemd-timesyncd`**. |
| **Offset from true time (ε)** | **11–15 ms**: six chrony measurements, 3 against `pool.ntp.org` (14.4, 11.1, 15.0 ms) and 3 against `time.google.com` (12.9, 13.5, 14.6 ms) |
| Wi-Fi router (192.168.1.1) as a time source | not available (it doesn't serve NTP) |

Measured with chrony in **measurement-only mode** (`chronyd -Q`), which never changes the clock:

```bash
sudo chronyd -Q -t 20 -f /dev/null "pool pool.ntp.org iburst maxsources 4"
# -> System clock wrong by 0.014421 seconds (ignored)
```

**Why timesyncd was a problem:** `systemd-timesyncd` **steps** (jumps) the clock
whenever it is off by more than 0.4 s, at any moment, including mid-run. chrony with
`makestep 1.0 3` only allows that during its first three updates after starting.

### How it was set up (Nov 11 2026)

1. **11:22 PST, first attempt:** chrony 3.2 installed on the host and **synced within 8 s**, but
   the script's `systemctl restart chrony` hit a restart race in Ubuntu 18.04's chrony 3.2 (the
   new start ran before the old process had exited, refused, and left nothing running).
2. **11:26 PST, diagnosis** ([`code/chrony_diagnose.sh`](code/chrony_diagnose.sh)): no port or
   AppArmor problem; `systemd-timesyncd` was put back so the clock stayed synced.
3. **11:28 PST, fixed script rerun:** [`code/chrony_setup.sh`](code/chrony_setup.sh) now stops
   chrony, waits for it to exit and starts it. Result from `chronyc tracking` 30 s after start:

```
Reference ID    : 2349C590 (time1.google.com)
Stratum         : 2
System time     : 0.000000160 seconds fast of NTP time
Last offset     : -0.001079093 seconds
Leap status     : Normal
```

   Measured again from the container at 19:29 UTC with `chronyd -Q` (measurement only):
   pool.ntp.org −0.58, −3.38, −0.05 ms; time.google.com +1.93, +1.67, +0.07 ms.

**Evidence that this clock has jumped before:** the host's system journal contains entries
dated Nov 13 2026, two days ahead of the real date, so at some point the clock was wrong and was
later stepped back. That is the kind of jump `makestep 1.0 3` now prevents during runs.

**Check before a run** (on the host): `chronyc tracking` should show `Leap status : Normal` and a
`System time` offset of a few milliseconds or less. Right after boot, wait a few minutes.

### The setup script and configuration

On the robot's host (robot desktop terminal, not VS Code / Docker). Rerunning it is safe:

```bash
bash ~/docker/tmp/jetauto_toolkit/host/chrony_setup.sh               # follow internet time (current setup)
bash ~/docker/tmp/jetauto_toolkit/host/chrony_setup.sh 192.168.1.X   # also follow a laptop (its IP)
```

[`code/chrony_setup.sh`](code/chrony_setup.sh) shows the current time service, installs chrony,
writes the configuration (keeping the original as `chrony.conf.orig`), turns off
`systemd-timesyncd`, starts chrony, waits 30 s and prints `chronyc tracking`. If chrony doesn't
start, it puts timesyncd back. Its output is saved to `~/docker/tmp/chrony_log.txt`.
The configuration on the robot now:

```
pool pool.ntp.org iburst maxsources 4
server time.google.com iburst
keyfile /etc/chrony/chrony.keys
driftfile /var/lib/chrony/chrony.drift
logdir /var/log/chrony
makestep 1.0 3
rtcsync
```

`makestep 1.0 3` lets chrony **step** the clock only during its **first 3 updates** after it
starts, and only if the clock is off by more than 1 s. After that it only **slews** (runs the
clock slightly fast or slow) and never jumps.

### For runs with a laptop or other cars

The laptop and any other car need chrony too (same configuration, `makestep 1.0 3`). If every
machine follows internet time, each is within a few milliseconds of true time, so two machines
can differ by a few milliseconds. For tighter agreement, run chrony on the laptop and give the
robot the laptop's IP (second command above): on this Wi-Fi the round trip is about 2 ms
(median ping).

To undo on the robot's host:
`sudo cp /etc/chrony/chrony.conf.orig /etc/chrony/chrony.conf; sudo systemctl disable --now chrony; sudo systemctl enable --now systemd-timesyncd`

## Files

| File | What |
|---|---|
| [`code/ros1_relay.py`](code/ros1_relay.py) | Hiwonder's IMU, battery, TF (and lidar when its driver runs) into ROS 2; `/controller/cmd_vel` out to its motor node, with a stop if commands go quiet |
| [`code/ros1_relay.yaml`](code/ros1_relay.yaml) | relay settings (topics, speed caps, timeout) |
| [`code/ros1_sub.py`](code/ros1_sub.py) | small ROS 1 client in plain Python (no ROS 1 install needed in the container) |
| [`code/relay_slam.sh`](code/relay_slam.sh) | starts the relay, the lidar if needed, and slam_toolbox |
| [`code/env.sh`](code/env.sh) | shared helpers, including the checks of what Hiwonder's stack is running |
| [`code/chrony_setup.sh`](code/chrony_setup.sh) | one-command chrony setup for the robot's host (`makestep 1.0 3`); falls back to timesyncd if chrony won't start |
| [`code/chrony_diagnose.sh`](code/chrony_diagnose.sh) | collects why chrony won't start on the host, and makes sure the clock is synced |
