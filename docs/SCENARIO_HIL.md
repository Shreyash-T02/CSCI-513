# Scenario 2: Hardware in the loop (JetAuto + ghost cars)

Goal: run the same coordination stack with **one physical JetAuto** (car0, mecanum) and N−1
simulated "ghost" cars. Real Wi-Fi carries their messages, so the latency, loss and
compute numbers are real.

## 1. Topology

```
 JetAuto (Jetson, car0)                           Sim desktop (Ubuntu 22.04, Humble, GPU)
 ───────────────────────                          ─────────────────────────────────────
 sensors → SLAM/localization                      Isaac Sim @ RTF≈1, wall clock
      → hw_adapter → /car0/odom                     ghosts /car1../carN-1 (ground truth odom)
 coord_agent car0 (+ cbf_filter, onboard)           twin of car0 (kinematic, driven by its pose)
      → /car0/cmd → hw_adapter → motor driver     coord_agent car1..carN-1 (one process each)
 e-stop                                           hil_bridge:
                                                     ghost↔ghost via Channel replaying
        ◄──────── real Wi-Fi (+ tc netem) ───────►  the measured Wi-Fi trace
        car0/outbox → ghosts' inboxes                car0↔ghost: pass-through, no added delay
        ghosts' outboxes → car0/inbox              rosbag2 on both machines
```

### Why it is shaped this way

- **The CBF runs onboard the Jetson.** Real compute time and real actuation delay are then
  part of the experiment.
- **The link is symmetric.**
  - car0's messages reach ghosts over Wi-Fi, and ghosts' messages reach car0 over Wi-Fi.
  - Ghost↔ghost messages never touch Wi-Fi (they are on the same machine), so
    `hil_bridge` delays them with a trace measured from the real link.
  - As a result, no pair of cars communicates over an artificially perfect channel.
- **`tc netem` on the Jetson's `wlan0`** adds controlled extra delay and loss on top of
  real Wi-Fi for the latency sweep:

  ```
  tc qdisc add dev wlan0 root netem delay 50ms 20ms loss gemodel 2% 30%
  ```

## 2. Clocks

- One clock domain: **wall time**, with `use_sim_time:=false` on every node.
- chrony runs between the desktop (server) and the Jetson (client). Record the offset
  estimate `ε` before and after each session, and put it in `params.network.clock_eps`.
- chrony must **slew, not step** during a session. Allow `makestep` only at boot (e.g.
  `makestep 1.0 3`). A step makes every peer stamp jump by the step size. Our watchdog and
  rate limiter run on the monotonic clock and survive it, but `τ` and the lock's ETAs
  would be wrong for that moment. (Docker Desktop's VM clock was seen stepping by up to
  6 s on Nov 9; see RESULTS_STAGE2.md §4.)
- Isaac must hold a real-time factor of about 1. `isaac_scenes` logs the RTF.
  - **Fallback:** if Isaac cannot hold RTF ≈ 1 with N ghosts, the ghosts are stepped by
    `fastsim`'s world model in a ROS wrapper at wall time, and Isaac only renders them.
- One-way latency is measured as `t_recv − stamp` with synced clocks. Before chrony is set
  up, use RTT/2 from ping-pong `LockMsg` pairs.

## 3. Frames

- SLAM publishes in `map`, and Isaac's road layout is in `world`.
- Calibration:
  1. Place AprilTags or tape marks at known `world` coordinates on the arena floor.
  2. Drive the JetAuto to each mark and record the `map` pose.
  3. Solve the 2-D rigid transform.
  4. Publish it as a static transform `world → map`.
- Check: drive a taped path and overlay the SLAM track on the Isaac path. The residual goes
  in the report.
- Keep runs short and the arena small to limit SLAM drift. Re-check the residual at the
  end of each session.

## 4. DDS over Wi-Fi

- Multicast discovery is unreliable over Wi-Fi. Use a **Fast DDS discovery server** on the
  desktop (`ROS_DISCOVERY_SERVER=<desktop_ip>:11811`), or `rmw_zenoh`.
- Same `ROS_DOMAIN_ID` on both machines.
- QoS follows [INTERFACES.md §2.3](INTERFACES.md): state messages use BEST_EFFORT,
  KEEP_LAST 1 and a lifespan. Lock messages use app-level retries, not DDS RELIABLE,
  because DDS retransmission adds unpredictable head-of-line delay.

## 5. Latency instrumentation

Stamps are taken along the chain:

```
t_sense → t_pose (SLAM out) → t_send (outbox) → t_recv (peer inbox) → t_qp_start → t_qp_end → t_cmd
```

- Each segment is reported as p50/p95/p99/max, not as a mean.
- Wi-Fi loss burstiness is recorded too, by fitting Gilbert–Elliott parameters to the
  loss sequence.
- The SLAM segment is often larger than the network segment, so measure it.
- These traces become the `trace(file)` inputs to the fastsim channel and the
  `hil_bridge`.

## 6. Hardware adapter (`ros2_ws/src/hil_bridge/hw_adapter.py`)

This is the only code that knows the JetAuto's native topics. Topic names come from the
Nov 3 bag ([HW_MEASUREMENTS.md](HW_MEASUREMENTS.md)). The robot runs ROS 2, so the
adapter is a plain rclpy node on the Jetson.

| Canonical | JetAuto native | Conversion |
|---|---|---|
| `/car0/odom` (pose in `world`, velocity) | TF `map → base_footprint`; velocity from successive poses (`/odom` echoes the command). Not yet available through the Nov 8 ROS 1 relay | transform `map→world`; stamp = measurement time |
| `/car0/cmd` (accel, steer) | `/controller/cmd_vel` (`geometry_msgs/msg/Twist`) | integrate accel into a `linear.x` speed setpoint; `linear.y` = 0; `angular.z` from lane-keeping, clamped to the yaw-rate limit |
| e-stop | Xbox B / dashboard → `/car0/estop` (`std_msgs/Bool`) | latches zero command |

## 7. Safety in the lab

- A hardware e-stop is mandatory. Use a speed cap well below `v_max` for the first runs.
- Ghost collisions are virtual. A collision between car0 and a ghost is found **offline**
  from the synchronized bags: car0's pose versus ghost ground truth on the same clock.
- First sessions run with ghosts only "approaching", not contending, then ramp up.

## 8. Bring-up checklist

1. [x] Data channels received; `hw_adapter` topic table filled in (Nov 3 bag)
2. [ ] Step tests: `v_max`, `a_max`, `a_brake`, `t_act`, yaw-rate limit → `params.yaml`
3. [x] chrony synced on the robot; `ε` = 7 ms recorded (Nov 11). Laptop still to do
4. [ ] Discovery server up; `ros2 topic list` on the Jetson shows ghost topics
5. [ ] Frame calibration done; taped-path residual < 5 cm
6. [ ] Latency baseline with no netem: p50/p95/p99/max per segment; GE loss fit
7. [ ] Isaac RTF ≈ 1 with N ghosts, or switch to the fastsim fallback
8. [ ] Dry run: `ros2 launch coord_ros hil_dry_run.launch.py` (scenario `hil_cross_2`: the
   robot against one ghost, all on the Jetson). Tested end to end in Docker with
   `fake:=true sim_time:=true`
9. [ ] Two-car run, two machines: `hil_ghosts.launch.py` on the laptop **first**, then
   `hil.launch.py` on the robot. Rehearsed with two containers by
   `ros2_ws/tools/hil_two_machine_test.sh` (passes)
10. [ ] Latency sweep with `tc netem` and N ghosts; bags from both machines archived
