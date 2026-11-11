# JetAuto recordings

Hardware recordings from the HIL robot (mecanum JetAuto, "Robot Shazam"). Each run has its
own folder with the rosbag, the analysis, graphs and the exact code and settings used, plus
a zip of the whole folder.

| Run | What | Zip |
|---|---|---|
| [`speed_test_20261108_0920`](speed_test_20261108_0920) | speed and hard-stop test, run 1 (method described here) | [zip](speed_test_20261108_0920.zip) |
| [`speed_test_20261108_0925`](speed_test_20261108_0925) | the same test repeated, run 2 | [zip](speed_test_20261108_0925.zip) |

**Robot setup** ([`robot_setup/`](robot_setup), Nov 11 2026): robot position for `hw_adapter`
(TF `map → base_footprint` through the ROS 1 relay and SLAM), ROS versions on the Jetson, and
chrony with `makestep 1.0 3` (clock now within about 1 ms, no jumps mid-run).

## Speed and hard-stop test: both runs (Nov 8 2026, battery 11.5 V, laminate floor)

| Commanded | Measured speed (run 1 / run 2) | First motion after command (IMU) | Braking starts after stop command (IMU) | Braking distance (run 1 / run 2) | Effective deceleration incl. delay |
|---|---|---|---|---|---|
| 0.2 m/s | 0.194 / 0.201 m/s | 0.16 / 0.17 s | 0.17 / 0.17 s | **5.0 / 4.4 cm** | 0.38 / 0.46 m/s² |
| 0.3 m/s | 0.291 / 0.307 m/s | 0.15 / 0.17 s | 0.15 / 0.17 s | **6.9 / 6.6 cm** | 0.61 / 0.71 m/s² |
| 0.5 m/s | 0.511 / 0.523 m/s | 0.16 / 0.15 s | 0.15 / 0.16 s | **10.9 / 9.7 cm** | 1.20 / 1.42 m/s² |

- The robot holds the commanded speed within 3–5 %, with a brief overshoot of up to 0.58 m/s at 0.5 m/s.
- Half of a commanded speed change arrives after 0.20–0.26 s, so the stack's `t_act` = 0.30 s stays conservative.
- For `a_brake`, the conservative values are the effective decelerations above, because they include the reaction delay.

**Network** (robot → Wi-Fi router, 1200 pings each run): 0 % loss in both runs; median
2.3–2.4 ms, 95 % under 52 ms, maximum 81–95 ms.

**E-stop**: Xbox **B** (Start releases) or the dashboard **E-STOP** → `/estop` (`std_msgs/Bool`,
latched). The dashboard also publishes `/car0/estop` for the `hw_adapter`.
