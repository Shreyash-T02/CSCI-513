# Mission Control (port 8092): status, MuJoCo campus twin, driving, services

One command. It opens the dashboard, and the dashboard starts the robot software itself
(`relay_slam.sh`: motor relay for `/controller/cmd_vel`, lidar, IMU, battery, SLAM).

```bash
~/share/tmp/jetauto_toolkit/scripts/twin_dashboard.sh        # robot (Jetson container)
./scripts/twin_dashboard.sh --fake                           # laptop: simulated robot, no ROS needed
```

Open the printed address (`http://<robot ip>:8092`) on a laptop or phone. Ctrl+C in the terminal
sends zero velocity, stops the services the dashboard started and closes the logs.

On first start the script installs the Python packages it needs (`mujoco tornado pyyaml "numpy<2"`)
and copies the team's campus twin from `origin/shreyash-dev` into `twin_assets/` (gitignored) with
`fetch_twin_assets.sh`. The team branch is never changed or merged; `twin_assets/map_scaled/SOURCE_COMMIT`
records the commit it came from. All settings are in `twin_dashboard.yaml`.

## The page

| Part | What it shows |
|---|---|
| Status bar | mode (SIM / MIRROR / DRIVE), ARMED, E-STOP, ROS domain; one dot per sensor (hover: topic, Hz, age); Wi-Fi bars + page round trip; Jetson CPU / GPU / RAM / temperature (hover: power mode); battery % with "~N min left" (hover: volts, %/min) |
| Banner | E-STOP latched, battery low / critical, log disk nearly full |
| Twin | the team's 1:10 USC campus with the JetAuto, drawn in the browser from the MuJoCo model (the robot computer does no rendering). Orange outline = where the real robot is (once anchored). Red dots = live lidar |
| Drive tab | modes, Arm, on-screen hold buttons (phones), why a command was zeroed, twin vs real distance, who publishes to the motors |
| Services tab | the robot software, with Start / Stop and its log. `relay_slam` starts automatically |
| Sensors tab | battery details, lidar plot, IMU, every sensor's rate |
| Events tab | every state change and warning with the reason, newest first |

### Tests tab: CSCI-513 scenarios anywhere

1. **Scenario**: pick one (`hil_cross_2`, the `_robot` copies of intersection_4 / merge_2 /
   corridor_2 / intersection_N), a variant (`full` = lock + CBF + margin; the others are the
   ablations) and where car 0 runs: **Twin simulation** (nothing physical moves) or **Robot**.
2. **Check space**: pre-flight (team code, twin; for the robot also battery, lidar, SLAM pose,
   motor driver, no E-STOP, nobody else on `/controller/cmd_vel`, Drive + Arm). The scenario is
   laid out from where the robot stands, facing its lane:
   - Twin: every car's lane is checked against the campus (buildings, trunks, signs, from the
     MuJoCo model). Blocked: **Turn** suggests a heading that fits, **Find free space** moves the
     twin to the nearest spot + heading where the whole scenario fits.
   - Robot: the robot's lane is checked with the real lidar (ghost lanes are virtual). Blocked:
     the page says how far to turn the robot.
   The lane shows green / red in the twin, blocked points as red dots.
3. **Start**: the team's own code runs live (`coord_core` Agent for every car: CBF filter, lease
   lock, latency margin; fastsim channel with the measured Nov 8 Wi-Fi delays). Ghost cars are
   drawn as tinted JetAutos with a ring for their lock state (amber waiting, green granted, blue
   in the box) and a label. In a robot test the Agent's command reaches the robot as a speed
   setpoint + lane keeping, exactly as `coord_ros/bridge.py` does for hw_adapter, capped at
   `tests.v_max`; the watchdog stops it on E-STOP, disarm, pose loss, an obstacle entering the
   lane ahead, a critical battery or the last page closing.
4. **Result**: PASS / FAIL with the five checks (no collision, no barrier violation, one car in
   the box at a time, no deadlock, every car finished), min h, time to clear, max wait, the order
   through the box, and a replay in the twin. Saved under `<session>/tests/<time>_<scenario>_<variant>_<source>/`
   (`result.json`, `summary.md`).

### Modes

| Mode | Twin | Real robot |
|---|---|---|
| **Sim only** (start) | keys move it | never commanded |
| **Mirror** | follows the real robot's SLAM pose | driven by anything else (Xbox pad, 8090, nav2): shows up here |
| **Drive** | keys move it | follows the same command **only after Arm** |

**Place robot**: click where the robot really is on the campus and drag toward where it faces.
That ties the robot's SLAM map to the campus (the anchor). Entering Mirror or Drive without a
placement anchors the robot where the twin is at that moment.

### Keys

| Key | Action |
|---|---|
| W / S or ↑ / ↓ | forward / back (hold) |
| A / D or ← / → | turn left / right (hold) |
| Q / E | strafe left / right (mecanum, hold) |
| Shift | slow (`drive.slow_factor`) |
| **Space** | **E-STOP** |
| 1 2 3 4 | top / chase / robot-eye / orbit view |

## Safety rules

- Starts in **Sim only**. The real robot moves only in Drive mode, after **Arm**, while keys are held.
- Arm is refused while another node already publishes `/controller/cmd_vel`, during E-STOP, or
  without a robot pose to anchor to.
- Dead-man: no key update for `drive.timeout_s` (0.3 s) means zero. The ROS 1 relay also stops
  the motors after 0.5 s without commands.
- Speed caps from the yaml (0.3 m/s forward, 0.2 m/s sideways, 0.8 rad/s).
- Lidar stop: no motion toward anything closer than `drive.stop_distance_m` in the travel
  direction (turning in place stays allowed).
- E-STOP (Space or the red button) sends zero, latches `/estop` and `/car0/estop`, and disarms.
  Release it on the Drive tab (`/car0/estop` stays latched in hw_adapter until it restarts).
- Changing mode, disarming, closing the last page and Ctrl+C all send zero velocity.
- **Before the first armed drive**, run `../spin_diag.sh turn` once: if +angular.z turns the robot
  clockwise, every turn is mirrored and the CSCI-513 runs spin in place.

## Logs (on the SSD)

Each session gets `CSCI-513/jetauto_recordings/twin_dashboard/<YYYYmmdd_HHMMSS>_session/`
(inside a CSCI-513 checkout: `<checkout>/jetauto_recordings/twin_dashboard/`):

| File | What |
|---|---|
| `events.jsonl` | every state change, warning and error: time, source, severity, why |
| `sensors.csv` | 1 row/s: battery, CPU/GPU/RAM/temp, Wi-Fi, mode, armed, robot pose, twin pose, motor command, divergence |
| `service_<name>.log` | output of each service the dashboard started |
| `twin_dashboard.yaml`, `git.json` | settings and git commits used in the session |

## Scenario videos (for Final Cut Pro)

On a Mac or laptop (needs MuJoCo and ffmpeg, not the robot):

```bash
cd ~/CSCI-513 && ./jetauto_toolkit/scripts/render_videos.sh
```

This writes one 1920x1080 H.264 `.mp4` per scenario in `render_video.yaml` to
`jetauto_recordings/scenario_videos/<YYYYmmdd_HHMMSS>/`. Each clip runs in this order:
1. The whole USC campus with a title card.
2. The camera flies down to the road at the scenario's site.
3. Lanes, the conflict box and stop lines fade in.
4. The run: the robot and ghost cars, a lock-state ring under each car, the live HUD, and a
   chase-camera inset following the robot.
5. The PASS/FAIL card with the 5 checks.

Alongside the clips:
- a poster `.png` per clip
- `README.md` with the time each run starts, which is a good cut point
- `videos.json`

The run is the dashboard's twin test (same engine, same Wi-Fi delays). It is simulated first
and then filmed frame by frame, so playback is smooth.

Options:
- `--only <name>`: render just one scenario.
- `--quick`: 960x540 at twice the speed, for a preview.
- `codec: prores` in the yaml: `.mov` ProRes 422 HQ, about 10x bigger, for the smoothest editing.

## Files

```
scripts/twin_dashboard.sh          the one command
scripts/twin_dashboard/
  twin_dashboard.yaml              all settings
  server.py                        web server, control loop, page actions, shutdown
  sources.py                       RosSource (robot) / FakeSource (laptop)
  twin.py                          MuJoCo twin: delayed command model, poses, scene export
  drive.py                         dead-man, caps, lidar stop, arm, E-STOP
  scenario_run.py                  live CSCI-513 run (team fastsim + coord_core), free-space check
  testrun.py                       Tests tab: pre-flight, placement, watchdog, results
  status.py                        battery %/time left, Jetson, Wi-Fi, topic rates
  geometry.py                      2-D poses and the twin <-> map anchor
  services.py, logbook.py          robot software processes, session logs
  fetch_twin_assets.sh             copy the campus twin from origin/shreyash-dev
  render_video.py/.yaml            scenario videos for editing (scripts/render_videos.sh)
  static/                          the page (three.js from ../dashboard/static/vendor, no CDNs)
  tests/                           python3 -m pytest -q tests
```

## Measured (laptop, fake mode)

- Campus: 11 059 MuJoCo geoms (4 521 trees, 596 building meshes). Sent once to the page:
  1.2 MB gzipped. Physics at `timestep` 0.02 s: 0.9 ms per step (4.5 % of one core in real
  time; contacts are 75 % of that, `twin.contacts: false` removes it). Mirror mode does no physics.
- The twin's drive model matches the Nov 8 robot: 0.51 m after 2 s at 0.3 m/s (0.16 s delay, 1.2 m/s²).
- Not yet measured on the Jetson (CPU/RAM with everything running).
