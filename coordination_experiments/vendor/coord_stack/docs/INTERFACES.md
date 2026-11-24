# Interfaces

These are the contracts between the concurrency layer, the CBF and the hardware. Agree on
them first so everyone can then build in parallel. Anything marked **TBD** needs an answer
from a teammate.

## 1. Conventions

- **Units:** SI (m, s, m/s, m/s², rad).
- **Frame:** all shared state is in the `world` frame (x east, y north, z up). On hardware,
  the SLAM `map` frame is tied to `world` by one static transform (see
  [SCENARIO_HIL.md](SCENARIO_HIL.md)).
- **Time:**
  - Stamps are float seconds in the active clock domain: sim time in fastsim and Isaac,
    wall time (chrony-synced) on HIL.
  - A message is never compared against a clock from another domain.
- **Car ids:** integers `0..N-1`. On HIL, `0` is the real robot (JetAuto, mecanum).

## 2. Messages

### 2.1 `CarState` (broadcast at `state_rate_hz`, best effort)

| Field | Type | Meaning |
|---|---|---|
| `car_id` | int | sender |
| `seq` | int | increments every message; receivers drop out-of-order states |
| `stamp` | float | time the state was **measured** (not when it was sent) |
| `p` | float[2] | position of the abstract point `Π(x)` (rear-axle or footprint centre, TBD with the CBF teammate) |
| `v` | float[2] | velocity vector |
| `a_max` | float | sender's acceleration-magnitude bound, used by receivers in `r(τ)` |
| `radius` | float | footprint bounding-circle radius |
| `heading` | float | yaw. Informational only; the abstract model does not need it |
| `path_id` | int | which lane path the car follows (scenario-defined) |
| `s` | float | arc length along `path_id`. Used for ETA and the inside test |

### 2.2 `LockMsg` (event-driven, app-level retries)

| Field | Type | Meaning |
|---|---|---|
| `kind` | enum | `REQUEST`, `ACK`, `RELEASE` |
| `region` | int | region id |
| `from_id` | int | sender |
| `to_id` | int | `-1` for broadcast (`REQUEST` and `RELEASE`); the requester for `ACK` |
| `epoch` | int | the requester's per-region epoch (an `ACK` echoes it) |
| `eta_enter` | float | `REQUEST` only. Frozen for the epoch |
| `eta_exit` | float | `REQUEST` only |
| `stamp` | float | send time |

In the fast sim, both messages are frozen Python dataclasses in `coord_core/messages.py`.
In ROS 2, they are `coord_msgs/CarState.msg` and `coord_msgs/LockMsg.msg`, with the same
fields.

### 2.3 ROS 2 topics (per car `K`)

| Topic | Type | QoS | Direction |
|---|---|---|---|
| `/carK/odom` | `nav_msgs/Odometry` | sensor data | env → car K (own state only) |
| `/carK/cmd` | `coord_msgs/DriveCmd` (accel, speed setpoint, lateral speed, yaw rate, steer); `hw_adapter` turns it into `/controller/cmd_vel` on the JetAuto | reliable, depth 1 | car K → env |
| `/carK/outbox/state` | `coord_msgs/CarState` | BEST_EFFORT, KEEP_LAST 1, lifespan = `tau_max` | car K → network |
| `/carK/outbox/lock` | `coord_msgs/LockMsg` | BEST_EFFORT, KEEP_LAST 10 (retries are app-level) | car K → network |
| `/carK/inbox/state` | `coord_msgs/CarState` | same as outbox | network → car K |
| `/carK/inbox/lock` | `coord_msgs/LockMsg` | same as outbox | network → car K |
| `/carK/diag` | `coord_msgs/AgentDiag` | reliable | lock state, CBF status, min h, τ per peer (for logging) |

A car only publishes to its outbox and only subscribes to its inbox. The network layer
(`netem_relay` or `hil_bridge`) is the only component that connects outboxes to inboxes.

## 3. CBF contract (`coord_core/cbf_api.py`)

Integration update (November 14): `cbf.backend` selects `legacy` (default) or the
experimental `lane_qp` controls-handoff adapter. The signature below is preserved.
`PeerView` additionally carries `accel_bound` from the state message, separately
from assumed guaranteed braking. See [CBF_INTEGRATION.md](CBF_INTEGRATION.md)
for current readiness failures and the lane/uncertainty contract. The stub
description below refers to the retained legacy baseline.

```python
@dataclass(frozen=True)
class EgoState:          # Σ2 state of this car, already predicted forward by t_act
    x: float; y: float; yaw: float; v: float; steer: float
    path_id: int; s: float

@dataclass(frozen=True)
class PeerView:          # produced by PeerTable for each peer
    car_id: int
    p: tuple[float, float]       # dead-reckoned to t_now
    v: tuple[float, float]
    radius: float
    tau: float                   # message age incl. ε
    margin: float                # r(τ); add to d_min for this peer
    known: bool                  # False when tau > tau_max

@dataclass(frozen=True)
class StopLine:          # active whenever this car does not hold the region lock
    region: int
    s_stop: float                # arc length of the stop line on ego's path

class CbfStatus(Enum):
    OK = 0                       # u_nom passed through unchanged
    ACTIVE = 1                   # u_nom was modified
    INFEASIBLE_FALLBACK = 2      # QP infeasible → max braking applied

def cbf_filter(ego: EgoState, peers: list[PeerView], u_nom: tuple[float, float],
               stop_line: StopLine | None, params: Params) -> tuple[tuple[float, float], CbfStatus, dict]:
    """u = (accel, steer_rate) or (accel, steer); see Q1 below.
    The returned dict holds diagnostics: min_h, active constraint ids, solve_time_s."""
```

Rules the concurrency layer relies on:

1. The required gap to peer `j` is `params.d_min + peer.margin`. It is never hard-coded.
2. For a peer with `known == False`, the filter treats the peer as a worst case. The lock
   layer will also keep `stop_line` on.
3. `stop_line` adds the barrier `h_stop = s_stop − s − v²/(2·a_brake) ≥ 0`, or the CBF
   teammate's equivalent. When it is `None`, the barrier is removed.
4. The filter must be callable from plain Python (no ROS) and run in under 2 ms on the
   desktop. Jetson time is TBD.
5. When the QP is infeasible, the filter returns max braking and `INFEASIBLE_FALLBACK`.
   It never raises.

Until the CBF teammate's code lands, `cbf_api.py` ships a **stub**. The stub is a closed-form
single-constraint CBF for each peer and for the stop line, on a double integrator along
the path, and it takes the most restrictive constraint. It is only good enough to run the
concurrency experiments.

### Questions for the CBF teammate

- **Q1:** Is the control `(accel, steer)` or `(accel, steer_rate)`? What is the Ackermann
  model (kinematic bicycle with wheelbase L)? The HIL robot is now a **mecanum** JetAuto
  (`vehicle.drive: mecanum`), which can command forward speed, sideways speed and yaw rate
  directly. Along a lane we use forward acceleration only and keep `steer = 0`.
- **Q2:** What are `Π` and `V` for the JetAuto (mecanum)? With holonomic drive, `Π` can
  track the chassis centre. (For an Ackermann JetAcker the question is rear axle or
  centre.)
- **Q3:** Does `r(τ)` go into `d_min` per peer (our default), or into their `φ(V)` term? We
  need to show the delay error fits their margin form.
- **Q4:** Which `a_max` do they assume for peers? It must match what hardware measures.
- **Q5:** What is the solve time on the laptop and on the Jetson? Python or MATLAB? (If
  MATLAB, we port it.)
- **Q6:** What is the braking distance from `v_max` to the stop line, and from how far
  before the line does braking start?
- **Q7:** What do they do with an UNKNOWN peer?

## 4. Shared parameters (`config/params.yaml`)

The values below are **placeholders** until hardware identification. Every environment
reads this one file.

```yaml
rates:
  control_rate_hz: 20
  state_rate_hz: 20
vehicle:              # HIL robot: Hiwonder JetAuto (mecanum); values TBD from hardware ID
  drive: mecanum      # mecanum (JetAuto) | ackermann (JetAcker); see §5
  wheelbase: 0.195    # MEASURED: robot static TF
  radius: 0.20        # footprint circle radius; TBD, measure on the JetAuto
  v_max: 0.5          # MEASURED: highest tested speed (Nov 8)
  a_max: 1.0          # nominal accel limit we command
  a_brake: 0.8        # MEASURED: mean braking decel once braking starts, lowest at 0.2 m/s
  a_bound: 3.7        # MEASURED: peak |decel| in a hard stop; advertised to peers for r(tau)
  t_act: 0.30         # MEASURED: command -> half of the speed change (HW_MEASUREMENTS.md)
cbf:
  d_min: 0.30
  alpha: 1.0
network:
  tau_max: 0.50       # peer UNKNOWN beyond this age
  clock_eps: 0.005    # ε, measured on HIL
  dead_reckon: true
lock:
  approach_horizon: 2.0   # m before the stop line: start requesting
  request_period: 0.20    # s between REQUEST resends
  lease_slack: 1.0        # s added to eta_exit
  fail_safe_on_unknown: true
```

## 5. Hardware contract (JetAuto, mecanum)

The HIL robot is a Hiwonder **JetAuto with mecanum wheels** running **ROS 2** (confirmed
from Nirmal's Nov 1 video and Nov 3 bag; see [HW_MEASUREMENTS.md](HW_MEASUREMENTS.md)). It is holonomic: it can drive sideways and turn in
place. Our stack only commands forward acceleration along the lane, so lateral speed and
yaw rate stay at whatever keeps the robot on the lane. `vehicle.drive` in `params.yaml`
selects `mecanum` (JetAuto) or `ackermann` (JetAcker), so switching robots is one line.

| Need | Source on the JetAuto (Nov 3 bag) | Status |
|---|---|---|
| Pose in `map` | TF `map → odom → base_footprint` (SLAM, ~30 Hz) | Measured on Nov 3. **Open:** the Nov 8 ROS 1 relay setup does not forward TF yet (HW_MEASUREMENTS.md) |
| Velocity | derived from successive TF poses | `/odom` and `/odom_raw` echo the command, so they are not used as measurements |
| Command input | `/controller/cmd_vel` (`geometry_msgs/msg/Twist`: `linear.x` forward, `linear.y` sideways, `angular.z` yaw rate) | Measured ~24 Hz; `hw_adapter` integrates our accel into a `linear.x` setpoint |
| E-stop | Xbox B / dashboard → `/estop` and `/car0/estop` (`std_msgs/Bool`, latched) | Wired (Nov 8); `hw_adapter` listens to `/car0/estop` |
| `t_act` | IMU response to command steps | **0.30 s** measured |
| `v_max`, `a_max`, `a_brake`, yaw-rate limit | step tests at speed | TBD (bag only reached 0.08 m/s) |
| `wheelbase`, footprint | static TF | **0.195 m** measured; `radius` 0.20 m kept as conservative |

`ros2_ws/src/hil_bridge/hw_adapter.py` is the only code that maps these topics to
`/car0/odom` and `/car0/cmd`.

What we give the hardware owner: the message definitions above, and the measured latency
distribution (p50/p95/p99/max) with the chosen `tau_max`.


## Standalone update — November 19, 2026: grant commitment

`LockClient.step(..., v=own.v)` accepts the measured nonnegative lane speed.
The agent passes it explicitly in both local runtimes. The default zero remains
for scripted legacy callers; any physical integration must supply current speed.
Do not pass the CBF's state predicted to command-application time here.

A GRANTED car becomes logically INSIDE when physically inside or when its stopping
envelope reaches `s_enter - radius`. Logical INSIDE includes commitment before
physical entry; it holds permission through lease expiry until the reported rear
of the car passes the region exit. Stop-line enforcement is otherwise unchanged.

For T = max(t_act, round(t_act/dt)*dt), the stopping reach is:

```text
s + v*T + 0.5*a_max*T*T + (v + a_max*T)^2 / (2*a_brake)
```

This allows all queued commands to accelerate at the configured commanded bound
through T and then brakes at the guaranteed bound. It deliberately does not cap
the envelope at v_max, so it may commit early. Adding only the quadratic delay
distance would omit the increased braking speed. The assumptions are the existing
forward lane dynamics, bounded commanded acceleration and configured delay and
braking capability; this is not a new calibration or hardware guarantee.

Before granting, occupancy uses each peer's `s_reported`; extrapolated position
cannot establish that a car left. Every epoch also waits for discovery for
`tau_max + 1/state_rate_hz`. This delivery-bound assumption does not establish
safety under an unbounded partition. No uncertainty or clearance bound changed.


## Optional public-lane simulation contract — November 20

`Agent(..., public_routes=None)` retains the Cartesian lane_qp path. A caller
may explicitly supply public route objects with `.points`; the agent copies
only static geometry, and combines it with its own pose and received reports
in `EgoState.lane_context`. This selects the forward-lane stopping-tube model.
Only the two scaled campus intersection configurations currently opt in. The
ROS and generic FastSim callers do not select it. This is a separate backup
filter with homogeneous cooperative braking / bounded tracking assumptions,
not the original handoff derivative QP and not a hardware certification.
The Cartesian bounds and rows remain unchanged when no context is supplied.
