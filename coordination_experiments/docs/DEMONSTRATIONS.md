Viewer commands now select hardware graphics automatically when available,
without reducing any rendering quality. No manual NVIDIA prefix is required.
Run `run.py graphics` for diagnostics; see [GRAPHICS.md](GRAPHICS.md).

For the supplied 1:10 map, use `--map scaled --scene intersection --backend legacy`
or `--scene delay_window`; see [the selected mapped location and controller
results](SCALED_INTERSECTION.md). The commands below default to the original map.

# Clear campus demonstrations

The existing mapped locations now have a dedicated presentation layer: fitted
camera presets, labeled cars and goals, direction arrows, and a status panel.
This does not add roads, walls or driving constraints. Map scale, physical
footprints, CBF/scheduler code, channel settings and actuator dynamics are
unchanged.

## Run

From `coordination_experiments/`:

```bash
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --scene intersection --backend legacy --pointcloud --viewer
.venv/bin/python run.py campus --scene hard_brake --backend lane_qp --pointcloud --viewer --camera follow0
```

The default `demo` camera fits the actual route extents from overhead. The wider
`context` preset shows the surrounding campus. `follow0`, `follow1`, `follow2`
track one robot closely; `free` leaves mouse camera positioning alone. `campus`
shows the whole map. Set an initial preset with `--camera <name>`; this option
applies to three-car runs. Map/site inspection modes retain their existing views.

When a live run ends, the window holds the actual final result for inspection.
Close the window to return to the terminal. `--close-on-finish` restores automatic
closing. Closing early still saves an incomplete result.

## Controls

| Key | Action |
|---|---|
| F6 | Cycle demo, campus context and free camera |
| F7 | Follow Car 0, then 1, then 2 |
| F8 | Toggle car/goal labels, bold route arrows and shared-region annotation |
| F9 | Toggle the loaded point-cloud overlay |
| F10 | Toggle the dashboard |
| Space | Pause/resume this simulation; camera controls still work while paused |
| Mouse / scroll | Rotate/pan/zoom; use free mode to keep a manually selected view |

The point cloud must be loaded with `--pointcloud` before F9 can show it. The
panel scales with the window; very narrow windows below 700 pixels omit it.

## Read the display

- Car 0 is blue, Car 1 amber and Car 2 green. Floating labels and markers are
  render annotations, not enlarged physical robots. Goal callouts point to the
  actual endpoints. Shared route sections may overlap.
- The cyan area is the scheduler's shared region. Red lines are stop-line
  annotations. They do not represent additional campus structures.
- **Lock** reports the latest real controller state: IDLE, WAITING_ACKS, GRANTED,
  INSIDE or RELEASED. The braking case correctly shows NO SHARED REGION.
  WAITING_ACKS means waiting for permission; the car may still approach its stop
  line. It does not mean the body is already stationary.
- **CBF** reports OK, ACTIVE, INFEASIBLE_FALLBACK or a stale-state stop. ACTIVE
  means the filter is constraining the command; it is not a collision verdict.
  Before the first control tick the display says NOT SAMPLED.
- Actual speed and commanded speed are separate, so command delay/servo response
  remain visible. The braking-event command is explicitly identified as an
  issued leader hard-stop command, not attributed to the CBF.
- **Evaluator** shows the minimum body gap observed so far, the required gap and
  recorded physical-gate violations. These are display/evaluation data and are
  never supplied to another car's controller.
- READY/RUNNING/PAUSED are presentation phases. PASS is shown only from the
  completed run's actual verdict; unfinished or failed runs show FAIL / INCOMPLETE.

Decorative tree crowns are placed in a separate visual group in the generated
demo model and hidden by default to expose cars beneath them. Physical trunks,
buildings and collision masks remain unchanged. `--solid-scenery` shows the
crowns. The loaded point-cloud display is translucent; its source data and
collision behavior are unchanged. `--no-annotations` and `--hide-hud` provide
uncluttered alternatives.

## Export clear evidence

```bash
.venv/bin/python run.py campus --scene merge --backend legacy --pointcloud --render
```

The normal per-scene result directory gains:

- `start.png`: fitted view and unsampled/initial status.
- `controls.png`: actual contention with a granted/inside car and a waiting car,
  or the issued leader braking event, if reached during the run.
- `preview.png`: final state, actual diagnostics and final verdict.
- `presentation.json`: initial camera and overlay settings/key bindings.

CSV, summary, replay positions and scene XML remain available. Short runs still
exit 1 when they do not meet the objective. A new short render removes a stale
`controls.png` rather than presenting an earlier run's event frame as current.

![Real merge state with car labels and controller status](figures/campus_demo_controls.png)

## Verification

The campus suite now has 16 passing tests. New tests exercise label/dashboard
generation, queued key handling and viewport overlays, and compare moving
simulations with presentation enabled/disabled. Positions, velocities, control
logs and model physical arrays match exactly. The full legacy merge run also
matches all 3,714 control-log rows and physical metrics from the earlier
map-derived baseline. The candidate braking demonstration passes as before.

Headless EGL frames were rendered and inspected. Live viewer event/layout paths
were tested through a viewer adapter; manual desktop keyboard/window operation
has not been exercised in this workspace. This presentation work does not fix
the separately documented controller/scheduler limitations or validate hardware.
