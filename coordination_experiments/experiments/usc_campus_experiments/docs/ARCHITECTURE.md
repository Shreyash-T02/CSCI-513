Current scale selection and route availability: [SCALED_MAP.md](../../../docs/SCALED_MAP.md).
`map_profiles.py` defines explicit SI coordinate profiles. Supplied scaled MJCF
angles are already radians. Map metadata/road widths/cloud crops transform once;
vehicle dimensions, dynamics and controller parameters do not scale.

> Historical integration report: earlier hand-placed layouts are superseded.
> Current map-derived locations and rules are in [REAL_MAP_LOCATIONS.md](../../../docs/REAL_MAP_LOCATIONS.md).

# Campus experiment architecture

This folder follows the repository's `ARCHITECTURE_README.md`, read on November
15, 2026. That guide describes the core/concurrency baseline as of November 9;
the experimental lane CBF and MuJoCo integration came later. Historical ROS
Docker results in the guide do not establish ROS execution of this experiment.

## Runtime boundary

```text
per-car MuJoCo measurement
    → local AgentRunner → local coord_core.Agent
        → inbox → PeerTable → LockClient → nominal controller → selected CBF
    → body velocity command → actuation-delay queue → MuJoCo actuators

Agent outbox → seeded delayed/lossy Channel → other agents' inboxes

separate evaluator → physical contacts, disc clearance, region occupancy,
                    discovery, actual request timing, completion
```

The CBF owns the acceleration constraint; the scheduler owns shared-region
admission. No controller reads another car's true state. The added map/cloud
modules do not change this boundary or reduce uncertainty margins. The raw
cloud and overlay are not injected into PeerTable or represented as vehicles.

## Local dependencies

`vendor/coord_core/` snapshots the working tree's controller, margins and lock.
`vendor/fastsim/` contains just the channel, path dynamics, scenario loader and
package initializers. `vendor/coord_ros/bridge.py` is the ROS-free adapter;
there is no ROS runtime dependency. `src/campus/runner.py` adapts the earlier
MuJoCo runner to this folder's scene builder and metadata. The URDF visual
importer was adapted to the local asset path and geom group 4.

Only `vendor/coord_core/config.py`'s default path is redirected to the single
local `config/params.yaml`. No CBF/scheduler behavior was changed. To update the
snapshot, explicitly review the upstream diff, refresh provenance hashes, run
the integration checks and repeat baseline comparisons. Avoid maintaining
unrecorded edits in both copies.

## Map and routes

The supplier's map is copied byte for byte. At runtime its includes are expanded
and asset paths resolved under this folder. The scene composer preserves static
geometry, enables the optional supplied cloud overlay, and adds three planar
lane plants and visual route/stop-line markings. Tests compare compiled static
geometry with the original supplied model.

Frame: local ENU metres, origin latitude 34.0216, longitude -118.2855; +x east,
+y north, z up. Ground is flattened to z=0. Our selected junction center is
(-206.75, -133.45); lane axes are rotated -28 degrees. Routes are 20 m long,
with 1.10 m center separation for opposing lanes. The shared region is an
axis-aligned 4 m square; the existing scenario loader derives each path's arc
interval. Stop offsets, initial states, frame metadata, network settings and
provisional plant constants are in the scene YAML files.

All cars start before the request horizon, allowing discovery through messages.
The delay case uses 150 ms delivery delay and checks actual request-time span.
The map's physical stop-sign poles and our experimental scheduler stop lines
are distinct; routes and admission geometry are not inferred from sign faces.

The `hard_brake` case, added November 16, puts all three cars on the same
Downey Way route with no shared-region definition. It uses the existing
8-second leader hard-stop event and evaluates stopping plus pairwise clearance,
rather than route completion. Request-horizon checks are not applicable to
that scenario; route/static-contact checks still apply.

The `merge` case adds a side approach to a main lane and uses separate downstream
goals after the shared lane, retaining parked bodies in evaluation. `corridor`
uses two opposing routes and a queued third car. Its two collidable walls are
generated from scene-local `fixtures` metadata with explicit artificial
provenance; imported campus assets remain unchanged. Fixture positions are map
coordinates, sizes are half extents, and yaw is specified in degrees before
conversion to MJCF radians. They are evaluated as static obstacles and carry
the `fixture_` name prefix. Default controller parameters are unchanged.

## Scope

This milestone provides a standalone campus environment and reproducible
three-car experiments. HIL, ROS transport, map-to-arena calibration, live
localization and calibrated mecanum/wheel dynamics are future work. Hardware
readiness also requires resolving the outstanding controller and scheduler
failures documented in the earlier integration.
