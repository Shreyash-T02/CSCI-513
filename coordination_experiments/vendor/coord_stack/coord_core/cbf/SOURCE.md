# Controls handoff provenance

Imported from `CSCI513_V2V_MASTER/project/v2vcbf/cbf.py`, packed November 13, 2026.
Source SHA-256: `f810a82c2a83cc724f449749b5a69c8c744219215befe01c8ebf355444bd09fc`.

`following_row` and `encounter_row` in `barriers.py` are copied without changes.
`robust_encounter_row` is our corrected velocity-error-ball adaptation. It keeps
the squared tangential speed nonnegative and bounds it independently of radial
speed. The original encounter row remains available for the archived reproducer.
`lane.py` is the integration adapter maintained in this repository.
It solves the lane-constrained scalar QP exactly as an interval projection;
the archive's free XY solver and standalone ROS command node are not used.
Simulation figures, generated reports, and duplicate workspaces remain outside
the runtime package. The original archive is available in Downloads locally.

November 20: `path_tube.py` is a separately implemented forward-lane backup
filter, not an imported handoff row or an equivalent rewrite of the XY QP.
It preserves the measured bounds but requires explicitly configured public
routes, bounded tracking error and cooperative braking. Only the two scaled
campus intersection configs opt in. Original handoff rows remain available
without that contract; generic FastSim and ROS behavior is unchanged.
