# USCILab3D geometry availability

Reviewed November 14, 2026. No actual USC geometry is bundled or reconstructed.

- Dataset page: https://sites.google.com/usc.edu/uscilab3d/
- Processing repository: https://github.com/HenghuiB/USCIlab3D
- Inspected commit: `93be8d59c4513871e519f81082139ccf3762fb54`
- Linked raw recording index: https://ilab.usc.edu/kiran/beonav/
- Linked data license: https://ilab.usc.edu/kiran/beonav/license.txt

The repository contains processing scripts, calibration, and sample annotations.
Its tracked tree has no PCD/PLY/OBJ/STL campus assets. `vision_toolkit/scripts/all_pcl.sh`
expects an external recording containing `/velodyne_points`; `run_LeGO.sh` moves
SLAM-generated `cornerMap.pcd`, `surfaceMap.pcd`, and `trajectory.pcd` from external
lab directories. Those files are not included in the repository. The project
website currently labels processed data as coming soon.

## Checked public recordings

Only the first 16 MiB (HTTP byte range 0–16777215) of each file was downloaded.
All expected topic connections were found in these samples, as checked against
`conn_count` in each bag's header:

| Recording | Connections expected / found | Geometry streams |
|---|---:|---|
| `2023-03-27-11-12-41.bag` | 8 / 8 | No point cloud or depth; RGB, IMU, control and wheel velocities |
| `2023-06-15-15-51-48.bag` | 5 / 5 | No point cloud or depth; RGB, control and wheel velocities |
| `2023-12-22-23-47-35.bag` | 8 / 8 | No point cloud or depth; RGB, IMU, control and wheel velocities |

This conclusion is limited to these three recordings, not every dataset sequence.
The linked `2023-06-24-18-55-48.bag` returned HTTP 404 during inspection.
Monocular reconstruction from available images would be a separate project and
would require calibration, scale recovery and reconstruction validation.

To reproduce one bounded sample download, from this directory:

```bash
mkdir -p data
curl --fail --location --range 0-16777215 --max-filesize 16777216 \
  --output data/usc_2023-03-27.prefix \
  https://ilab.usc.edu/kiran/beonav/2023-03-27-11-12-41.bag
.venv/bin/python inspect_recording.py data/usc_2023-03-27.prefix
```

The June and December samples use the same URL base with the filenames above.
Do not describe RGB recordings or the synthetic prototype as a 3D campus map.

## What to request from the dataset authors

> Could you share one small registered USC campus point-cloud map (PCD/PLY),
> preferably a flat walkway or crossing? Alternatively, could you share a ROS bag
> containing `/velodyne_points`, matching poses/TF and calibration? Please include
> coordinate frame, units, and attribution requirements. The linked BeoNav samples
> we inspected have RGB/control data but no lidar or depth.

A registered map is the shortest route to the environment importer. Raw lidar
without poses would first need a mapping pipeline; the site describes LeGO-LOAM
processing for this purpose. No messages have been sent to the authors.
