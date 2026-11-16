# Broadcast at state_rate_hz, best effort (INTERFACES.md §2.1).
int32 car_id
int64 seq
float64 stamp          # time the state was measured, s, active clock domain
float64[2] p           # position of the abstract point Pi(x), world frame
float64[2] v           # velocity vector, world frame
float64 a_max          # acceleration-magnitude bound used by receivers in r(tau)
float64 radius         # footprint bounding-circle radius
float64 heading        # yaw, informational
int32 path_id          # lane path (scenario-defined)
float64 s              # arc length along path_id
