# Per-step diagnostics from one coord_agent, for logging and metrics.
float64 stamp
int32 car_id
string lock_state      # IDLE / WAITING_ACKS / GRANTED / INSIDE / RELEASED / NONE
bool fail_safe
string cbf_status      # OK / ACTIVE / INFEASIBLE_FALLBACK
float64 min_h_belief
float64 accel          # commanded acceleration
float64 s
float64 v
