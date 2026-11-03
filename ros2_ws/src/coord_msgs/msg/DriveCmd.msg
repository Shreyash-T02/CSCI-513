# Command from one coord_agent to its environment adapter (sim_env, Isaac or hw_adapter).
# Robots that take velocity (the mecanum JetAuto) use speed / lateral_speed / yaw_rate;
# simulators that take acceleration use accel; Ackermann robots use speed and steer.
float64 stamp
float64 accel          # m/s^2, output of cbf_filter
float64 speed          # m/s, forward speed setpoint: predicted speed + accel * dt, >= 0
float64 lateral_speed  # m/s, lane keeping (holonomic drives only)
float64 yaw_rate       # rad/s, lane keeping
float64 steer          # rad, Ackermann only
