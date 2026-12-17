# Simulation timestamp
builtin_interfaces/Time stamp

# Controller timing
uint64 update_index
float64 dt

# Actual joint states
float64[7] q
float64[7] dq

# Desired joint states
float64[7] q_ref
float64[7] dq_ref

# Joint position tracking error
float64[7] position_error

# Requested torque before controller-manager limiting
float64[7] tau_cmd

# Controller operating mode
bool zero_torque_mode
