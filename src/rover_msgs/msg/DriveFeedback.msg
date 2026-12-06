# Entries are in drive motor order. When valid_data is false, telemetry may be stale.
bool[] valid_data
float64[] target_velocities  # wheel surface speed, m/s
float64[] actual_velocities  # wheel surface speed, m/s
float64[] actual_positions   # output shaft, rad
float64[] torques            # N*m
float64[] voltages           # V
float64[] q_currents         # A
float64[] powers             # W
float64[] temperatures       # controller temperature, degrees C
int32[] modes
int32[] faults
bool[] limit_switches        # not queried by the drive driver