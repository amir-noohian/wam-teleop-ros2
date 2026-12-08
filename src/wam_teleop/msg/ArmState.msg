# Publisher's local steady-clock time. Receivers track freshness on their own clock.
uint64 sample_time_ns
# Latest peer sample processed by this arm's control loop. Zero means no fresh peer sample.
uint64 echoed_sample_time_ns
# This arm's original sample and its measured round-trip time. Zero means unavailable.
uint64 round_trip_sample_time_ns
uint64 round_trip_ns
bool linked
float64[7] joint_position
float64[7] joint_velocity
float64[7] dynamics_torque
float64[7] external_torque
float64[7] filtered_external_torque
float64[3] tool_position
float64[4] tool_orientation_wxyz

# Leader command: -1 is open, 0 is idle, +1 is close.
int8 gripper_command
bool gripper_feedback_valid
float64 gripper_position
float64 gripper_velocity
float64 gripper_torque
float64 gripper_current_a
int32 gripper_object_status
int32 gripper_fault
