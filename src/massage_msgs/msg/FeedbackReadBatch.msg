# SDK read evidence, never a sensor acquisition timestamp.
# cabinet_sdk_proxy uses a conservative host observation window; original
# cabinet clock values remain in its trace and are not compared across hosts.
string host_id
string boot_id
string reader_instance_id
string feedback_source
string session_id
uint64 batch_id
bool valid
int64 start_monotonic_ns
int64 end_monotonic_ns
int64 start_unix_ns
int64 end_unix_ns
int64 lock_wait_ns
string[] signal_names
int64[] signal_start_monotonic_ns
int64[] signal_end_monotonic_ns
int32[] signal_error_codes
bool mode_valid
bool force_enabled
int32 force_frame
int32 torque_reference
float64[6] compensated_wrench_raw
float64[6] tcp_raw_mm_rad
# Read together with TCP; absent/failed identity reads remain unknown.
bool tool_valid
int32 tool_id -1
int32 user_frame_id -1
float64[6] tool_tcp_mm_rad
bool joints_valid
float64[6] joint_position_rad
# The selected SDK has no source clock or sequence fields.
bool sensor_time_available
int64 sensor_time_ns
string sensor_clock_domain
bool sensor_sequence_available
uint64 sensor_sequence

# Raw internal sensor result is a separate domain from signal_error_codes (SDK).
# No status enum is inferred. Empty ft_healthy_status_codes means health unknown.
bool sensor_health_available
bool sensor_healthy
int32 sensor_status
int32 sensor_error_code
string sensor_health_reason "sensor_read_not_attempted"
# Same host-read batch only; false validity leaves all derived state unknown.
bool robot_state_valid
bool robot_powered
bool robot_enabled
bool robot_motion_allowed
bool robot_idle
