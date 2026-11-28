int16 motion_state
int16 power_state
int16 servo_state
int16 collision_state
# These fields describe this message's serialized SDK safety read.
# A cabinet proxy reports a conservative host observation window.
# No hardware sample clock/counter is available. Rebuild publishers/consumers together.
string host_id
string boot_id
string reader_instance_id
uint64 session_epoch
uint64 feedback_sequence
int64 read_start_monotonic_ns
int64 read_end_monotonic_ns
bool safety_valid
int32 controller_code
int32 sdk_read_error
