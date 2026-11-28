uint8 TECHNIQUE_PUSH=0
uint8 TECHNIQUE_PRESS=1
uint8 TECHNIQUE_KNEAD=2

uint8 TRANSITION_RETURN_TO_STANDBY=0
uint8 TRANSITION_DIRECT_FREE_SPACE=1
uint8 TRANSITION_REQUIRE_RELEASE=2

string segment_id
massage_msgs/CurrentTechniqueParameters current
uint8 technique
massage_msgs/WorkPoint work_point
massage_msgs/DirectionConfig direction
uint32 repetitions
uint8 transition_policy

float64 push_direction_x
float64 push_direction_y
float64 push_length
float64 push_speed
float64 push_sample_period
float64 push_maximum_speed
uint32 push_cycles 1

float64 press_stroke
float64 press_hold_duration 0.0
float64 press_cycle_duration
uint32 press_cycles
float64 press_sample_period
float64 press_maximum_speed
massage_msgs/PressForceConfig press_force

float64 knead_initial_direction_x
float64 knead_initial_direction_y
float64 knead_radius
float64 knead_cycle_duration
uint32 knead_cycles
float64 knead_sample_period
float64 knead_maximum_speed

# Version 0: legacy uniform knead_cycle_duration; peak/ramp/action_duration must be zero.
# Version 1 and unversioned nonzero peak/ramp are retired per-circle profiles: reject.
# Version 2: one envelope for all knead_cycles; only the action start/end are stationary.
uint8 knead_profile_version 0
# TCP tangential target peak (m/s), symmetric time-linear ramp at action start/end (s).
# Version 2 requires knead_cycle_duration=0. Total duration is N*2*pi*radius/peak + ramp.
float64 knead_peak_speed_m_s 0.0
float64 knead_ramp_duration_s 0.0
# Zero derives the entire action duration; otherwise it must match the derived duration.
float64 knead_action_duration_s 0.0
