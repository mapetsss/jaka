# New current-position entry; SI conversion happens once in massage_task.
bool enabled false
uint32 cycles
float64 force_n
float64 duration_s
float64 speed_mm_s
float64 radius_mm
# PRESS: legacy/unspecified is rejected. duration_s is one down/stop/return wall-clock budget.
uint8 PRESS_MODE_UNSPECIFIED=0
uint8 PRESS_FORCE_ROUND_TRIP=1
uint8 press_mode
# Cadence mode: set frequency + total run time; legacy cycles/duration/speed/mode stay zero.
# One cycle is a press round trip, an outward push, or a complete outward/inward spiral.
float64 frequency_per_min
float64 run_duration_s
# PUSH only. KNEAD uses radius_mm; PRESS needs neither dimension.
float64 stroke_mm
