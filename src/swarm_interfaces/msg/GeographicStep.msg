uint8 TAKEOFF=1
uint8 GOTO=2
uint8 HOLD=3
uint8 LAND=4
string feature_id
# One-based contiguous sequence in the assigned route.
uint32 sequence
uint8 action
swarm_interfaces/GeographicPosition target
float64 timeout_sec
# Zero for stages other than HOLD.
float64 hold_duration_sec
