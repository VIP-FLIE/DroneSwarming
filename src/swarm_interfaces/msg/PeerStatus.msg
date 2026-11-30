# Receiver binds these identifiers to one configured topic and boot session.
string<=64 aircraft_id
string<=64 boot_id
uint64 sequence
# SHA-256 of the commissioned flight plan. Empty when no task is reported.
string<=64 flight_plan_id
string<=64 task_id
uint8 UNKNOWN=0
uint8 ACCEPTED=1
uint8 EXECUTING=2
uint8 COMPLETED=3
uint8 GROUNDED=4
uint8 task_status
bool position_valid
swarm_interfaces/GeographicPosition geographic_position
bool health_valid
bool healthy
bool route_progress_valid
uint32 completed_waypoints
