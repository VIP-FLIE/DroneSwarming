# Version 1 requires explicit validity for PX4 status and land detection.
uint8 TELEMETRY_CONTRACT_VERSION=1
# The stamp is ROS publication time. The frame is <aircraft namespace>/local_enu,
# or local_enu in the root namespace. Position is in meters from the estimator origin.
std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
bool position_valid
bool velocity_valid
# Counterclockwise from east, in radians in [-pi, pi].
float32 yaw_rad
bool yaw_valid
# Arm, mode, and failsafe flags require valid status. False flags alone are unknown.
bool status_valid
# In the commissioned fleet profile, fresh DDS and the MAVLink endpoint agree with the
# configured PX4 system. False includes disabled verification or unavailable evidence.
bool px4_identity_verified
bool armed
bool offboard
bool holding
bool mission
bool failsafe
# Land detection has its own expiry. A false value with invalid land state is unknown.
bool land_state_valid
bool landed
bool battery_available
float32 battery_percentage
uint64 setpoint_publication_count
# Process-local epoch. Zero means no connection has been established.
uint64 connection_epoch
# Revision changes when the local position frame or its geographic reference resets.
uint64 local_frame_revision
# Changes independently of local position on a PX4 heading reset.
uint64 heading_revision
# PX4 sample time within the connection epoch. Zero means unavailable.
uint64 local_sample_timestamp_us
# Geographic coordinates of the local_enu origin. Altitude is meters AMSL.
# These fields are usable only when global_reference_valid is true.
bool global_reference_valid
float64 reference_latitude_deg
float64 reference_longitude_deg
float64 reference_altitude_amsl_m

# Fused WGS84 position and uncertainty. Altitude is meters AMSL. All require validity.
bool global_position_valid
swarm_interfaces/GeographicPosition geographic_position
float32 horizontal_position_uncertainty_m
float32 vertical_position_uncertainty_m
