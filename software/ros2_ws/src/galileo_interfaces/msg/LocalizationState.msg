# Coherent table estimate. Bounds are conservative model bounds, not calibrated
# probabilities. The timestamp identifies the accepted source measurement.
builtin_interfaces/Time stamp
string session_id
uint64 correction_revision
galileo_interfaces/Pose2D pose
galileo_interfaces/Pose2D map_from_odom
float64 error_bound_x
float64 error_bound_y
float64 error_bound_theta
bool valid
int8 last_contact_wall
builtin_interfaces/Time last_contact_stamp
uint8 CONTACT_NONE=0
uint8 CONTACT_INFERRED=1
uint8 CONTACT_CONFIRMED=2
uint8 contact_evidence
