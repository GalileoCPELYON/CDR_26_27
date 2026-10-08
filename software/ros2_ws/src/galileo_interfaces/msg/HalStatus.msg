# Observable state shared by every HAL backend.
uint8 INITIALIZING=0
uint8 READY=1
uint8 BUSY=2
uint8 DEGRADED=3
uint8 ESTOPPED=4
uint8 FAULT=5

uint8 state
string backend
bool motion_active
bool emergency_stop_active
float32 odom_age
string detail
string session_id
string lease_id
bool motion_permitted
string[] inhibit_causes
# Ce que le HAL applique aux mouvements : un LoadState (UNKNOWN, EMPTY ou
# CARRYING), dont robot/load publie l'empreinte et les plafonds (ADR-047).
uint8 load
