# Estado consolidado do UAV, publicado pelo agente (porte de iod_msgs/UavState).
string STATE_IDLE=idle
string STATE_SCANNING=scanning
string STATE_COMPLETED=completed
string STATE_ERROR=error

std_msgs/Header header
string uav_id
string backend               # simulated | mavros
string operational_state     # um dos STATE_* acima
bool armed
string mode
int32 current_waypoint
int32 total_waypoints
int32 captures
float32 battery_pct          # 0.0 a 1.0
geometry_msgs/Point position # frame map, metros
