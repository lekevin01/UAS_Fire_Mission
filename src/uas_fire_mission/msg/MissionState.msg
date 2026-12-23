# Mission phase and pause status for monitoring, UI, and the hotspot bridge.
std_msgs/Header header
string phase            # waiting, preparing, offboard, arming, takeoff, hover,
                        # travel, hold_waypoint, paused, landing, done, failed,
                        # or disabled when fly:=false
bool flight_enabled
bool paused
bool finished
bool succeeded
float32 pause_remaining_s
uint32 waypoint_index   # 0-based current waypoint; 0 when not travelling
uint32 waypoint_count
string route
string detail           # last mission transition or failure message
