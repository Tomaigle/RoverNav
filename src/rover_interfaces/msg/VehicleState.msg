std_msgs/Header header

uint8 OK = 0
uint8 NO_FC = 1
uint8 NOT_ARMED = 2
uint8 NOT_GUIDED = 3
uint8 NO_ODOM = 4
uint8 blocker
string blocker_name

string mode
bool armed
bool cmd_active
bool cmd_limited
float32 cmd_speed
float32 cmd_yaw_rate
float32 speed
float32 yaw_rate
float32 battery_voltage
float32 odom_age

# TODO: add gps fix status estop blocker or other hardware things
