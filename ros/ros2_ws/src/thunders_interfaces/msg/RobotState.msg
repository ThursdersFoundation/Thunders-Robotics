# High level robot state published by thunders_robot/robot_node at a fixed rate.
# Transitions BOOT -> IDLE -> {TELEOP, AUTONOMOUS} -> {SAFE_STOP, FAULT}
# are validated by thunders_robot/robot_state.py.
std_msgs/Header header

uint8 STATE_BOOT       = 0
uint8 STATE_IDLE       = 1
uint8 STATE_TELEOP     = 2
uint8 STATE_AUTONOMOUS = 3
uint8 STATE_SAFE_STOP  = 4
uint8 STATE_FAULT      = 5

uint8 state

# Low 16 bits of the firmware fault word (FAULT_* bitmask)
uint8 safety_flags

# Hardware emergency stop pressed (estop button / soft stop latched)
bool estop

# Main battery voltage [V] (3S LiPo: nominal 11.1 V)
float32 battery_voltage

uint32 sequence
