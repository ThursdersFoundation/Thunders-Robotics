# Unified drive command consumed by the thunders_hardware bridges
# (serial_bridge -> STM32 master over UART4 @ 921600 baud,
#  can_bridge -> Arduino Mega 2560 motor controller over CAN @ 500 kbit/s).
#
# Wire mapping (MODE_BODY_VELOCITY):
#   body_velocity[0] -> vx  [m/s]  -> int16 x1e-3 (firmware MSG_CMD_VELOCITY 0x10)
#   body_velocity[1] -> vy  [m/s]  -> int16 x1e-3
#   body_velocity[2] -> wz  [rad/s]-> int16 x1e-3
# Wheel order everywhere is FL, FR, RL, RR.
std_msgs/Header header

# Command mode selector
uint8 MODE_BODY_VELOCITY  = 0
uint8 MODE_WHEEL_VELOCITY = 1
uint8 MODE_DIRECT_PWM     = 2
uint8 mode

# MODE_BODY_VELOCITY: vx, vy [m/s], wz [rad/s] in the base_link frame
float32[3] body_velocity

# MODE_WHEEL_VELOCITY: wheel angular speed [rad/s], order FL, FR, RL, RR
float32[4] wheel_velocity

# MODE_DIRECT_PWM: normalized duty in [-1.0, 1.0], order FL, FR, RL, RR
float32[4] pwm

# Keep motor outputs enabled (false => firmware coasts / disables motors)
bool enable
