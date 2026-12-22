# Motor telemetry assembled by the thunders_hardware bridges from
# firmware telemetry (MSG_TLM_ODOM / MSG_TLM_ENCODERS / MSG_TLM_POWER)
# and from the Arduino motor_controller CAN telemetry (0x200/0x210/0x211).
std_msgs/Header header

bool enabled                # motor outputs enabled
bool safe_stop              # firmware SAFE_STOP state latched

# Measured wheel angular speed [rad/s], order FL, FR, RL, RR
float32[4] wheel_velocity

# Applied PWM duty [-1.0, 1.0], order FL, FR, RL, RR
float32[4] pwm

# Motor current [A], order FL, FR, RL, RR
float32[4] current

# Cumulative encoder ticks (11 PPR x 30:1 gearbox x 4 quadrature = 1320 CPR)
int32[4] encoder_ticks

# Firmware fault bitmask (FAULT_TASK_TIMEOUT=0x01 ... FAULT_WATCHDOG=0x0800)
uint16 fault_bits

# Firmware telemetry sequence counter
uint32 sequence
