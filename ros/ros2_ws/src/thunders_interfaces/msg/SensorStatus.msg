# Aggregated sensor health report published by thunders_hardware/hardware_manager.
# Filled from firmware MSG_TLM_STATUS / MSG_TLM_POWER, CAN 0x220/0x230 telemetry
# and ROS-side sensor node heartbeats.
std_msgs/Header header

bool imu_ok
bool lidar_ok
bool camera_ok
bool gps_ok
bool ultrasonic_ok
bool battery_ok

# Power telemetry
float32 battery_voltage    # [V]
float32 battery_current    # [A]
float32 mcu_temperature    # [degC]

# Firmware fault bitmask (low 16 bits of the firmware 32-bit fault word)
uint16 fault_bits

uint32 sequence
