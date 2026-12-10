std_msgs/Header header

uint32 sensors_present
uint32 sensors_enabled
uint32 sensors_health
uint16 load
uint16 voltage_battery
int16 current_battery
int8 battery_remaining
uint16 drop_rate_comm
uint16 errors_comm
uint16 errors_count1
uint16 errors_count2
uint16 errors_count3
uint16 errors_count4

# Extended sensor bit-fields (MAV_SYS_STATUS_SENSOR_EXTENDED), valid only when
# sensors_present has MAV_SYS_STATUS_EXTENSION_USED (0x80000000) set.
uint32 sensors_present_extended
uint32 sensors_enabled_extended
uint32 sensors_health_extended
