# Complete MAVLink BATTERY_STATUS (147) message.
# Preserves original field types, units, and unknown-value sentinels.
# https://mavlink.io/en/messages/common.html#BATTERY_STATUS

std_msgs/Header header

uint8 id                # Battery ID within the source component
uint8 battery_function  # MAV_BATTERY_FUNCTION
uint8 type              # MAV_BATTERY_TYPE

int16 temperature       # Centidegrees Celsius, INT16_MAX if unknown
uint16[10] voltages     # Cells 1-10 or pack voltage in mV, UINT16_MAX if unused
int16 current_battery   # Current in cA, -1 if unknown
int32 current_consumed  # Consumed charge in mAh, -1 if unknown
int32 energy_consumed   # Consumed energy in hJ, -1 if unknown
int8 battery_remaining  # Remaining energy in percent (0-100), -1 if unknown

# MAVLink 2 extension fields
int32 time_remaining    # Remaining time in seconds, 0 if unknown
uint8 charge_state      # MAV_BATTERY_CHARGE_STATE
uint16[4] voltages_ext  # Cells 11-14 in mV, 0 or UINT16_MAX if unused
uint8 mode              # MAV_BATTERY_MODE
uint32 fault_bitmask    # MAV_BATTERY_FAULT flags
