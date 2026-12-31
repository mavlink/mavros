# Supplemental battery telemetry alongside sensor_msgs/BatteryState.

# [[[cog:
# import mavros_cog
# mavros_cog.idl_decl_enum('MAV_BATTERY_FUNCTION', 'FUNCTION_')
# mavros_cog.idl_decl_enum('MAV_BATTERY_CHARGE_STATE', 'CHARGE_STATE_')
# mavros_cog.idl_decl_enum('MAV_BATTERY_MODE', 'MODE_')
# mavros_cog.idl_decl_enum('MAV_BATTERY_FAULT', 'FAULT_', 32)
# ]]]
# MAV_BATTERY_FUNCTION
uint8 FUNCTION_UNKNOWN = 0               # Battery function is unknown
uint8 FUNCTION_ALL = 1                   # Battery supports all flight systems
uint8 FUNCTION_PROPULSION = 2            # Battery for the propulsion system
uint8 FUNCTION_AVIONICS = 3              # Avionics battery
uint8 FUNCTION_PAYLOAD = 4               # Payload battery
# MAV_BATTERY_CHARGE_STATE
uint8 CHARGE_STATE_UNDEFINED = 0         # Low battery state is not provided
uint8 CHARGE_STATE_OK = 1                # Battery is not in low state. Normal operation.
uint8 CHARGE_STATE_LOW = 2               # Battery state is low, warn and monitor close.
uint8 CHARGE_STATE_CRITICAL = 3          # Battery state is critical, return or abort immediately.
uint8 CHARGE_STATE_EMERGENCY = 4         # Battery state is too low for ordinary abort sequence. Perform fastest possible emergency stop to prevent damage.
uint8 CHARGE_STATE_FAILED = 5            # Battery failed, damage unavoidable. Possible causes (faults) are listed in MAV_BATTERY_FAULT.
uint8 CHARGE_STATE_UNHEALTHY = 6         # Battery is diagnosed to be defective or an error occurred, usage is discouraged / prohibited. Possible causes (faults) are listed in MAV_BATTERY_FAULT.
uint8 CHARGE_STATE_CHARGING = 7          # Battery is charging.
# MAV_BATTERY_MODE
uint8 MODE_UNKNOWN = 0                   # Battery mode not supported/unknown battery mode/normal operation.
uint8 MODE_AUTO_DISCHARGING = 1          # Battery is auto discharging (towards storage level).
uint8 MODE_HOT_SWAP = 2                  # Battery in hot-swap mode (current limited to prevent spikes that might damage sensitive electrical circuits).
# MAV_BATTERY_FAULT
uint32 FAULT_DEEP_DISCHARGE = 1          # Battery has deep discharged.
uint32 FAULT_SPIKES = 2                  # Voltage spikes.
uint32 FAULT_CELL_FAIL = 4               # One or more cells have failed. Battery should also report MAV_BATTERY_CHARGE_STATE_FAILE (and should not be used).
uint32 FAULT_OVER_CURRENT = 8            # Over-current fault.
uint32 FAULT_OVER_TEMPERATURE = 16       # Over-temperature fault.
uint32 FAULT_UNDER_TEMPERATURE = 32      # Under-temperature fault.
uint32 FAULT_INCOMPATIBLE_VOLTAGE = 64   # Vehicle voltage is not compatible with this battery (batteries on same power rail should have similar voltage).
uint32 FAULT_INCOMPATIBLE_FIRMWARE = 128 # Battery firmware is not compatible with current autopilot firmware.
uint32 FAULT_INCOMPATIBLE_CELLS_CONFIGURATION = 256 # Battery is not compatible due to cell configuration (e.g. 5s1p when vehicle requires 6s).
# [[[end]]] (sum: S7CGhmXLsU)

std_msgs/Header header

uint8 id                # Battery ID within the source component
uint8 battery_function  # MAV_BATTERY_FUNCTION
uint8 charge_state      # MAV_BATTERY_CHARGE_STATE
uint8 mode              # MAV_BATTERY_MODE
uint32 fault_bitmask    # MAV_BATTERY_FAULT flags

# The reference point depends on the source. MAVLink BATTERY_STATUS does not specify it.
# In BATTERY_STATUS_V2, charge is counted since power-on or, if
# MAV_BATTERY_STATUS_FLAGS_CAPACITY_RELATIVE_TO_FULL is set, since the battery was full.
float64 charge_consumed # Charge used in Ah, NaN if unknown
float64 energy_consumed # Energy used in J, NaN if unknown
float64 time_remaining  # Estimated remaining time in s, NaN if unknown
