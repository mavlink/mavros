# Mission execution state reported by the FCU.
# MAVLink message: MISSION_CURRENT
# https://mavlink.io/en/messages/common.html#MISSION_CURRENT
#
# FCUs that do not send the MISSION_CURRENT extension fields report
# STATE_UNKNOWN, MODE_UNKNOWN, total 0 and mission_id 0.
#
# Latched, and only updated when MISSION_CURRENT arrives: after a link loss
# or an FCU reboot the last message stays, so check header.stamp for its age.

std_msgs/Header header

# MISSION_STATE
uint8 STATE_UNKNOWN = 0       # mission state reporting is not supported
uint8 STATE_NO_MISSION = 1    # no mission on the vehicle
uint8 STATE_NOT_STARTED = 2   # mission uploaded but not started yet
uint8 STATE_ACTIVE = 3        # mission is active, executes items when in auto mode
uint8 STATE_PAUSED = 4        # mission is paused when in auto mode
uint8 STATE_COMPLETE = 5      # mission has executed all items

# MISSION_CURRENT.mission_mode
uint8 MODE_UNKNOWN = 0
uint8 MODE_MISSION = 1        # in a mode that can execute mission items
uint8 MODE_SUSPENDED = 2      # mission execution is suspended

uint16 current_seq            # sequence of the current mission item
uint16 total                  # mission items on the vehicle; 0: not supported,
                              # 65535: no mission on the vehicle
uint8 state                   # STATE_*
uint8 mode                    # MODE_*
uint32 mission_id             # id of the on-vehicle mission plan, 0 if not supported
