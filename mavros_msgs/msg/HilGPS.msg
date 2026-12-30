# HilControls.msg
#
# ROS representation of MAVLink HIL_GPS
# See mavlink message documentation here:
# https://mavlink.io/en/messages/common.html#HIL_GPS

std_msgs/Header header
uint8 fix_type
# Latitude and longitude are in degrees; altitude is in meters (ROS REP 103).
# The HIL plugin converts these values to MAVLink degE7 and millimeters.
geographic_msgs/GeoPoint geo
# eph/epv are HDOP/VDOP multiplied by 100.
uint16 eph
uint16 epv
# Ground speed and NED velocity components are in centimeters per second.
uint16 vel
int16 vn
int16 ve
int16 vd
# Course over ground is in centidegrees.
uint16 cog
uint8 satellites_visible
uint8 id
# Yaw is in centidegrees.
uint16 yaw
