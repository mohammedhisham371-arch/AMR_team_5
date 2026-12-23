# LaneInfo.msg  -  the "form" the lane detector fills in for every picture.
#
# Signs (same as everywhere in ROS: x forward, y LEFT):
#   lateral_error > 0 : the lane centre is to my LEFT  -> I should move left
#   heading_error > 0 : the lane points more LEFT than me -> I should turn left

std_msgs/Header header    # time of the camera picture + frame name

bool valid                # true = "you can trust these numbers"
string source             # "both", "left only", "right only" or "none"
string reason             # if not valid: WHY (e.g. "heading too big")

float32 lateral_error     # metres
float32 heading_error     # radians
float32 lane_width        # metres (measured, only when both tapes are seen; else 0)
