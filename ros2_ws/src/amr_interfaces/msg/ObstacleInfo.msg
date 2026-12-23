# ObstacleInfo.msg  -  the "form" the obstacle detector fills in (20 times per second).
#
# Distances are in metres, measured from each ultrasonic sensor.
# inf (infinity) = "nothing seen within 4 m".

std_msgs/Header header

float32 front_distance     # front sensor  (looks forward)
float32 left_distance      # left sensor   (looks to the left)
float32 right_distance     # right sensor  (looks to the right)

bool front_detected        # true = something CLOSER than front_threshold, seen several times in a row
bool left_detected         # true = something closer than side_threshold on the left
bool right_detected        # true = something closer than side_threshold on the right
