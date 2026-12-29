# What the robot found at one checkpoint. Published once per checkpoint.
uint8 CLEAR=0
uint8 BLOCKED=1
uint8 DOOR_OPEN=2
uint8 DOOR_CLOSED=3
uint8 NOT_REACHED=4   # every drive to the checkpoint failed
uint8 NO_DATA=5       # reached, but no laser scan arrived

std_msgs/Header header
uint32 checkpoint_id
uint8 finding
uint8 attempts        # drives needed, counting the last one
float32 range_m       # mean range straight ahead, NaN when nothing was in range
DetectedObject[] objects
Climate[] climate     # empty without a reading taken at the checkpoint
bool too_warm
