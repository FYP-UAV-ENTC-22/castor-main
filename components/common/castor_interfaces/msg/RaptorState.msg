# The RAPTOR figure-8 node's state (<ns>/system/raptor), 5 Hz. The payload's ESP32 reads it
# from every drone and sends state, reason and laps to the ground over LoRa, so the fixed-size
# fields come before the string and their order must not change.

uint8 OFF=0          # switch off; the node sends nothing to PX4
uint8 REFUSED=1      # switch on, but a check failed when it was switched on (see reason); latched until off
uint8 ENGAGING=2     # streaming the start point, asking PX4 for RAPTOR
uint8 FLYING=3       # RAPTOR in control, flying the 8
uint8 RETURNING=4    # switch off: slowing down to the centre of the 8
uint8 LEAVING=5      # at the centre: asking PX4 for Position (Hold if PX4 refuses)
uint8 ABORTED=6      # stopped without being switched off (see reason); nothing sent; latched until off

uint8 REASON_NONE=0
uint8 REASON_NO_CONTROL=1      # robot.yaml fc.control is false: the vehicle component forwards nothing
uint8 REASON_NO_FC=2           # no fresh vehicle state (PX4 link down)
uint8 REASON_NO_POSITION=3     # no fresh odometry
uint8 REASON_NOT_ARMED=4
uint8 REASON_LANDED=5
uint8 REASON_TOO_LOW=6         # below min_height above home
uint8 REASON_WRONG_MODE=7      # PX4 not in Position or Hold when switched on
uint8 REASON_FAILSAFE=8        # PX4 failsafe
uint8 REASON_NO_RAPTOR=9       # PX4 did not switch to RAPTOR in time
uint8 REASON_MODE_CHANGED=10   # PX4 left RAPTOR (RC switch, QGC, PX4 itself)
uint8 REASON_COMMAND_LOST=11   # no /team/raptor for command_timeout_s while flying: flew back, then Position
uint8 REASON_POSITION_REFUSED=12   # PX4 took neither Position nor Hold at the end

std_msgs/Header header
uint32 robot_id
uint8 state
uint8 reason
uint16 laps          # 8s completed since RAPTOR took over
string text          # the same in words, for logs and the app
