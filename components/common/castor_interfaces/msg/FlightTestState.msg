# The flight-test node's state (<ns>/system/test), 10 Hz. TEMPORARY: feat/flight-tests only, removed when the
# system layer replaces it. Teammates read the whole message (the team slot 0 drone's plan drives everyone);
# the payload's ESP32 reads only the fixed-size fields at the start and sends them to the app over LoRa, so their
# order must not change.

uint8 IDLE=0
uint8 REFUSED=1      # a check failed at the start (see reason); latched until the next start
uint8 READY=2        # checks passed, waiting for the team
uint8 ARMING=3       # streaming the ground position, Offboard, arm; the climb starts at the team's start time
uint8 CLIMB=4
uint8 HOVER=5        # test 1: holding at 3 m
uint8 YAW=6          # test 2: turning to drone 1's heading at 4 m
uint8 FORM=7         # test 2: moving to the triangle slots at 4 m
uint8 LEVEL=8        # test 2: down to 3 m in formation
uint8 FORMED=9       # test 2: in formation, waiting for a move
uint8 MOVE=10        # test 2: the formation moving
uint8 HELD=11        # holding where the reference is (hold button or a safety check, see reason)
uint8 DESCEND=12     # slow descent to 0.3 m
uint8 LANDING=13     # PX4 Land, then disarm
uint8 DONE=14
uint8 ABORTED=15     # stopped (see reason): PX4 Hold in the air, disarm on the ground; nothing more is sent

std_msgs/Header header
uint32 robot_id
uint8 state
uint8 reason             # castor_supervisor/flight_test.hpp Reason
uint8 test               # 0 none, 1, 2
uint8 seq_done           # sequence number of the last app command this drone took
uint16 datum_id          # the datum its map frame uses (0 none, 0xFFFF the launch argument's)
int16 z_error_cm         # height minus the reference height
uint32 team_index
uint8 mode               # 0 Offboard, 1 RAPTOR once in the air
bool map_ok              # x, y, z are in the map frame (else in its own frame)
bool armed
bool settled             # at the end of the current phase
uint16 applied           # the plan sequence number this drone is flying
float64 x
float64 y
float64 z
float64 yaw
float64 height           # above its own take-off point
# The plan: what the team slot 0 drone tells the team to fly next (the others' are ignored).
uint16 plan_seq
uint8 plan_phase
uint8 plan_test
uint8 plan_mode
float64 plan_t0          # [s] ROS time the phase starts
float64 plan_duration    # [s]
float64 plan_level       # test 2: the formation's height in the map frame
float64 plan_psi         # test 2: drone 1's heading, "forward" [rad ENU]
float64 plan_ax          # test 2: drone 1's slot (the front vertex) at the end of the phase, map frame
float64 plan_ay
float64 plan_hold_s      # test 1: hover time
string text
