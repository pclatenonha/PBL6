# Arduino Mega 'M' line (50 Hz). Positions in FIRMWARE frame [rad]
# (open loop: these are pulse counts, not measured angles).
std_msgs/Header header

uint32 mcu_ms
uint8 state            # see STATE_*
uint8 flags            # see FLAG_*
float64 q1
float64 q3
float64 q5
float64 q6
uint8 lim              # bit0 J1, bit1 J3, bit2 J5, bit3 J6, bit4 J2
uint8 homed            # bit0..3 = J1, J3, J5, J6
uint16 qlen
int32 seg_id
uint8 cpu_percent

uint8 STATE_IDLE=0
uint8 STATE_HOMING=1
uint8 STATE_JOG=2
uint8 STATE_RUN=3
uint8 STATE_STOPPING=4
uint8 STATE_FAULT=5
uint8 STATE_SETTLE=6

uint8 FLAG_LIMIT=1
uint8 FLAG_J2_FAULT=2
uint8 FLAG_QFULL=4
uint8 FLAG_SOFTLIM=8
uint8 FLAG_FOLLOW=16
