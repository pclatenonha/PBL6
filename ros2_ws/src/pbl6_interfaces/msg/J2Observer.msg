# J2 joint layer telemetry from STM32 'J' line (100 Hz).
# All values in FIRMWARE frame (not URDF frame), SI units.
std_msgs/Header header

uint32 mcu_ms          # STM32 timestamp [ms]
uint8 state            # see STATE_* below
uint16 flags           # see FLAG_* below

float64 q              # measured position [rad]
float64 q_des          # desired position [rad]   (field 'qd' in firmware; GUESS: desired)
float64 dq             # velocity [rad/s]          (field 'dq' in firmware; GUESS: velocity)
float64 iq             # [A]
float64 id             # [A]
float64 iq_cmd         # iq* [A]
float64 tau_m          # motor torque estimate at joint [N*m]
float64 g              # gravity model [N*m]
float64 r              # momentum observer residual ~ tau_ext [N*m]
float64 tau_f          # friction model [N*m]
int32 seg_id
uint16 qlen
uint16 isr_us
float64 q3_cmd         # J3 command used for g [rad]

uint8 STATE_OFF=0
uint8 STATE_HOLD=1
uint8 STATE_ARMED=2
uint8 STATE_TRAJ=3
uint8 STATE_JOG=4
uint8 STATE_TORQUE=5
uint8 STATE_CALENC=6
uint8 STATE_STOP=7

uint16 FLAG_COLL=1
uint16 FLAG_FOLLOW=2
uint16 FLAG_SOFTLIM=4
uint16 FLAG_ENC=8
uint16 FLAG_QFULL=16
uint16 FLAG_CALFAIL=32
uint16 FLAG_HW=64
uint16 FLAG_ABORTED=128
uint16 FLAG_NOCAL=256
uint16 FLAG_NOHOME=512
