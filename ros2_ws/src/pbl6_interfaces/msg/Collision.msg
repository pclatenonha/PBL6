# Collision reported by the J2 momentum observer (STM32 event EV,COLL,r_mNm,cact).
uint8 ACTION_REPORT=0   # CACT 0: only report
uint8 ACTION_STOP=1     # CACT 1: J2_OK pulled low, Mega stops the whole arm
uint8 ACTION_SOFT=2     # CACT 2: compliant mode (gravity + friction compensation only)

std_msgs/Header header
string joint_name       # "joint_2" (observer only covers J2 for now)
float64 residual        # observer output r, estimated external torque [N·m]
uint8 action            # what the firmware did, one of ACTION_*
