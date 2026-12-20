# A car. Coordinates along the driving direction of its lane, 0 = middle of the crossing.
uint32 id
uint8 lane          # 0: lane y<0, driving in +x;  1: lane y>0, driving in -x
float32 front       # [m] position of the front bumper
float32 rear        # [m] rearmost visible point
float32 speed       # [m/s]
float32 speed_std   # [m/s] speed uncertainty
float32 accel       # [m/s^2]
uint16 hits         # number of scans in which the car was seen
