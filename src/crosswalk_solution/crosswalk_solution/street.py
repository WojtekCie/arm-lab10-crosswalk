"""Known map of the crossing (world frame): dimensions from the assignment and the signal plan."""

ROAD_HALF = 3.5                 # road: |y| < 3.5
CROSSWALK_HALF = 2.0            # zebra crossing: |x| < 2
SIDEWALK_OUTER = 7.5
STOP_LINE = -5.0                # stop line, coordinate along the driving direction

# lane 0: y<0, driving in +x; lane 1: y>0, driving in -x
LANE_Y = (-1.75, 1.75)
LANE_DIR = (1, -1)

# Signal on the north side that the robot watches (lamp centers).
LAMP_RED = (-2.6, 3.767, 2.45)
LAMP_GREEN = (-2.6, 3.767, 2.15)
LAMP_RADIUS = 0.11

# Signal poles: the lidar sees them, but they are not pedestrians.
POLES = ((-2.6, 4.0), (2.6, -4.0), (-6.0, -4.1), (6.0, 4.1))

# Signal plan, counted from the start of the pedestrian green [s].
GREEN_TIME = 12.0               # steady green
CARS_START = 12.0 + 4.0 + 2.0 + 1.5   # cars get green here
CARS_STOP = CARS_START + 25.0 + 3.0   # end of green and amber for cars
