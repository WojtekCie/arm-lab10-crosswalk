# Uczestnicy ruchu widziani lidarem, w ramce world.
std_msgs/Header header
Car[] cars
Pedestrian[] pedestrians
# Do jakiej odległości od robota (wzdłuż pasa, pod prąd) widać każdy z pasów. [m]
# Za tym miejscem może jechać auto, którego lidar nie widzi (np. zasłonięte przez pieszych).
float32[2] visible_range
