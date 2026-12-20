"""Znana mapa przejścia (ramka world): wymiary z instrukcji i plan sygnalizacji."""

ROAD_HALF = 3.5                 # jezdnia: |y| < 3.5
CROSSWALK_HALF = 2.0            # pasy: |x| < 2
SIDEWALK_OUTER = 7.5
STOP_LINE = -5.0                # linia zatrzymania, współrzędna wzdłuż kierunku jazdy

# pas 0: y<0, jazda w +x; pas 1: y>0, jazda w -x
LANE_Y = (-1.75, 1.75)
LANE_DIR = (1, -1)

# Sygnalizator po północnej stronie, który obserwuje robot (środki lamp).
LAMP_RED = (-2.6, 3.767, 2.45)
LAMP_GREEN = (-2.6, 3.767, 2.15)
LAMP_RADIUS = 0.11

# Słupy sygnalizatorów: lidar je widzi, ale to nie piesi.
POLES = ((-2.6, 4.0), (2.6, -4.0), (-6.0, -4.1), (6.0, 4.1))

# Plan sygnalizacji liczony od zapalenia zielonego dla pieszych [s].
GREEN_TIME = 12.0               # zielone ciągłe
CARS_START = 12.0 + 4.0 + 2.0 + 1.5   # wtedy samochody dostają zielone
CARS_STOP = CARS_START + 25.0 + 3.0   # koniec zielonego i żółtego dla samochodów
