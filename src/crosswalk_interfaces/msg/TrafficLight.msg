# Stan sygnalizatora dla pieszych rozpoznany z obrazu kamery.
uint8 UNKNOWN=0     # sygnalizator zasłonięty albo poza kadrem
uint8 RED=1
uint8 GREEN=2       # zielone ciągłe
uint8 BLINKING=3    # zielone migające: nie wolno już wchodzić

std_msgs/Header header
uint8 state
# Ile sekund temu zapaliło się zielone: przedział [age_min, age_max].
# Początek leży między ostatnią klatką z czerwonym a pierwszą z zielonym.
# -1 = początku nie widziano i wiek jest nieznany.
float32 age_min
float32 age_max
