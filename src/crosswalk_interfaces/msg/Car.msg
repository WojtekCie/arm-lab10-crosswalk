# Samochód. Współrzędne wzdłuż kierunku jazdy jego pasa, 0 = środek przejścia.
uint32 id
uint8 lane          # 0: pas y<0, jazda w +x;  1: pas y>0, jazda w -x
float32 front       # [m] położenie przedniego zderzaka
float32 rear        # [m] najdalszy widziany punkt z tyłu
float32 speed       # [m/s]
float32 speed_std   # [m/s] niepewność prędkości
float32 accel       # [m/s^2]
uint16 hits         # liczba skanów, w których auto było widziane
