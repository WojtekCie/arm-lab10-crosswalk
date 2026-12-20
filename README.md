# Lab 10 – Robot kurierski na przejściu dla pieszych

![Demo](media/demo.gif)

Auto jedzie 45 km/h na czerwonym. Robot zauważył je w trakcie przejazdu, zatrzymał się między pasami i puścił je przodem. [Pełny film (mp4)](media/demo.mp4)

Robot w symulacji [`arm_crosswalk_sim`](https://github.com/kamilmlodzikowski/arm_crosswalk_sim) (ROS 2 Jazzy, Gazebo
Harmonic) przechodzi przez ulicę z sygnalizacją. Sam rozpoznaje światła z kamery, śledzi pieszych i auta lidarem,
a gdy ktoś jedzie na czerwonym, zatrzymuje się między pasami albo wycofuje na chodnik.

**Raport:** [`raport/raport.pdf`](raport/raport.pdf)

## Wyniki

| Scenariusz | Udane | Potrącony przez auto | Dotknął pieszego na jezdni | Kontakt z pieszym na chodniku | Auta na czerwonym | Przejazdy z azylem | Wycofania | Średni czas [s] |
|---|---|---|---|---|---|---|---|---|
| `easy` | 20 / 20 | 0 | 0 | 0 | 0 | 5 | 0 | 46 |
| `default` | 51 / 52 | 0 | 0 | 1 | 24 | 7 | 1 | 51 |
| `hard` | 87 / 92 | 0 | 0 | 2 | 91 | 26 | 7 | 67 |
| `runner_test` | 52 / 52 | 0 | 0 | 0 | 53 | 13 | 3 | 35 |
| **razem** | 210 / 216 | 0 | 0 | 3 | 168 | 51 | 11 | 53 |

Żadne auto nie potrąciło robota, choć 168 razy ktoś przejechał na czerwonym. W nieudanych przejazdach robot nie zmieścił się w limicie czasu
(najpewniej dlatego, że w tłumie brał zasłoniętą lampę za migającą) albo na chodniku dotknął go pieszy. Dla porównania wersja „zielone, więc jedź” została potrącona w 11 z 30 przejazdów `runner_test`.
Serie i ziarna losowe opisuje [`wyniki/README.md`](wyniki/README.md).

![Kolizje w trzech wersjach programu](raport/img/kolizje.svg)

## Uruchomienie

Wymagania: Docker i obraz `arm/lab10` z laboratorium
([LabARM/Lab10-Problem2](https://github.com/kamilmlodzikowski/LabARM/tree/main/Lab10-Problem2), skrypt `arm_10_build.sh`).
Karta NVIDIA jest używana, jeśli działa w Dockerze. W przeciwnym razie skrypty biorą kartę zintegrowaną.

```bash
./docker/build.sh            # obraz arm/lab10-solution: lab10 + robot_localization, scikit-learn
./docker/colcon.sh           # budowanie pakietów i testy jednostkowe
./docker/demo.sh hard        # pokaz na żywo: Gazebo + RViz + przejazd
./docker/evaluate.sh proba hard 10      # 10 przejazdów bez okien, wyniki w wyniki/
```

W istniejącym środowisku ROS 2 Jazzy z symulatorem wystarczy skopiować `src/` do workspace'u, zbudować i uruchomić:

```bash
ros2 launch crosswalk_sim sim.launch.py
ros2 launch crosswalk_solution solution.launch.py autostart:=true
```

Cel można też wysłać ręcznie:

```bash
ros2 action send_goal /cross_street crosswalk_interfaces/action/CrossStreet "{target: {x: 0.0, y: 6.0}}" --feedback
```

## Jak to działa

![Node'y i topici](raport/img/architektura.svg)

| Node | Rola |
|---|---|
| `ekf_node` (`robot_localization`) | poza robota z kół i IMU |
| `traffic_light_node` | rzutuje lampy z mapy na obraz, sprawdza kolor w wycinku, wykrywa miganie i liczy wiek zielonego |
| `object_tracker_node` | śledzi pieszych i auta w chmurze punktów, podaje zasięg widoczności pasów |
| `crossing_server` | serwer akcji `/cross_street`: decyzje „jedź / azyl / wycofaj się”, omijanie pieszych, `/cmd_vel` |
| `evaluator` | tylko pomiar: jedyny czyta `/debug/` i nie przekazuje niczego robotowi |

Logika jest oddzielona od ROS-a (`light_logic.py`, `tracking.py`, `crossing_policy.py`, `pedestrian_avoidance.py`),
więc testy działają bez symulatora.

Tryby do porównań: `mode:=full` (domyślny), `mode:=look` (sprawdza auta tylko przed wjazdem), `mode:=naive` (zielone, więc jedzie).

## Struktura

```
src/crosswalk_interfaces/   wiadomości i akcja CrossStreet
src/crosswalk_solution/     node'y, logika, launch, testy
src/crosswalk_evaluation/   ewaluator
docker/                     obraz i skrypty uruchomieniowe
tools/                      podsumowania, wykresy, nagrywanie i montaż filmu
wyniki/                     zapis każdego przejazdu (jsonl) i dokładność percepcji
raport/                     raport (HTML, PDF) i rysunki
```

## Autorzy i podziękowania

**Symulacja:** Kamil Młodzikowski, autor [`arm_crosswalk_sim`](https://github.com/kamilmlodzikowski/arm_crosswalk_sim).
Projekt działa w tej symulacji. Pochodzą z niej: ulica z sygnalizacją, ruch aut i pieszych, scenariusze, model robota
z czujnikami oraz sędzia, który wykrywa kolizje i naruszenia. Tego kodu nie ma w repozytorium: obraz Dockera
z laboratorium pobiera go z repozytorium autora.

**Materiały z zajęć:** projekt powstał jako zadanie Lab 10 z przedmiotu o autonomicznych robotach mobilnych. Treść
zadania i obraz `arm/lab10`, na którym opiera się `docker/Dockerfile`, pochodzą z materiałów
[LabARM](https://github.com/kamilmlodzikowski/LabARM/tree/main/Lab10-Problem2) Kamila Młodzikowskiego.

**Modele 3D:** auta (OpenRobotics) i idący pieszy (Mingfei) z [Gazebo Fuel](https://app.gazebosim.org/), pobierane przez symulację.

**Otwarte pakiety:** [`robot_localization`](https://github.com/cra-ros-pkg/robot_localization) wyznacza pozę robota,
OpenCV przetwarza obraz z kamery, a scikit-learn (DBSCAN) i SciPy (przypisanie węgierskie) pomagają śledzić pieszych i auta.

**Powstało w tym projekcie:** rozpoznawanie świateł, śledzenie pieszych i aut, decyzje na przejściu i omijanie pieszych,
serwer akcji, ewaluator, skrypty do pomiarów i filmu oraz raport. Licencja [MIT](LICENSE) obejmuje tylko tę część,
a nie prace wymienionych wyżej autorów.
