# Lab 10 – Delivery robot at a pedestrian crossing

![Demo](media/demo.gif)

A car drives through a red light at 45 km/h. The robot notices it while crossing, stops between the lanes and lets it pass. [Full video (mp4)](media/demo.mp4)

In the [`arm_crosswalk_sim`](https://github.com/kamilmlodzikowski/arm_crosswalk_sim) simulation (ROS 2 Jazzy, Gazebo
Harmonic) the robot crosses a street with traffic lights. It recognizes the light with its camera, tracks pedestrians and
cars with a lidar, and when someone runs a red light it stops between the lanes or retreats to the sidewalk.

**Report:** [`report/report.pdf`](report/report.pdf) · short version, 3 pages: [`report/report_short.pdf`](report/report_short.pdf) · [Polish versions](report/pl)

## Results

| Scenario | Successful | Hit by a car | Touched a pedestrian on the road | Contact with a pedestrian on the sidewalk | Red-light runners | Runs using the refuge | Retreats | Mean time [s] |
|---|---|---|---|---|---|---|---|---|
| `easy` | 20 / 20 | 0 | 0 | 0 | 0 | 5 | 0 | 46 |
| `default` | 51 / 52 | 0 | 0 | 1 | 24 | 7 | 1 | 51 |
| `hard` | 87 / 92 | 0 | 0 | 2 | 91 | 26 | 7 | 67 |
| `runner_test` | 52 / 52 | 0 | 0 | 0 | 53 | 13 | 3 | 35 |
| **total** | 210 / 216 | 0 | 0 | 3 | 168 | 51 | 11 | 53 |

No car hit the robot, although cars ran the red light 168 times. In the failed runs the robot exceeded the time limit
(most likely because in a crowd it took a covered lamp for a blinking one) or was touched by a pedestrian on the sidewalk.
For comparison, the "green, so go" version was hit in 11 of 30 `runner_test` runs.
The series and random seeds are described in [`results/README.md`](results/README.md).

![Collisions in three versions of the program](report/img/collisions.svg)

## Running it

Requirements: Docker and the `arm/lab10` image from the course
([LabARM/Lab10-Problem2](https://github.com/kamilmlodzikowski/LabARM/tree/main/Lab10-Problem2), script `arm_10_build.sh`).
An NVIDIA card is used if it works in Docker. Otherwise the scripts use the integrated one.

```bash
./docker/build.sh            # image arm/lab10-solution: lab10 + robot_localization, scikit-learn
./docker/colcon.sh           # build the packages and run the unit tests
./docker/demo.sh hard        # live demo: Gazebo + RViz + a crossing
./docker/evaluate.sh trial hard 10      # 10 runs without windows, output in results/
```

In an existing ROS 2 Jazzy environment with the simulator, copy `src/` to the workspace, build it and run:

```bash
ros2 launch crosswalk_sim sim.launch.py
ros2 launch crosswalk_solution solution.launch.py autostart:=true
```

The goal can also be sent by hand:

```bash
ros2 action send_goal /cross_street crosswalk_interfaces/action/CrossStreet "{target: {x: 0.0, y: 6.0}}" --feedback
```

## How it works

![Nodes and topics](report/img/architecture.svg)

| Node | Role |
|---|---|
| `ekf_node` (`robot_localization`) | robot pose from the wheels and the IMU |
| `traffic_light_node` | projects the lamps from the map into the image, checks the color in the crop, detects blinking and measures the age of green |
| `object_tracker_node` | tracks pedestrians and cars in the point cloud, reports how far each lane is visible |
| `crossing_server` | action server `/cross_street`: "go / refuge / retreat" decisions, pedestrian avoidance, `/cmd_vel` |
| `evaluator` | measurement only: reads `/debug/` and passes nothing to the robot |

No node of the solution reads `/debug/`. Only the evaluator, the video recorder and the RViz view (street map in the background) do.

The logic is separate from ROS (`light_logic.py`, `tracking.py`, `crossing_policy.py`, `pedestrian_avoidance.py`),
so the tests run without the simulator.

Modes for comparison: `mode:=full` (default), `mode:=look` (checks for cars only before entering), `mode:=naive` (green, so it goes).

## Structure

```
src/crosswalk_interfaces/   messages and the CrossStreet action
src/crosswalk_solution/     nodes, logic, launch file, tests
src/crosswalk_evaluation/   evaluator
docker/                     image and run scripts
tools/                      summaries, plots, recording and editing the video
results/                    record of every run (jsonl) and perception accuracy
report/                     report (HTML, PDF) and figures, Polish versions in pl/
```

## Credits

**Simulation:** Kamil Młodzikowski, author of [`arm_crosswalk_sim`](https://github.com/kamilmlodzikowski/arm_crosswalk_sim).
This project runs in that simulation: the street with its traffic lights, the car and pedestrian traffic, the scenarios, the
robot model with its sensors, and the referee that detects collisions and violations all come from it. That code is not in
this repository: the course Docker image downloads it from the author's repository.

**Course materials:** the project started as the Lab 10 assignment in a university course on autonomous mobile robots. The
assignment and the `arm/lab10` image that `docker/Dockerfile` builds on come from the
[LabARM](https://github.com/kamilmlodzikowski/LabARM/tree/main/Lab10-Problem2) materials by Kamil Młodzikowski.

**3D models:** the cars (OpenRobotics) and the walking person (Mingfei) come from [Gazebo Fuel](https://app.gazebosim.org/) and are downloaded by the simulation.

**Open-source packages:** [`robot_localization`](https://github.com/cra-ros-pkg/robot_localization) estimates the robot pose,
OpenCV processes the camera image, and scikit-learn (DBSCAN) and SciPy (Hungarian assignment) help track pedestrians and cars.

**Written for this project:** traffic light recognition, pedestrian and car tracking, crossing decisions and pedestrian
avoidance, the action server, the evaluator, the measurement and video scripts, and the report. The [MIT](LICENSE) license
covers this part only, not the work of the authors above.
