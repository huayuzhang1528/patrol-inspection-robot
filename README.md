# Patrol and Inspection Robot

[![Build and test](https://github.com/huayuzhang1528/patrol-inspection-robot/actions/workflows/build.yml/badge.svg)](https://github.com/huayuzhang1528/patrol-inspection-robot/actions/workflows/build.yml)

A two-wheeled robot patrols a building in Gazebo. At each checkpoint it uses its lidar to
tell whether a door is open or a room is blocked, places the objects it sees on the map, takes a
temperature and humidity reading and publishes a report.

Temperature and humidity come from a sensor board on the network. The board sets its clock by the
computer's, using NTP, and sends each reading together with the time of the measurement over UDP.
`climate_receiver` publishes it on the topic `climate`, and the mission uses only readings measured
after the robot arrived at the checkpoint. The same protocol code runs in a simulated board and in
firmware for an STM32F767ZI with FreeRTOS and lwIP.

Written in C++20 and C for ROS 2 Jazzy and Gazebo Harmonic.

![Path of the robot with a pallet in the hall, direct and Nav2](media/paths.png)

*A pallet that is not on the map stands in the hall. The direct controller stops in front of
it, turns back and checks only what it can still reach. Nav2 goes around it and visits all six
checkpoints.*

## How it works

```
              NavigateToPose action            cmd_vel
mission_node ----------------------> driver ------------> robot in Gazebo
     ^                                 ^                       |
     |        scan, logical_camera     |      scan, odom       |
     +---------------------------------+-----------------------+
     |
     |<-- climate -- climate_receiver <==== UDP: time and readings ====> sensor node
     |                                              (simulated_board or STM32)
     +--> inspection_report, CSV file
```

Two drivers serve the same `NavigateToPose` action, so the mission does not know which one runs:

| `navigation:=` | Driver | Unmapped obstacle |
|---|---|---|
| `direct` | `controller_node`: proportional control along a straight line, on wheel odometry | stops and reports it |
| `nav2` | AMCL on a map, NavFn planner, regulated pure pursuit | goes around it |

| Package | What it does |
|---|---|
| `patrol_inspection` | `mission_node`, `controller_node` and their tests |
| [`climate_sensor`](climate_sensor) | Sensor node: STM32 firmware, simulated board, time synchronization, receiver |
| `patrol_interfaces` | `InspectionReport`, `DetectedObject` and `Climate` messages |
| `patrol_sim` | Building, robot model, map, Nav2 parameters, launch file and scenario check |

**Mission.** `mission_node` is a small state machine: drive, inspect, report, next. It inspects
only with sensor data newer than the arrival. A checkpoint that cannot be reached goes to the
back of the queue and is given up after `max_attempts` drives. A pause cancels the drive, and a
late answer from a cancelled drive is ignored.

**Controller.** `controller_node` steers toward the goal at 20 Hz and slows down by the cosine
of the bearing error, then turns on the spot to the final heading. It ends a drive when it
arrives, is cancelled, gets a new goal, runs out of time or finds an obstacle within 0.35 m in
the direction of the goal.

**Inspection.** A door is open when the mean range in a 20 degree cone reaches past the doorway.
Objects come from Gazebo's logical camera, which reports true poses and also sees through walls.
The robot keeps an object only if the lidar has a free line to it, and moves its position to the
map frame with TF.

**Climate.** Gazebo has its own simulated time, while the sensor node keeps the time of day. On
arrival the mission notes the system time, and accepts only a reading that was measured after it.
The report holds temperature, humidity and the time of the measurement, and marks a place that is
warmer than `max_temperature_c`. The simulated board starts with its clock at 1970 and 40 ppm
fast, and synchronizes it over the network with the same code as the firmware. More in
[`climate_sensor`](climate_sensor).

## Results

`run_scenario.py` runs a patrol without a window and compares every finding, and the position of
every object to within 0.15 m, with the true state of the world. It also checks that the
temperature is within 1 °C of the building's at that place and was measured during the run.

Checkpoints reported correctly, out of 6:

| World | `direct` | `nav2` |
|---|---|---|
| `normal`: one door closed | 6 | 6 |
| `doors_changed`: another door closed | 6 | 6 |
| `hall_blocked`: a pallet in the hall | 2, the other four `not_reached` | 6 |

Two rows of the report file from `normal` with `nav2`:

| checkpoint | finding | objects | temperature | humidity | measured at |
|---|---|---|---|---|---|
| 5 | `door_open` | | 21.07 °C | 44.81 % | 2026-12-29T01:56:36.272Z |
| 6 | `clear` | `spill` at 1.58, 5.56 | 35.23 °C, too warm | 19.16 % | 2026-12-29T01:56:46.772Z |

In `doors_changed` one room is locked. The correct finding for the checkpoint inside it is
`not_reached`.

## Build and test

```bash
mkdir -p ~/patrol_ws/src && cd ~/patrol_ws/src
git clone https://github.com/huayuzhang1528/patrol-inspection-robot.git
cd ~/patrol_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
colcon test --packages-select patrol_inspection climate_sensor
colcon test-result --verbose
```

The tests need no simulator. They cover the scan and inspection rules, the controller in
closed loop with a simulated robot, the mission against a scripted navigation server, and the
sensor node with its receiver over real UDP sockets.

## Run

```bash
ros2 launch patrol_sim patrol.launch.py                          # Nav2
ros2 launch patrol_sim patrol.launch.py navigation:=direct
ros2 launch patrol_sim patrol.launch.py world:=hall_blocked      # or doors_changed
```

`headless:=true` runs without a window. `board:=stm32` takes the readings from an STM32
on the network. Pause and resume:

```bash
ros2 service call /set_patrol_active std_srvs/srv/SetBool "{data: false}"
ros2 service call /set_patrol_active std_srvs/srv/SetBool "{data: true}"
```

Check one scenario:

```bash
ros2 run patrol_sim run_scenario.py hall_blocked nav2
```

Checkpoints and gains are in `patrol_sim/config/patrol.yaml`. The building, the worlds and the
map are written together by `patrol_sim/scripts/generate_building.py`.

## License

MIT, see [LICENSE](LICENSE). The firmware contains third-party code under other licenses, listed in
[`climate_sensor/firmware/third_party`](climate_sensor/firmware/third_party/README.md).
