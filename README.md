# Patrol and Inspection Robot

A two-wheeled robot patrols a building in Gazebo. At each checkpoint it uses its lidar to
tell whether a door is open or a room is blocked, places the objects it sees on the map and
publishes a report. Written in C++20 for ROS 2 Jazzy and Gazebo Harmonic.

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
| `patrol_interfaces` | `InspectionReport` and `DetectedObject` messages |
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

## Results

`run_scenario.py` runs a patrol without a window and compares every finding, and the position of
every object to within 0.15 m, with the true state of the world.

Checkpoints reported correctly, out of 6:

| World | `direct` | `nav2` |
|---|---|---|
| `normal`: one door closed | 6 | 6 |
| `doors_changed`: another door closed | 6 | 6 |
| `hall_blocked`: a pallet in the hall | 2, the other four `not_reached` | 6 |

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
colcon test --packages-select patrol_inspection
colcon test-result --verbose
```

The 26 tests need no simulator. They cover the scan and inspection rules, the controller in
closed loop with a simulated robot, and the mission against a scripted navigation server.

## Run

```bash
ros2 launch patrol_sim patrol.launch.py                          # Nav2
ros2 launch patrol_sim patrol.launch.py navigation:=direct
ros2 launch patrol_sim patrol.launch.py world:=hall_blocked      # or doors_changed
```

`headless:=true` runs without a window. Pause and resume:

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

## Limits

- The logical camera stands in for an object detector. A real robot needs a trained one.
- The direct driver has no localization, so its error grows with the distance driven.
- Tested in simulation only.

## License

MIT, see [LICENSE](LICENSE).
