# Autonomous Warehouse Navigation | ROS 2 Jazzy, Nav2 & Gazebo Harmonic

**ROS 2 Jazzy · Nav2 · Gazebo Harmonic**  
Portfolio project by [Muhammad Ahmed](https://github.com/muhammadahmedajaz)

[**Watch full walkthrough (10×)**](docs/media/warehouse-navigation-demo.mp4) · [**Screenshots**](docs/visual-tour.md) · [**Code and project files**](#project-files) · [**Test results**](#what-happened-in-the-tests) · [**Setup**](#run-the-simulation)

A differential-drive robot navigates a simulated warehouse, delivers two loads to separate stations, and returns home. The project covers robot modeling, localization, navigation, mission sequencing, and repeatable testing.

[![Gazebo warehouse with the delivery robot at its loading station](docs/media/01-warehouse-overview.jpg)](docs/visual-tour.md)

| Post-fix missions completed | Mean return-position error | Nav2 recoveries in those runs |
| :--- | :--- | :--- |
| **3 / 3** | **5.13 cm** | **0** |

## Watch the demo

[![Play the full Gazebo and RViz simulation walkthrough at 10×](docs/media/warehouse-demo-poster.jpg)](docs/media/warehouse-navigation-demo.mp4)

[**Watch or download the MP4**](docs/media/warehouse-navigation-demo.mp4). The full 7:24 recording plays at 10× in about 44 seconds, with no simulation sequences cut. The public version is muted and masks private desktop details. The closing figures come from separate validation logs.

## See the robot and navigation

| Gazebo: robot at the loading station | RViz: LiDAR and navigation |
| :--- | :--- |
| [![Gazebo loading station](docs/media/02-loading-station.jpg)](docs/media/02-loading-station.jpg) | [![RViz LiDAR returns and navigation view](docs/media/06-lidar-and-navigation.jpg)](docs/media/06-lidar-and-navigation.jpg) |

[**Open the full eight-image walkthrough →**](docs/visual-tour.md)

## Project files

| File | What to look for |
| :--- | :--- |
| [Mission controller · Python](warehouse_sim/scripts/mission_controller.py) | Sequences Nav2 goals, verifies cargo transfers in Gazebo, and records the outcome of each run. |
| [Nav2 parameters · YAML](warehouse_sim/config/nav2_params.yaml) | AMCL localization, costmaps, controllers and collision monitoring. |
| [Startup script · Bash](warehouse_sim/start_project.sh) | Brings up Gazebo, the ROS bridge, robot state publisher and navigation. |
| [Robot model · SDF](warehouse_sim/models/warehouse_robot_cep.sdf) | Differential-drive base with simulated LiDAR and IMU. |
| [Warehouse world · SDF](src/my_robot_description/worlds/warehouse_showcase.sdf) | The simulated warehouse and loading environment. |
| [Saved map](warehouse_sim/maps/warehouse_navigation.yaml) | Map resolution, origin, and Occupancy Grid image reference. |
| [Trial data · CSV and JSON](warehouse_sim/results/10_validation) | All five runs, including two development failures and three successful post-fix runs. |

## What happened in the tests

| Trial | Outcome | Return error | Nav2 recoveries |
| --- | --- | ---: | ---: |
| 01 | Stopped when stationarity could not be confirmed | — | 0 recorded |
| 02 | Stopped when a cargo pose could not be read | — | 0 recorded |
| 03 | Both deliveries and return completed | 6.62 cm | 0 |
| 04 | Both deliveries and return completed | 3.82 cm | 0 |
| 05 | Both deliveries and return completed | 4.96 cm | 0 |

Three consecutive successful runs after the two development failures; **5.13 cm mean return error**, measured against the home target in the Gazebo world frame. This is three successes across five logged development attempts, not a field-test reliability claim. The station transfers cargo using simulation services. The robot does not physically pick up boxes, and the results do not establish real-world navigation accuracy.

## Run the simulation

Use Ubuntu with ROS 2 Jazzy, Gazebo Harmonic, ROS–Gazebo bridge, Nav2/Navigation2, robot_state_publisher, RViz2, and PyYAML. Use a separate ROS domain/session from any live robot. From the repository root:

```bash
bash warehouse_sim/start_project.sh
```

Keep the console open. In a second terminal, wait until Nav2 is active and the robot is stationary at the loading station:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=81
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
python3 warehouse_sim/scripts/mission_controller.py portfolio_run_01
```

Use a different run name each time. Start from a clean simulation session before rerunning the mission. For a live visual, open RViz from startup or start the Gazebo GUI with `gz sim -g` from the same environment.

**Snapshot verification:** Python and Bash syntax, SDF/URDF XML, YAML parsing, map-file presence, and CSV/JSON consistency were checked. The launch and controller paths were made relative to the checkout; a fresh ROS/Gazebo run of this trimmed snapshot was not performed. Archived validation runs cover the original simulation environment.

The three adapted Nav2 launch files retain their original copyright and Apache-2.0 headers; see [the license text](licenses/Apache-2.0.txt).
