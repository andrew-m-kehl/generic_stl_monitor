# Online STL Monitoring in ROS 2

A modular ROS 2 architecture integrating the STLRom C++ engine to evaluate Signal Temporal Logic (STL) formulas in real time, with launch configurations for `turtlesim` and support for `nav_msgs::msg::Odometry`-based robots such as the iRobot Create 3.

## Contents

1. [Build Directions and Architecture](#1-build-directions-and-architecture)
2. [System Workflow](#2-system-workflow)
3. [Driver Files](#3-driver-files)
4. [Waypoint Files](#4-waypoint-files)
5. [Adapter Files](#5-adapter-files)
6. [Evaluation Files](#6-evaluation-files)
7. [Processing Files](#7-processing-files)
8. [Visualization Files](#8-visualization-files)
9. [Multi-Node Launch Files](#9-multi-node-launch-files)
10. [Create 3 iRobot Directions](#10-create-3-irobot-directions)

---

## 1. Build Directions and Architecture

<!-- DELETE ME
```bash
mkdir -p ~/ros2_ws/deps ~/ros2_ws/src
touch ~/ros2_ws/deps/COLCON_IGNORE

git clone [https://github.com/decyphir/STLRom](https://github.com/decyphir/STLRom) ~/ros2_ws/deps/STLRom
git clone [https://github.com/andrew-m-kehl/generic_stl_monitor](https://github.com/andrew-m-kehl/generic_stl_monitor) ~/ros2_ws/src/stl_monitor
``` -->


### Create the workspace
 In your ros2_ws, create a deps directory for STLRom and a src directory for stl_monitor.

```text
ros2_ws/
├── deps/
└── src/
```

### Clone the STLRom repository in the deps/ folder.
```bash
cd /ros2_ws/deps/
git clone https://github.com/decyphir/STLRom
```

### Clone the stl_monitor repository in the src/ folder
```bash
cd ..
cd /ros2_ws/src/
git clone https://github.com/andrew-m-kehl/stl_monitor
```


Expected workspace architecture:

```text
ros2_ws/
├── deps/
│   └── STLRom/
└── src/
    └── stl_monitor/
        ├── formulas/
        │   ├── 1t_formulas.yaml
        │   ├── 1t_formulas.stl
        │   ├── 2t_formulas.yaml
        │   ├── 2t_formulas.stl
        │   ├── 3t_formulas.yaml
        │   ├── 3t_formulas.stl
        │   ├── 5t_formulas.yaml
        │   ├── 5t_formulas.stl
        │   ├── robu_formulas.yaml
        │   └── robu_formulas.stl
        ├── launch/
        │   ├── 1_turtle.launch.py
        │   ├── 2_turtle_ho.launch.py
        │   ├── 2_turtle_ot.launch.py
        │   ├── 3_turtle.launch.py
        │   ├── 5_turtle.launch.py
        │   └── robudrive.launch.py
        ├── src/
        │   ├── odom_driver.cpp
        │   ├── robustness_driver.cpp
        │   ├── manual_driver.cpp
        │   ├── turtlesim_adapter.cpp
        │   ├── odom_adapter.cpp
        │   ├── generic_stl_monitor.cpp
        │   ├── event_listener.cpp
        │   └── safety_supervisor.cpp
        ├── stl_monitor/
        │   ├── __init__.py
        │   └── stl_plotter.py
        ├── test/
        ├── waypoints/
        │   ├── waypoints_Bsquare_CCW.yaml
        │   ├── waypoints_Bsquare_CW.yaml
        │   ├── waypoints_BSsquare_CCW.yaml
        │   ├── waypoints_Ssquare_CCW.yaml
        │   ├── waypoints_Ssquare_CW.yaml
        │   └── waypoints_track_CCW.yaml
        ├── .gitignore
        ├── CMakeLists.txt
        ├── package.xml
        └── README.md
```

### Build the STLRom Library

Compile `STLRom` before building the ROS 2 package:

```bash
cd /ros2_ws/deps/STLRom
cmake -B build
cmake --build build
```
If any errors occur or if files are missing, check the STLRom README.md for file dependencies.

### Build the ROS 2 Workspace

```bash
cd /ros2_ws
touch deps/COLCON_IGNORE
colcon build --symlink-install
source install/setup.bash
```

Confirm all executables registered cleanly:

```bash
ros2 pkg executables stl_monitor
```

Test a 2-Turtle sim launch file:
```bash
ros2 launch stl_monitor 2_turtle_ot.launch.py
```

## 2. System Workflow

```text
           +-----------+     +----------+     +-----------+
           |  Driver   |     |  Manual  |     |  Driver   |
  +------->| (turtle1) |<--->| Override |<--->| (turtle2) |<--------+
  |        |  (C++)    |     |  (C++)   |     |   (C++)   |         |
  |        +-----------+     +----------+     +-----------+         |
  |            |      ^                        ^      |             |
  |         cmd_vel   |                        |   cmd_vel          |
  |         (Twist)  pose                    pose  (Twist)          |
  ^            v      |                        |      v             ^
  |        +----------------+           +----------------+          |
  |        | turtlesim_node |           | turtlesim_node |          |
  |        |   (turtle1)    |           |   (turtle2)    |          |
  |        +----------------+           +----------------+          |
  |                 |                             |                 |
  |           /turtle1/pose                 /turtle2/pose           |
  |                 v                             v                 |
  |        +---------------+             +---------------+          |
  |        |    Adapter    |             |    Adapter    |          |
  |        |   (turtle1)   |             |   (turtle2)   |          |
  |        |     (C++)     |             |     (C++)     |          |
  |        +---------------+             +---------------+          |
  |                 |                             |                 |
  |       /turtle1/stl_input             /turtle2/stl_input         |
  |       (t, x1, y1, v1)                (t, x2, y2, v2)            |
  |        Float64MultiArray              Float64MultiArray         |
  |                 |                             |                 |
  |                 +--------------+--------------+                 |
  |                                |                                |
  |                                v                                |
  |                    +-----------------------+                    |
  |                    |  Generic STL Monitor  |                    |
  |                    |         (C++)         |                    |
  |                    +-----------------------+                    |
  |                                |                                |
  |                                v                                |
  |                         (t, sig1, sig2)                         |
  |                                |                                |
  ^                                v                                ^
  |                         +------------+                          |
  |                         | STLRom API |                          |
  |                         |   (C++)    |                          |
  |                         +------------+                          |
  |                                |                                |
  |                                v                                |
  |                          /stl_metrics                           |
  |                                |                                |
  |                                v                                |
  |   +-------------+     +----------------+                        |
  |   | STL Plotter |<----| Event Listener |                        |
  |   |   (Python)  |     |      (C++)     |                        |
  |   +-------------+     +----------------+                        |
  |                                |                                |
  ^                                v                                ^
  |                          /stl_verdicts                          |
  |                                |                                |
  |                                v                                |
  |                    +----------------------+                     |
  +---------<----------|   Safety Supervisor  |----------->---------+
/turtle1/speed_scale   | (C++, /turtleN/pose) |  /turtle2/speed_scale
/turtle1/avoid_offset  +----------------------+  /turtle2/avoid_offset
```

### Basic TurtleSim Commands

Spawn the first turtle:

```bash
ros2 run turtlesim turtlesim_node
```

Spawn an additional turtle:

```bash
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2.0, y: 2.0, theta: 0.0, name: 'turtle2'}"
```

Activate Teleop-Twist manual control:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/turtle2/cmd_vel
```

---

## 3. Driver Files

### `odom_driver.cpp`

Odometry Driver is a timed trajectory navigator that receives a list of X/Y waypoints and calculates linear velocities, angular velocities, and segment durations to move the `turtlesim` robot through each point. It supports manual override (saving circuit progress by elapsed velocity duration so autonomous driving resumes at the interrupted point), external speed scaling, and lateral pull-over avoidance.

**Parameters:** `waypoints_x`, `waypoints_y`, `speed_multiplier`

Launch for `turtle1`:

```bash
ros2 run stl_monitor odom_driver --ros-args \
  -p waypoints_x:="[2.0, 8.0, 8.0, 2.0]" \
  -p waypoints_y:="[2.0, 2.0, 8.0, 8.0]" \
  -p speed_multiplier:=1.5
```

Launch for additional turtles:

```bash
ros2 run stl_monitor odom_driver --ros-args \
  -r __node:=odom_driver_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -r /turtle1/speed_scale:=/turtle2/speed_scale \
  -r /turtle1/avoid_offset:=/turtle2/avoid_offset \
  -p waypoints_x:="[2.0, 2.0, 8.0, 8.0]" \
  -p waypoints_y:="[2.0, 8.0, 8.0, 2.0]" \
  -p speed_multiplier:=2.5
```

### `robustness_driver.cpp`

Robustness Driver is a driver that reacts to STL formulas published on /stl_metrics and steers using robustness results within a corridor defined by outer_bounds and inner_bounds.  

**Parameters:** `outer_formula_name`, `inner_formula_name`, `direction`, `threshold`, `turn_angle_deg`, `step_distance`, `forward_speed`, `turn_speed`

Launch for `turtle1`:
```bash
ros2 run stl_monitor robustness_driver --ros-args \
  -p outer_formula_name:=outer_bounds \
  -p inner_formula_name:=inner_bounds \
  -p direction:=CCW \
  -p threshold:=1.0 \
  -p turn_angle_deg:=35.0 \
  -p step_distance:=0.75 \
  -p forward_speed:=3.0 \
  -p turn_speed:=2.0
```

### `manual_driver.cpp`

Manual Driver is a standalone teleoperation node for controlling a robot using the `W`/`S`/`A`/`D` keys.

Launch for `turtle1`:

```bash
ros2 run stl_monitor manual_driver
```

Launch for `turtle2`:

```bash
ros2 run stl_monitor manual_driver --ros-args \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel
```

---

## 4. Waypoint Files

YAML files under `waypoints/` supply `waypoints_x`, `waypoints_y`, and `speed_multiplier` values for `odom_driver.cpp`.

---

## 5. Adapter Files

### `turtlesim_adapter.cpp`

Converts `turtlesim::msg::Pose` messages into timestamped `std_msgs::msg::Float64MultiArray` telemetry vectors (`[t, x, y, v]`).

Launch for `turtle1`:

```bash
ros2 run stl_monitor turtlesim_adapter --ros-args \
  -r __node:=turtlesim_adapter_turtle1 \
  -r /turtle1/pose:=/turtle1/pose \
  -r /stl_input:=/turtle1/stl_input
```

Launch for `turtle2`:

```bash
ros2 run stl_monitor turtlesim_adapter --ros-args \
  -r __node:=turtlesim_adapter_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /stl_input:=/turtle2/stl_input
```

### `odom_adapter.cpp`

Converts ROS 2 position and velocity messages from `nav_msgs::msg::Odometry` into `std_msgs::msg::Float64MultiArray`.

Launch for `robot1`:

```bash
ros2 run stl_monitor odom_adapter --ros-args -p odom_topic:=/robot1/odom
```

---

## 6. Evaluation Files

### `generic_stl_monitor.cpp`
Generic STL Monitor is a real-time Signal Temporal Logic (STL) runtime monitoring node wrapping the STLRom engine. It takes in time-stamped telemetry vectors, evaluates multiple STL formulas over sliding lookahead windows, logs benchmark latency statistics, and publishes continuous robustness bounds.

**Parameters:** `formula_file`, `formula_string`, `input_topics`, `metrics_topic`, `phi_names`, `phi_lookaheads`

#### Inline Formula Launch for One Turtle

```bash
ros2 run stl_monitor generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x, y, v\nis_moving := v[t] > 0.01\n' \
  -p input_topics.turtle1.topic:=/turtle1/stl_input \
  -p input_topics.turtle1.signal_names:="['x', 'y', 'v']" \
  -p metrics_topic:=/stl_metrics \
  -p phi_names:="['is_moving']" \
  -p phi_lookaheads:="[0.0]"
```

#### Inline Formula Launch for Two Turtles

```bash
ros2 run stl_monitor generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x1, y1, v1, x2, y2, v2\n1_is_moving := v1[t] > 0.01, 2_is_moving := v2[t] > 0.01, safe_1_2 := (x1[t] - x2[t]) * (x1[t] - x2[t]) + (y1[t] - y2[t]) * (y1[t] - y2[t]) > 2.25\n' \
  -p input_topics.turtle1.topic:=/turtle1/stl_input \
  -p input_topics.turtle1.signal_names:="['x1', 'y1', 'v1']" \
  -p input_topics.turtle2.topic:=/turtle2/stl_input \
  -p input_topics.turtle2.signal_names:="['x2', 'y2', 'v2']" \
  -p metrics_topic:=/stl_metrics \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']" \
  -p phi_lookaheads:="[0.0, 0.0, 0.0]"
```

#### Formula (`.stl`) and Parameter (`.yaml`) Files

STL formulas are stored in `.stl` files while topic mappings, signal names, `phi_names`, and lookahead windows are stored in `.yaml` files under `formulas/`:

```bash
ros2 run stl_monitor generic_stl_monitor --ros-args \
  --params-file "$(ros2 pkg prefix stl_monitor)/share/stl_monitor/formulas/1t_formulas.yaml" \
  -p formula_file:="$(ros2 pkg prefix stl_monitor)/share/stl_monitor/formulas/1t_formulas.stl"
```
## 7. Processor Files

### `event_listener.cpp`

The Event Listener receives numerical STLRom robustness results from the STL monitor and converts them into discrete satisfied or violated verdicts. It filters selected formulas from the monitor output and publishes their verdicts for downstream nodes.

**Parameters:** `metrics_topic`, `verdicts_topic`, `phi_names`

Launch for one turtle:

```bash
ros2 run stl_monitor event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['is_moving', 'in_zone', 'is_fast_enough']"
```

Launch for two turtles:

```bash
ros2 run stl_monitor event_listener --ros-args \
  -p metrics_topic:=/stl_metrics \
  -p verdicts_topic:=/stl_verdicts \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']"
```

### `safety_supervisor.cpp`

The Safety Supervisor receives STL verdicts and coordinates robot behavior when potential collisions or unsafe encounters are detected. It analyzes turtle positions and headings to decide which robot should yield, slow down, pause, or pull over, then publishes speed and avoidance commands with cooldown gating for safe recovery once conflicts clear.

**Parameters:** `verdicts_topic`, `phi_names`, `yield_scale`, `cooldown_sec`, `avoid_offset`, `pause_sec`, `pullover_sec`

```bash
ros2 run stl_monitor safety_supervisor --ros-args \
  -p phi_names:="['safe_1_2', 'safe_1_3', 'safe_2_3']" \
  -p yield_scale:=0.3 \
  -p cooldown_sec:=2.0 \
  -p avoid_offset:=1.0 \
  -p pause_sec:=1.5 \
  -p pullover_sec:=3.5
```

---

## 8. Visualization Files

### `stl_plotter.py`

STL Plotter is a real-time Matplotlib visualization node that dynamically creates and updates one subplot per monitored STL formula, plotting discrete satisfaction verdicts (or continuous robustness metrics) over time as messages arrive.

Launch with inline parameters:

```bash
ros2 run stl_monitor stl_plotter --ros-args \
  -p phi_names:="['1_is_moving', '2_is_moving', 'safe_1_2']" \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

Launch with parameters from an existing formula YAML file:

```bash
ros2 run stl_monitor stl_plotter --ros-args \
  --params-file "$(ros2 pkg prefix stl_monitor)/share/stl_monitor/formulas/1t_formulas.yaml" \
  -p metrics_topic:=/stl_verdicts \
  -r /stl_metrics:=/stl_verdicts
```

---

## 9. Multi-Node Launch Files

### 1 Turtle Launch

Tests single-agent end-to-end STL monitoring and manual override trajectory recovery from telemetry intake and multi-formula STLRom evaluation to discrete verdicts and live plotting.

```bash
ros2 launch stl_monitor 1_turtle.launch.py
```

Launches:

```text
turtlesim_node (turtle1)
odom_driver (Bsquare CCW)
manual_driver
turtlesim_adapter
generic_stl_monitor (1t_formulas: c0, c1, c2, c3, is_moving, in_zone, is_fast_enough, all_nodes)
event_listener
stl_plotter
```

Validates:

* **End-to-End Telemetry-to-Plot Pipeline:** Confirms `/turtle1/pose` updates flow cleanly through `turtlesim_adapter` (`[t, x, y, v]`), `generic_stl_monitor` (`/stl_metrics`), `event_listener` (`/stl_verdicts`), and `stl_plotter`.
* **Multi-Formula Evaluation:** Evaluates multiple formulas simultaneously over their configured lookahead windows.
* **Controlled Fault Injection:** Allows `manual_driver` to take over to intentionally violate monitored formulas.
* **Trajectory Recovery:** Verifies recovery back to saved circuit progress once manual override is released.
* **Monitor Latency and Warmup Behavior:** Validates lookahead warmup gating and measures single-source STLRom evaluation latency (mean, P95, P99) at full pose update rate before scaling to multi-turtle vectors.

### 2 Turtle Overtaking Launch

Tests two-turtle overtaking scenario verifying same-direction catch-up detection, trailing-turtle throttling, and cooldown clearing.

```bash
ros2 launch stl_monitor 2_turtle_ot.launch.py
```

Launches:

```text
turtlesim_node (turtle1)
spawn (turtle2)
odom_driver (turtle1 Bsquare CCW)
odom_driver (turtle2 Bsquare CW)
turtlesim_adapter (turtle1, turtle2)
generic_stl_monitor (2t_formulas)
event_listener ('phi_names': ['safe_1_2'])
safety_supervisor ('phi_names': ['safe_1_2'])
```

### 2 Turtle Head-On Launch

Tests two-turtle head-on collision scenario, verifying opposite-direction turtles detect impending head-on collisions, take on pause or pull-over roles via `safety_supervisor`, and recover onto their trajectories.

```bash
ros2 launch stl_monitor 2_turtle_ho.launch.py
```

Launches:

```text
turtlesim_node (turtle1)
spawn (turtle2)
odom_driver (turtle1 Bsquare CCW)
odom_driver (turtle2 Bsquare CW)
turtlesim_adapter (turtle1, turtle2)
generic_stl_monitor (2t_formulas)
event_listener ('phi_names': ['safe_1_2'])
safety_supervisor ('phi_names': ['safe_1_2'])
```

Validates:

* **Multi-Source Telemetry Synchronization:** Confirms `generic_stl_monitor` gates startup until both `turtlesim_adapter` streams publish, merges `[monitor_t, x1, y1, v1, x2, y2, v2]` in alphabetical order, and evaluates `safe_1_2` in STLRom.
* **Asymmetric Head-On Role Assignment:** Verifies that when `turtle1` (CCW) and `turtle2` (CW) meet nose-to-nose (`heading_dot < -0.85`), `safety_supervisor` assigns `turtle1` (`min(1, 2)`) to pause (`speed_scale = 0.0` for `pause_sec`) while `turtle2` (`max(1, 2)`) pulls over (`avoid_offset` for `pullover_sec`).
* **Wall-Clamped Pull-Over and Left Fallback:** Exercises `build_sidestep_path()` across all four sides of the square, verifying right-hand sidesteps along the arena edges and automatic left-hand fallback whenever `[1.0, 10.0]` wall clamping truncates the maneuver.
* **Encounter Latching, Corner Promotion, and Re-Arm Gating:** Validates that `pair_yielder_` prevents role oscillation mid-maneuver, upgrades corner-entry throttles one-way into head-on pull-overs once headings align, and blocks re-triggering until `turtle2` returns to `current_offset == 0.0`.
* **Closed-Loop Recovery and Timing Margin:** Confirms `turtle1` clears the lane before `pullover_sec` expires and `turtle2` executes `build_recovery_path()` back onto the CW square without drifting out of sync.



### 3 Turtle Launch

Tests simultaneous multi-pair STL monitoring and collision avoidance, combining head-on encounters with overtaking aft/side approaches.

```bash
ros2 launch stl_monitor 3_turtle.launch.py
```

Launches:

```text
turtlesim_node (turtle1)
spawn (turtle2, turtle3)
odom_driver (turtle1 Bsquare CCW, Spd 1.5)
odom_driver (turtle2 Bsquare CCW, Spd 1.0)
odom_driver (turtle3 Bsquare CW, Spd 1.5)
turtlesim_adapter (turtle1, turtle2, turtle3)
generic_stl_monitor (3t_formulas)
event_listener ('phi_names': ['safe_1_2', 'safe_1_3', 'safe_2_3'])
safety_supervisor ('phi_names': ['safe_1_2', 'safe_1_3', 'safe_2_3'])
```

Validates:

* **3-Source Telemetry Synchronization and Multi-Pair Evaluation:** Verifies `generic_stl_monitor` gates startup until all three adapters publish, builds `[t, x1, y1, v1, x2, y2, v2, x3, y3, v3]`, and evaluates all three pairwise safety formulas simultaneously.
* **Overtaking and Aim-Based Throttling (`safe_1_2`):** `turtle1` (1.5) repeatedly overtakes `turtle2` (1.0) traveling CCW on the same square; verifies `pick_yielding_turtle(1, 2)` selects the trailing turtle (`aim_1 > aim_2`), throttles `turtle1` to `yield_scale`, and refreshes `cooldown_sec` while `safe_1_2` remains violated.
* **Equal-Speed Head-On Avoidance (`safe_1_3`):** When `turtle1` (CCW, 1.5) and `turtle3` (CW, 1.5) meet nose-to-nose, `turtle1` (`min(1, 3)`) pauses while `turtle3` (`max(1, 3)`) executes a wall-clamped pull-over and recovers.
* **Asymmetric-Speed Head-On Avoidance (`safe_2_3`):** Verifies the same pause/pull-over split when `turtle2` (CCW, 1.0) meets `turtle3` (CW, 1.5), confirming `turtle2` clears the lane within `pullover_sec` despite slower cruise speed.
* **Corner-Entry Promotion and Side Approaches:** Exercises perpendicular corner intersections (`|aim_i - aim_j| <= 0.2` deadband fallback to `max(i, j)`) and one-way promotion from corner throttling to head-on pull-over once headings align (`heading_dot < -0.85`).
* **Compound 3-Turtle Interactions and Offset Guarding:** Tests chained encounters—such as `turtle2` pausing head-on for `turtle3` while `turtle1` closes behind `turtle2`—and `current_offset == 0.0` gating preventing `turtle3` from being double-commanded while already parked off-track.

### 5 Turtle Launch

Tests high-density 5-agent STL monitoring and multi-zone collision avoidance across two concentric counter-rotating square loops intersected by a high-speed hourglass track.

```bash
ros2 launch stl_monitor 5_turtle.launch.py
```

Launches:

```text
turtlesim_node (turtle1)
spawn (turtle2, turtle3, turtle4, turtle5)
odom_driver (turtle1 Bsquare CCW, Spd 1.0)
odom_driver (turtle2 Bsquare CW, Spd 0.75)
odom_driver (turtle3 Ssquare CW, Spd 1.0)
odom_driver (turtle4 Ssquare CCW, Spd 0.75)
odom_driver (turtle5 track CCW, Spd 1.25)
turtlesim_adapter (turtle1 ... turtle5)
generic_stl_monitor (5t_formulas)
event_listener ('phi_names': ['safe_1_2' ... 'safe_4_5'])
safety_supervisor ('phi_names': ['safe_1_2' ... 'safe_4_5'], 'yield_scale': 0.01, 'cooldown_sec': 2.0)
```

Validates:

* **5-Source Synchronization and 10-Pair STL Scaling:** Verifies `generic_stl_monitor` waits through staggered spawns until all five adapters publish, assembles `[t, x1, y1, v1, ..., x5, y5, v5]`, and evaluates all 10 pairwise safety formulas (`safe_1_2` through `safe_4_5`) within real-time latency.
* **Dual Concentric Head-On Loops (`safe_1_2` and `safe_3_4`):** Tests simultaneous independent head-on pause/pull-over resolution on the outer 8×8 loop (`turtle1` CCW at 1.0 vs. `turtle2` CW at 0.75) and the inner 4×4 loop (`turtle3` CW at 1.0 vs. `turtle4` CCW at 0.75), separated by a 2.0-unit radial buffer.
* **45° Cross-Track Oblique Intersections (`safe_1_5`..`safe_4_5`):** Because `turtle5` (1.25) cuts diagonally across all four corners through `(5.5, 5.5)`, opposing crossings meet at 45° (`heading_dot ≈ -0.71 > -0.85`), exercising aim-based near-stop throttling (`yield_scale: 0.01`) rather than head-on pull-overs.
* **Wall-Clamped Left-Hand Pull-Over Fallback:** Exercises `build_sidestep_path()` along `turtle5`'s bottom (`y = 1.0`, eastbound) and top (`y = 10.0`, westbound) straights, where outward right-hand sidesteps clamp at `[1.0, 10.0]` and force inward left-hand pull-overs.
* **Multi-Turtle Contention and Highest-ID Arbitration:** Verifies `turtle5` (`max(i, 5)`) consistently takes the pull-over role in head-on encounters while `current_offset == 0.0` gating prevents double-commanding while parked off-track.

**Geometric Behavior to Watch:** `turtle5`'s horizontal legs run along `y = 1.0` and `y = 10.0`, only 0.5 units outside `Bsquare`'s `y = 1.5` and `y = 9.5` edges (`turtle1` and `turtle2`). If the `5t_formulas.stl` safety threshold exceeds 0.5 units (such as 1.0 or 1.5), `safe_1_5` and `safe_2_5` will trigger when turtles pass on adjacent horizontal lanes.

### Robustness Driver Launch

Tests autonomous navigation along a square corridor using robustness scores generated by inner and outer boundary STL formulas evaluated by the `generic_stl_monitor`. Turtle1 uses these robustness scores to navigate within the corridor boundaries, while Turtle2 visually traces the inner and outer boundaries using predefined odom_driver waypoints.

```bash
ros2 launch stl_monitor robudrive.launch.py
```
Launches:

```text
turtlesim_node (turtle1)
spawn (turtle2)
robustness_driver (turtle1)
odom_driver (turtle2 BSsquare CCW)
turtlesim_adapter (turtle1, turtle2)
generic_stl_monitor (2t_formulas)
```

---

## 9. Create 3 iRobot Directions

### Manual Driver

```bash
ros2 run stl_monitor manual_driver --ros-args \
  -r /turtle1/cmd_vel:=/robot1/cmd_vel
```