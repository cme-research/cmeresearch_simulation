# CME Research Simulation Package

Simulation environments for CME Research autonomous mobile robots.
Uses **Webots** with ROS 2 Jazzy.

## Contents

| Directory | Description |
|---|---|
| `worlds/cmexamini/` | CMEXA Mini in an 8 x 6 m room (generic launch) |
| `worlds/cmexaiii/webots/` | Webots world file for CMEXAIII |
| `config/cmexaiii/` | ros2\_control controller configuration (CMEXAIII launch files) |
| `resource/` | Webots part of the robot description (`<robot>/webots.xml`), CMEXAIII driver URDF |
| `cmeresearch_simulation/` | Python: robot table, Webots plugins (ground truth, LaserScan) |
| `launch/` | `webots.launch.py`, `nav.launch.py` (generic), CMEXAIII launch files |
| `maps/` | Pre-built occupancy grid maps (house, laboriii) |
| `scripts/` | Utility scripts (`joint_states_to_wheel_feedback.py`) |
| `test/` | Unit tests, `full_mapping_navigation.sh` with its helpers in `test/sim/` |

---

## Webots simulation on the bringup stack (`webots.launch.py`)

A robot-generic launch that simulates only the hardware and runs everything
else from `cmeresearch_bringup`, so the simulation tests the same launch files
and configs as the robot. Supported robots: `cmexamini` (CMEXA III and CMEXA
follow; their older launch files below are unchanged).

```bash
# Webots + ros2_control + twist_mux + mqtt_bridge + map_pose_node
ros2 launch cmeresearch_simulation webots.launch.py robot:=cmexamini
# the same with the bringup nav stack
ros2 launch cmeresearch_simulation webots.launch.py robot:=cmexamini nav:=mapping maps_dir:=/tmp/maps
# the nav stack alone (start, stop and restart it while Webots keeps running)
ros2 launch cmeresearch_simulation nav.launch.py robot:=cmexamini mode:=mapping maps_dir:=/tmp/maps
ros2 launch cmeresearch_simulation nav.launch.py robot:=cmexamini mode:=localization \
  maps_dir:=/tmp/maps map_name:=hall
```

| Argument (`webots.launch.py`) | Default | Description |
|---|---|---|
| `robot` | `cmexamini` | robot to simulate |
| `nav` | `none` | `none`, `mapping` or `localization`: include `nav.launch.py` |
| `maps_dir`, `map_name` | `/maps`, empty | where map_manager saves/loads maps; map for localization |
| `gui` | `true` | Webots window; `false` runs headless (`--no-rendering`, set `WEBOTS_OFFSCREEN=1` without a display) |
| `mode` | `realtime` | Webots run mode |
| `port` | `1234` | Webots port, to run two simulations side by side (also use another `ROS_DOMAIN_ID`) |
| `mqtt` | `true` | start mqtt_bridge with bringup's `mqtt_bridge_params.yaml` (needs a broker on localhost:1883) |
| `wheel_separation` | empty | test only: override `wheel_separation` of the bringup drive controller (see below) |

**What comes from where**

| Part | Source |
|---|---|
| Webots world, ground truth, LaserScan plugin | this repo: `worlds/<robot>/`, `resource/<robot>/webots.xml`, `cmeresearch_simulation/` |
| URDF | `cmeresearch_description` `urdf/<robot>/robot.urdf.xacro`; the launch swaps the ros2_control `<hardware>` for `webots_ros2_control::Ros2ControlSystem` and adds the `<webots>` block |
| Drive controller | `cmeresearch_bringup` `config/<robot>/<robot>_base_diff_controllers.yaml`, spawned like `<robot>_hardware.launch.py` |
| twist_mux, mqtt_bridge | `cmeresearch_bringup` `config/<robot>/twist_mux_*.yaml`, `mqtt_bridge_params.yaml` |
| `/robot_pose` | `cmeresearch_robot_state` `map_pose_node` (map_manager needs it for "save & navigate") |
| Nav2, slam_toolbox, map_manager, rosbridge | `cmeresearch_bringup` `launch/<robot>_nav_<mode>.launch.py`, with `use_sim_time` |
| Wheel feedback | `scripts/joint_states_to_wheel_feedback.py` on `/cmexa_base/<wheel>/feedback` for the driven wheels |

Nothing of bringup is copied here; the launch reads it from the installed
`cmeresearch_bringup` share directory.

**CMEXA Mini model** (`worlds/cmexamini/cmexamini.wbt`, ENU like ROS): the
geometry of `urdf/cmexamini/` (wheel radius 0.035 m, track 0.150 m, wheelbase
0.130 m, LD19 `base_laser` at (0.05, 0, 0.12)), motors on `front_right` and
`rear_left` only (the other two have a motor with `maxTorque 0`, so
ros2_control can command all four joints as with `cmexa_base`, but they roll
freely). The wheels slide sideways easily (asymmetric friction), otherwise the
diagonal drive cannot turn on the spot. 8 x 6 m room with boxes and wall
stubs, the room of `cmexa_install` `tools/sim/fake_robot.py`; the robot starts
at the origin facing +x.

**Topics added by the simulation**

| Topic | Type | Description |
|---|---|---|
| `/truth` | `geometry_msgs/PoseStamped` | true pose relative to the start pose (= map origin of a map recorded from there), 20 Hz, sim time |
| `/scan` | `sensor_msgs/LaserScan` | 360 rays, 10 Hz, counter-clockwise, frame `base_laser` |

The LaserScan comes from our plugin, not from webots_ros2_driver: the driver
(2025.0.0) publishes a 360 degree scan from +pi to -pi with a negative
`angle_increment` of 2pi/(N-1); slam_toolbox reads it mirrored and never
corrects the odometry, and the step does not match Webots' rays (2pi/N).

## Mapping and navigation test (`test/full_mapping_navigation.sh`)

```bash
source install/setup.bash      # workspace with this repo and its dependencies
src/cmeresearch_simulation/test/full_mapping_navigation.sh cmexamini
```

Runs headless and in real time, takes about 4 to 5 minutes:

1. `webots.launch.py nav:=none`, then `nav.launch.py mode:=mapping`
2. drives a loop through the room (`test/sim/drive.py`, steering by `/truth`,
   commands through twist_mux like the joystick)
3. pose error `map -> base_link` vs `/truth`
4. saves the map with map_manager (`/map_manager/command`, `"navigate": true`)
5. stops the nav stack completely (Webots keeps running, the robot stays where it is)
6. `nav.launch.py mode:=localization map_name:=...`: map_manager hands the
   kept position to slam_toolbox (`/initialpose`); pose error again
7. three Nav2 `NavigateToPose` goals across the room: status and pose error

It exits 1 if a step fails, a pose error is 0.10 m or more (`MAX_ERROR`) or a
goal does not succeed. Output (summary, launch logs, the saved map) goes to a
new folder under `$TMPDIR` (or `OUT=...`). Environment: `ROS_DOMAIN_ID`
(default 77), `WEBOTS_PORT`, `GUI=1`, `MQTT=1`, `WHEEL_SEPARATION`.

Webots needs its IPC folder in `/tmp`: do not point `TMPDIR` elsewhere for the run.

**Results** (Webots R2025a, ROS 2 Jazzy, bringup/description `jazzy_dev` of 2026-12-17):

| Step | bringup as it is | `WHEEL_SEPARATION=0.150` (URDF track) |
|---|---|---|
| pose error after mapping (loop of about 14 m) | 5.52 m, yaw 158 deg: FAIL | 0.041 m, yaw 3.3 deg |
| map save (`"navigate": true`) | ok | ok |
| pose error after restarting in localization | 5.49 m: FAIL | 0.008 m, yaw 0.1 deg |
| goal (3.3, 0.9): status / pose error | 6 (aborted) / 5.28 m | 4 / 0.030 m (robot 0.017 m from the goal) |
| goal (5.0, -0.8): status / pose error | 6 / 5.41 m | 4 / 0.056 m (0.052 m from the goal) |
| goal (-1.0, 1.0): status / pose error | 6 / 5.62 m | 4 / 0.050 m (0.041 m from the goal) |
| run time | 236 s | 228 s |

The run with `WHEEL_SEPARATION=0.150` passed three times in a row with
errors within 1 cm of these. After the last goal the heading is off by about
14 degrees: Nav2 turns the robot on the spot at the goal, and slam_toolbox only
corrects the heading once the robot moves again (see below).

**Why the bringup configuration fails in the simulation.**
`config/cmexamini/cmexamini_base_diff_controllers.yaml` has
`wheel_separation: 0.105`, but the URDF track is 0.150 m
(`urdf/cmexamini/robot_properties.urdf.xacro`). With `open_loop: true` the
odometry integrates the commanded twist, and the controller turns the wheels
for a 0.105 m axle: the robot turns about 1.5 times less than the odometry
says. slam_toolbox only adds a scan after the robot has moved about 0.3 m, so
a turn on the spot is never corrected while it happens; after a 90 degree
turn the heading is off by 30 degrees or more, outside the scan matcher's
search window, and the map breaks. With `WHEEL_SEPARATION=0.150` (the URDF
track) the same run passes. Which value is right for the real robot has to be
measured on it (turn on the spot by a known angle and compare with
`/cmexa_base_diff_controller/odom`).

**CI**: not a CI job. A run takes 4 to 5 minutes plus the Webots image, needs
real-time simulation and fails with the bringup configuration as it is (see
above); run it locally before changing bringup launch files or configs.

---

## Webots Simulation – CMEXAIII

The CMEXAIII is a 4-wheeled mecanum-drive (omnidirectional) robot.
The Webots simulation uses **webots\_ros2\_control** to expose the four wheel
joints via **ros2\_control**, driven by **mecanum\_drive\_controller**.
Both LiDAR sensors publish on the same topics as the real hardware, so the
full navigation and SLAM stack works without modification.

### Prerequisites

**1. Webots R2025a**

```bash
# Download the .deb from https://cyberbotics.com or install via apt:
sudo apt install webots
```

Verify the installed version:

```bash
webots --version   # must report R2025a
```

**2. ROS 2 Jazzy workspace** with the following packages checked out under `src/`:

| Package | Repository |
|---|---|
| `cmeresearch_simulation` | this repo |
| `cmeresearch_description` | cme-research/cmeresearch\_description |
| `cmeresearch_msgs` | cme-research/cmeresearch\_msgs |

**3. webots\_ros2 ROS packages**

```bash
sudo apt install ros-jazzy-webots-ros2-driver \
                 ros-jazzy-webots-ros2-control
```

**4. ros2\_controllers** (provides `mecanum_drive_controller`)

```bash
sudo apt install ros-jazzy-ros2-controllers
```

**5. Build the workspace**

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select cmeresearch_msgs cmeresearch_description cmeresearch_simulation
source install/setup.bash
```

---

### Running the simulation

```bash
ros2 launch cmeresearch_simulation cmexaiii_webots.launch.py
```

**Launch arguments**

| Argument | Default | Description |
|---|---|---|
| `gui` | `true` | Open the Webots 3D window |
| `use_sim_time` | `true` | Use Webots simulation clock |
| `rviz` | `false` | Launch RViz2 alongside Webots |

Example – headless (no GUI, useful for CI or remote machines):

```bash
ros2 launch cmeresearch_simulation cmexaiii_webots.launch.py gui:=false
```

Example – with RViz:

```bash
ros2 launch cmeresearch_simulation cmexaiii_webots.launch.py rviz:=true
```

> **X11 / display note:** Webots requires a display even in headless mode
> unless you use a virtual framebuffer.  On a remote machine run:
> ```bash
> export DISPLAY=:0   # or use Xvfb
> ```

---

### What the launch file starts

```
WebotsLauncher  ──────────────────────────────  opens indoor_office.wbt
Ros2Supervisor  ──────────────────────────────  Webots ↔ ROS 2 time bridge
robot_state_publisher  ───────────────────────  full URDF from cmeresearch_description
WebotsController (cmexaiii)  ─────────────────  webots_ros2_driver + controller_manager
  └─ webots_ros2_control::Ros2Control  ──────── reads wheel RotationalMotors/PositionSensors
  └─ controller_manager  ────────────────────── spawned after 4 s delay
       ├─ joint_state_broadcaster
       └─ base_mecanum_controller  ───────────── mecanum_drive_controller
```

---

### Key ROS 2 topics

| Topic | Type | Description |
|---|---|---|
| `/base_mecanum_controller/reference` | `geometry_msgs/TwistStamped` | Velocity command input (Jazzy uses TwistStamped) |
| `/base_mecanum_controller/odometry` | `nav_msgs/Odometry` | Odometry from wheel encoders |
| `/scan_front_left` | `sensor_msgs/LaserScan` | Front-left LiDAR (360°, 8 m range) |
| `/scan_rear_right` | `sensor_msgs/LaserScan` | Rear-right LiDAR (360°, 8 m range) |
| `/joint_states` | `sensor_msgs/JointState` | All wheel joint states |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Transform tree (odom → base\_link) |

---

### Full simulation stack (`cmexaiii_webots_full.launch.py`)

Adds SLAM, navigation, and the robot state machine on top of the base simulation:

```bash
ros2 launch cmeresearch_simulation cmexaiii_webots_full.launch.py
```

**Start sequence and timing**

```
t = 0 s   Webots + robot_state_publisher + ros2_control (base sim)
t = 6 s   dual_laser_merger  /scan_front_left + /scan_rear_right → /scan_combined
t = 6 s   twist_mux          /cmd_vel + /teleop/cmd_vel + /mqtt/cmd_vel
                             → /base_mecanum_controller/reference  (TwistStamped)
t = 6 s   mqtt_bridge_node   MQTT cmeresearch/cmexa-001/mqtt/cmd_vel ↔ /mqtt/cmd_vel
t = 6 s   state machine      sm_robot, nav_status, system_stats
t = 12 s  SLAM Toolbox        online async mapping on /scan_combined
t = 12 s  Nav2 bringup        planner + controller + recovery behaviours
```

**Additional topics (full stack)**

| Topic | Type | Description |
|---|---|---|
| `/scan_combined` | `sensor_msgs/LaserScan` | Merged 360° scan from both LiDARs |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Nav2 velocity output (twist_mux input, priority 10) |
| `/teleop/cmd_vel` | `geometry_msgs/TwistStamped` | Manual teleop input (twist_mux input, priority 100) |
| `/mqtt/cmd_vel` | `geometry_msgs/TwistStamped` | MQTT-driven velocity (twist_mux input, priority 80) |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM live map |
| `/robot_state` | `cmeresearch_msgs/RobotState` | State machine output |
| `/nav_status` | `std_msgs/String` | Navigation goal status |
| `/system_stats` | `std_msgs/String` | CPU / memory / temperature (JSON) |

---

### Driving the simulated robot from the web dashboard (MQTT)

The full-stack launch starts an `mqtt_bridge_node` so the
[`cmeresearch_amr_webcontrol`](https://github.com/cme-research/cmeresearch_amr_webcontrol)
Django dashboard can drive the simulated robot through the same chain it uses
for real hardware:

```
Browser → Django amr_control → Mosquitto broker → mqtt_bridge_node
        → /mqtt/cmd_vel (TwistStamped)
        → twist_mux  (priority 80)
        → /base_mecanum_controller/reference
        → MecanumDriveController → wheel motors
```

**Prerequisites**

1. **Mosquitto broker** running on the same host:
   ```bash
   sudo apt install -y mosquitto mosquitto-clients
   sudo systemctl enable --now mosquitto
   ```
2. The webapp's `app_config.json` `topics.movement` must match the bridge's
   private path. Defaults are already aligned:
   - bridge `private_path`: `cmeresearch/cmexa-001`
   - webapp topic: `cmeresearch/cmexa-001/mqtt/cmd_vel`

**Test the chain without the webapp**

```bash
# Start the full sim in one terminal
ros2 launch cmeresearch_simulation cmexaiii_webots_full.launch.py

# In another terminal, send a forward velocity via MQTT
mosquitto_pub -h localhost -t 'cmeresearch/cmexa-001/mqtt/cmd_vel' \
  -m '{"header":{"frame_id":"base_link","stamp":{"sec":0,"nanosec":0}},
       "twist":{"linear":{"x":0.2,"y":0.0,"z":0.0},
                "angular":{"x":0.0,"y":0.0,"z":0.0}}}'
```

The robot should start moving in Webots. Inspect the live ROS topic to confirm
the bridge translated the MQTT payload:

```bash
ros2 topic echo /mqtt/cmd_vel
```

**Use the actual webapp**

```bash
cd ~/git/ros2_ws/src/cmeresearch_amr_webcontrol
pip install -r requirements.txt
python manage.py migrate
python manage.py runserver 0.0.0.0:8000
```

Open <http://localhost:8000>, click a movement button, and the simulated
robot moves.

---

### Sending commands manually

In ROS 2 Jazzy the `mecanum_drive_controller` uses **`TwistStamped`** on the
`/reference` topic by default:

```bash
# Move forward at 0.3 m/s
ros2 topic pub --once /base_mecanum_controller/reference \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: ''}, twist: {linear: {x: 0.3}}}"

# Rotate in place
ros2 topic pub --once /base_mecanum_controller/reference \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: ''}, twist: {angular: {z: 0.5}}}"

# Stop
ros2 topic pub --once /base_mecanum_controller/reference \
  geometry_msgs/msg/TwistStamped "{}"
```

---

### World – indoor\_office.wbt

Two-room office layout (14 × 12 m total):

```
  +─────────────┬─────────────+
  │   Room A    │   Room B    │
  │  (lab/open) │  (office)   │
  │             D             │   D = 1.5 m door opening
  │             │             │
  +─────────────┴─────────────+
```

- Outer walls, one internal dividing wall with a 1.5 m door opening
- Scattered box and table obstacles for navigation
- CMEXAIII robot spawned in Room A at (−4, 0, −2) facing north (−Z / ROS +X)

The world is built entirely from Webots primitive nodes (`Solid` + `Box` +
`PBRAppearance`), so it loads instantly without any EXTERNPROTO downloads —
useful in containers, CI, and offline machines where the Cyberbotics PROTO
CDN may be unreachable.

---

### Architecture notes

**Coordinate frames**

```
Webots  −Z  ←→  ROS +X  (forward)
Webots  −X  ←→  ROS +Y  (left)
Webots  +Y  ←→  ROS +Z  (up)
```

The `webots_ros2_driver` handles this conversion automatically;
RViz / Nav2 see a standard ROS ENU robot frame.

**Mecanum physics**

Webots uses standard cylinder-shaped wheels (no roller-slip physics).
Forward drive and in-place rotation are physically correct.
True lateral (strafing) motion is constrained by ground friction in simulation —
the `mecanum_drive_controller` will still command the correct per-wheel
velocities but the robot will not move sideways.
All navigation, SLAM, and state machine functionality works correctly.

**Reusing the hardware stack**

Because topic names match the real robot, the following nodes can be launched
alongside the simulation without modification:

```bash
# SLAM mapping (in a second terminal, after the sim is running)
ros2 launch cmeresearch_bringup cmexaiii_nav_mapping.launch.py use_sim_time:=true

# State machine
ros2 launch cmeresearch_robot_state sm_robot.launch.py use_sim_time:=true
```

---

---

## Docker

A self-contained image that bundles Webots R2025a, ROS 2 Jazzy, and all
simulation packages. Useful for CI, clean-room testing, or running the sim
on a machine without a local ROS install.

### Build

Run from the **workspace root** (`ros2_ws/`), not from inside the package:

```bash
docker build \
  -f src/cmeresearch_simulation/docker/Dockerfile \
  -t cmeresearch/simulation:latest \
  .
```

The build:
1. Starts from `ros:jazzy-ros-base`
2. Installs Webots R2025a via the Cyberbotics apt repository
3. Installs all ROS 2 apt dependencies (nav2, slam\_toolbox, webots\_ros2, etc.)
4. Clones the other cme-research source packages via `docker/simulation.repos`
5. Runs `rosdep install` and `colcon build`

> **GitHub authentication**: the repos file uses HTTPS URLs so no SSH key is
> needed inside the build context.  If any repo is private, pass a `GITHUB_TOKEN`
> build-arg and adjust the clone step accordingly.

### Run – with display (X11 forwarding)

```bash
# Allow the container to use the host X server
xhost +local:docker

docker run -it --rm \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  cmeresearch/simulation:latest
```

This starts the full stack (`cmexaiii_webots_full.launch.py`) with the Webots
GUI visible on your desktop.

### Run – headless (no display)

The entrypoint automatically starts **Xvfb** (virtual framebuffer) when
`DISPLAY` is not set, so Webots can initialise without a physical monitor:

```bash
docker run -it --rm \
  cmeresearch/simulation:latest \
  ros2 launch cmeresearch_simulation cmexaiii_webots_full.launch.py gui:=false
```

### Run – base simulation only

```bash
docker run -it --rm \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  cmeresearch/simulation:latest \
  ros2 launch cmeresearch_simulation cmexaiii_webots.launch.py
```

### Useful flags

| Flag | Purpose |
|---|---|
| `--network host` | Share the host network (needed if connecting RViz from the host) |
| `-v $(pwd)/maps:/maps` | Mount a host directory to save SLAM maps |
| `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` | Switch DDS middleware |

---

### Docker Compose

`docker/docker-compose.yml` splits the simulation into two services that
communicate over the host network via ROS 2 DDS:

| Service | Profile | What it runs |
|---|---|---|
| `webots_sim` | `base`, `full` | Webots + robot driver + ros2\_control |
| `nav_stack` | `full` | laser merger + twist\_mux + SLAM + Nav2 + state machine |
| `rviz` | `rviz` | RViz2 window (combine with any other profile) |

**Full stack with GUI** (run from `ros2_ws/`):

```bash
xhost +local:docker
docker compose -f src/cmeresearch_simulation/docker/docker-compose.yml \
  --profile full up
```

**Headless** (Xvfb starts automatically inside each container):

```bash
WEBOTS_GUI=false \
docker compose -f src/cmeresearch_simulation/docker/docker-compose.yml \
  --profile full up
```

**Base simulation only** (no SLAM / Nav2):

```bash
xhost +local:docker
docker compose -f src/cmeresearch_simulation/docker/docker-compose.yml \
  --profile base up
```

**Environment variables** (set before `docker compose up`):

| Variable | Default | Description |
|---|---|---|
| `DISPLAY` | _(unset)_ | X11 display; unset → Xvfb |
| `WEBOTS_GUI` | `true` | Set `false` for headless Webots |
| `NAV_STARTUP_DELAY` | `10.0` | Extra seconds nav\_stack waits for Webots |
| `ROS_DOMAIN_ID` | `0` | ROS 2 domain (must match on host if connecting) |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | DDS middleware |

---

## License

GPL-3.0-only — see [LICENSE](LICENSE)

## Contact

- Email: info@cme-robotics.com
- Website: https://cme-robotics.com
