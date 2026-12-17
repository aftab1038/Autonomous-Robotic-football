# Autonomous Robotic Football

A camera-guided robotic football system that pits a manually controlled RC car against an autonomous opponent. Built as a team robotics project at **FAST-NUCES, Islamabad**, the project combines computer vision, graph-based path planning, ROS 2, Gazebo simulation, and an ESP32-based physical prototype.

**Stack:** Python · ROS 2 Jazzy · Gazebo Harmonic · OpenCV · NumPy · Dijkstra's algorithm · ESP32 (hardware prototype)

| Gazebo simulation | Physical football prototype |
| :---: | :---: |
| <img src="assets/gazebo-simulation.jpg" width="750"> | <img src="assets/physical-football-demo.jpg" width="750"> |
| Camera-guided autonomous navigation and live scorekeeping | Real RC cars, ball and goals on a custom-built field |

> **Project status:** Autonomous gameplay was developed and demonstrated in simulation. The physical prototype was built and manual gameplay demonstrated. The team explored OpenCV/YOLO-based autonomy for the second car, but end-to-end physical autonomy was not fully integrated or validated. This repository contains the **simulation source code**; the hardware firmware and YOLO integration code are not included in the supplied project archive.

## Project objective

Design a robotic football opponent that can perceive the field through an overhead camera, plan a path toward the ball, avoid the other car, and push the ball toward the opposing goal. Simulate the complete match before transferring the approach to physical RC cars.

## Key features

- Human-controlled RC car using keyboard commands.
- Camera-based detection of the ball, autonomous car and opposing car; heading estimated from colored markers.
- Collision-aware path planning using a visibility graph and **Dijkstra's shortest-path algorithm**.
- Joint planning of the car's approach and the ball's dribbling direction.
- Dynamic replanning when the ball or opponent moves or a route becomes blocked.
- Live scoreboard, goal confirmation, automatic kickoff resets and first-to-three match rules.
- Tracking-loss safeguards, match interlocks and a keyboard dead-man timeout.

## How it works

### 1. System architecture

```mermaid
flowchart TD
    A[Gazebo football arena] --> B[Overhead RGB camera]
    B --> C[ROS-Gazebo bridge]
    C --> D[OpenCV perception]
    D --> E[Ball and car positions / heading]
    E --> F[Attack planning and Dijkstra routing]
    F --> G[Approach / align / push controller]
    G --> H[ROS 2 velocity commands]
    H --> A
    I[WASD keyboard controller] --> J[Manual car velocity commands]
    J --> A
    E --> K[Goal detection and match manager]
    K --> L[Scoreboard / match interlock]
    L --> I
    L --> G
    K --> A
```

### 2. Computer vision

The virtual overhead camera produces 1280 × 960 images at a configured 30 Hz. The controller converts BGR images to HSV, segments colored markers and the orange ball, removes small noise using morphological opening, and computes contour centroids. Marker pairs determine the autonomous car's center and orientation; a separate marker identifies the manual opponent. Image coordinates are converted into estimated field coordinates.

### 3. Path planning and closed-loop control

The approach is classical, rule-based autonomy rather than a trained reinforcement-learning agent.

1. Determine the ball position, car heading and opponent position.
2. Represent the other car and ball as inflated circular obstacles, with field-boundary constraints.
3. Build a visibility graph of collision-checked waypoints and use Dijkstra's algorithm when a direct route is obstructed.
4. Evaluate potential push directions and lengths together with the car's path to the staging point.
5. Choose a feasible attack using a heuristic that accounts for the remaining ball travel, approach distance, turning effort and clearance.
6. Navigate to the staging point, align with the ball and execute a short controlled push.
7. Replan when the opponent or ball moves, progress stalls or the current path becomes unsafe.

The controller's central states are **SEARCH → APPROACH → ALIGN → PUSH**, with REPLAN, BLOCKED and GOAL handling as needed.

### 4. ROS 2 communication

| Topic | Message type | Purpose |
| --- | --- | --- |
| `/overhead_camera/image` | `sensor_msgs/msg/Image` | Camera input for perception |
| `/autonomous_car/cmd_vel` | `geometry_msgs/msg/Twist` | Autonomous drive commands |
| `/manual_car/cmd_vel` | `geometry_msgs/msg/Twist` | Human-operated drive commands |
| `/football/play_enabled` | `std_msgs/msg/Bool` | Enables motion only during play |

The ROS-Gazebo bridge transfers camera images and velocity commands between the simulator and ROS 2. A separate Gazebo world-control service is used to pause and reset the match.

## Physical prototype

Following the simulation work, the team constructed two ESP32-based RC cars using four-wheel chassis, geared DC motors, motor-driver electronics and wireless control. One car was used for manual control; the other was designed as a dual-mode prototype for manual and autonomous operation.

| Hardware assembly | ESP32 and motor-driver electronics |
| :---: | :---: |
| <img src="assets/hardware-assembly.webp" alt="Original photo of the chassis and component assembly" width="600"> | <img src="assets/esp32-electronics.webp" alt="Original photo of the ESP32 and motor-control board" width="450"> |

**Physical implementation status:** Manual driving and the custom football pitch were demonstrated. Camera-based OpenCV/YOLO autonomy was explored, but the complete autonomous hardware pipeline was not finalized. No physical autonomy performance claim is made.

## Repository structure

```text
autonomous-robotic-football/
├── README.md
├── .gitignore
├── start.sh
├── install.sh
├── test_results.txt
├── assets/
│   ├── gazebo-simulation.jpg
│   ├── physical-football-demo.jpg
│   ├── hardware-assembly.webp
│   ├── esp32-electronics.webp
│   └── team-and-football-pitch.webp
├── scripts/
│   ├── autonomous_control.py
│   └── keyboard_control.py
├── tests/
│   └── test_planner.py
└── worlds/
    └── football_arena.sdf
```

| File | Responsibility |
| --- | --- |
| [`autonomous_control.py`](scripts/autonomous_control.py) | OpenCV vision, geometry, Dijkstra planning, state machine, ROS node and scoreboard |
| [`keyboard_control.py`](scripts/keyboard_control.py) | Interactive manual driving with match interlock and timeout |
| [`football_arena.sdf`](worlds/football_arena.sdf) | Football world with cars, ball, goals, boundaries and overhead camera |
| [`start.sh`](start.sh) | Starts Gazebo, bridge and both controller processes |
| [`test_planner.py`](tests/test_planner.py) | Offline geometry, synthetic vision and simplified motion tests |
| [`install.sh`](install.sh) | Optional migration script for an existing simulation directory; not needed for a fresh run |

## Setup and running the simulation

### Prerequisites

The project targets its original Ubuntu development environment:

- Ubuntu 24.04 LTS
- ROS 2 Jazzy, including its Python bindings and standard message packages
- Gazebo Harmonic and the ROS-Gazebo bridge (`ros_gz_bridge`)
- System Python 3.12, NumPy, OpenCV and ROS 2 `cv_bridge`
- Desktop session with Gazebo and OpenCV GUI support

The simulation source is provided as Python scripts and an SDF world; a separate colcon build is not required by the supplied startup script.

### Run from the repository root

After downloading or cloning the repository, open a terminal in the extracted project root. Deactivate Conda first if it is active; the startup script deliberately uses Ubuntu's system Python.

```bash
source /opt/ros/jazzy/setup.bash

# Confirm the required Python modules are available.
/usr/bin/python3 -c "import rclpy, cv2, cv_bridge, numpy, std_msgs"

# Launch the full simulation.
bash start.sh
```

The launcher starts Gazebo, waits for the world-control service, opens the ROS-Gazebo bridge, then runs the autonomous match controller and manual keyboard controller. Do not start duplicate controllers separately.

The optional `install.sh` is intended only for an already-existing simulation project. It backs up existing scripts and replaces them with the supplied versions; it requires the target world to exist and does not install ROS/Gazebo dependencies or copy the world.

### Controls

| Key | Action | Focus |
| --- | --- | --- |
| W / S | Forward / backward | Keyboard terminal |
| A / D | Turn left / right | Keyboard terminal |
| Space | Stop | Keyboard terminal |
| Q | Quit manual controller | Keyboard terminal |
| R | Restart the match | OpenCV scoreboard |
| Q | Quit the match controller | OpenCV scoreboard |

Hold/repeat the driving keys and keep the terminal focused. Motion is enabled only during play, and the command times out after inactivity. The scoreboard's Q stops the match controller and pauses the world; exit the terminal controller to allow the launcher to finish cleaning up.

### Match rules

- The autonomous car attacks the bottom goal; the manual car attacks the top goal in the overhead camera view.
- A goal is confirmed across consecutive camera frames.
- For a non-winning goal, the match pauses for three seconds, then the cars and ball reset to kickoff with scores retained.
- The first car to score three goals wins, and the match pauses.
- Press R in the scoreboard window to begin a new match.

## Testing and results

Run the offline planner tests after installing NumPy and OpenCV:

```bash
/usr/bin/python3 tests/test_planner.py
```

The original project included the following recorded test outcomes:

| Offline test | Recorded result |
| --- | --- |
| Geometry and synthetic marker detection | PASS |
| Clear lane to goal | PASS |
| Opponent blocks path to goal | PASS |
| Ball close to opponent | PASS |
| Offset ball | PASS |
| Car initially ahead of ball | PASS |
| Opponent changes position | PASS |
| Installer preserves prior scripts (mock project) | PASS |

See [the original recorded test results](test_results.txt). The six motion cases use simplified 2D kinematics and idealized ball contact; they do not establish full Gazebo physics performance or real-world scoring rates. The mock installer check is recorded separately in the original results, not executed by `test_planner.py`. 

**Verification note:** The results above are supplied historical results, not a fresh integration-test report. Full Gazebo integration and hardware autonomy require further local verification.

## Limitations and future work

- Calibrate camera scaling, color thresholds and collision clearances for actual field geometry and lighting.
- Improve close-contact behavior, ball friction and turning accuracy using the full simulator.
- Test shutdown and restart handling across the ROS/Gazebo processes; the original logs included a ROS publisher-context error during shutdown or execution.
- Complete and validate the physical OpenCV/YOLO-to-ESP32 autonomy pipeline.
- Establish repeatable metrics such as scoring success rate, tracking reliability and time to goal under controlled conditions.

## Team

FAST-NUCES Islamabad — Robotics group project (2026)

- Aftab Nafees
- Abdul Wahab
- Abu Bakr
- Safwan Ul Haq
- Abdul Samad

![Original team photograph with the physical football pitch and both robotic cars](assets/team-and-football-pitch.webp)

*Media: original project photos and stills from the team's earlier simulation and physical demonstration footage. No stock or AI-generated project images are used.*
