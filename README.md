# PX4 Swarm Drone SITL With Multi-Agent Coordination

ROS 2/PX4 SITL swarm simulation stack for testing multi-UAV coordination in Gazebo. The stack launches multiple PX4 vehicles, bridges PX4 topics into ROS 2, discovers active swarm members, accepts a shared mission goal, and runs per-drone Reynolds-style swarm control through PX4 offboard velocity setpoints.

This repository was built as part of a UAV club swarm software effort. It is intentionally organized as a multi-package ROS 2 workspace so simulation, PX4 bridging, mission planning, and swarm-control algorithms can evolve independently across team members.

<p align="center">
  <img src="assets/swarm_demo.gif" width="85%" alt="PX4 swarm drone SITL demo">
</p>

## Features

- Multi-drone PX4 SITL launch orchestration with Gazebo and Micro XRCE-DDS.
- Per-vehicle ROS 2 namespaces and dynamic drone spawning.
- PX4 offboard bridge for ENU-to-NED velocity setpoints, OFFBOARD/ARM command flow, and odometry republishing.
- ROS graph-based swarm registry for discovering active drone odometry topics.
- Shared mission goal service with transient-local goal publication for late-joining agents.
- Per-drone swarm agent with wait-goal, takeoff, and mission state machine.
- Decentralized Reynolds/Reynoids controller with separation, alignment, cohesion, goal attraction, velocity clipping, stale-neighbor filtering, and altitude hold.
- Package boundaries designed for team development: simulation, bridge, mission planner, agent, algorithms, and interfaces are separated.

## Quick Start

### Prerequisites

- ROS 2 Jazzy
- PX4-Autopilot built with Gazebo, including `build/px4_sitl_default`
- Micro XRCE-DDS Agent, available as `MicroXRCEAgent` or `micro-xrce-dds-agent`
- QGroundControl for monitoring PX4 SITL vehicles

Initialize submodules if needed:

```bash
git submodule update --init --recursive
```

Build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Point the launch files at your PX4 checkout:

```bash
export PX4_DIR=~/Projects/ros2/PX4-Autopilot
```

For fish:

```fish
set -gx PX4_DIR ~/Projects/ros2/PX4-Autopilot
```

Start QGroundControl before launching the swarm.

### Launch the Swarm

Edit vehicle IDs, spawn poses, and PX4 airframe IDs in [swarm_setup.yaml](src/uavcons_bringup/config/swarm_setup.yaml), then launch Gazebo, PX4 SITL, the PX4-ROS 2 bridge, swarm agents, and the mission planner:

```bash
ros2 launch uavcons_bringup swarm_sim.launch.py mission_enabled:=true swarm_agent_enabled:=true viz_enabled:=true
```

Wait until the vehicles are spawned, then send a shared goal:

```bash
ros2 service call /uavcons/swarm/set_goal uavcons_interfaces/srv/SetGoalPose \
"{goal: {header: {frame_id: 'map'}, pose: {position: {x: 10.0, y: 10.0, z: 3.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
```

Spawn another drone into the running swarm:

```bash
ros2 launch uavcons_bringup spawn_drone.launch.py vehicle_id:=3 model_pose:=0,10 viz_enabled:=true
```

Inspect the swarm:

```bash
ros2 topic list | grep uavcons
ros2 topic echo /uavcons/swarm/members
rviz2
```

Notes:

- The mission planner republishes the latest goal on `swarm/goal` with transient-local QoS, so late-joining agents can receive it.
- The controller expects ROS ENU coordinates: `x = East`, `y = North`, `z = Up` (not Aircraft NED frame).
- If `frame_id` is `map` or empty, the bridge uses the configured `model_pose` as the vehicle spawn offset.
- If QGroundControl does not see all vehicles, add UDP links for vehicle ports such as `127.0.0.1:18570`, `18571`, and `18572`.

## Architecture

<p align="center">
  <img src="assets/sim_arch.png" width="45%" alt="Simulation architecture">
  <img src="assets/swarm_flow.png" width="45%" alt="Swarm system interaction">
</p>

The workspace is split into focused ROS 2 packages:

| Package | Responsibility |
| --- | --- |
| `uavcons_bringup` | Full swarm launch files, single-drone helper launch, and YAML swarm configuration. |
| `uavcons_sim` | Gazebo and PX4 SITL process launch. |
| `uavcons_px4_bridge` | PX4 offboard command publication, ENU/NED transforms, ROS odometry, and optional path visualization. |
| `uavcons_mission_planner` | Shared goal service and swarm membership publication. |
| `uavcons_swarm_agent` | Per-drone state machine and swarm algorithm execution. |
| `uavcons_interfaces` | Custom swarm messages and services. |

Runtime flow:

1. `uavcons_bringup` reads the swarm YAML and starts one PX4 SITL instance, bridge, and optional agent per vehicle.
2. Each `uavcons_px4_bridge` republishes PX4 odometry in ROS ENU and converts ROS velocity setpoints into PX4 NED trajectory setpoints.
3. `SwarmRegistry` scans the ROS graph for `.../px4_<id>/odometry` topics and publishes `swarm/members`.
4. `MissionPlanner` accepts a global goal through `/uavcons/swarm/set_goal` and republishes it on `swarm/goal`.
5. Each `SwarmAgent` subscribes to its own odometry, the shared goal, and neighbor odometry, then publishes `target/twist` for the PX4 bridge.

## Swarm Algorithm

The agent is algorithm-oriented. New controllers should implement the common interface in [base.py](src/uavcons_swarm_agent/uavcons_swarm_agent/algorithms/base.py):

```python
compute_setpoint(self_odom, neighbors, goal, now_ns) -> TwistStamped
```

The current controller, `ReynoidsAlgorithm`, combines separation, alignment, cohesion, and goal attraction:

$$
u = k_{\mathrm{sep}} u_{\mathrm{sep}} + k_{\mathrm{align}} u_{\mathrm{align}} + k_{\mathrm{coh}} u_{\mathrm{coh}} + k_{\mathrm{goal}} u_{\mathrm{goal}}
$$

$$
v_{\mathrm{cmd}} = \text{clamp}(u, v_{\max})
$$

For drone $i$ with position $p_i$, velocity $v_i$, goal $p_{\mathrm{goal}}$, and neighbor set $\mathcal{N}_i$:

$$
u_{\mathrm{sep}} = \sum_{j \in \mathcal{N}_i} (p_i - p_j)\frac{1}{\|p_i - p_j\|^2}
$$

$$
u_{\mathrm{align}} = \frac{1}{|\mathcal{N}_i|}\sum_{j \in \mathcal{N}_i} v_j - v_i
$$

$$
u_{\mathrm{coh}} = \frac{1}{|\mathcal{N}_i|}\sum_{j \in \mathcal{N}_i} p_j - p_i
$$

$$
u_{\mathrm{goal}} = p_{\mathrm{goal}} - p_i
$$

Neighbors outside `r_neighbor` are ignored, stale neighbor messages are filtered by `neighbor_timeout_s`, and an additional separation penalty is applied when distance is below `min_sep`.

In the default 2D mode, horizontal swarm behavior is decoupled from altitude hold:

$$
v_z = \text{clamp}(k_{\mathrm{alt}}(z_{\mathrm{target}} - z), -v_{\max}, v_{\max})
$$
