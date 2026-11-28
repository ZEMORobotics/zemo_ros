# ZEMO_NAVIGATION

`zemo_navigation` contains the robot's navigation configuration and custom Nav2 plugins. It extends Nav2 with controllers for robot-specific movement and costmap plugins, and collision-detection functionality for the ZEMO competition robot.

---

## Launching

Launch the navigation components with:

```bash
ros2 launch zemo_navigation zemo_navigation_launch.py
```

The launch file starts a multithreaded component container containing:

- `MoveActionServer` (`move`)
- Nav2 `ControllerServer`
- Nav2 `PlannerServer`
- Nav2 `BehaviorServer`
- `CollisionDetector`
- `LifecycleManager` for the Nav2 servers and collision detector

Parameters for the navigation stack are in `config/nav2_params.yaml`. It follows a NAV2 configuration tutorial tailored to our needs and our custom plugins and can be found on their official website.

---

## Navigation

The configuration includes:

- **Planner:** `nav2_navfn_planner::NavfnPlanner`
- **Controller server:** DWB (`dwb_core::DWBLocalPlanner`) and the custom controllers listed below
- **Behavior server:** Nav2's standard `Spin`, `BackUp`, `DriveOnHeading` and `Wait` behaviors
- **Costmaps:** local and global costmaps, with obstacle and inflation layers

The global costmap also uses the custom `AdditionalObstacleLayer`.

## Controller Plugins

The package provides the following controller plugins for `nav2_controller`:

| Plugin | Purpose |
|---|---|
| `zemo_navigation::StraightLineMove` | Executes straight-line movement while handling the robot's orientation towards the target. |
| `zemo_navigation::Rotation` | Rotates the robot to a target orientation. |
| `zemo_navigation::CircularArcController` | Circular-arc controller implementation; currently a stub. |

The controllers use the robot's current pose and target information provided through the Nav2 controller interface to calculate the required motion. Movement is regulated using velocity profiles generated with **Ruckig**, allowing smooth acceleration and deceleration while respecting velocity and acceleration limits.

Collision detection is supported through **LaserScan** data, allowing the controllers to react to detected obstacles and stop or prevent movement when necessary. Additionally, an optional **IR sensor** input can be used as another safety mechanism to interrupt or prevent motion.

All of these plugins publish `/stopping_distance` (`std_msgs/msg/Float32`) topic needed for collision detection.

---

## Additional Obstacle Layer

`zemo_navigation::AdditionalObstacleLayer` is a custom Nav2 costmap layer, adapted to represent predefined obstacles that may become active during a match.

Obstacle geometry is defined as a list of polygon vertices in `config/nav2_params.yaml`. Each polygon is assigned a label in `obstacle_labels`.

The layer listens for `std_msgs/msg/String` messages on:

- `/add_obstacles` — activates the predefined obstacle whose label matches the message data.
- `/del_obstacles` — deactivates the obstacle with the matching label.

When activated, the polygon is written to the costmap as a lethal obstacle. When deactivated, its area is cleared from the costmap.

The layer is configured under `local_costmap` in `nav2_params.yaml`:

```yaml
additional_obstacle_layer:
  plugin: "zemo_navigation::AdditionalObstacleLayer"
  enabled: true
  add_obstacle_topic: /add_obstacles
  del_obstacle_topic: /del_obstacles
  obstacle_labels: ["obstacle_1", "obstacle_2"]
  obstacle_1: "[[x1, y1], [x2, y2], [x3, y3], [x4, y4]]"
  obstacle_2: "[[x1, y1], [x2, y2], [x3, y3], [x4, y4]]"
```

Replace the example labels and coordinates with the obstacle definitions used on the robot's map. Coordinates are expressed in the global costmap frame.

---

### Collision Detector

The collision detector processes incoming `/scan` LaserScan data and checks for obstacles within its configured collision zone. The zone consists of a fixed-width section matching the robot's width and a dynamically adjustable section whose size is updated using the stopping distance received from the `/stopping_distance` topic (`std_msgs/msg/Float32`).

Based on the detected obstacles within this zone, the detector determines whether a potential collision is present. It also publishes the updated zone visualization and collision state.

---

### Path Command Script

The `pathCommand.sh` script provides a simple way to send a navigation goal directly to the Nav2 `FollowPath` action for testing controller plugins.

Before execution, the desired controller plugin and target position can be configured by changing the corresponding variables:

- `ControllerPlugin` – selects the controller plugin (`StraightLine`, `Rotation` or `CircularArc`).
- `X`, `Y` – define the target position in the `map` frame.

The script constructs a path containing a single target pose, including its position and orientation, and sends it to `/follow_path` using `ros2 action send_goal`. The selected controller is passed through the `controller_id` field.

**Usage:**

1. Make the script executable (only once):

   ```bash
   chmod +x pathCommand.sh
   ```

2. Set the desired controller and target coordinates inside the script.
3. Run it:

   ```bash
   ./pathCommand.sh
   ```

The script can be edited and executed again with different controller selections and target positions, making it useful for testing controller behavior independently.