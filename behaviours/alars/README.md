# The ALARS Actions

These are action servers implementing [The gentler action server](../smarc_action_base/smarc_action_base/gentler_action_server.py). The officer starts them.

## Alars search
Implements different kinds of search patterns in order to find the object of interest in the water.

## Alars localize
Moves the drone on top of the found object to geo-localize it.
This way, we can avoid doing image processing to estimate the position of the object in the water.
Can also be used (TODO) to continually track the object in the water.

## Alars recover

A ROS 2 action server that computes and publishes a multi-phase recovery trajectory for drone-SAM recovery missions. It receives GeoPoints for the **SAM** and the **buoy** as input and publishes the trajectory as `PoseStamped` setpoints.

The trajectory looks like this, defined on the plane perpendicular to SAM-Buoy line and water surface:
```
A                       F
 |                     /
   \                  /
     -- B____C______D
A-B is a curved trajectory defined by tau-law
B-C-D is a straight line parallel to water, at height min_height_above_water above water
D-F is a straight incline at defined by raise_horizontal and raise_vertical
A = pickup_traj_start_point
B = touchdown point
C = where we expect rope to be
D = where we expect to be after straight_distance, designed to accomodate rope lengths etc.
F = hopefully by this point the target is hooked and hanging from the drone
```

---

### Inputs & Outputs

#### Input

The server expects a JSON **dict** with the following fields:

```json
   {
   "object_position": {            // SAM head (GeoPoint)
      "latitude":  <float>,
      "longitude": <float>,
      "altitude":  <float>
   },
   "buoy_position": {              // Buoy (GeoPoint)
      "latitude":  <float>,
      "longitude": <float>,
      "altitude":  <float>
   },

   "min_height_above_water": <float>,  
   "swoop_vertical":         <float>,  // start-point height
   "swoop_horizontal":       <float>,  // start-point lateral distance (perpendicular to rope)
   "straight_before_rope":   <float>,  // switching distance to flat pass
   "straight_distance":      <float>,  // flat pass length after collecting SAM rope
   "raise_horizontal":       <float>,  // fly-out horizontal distance
   "raise_vertical":         <float>   // fly-out vertical distance
   }
```

All vertical distances are from the same reference altitude.

#### Output

- **Waypoints:** `geometry_msgs/PoseStamped` published on `dji_msgs/Topics.MOVE_TO_SETPOINT_TOPIC`  
- **Action result:** Success/failure logged
- **Logs:** INFO logs for validation, phase transitions, completion

---

### Parameters - Needed to be Changed/Adjusted

Goal JSON (per mission; shown with sensible starting values):

* `swoop_horizontal` (m): lateral offset from rope midpoint (example: `12.0`)
* `swoop_vertical` (m): vertical offset above rope midpoint (example: `8.0`)
* `min_height_above_water` (m): safety margin at midpoint (example: `3.0`)
* `straight_before_rope` (m): switch distance to flat pass (example: `6.0`)
* `straight_distance` (m): length of straight pass after SAM (example: `10.0`)
* `raise_horizontal` (m), `raise_vertical` (m): inclined fly-out vector (examples: `20.0`, `10.0`)

ROS params:

* `setpoint_topic`: topic your controller subscribes to (default: `dji_msgs/Topics.MOVE_TO_SETPOINT_TOPIC`)

---

### Parameters - Might Need to be Changed (tuning/validation)

* `setpoint_tolerance` (m): “reached”/phase transition tolerance (default: `0.2`)
* `num_steps`: τ-law resolution, samples start→touchdown (default: `100`)
* `target_index_offset`: look-ahead along τ-law (default: `5`)
* `tau_trajectory_starting_threshold` (m): arrival threshold at τ start (default: `0.2`)
* `width_goal_threshold` (m): max SAM-buoy separation (default: `10.0`)
* `dist_goal_threshold` (m): max drone-SAM distance (default: `1000.0`)

---

### Parameters - Not Needed to be Changed

* `initial_velocity` (m/s): τ timing scale (default: `5.0`)
* `tau_k`: τ shape parameter (default: `0.4`, range: `0.1` to `0.5`)
* `kd_alpha`: α-coupling exponent (default: `0.8`)

---

### Phase Overview

1. **Go to Start (Pre-Approach Alignment)**  
   Build start point perpendicular to rope midpoint:  
   `start = midpoint + (perp_xy * swoop_horizontal) + (ẑ * swoop_vertical)`

2. **τ-law Trajectory**  
   Smooth curved approach from `start` to `touchdown` (`midpoint + min_height_above_water` in Z),  
   with look-ahead tracking via `target_index_offset`.

3. **Flat-Horizontal Phase**  
   When within `straight_before_rope` of SAM, fly straight at constant altitude for `straight_distance`.  
   This is where the drone hook/rope should make contact with the SAM rope.

4. **Inclined Fly-Out**  
   From end of flat pass, climb along vector defined by `raise_horizontal` and `raise_vertical`.


## Alars Balloon mode
A simple PD controller which subscribes onto estimated rope force topic and tries to keep the rope vertical.

Does not take any goal params, run with: `ros2 action send_goal /M350/alars_balloon_mode smarc_msgs/action/BaseAction '{"goal": {"data": "{\"a\": 1}"}}'`

## Alars Rope Length
Measures the rope length by lifting the drone until the load cell
(`sensor/load_cell_weight`, kg) reports high-enough load, then slowly moving down
until the load gets significantly lower again. This lift/lower cycle is repeated
`num_cycles` times (rosparam, default 3).

For each cycle it records the drone's **z in the map frame** (from
`DroneState.drone_in_map`) at the moment the load jumps up, and prints that
distance from the map frame as the "rope length" — per cycle, plus mean and
median:

```
Rope length (drone z in M350/map at the load jump):
  cycle 1: 2.953 m
  cycle 2: 3.011 m
  cycle 3: 2.987 m
ROPE LENGTH: mean 2.984 m, median 2.987 m
```

All distance limits are measured relative to the z the drone started at. After
a **successful or failed** measurement the drone flies back to that start z
(`return_speed_mps`) and holds there. A stale or missing **position** is the
only failure that aborts in place: without knowing where we are we cannot fly
home. Any other failure (stale load cell, guard trip) returns home first.

Launch with:
`ros2 launch alars alars_rope_length_server_launch.py robot_name:=M350`

Send a goal with `ros2 action send_goal /M350/alars_rope_length smarc_msgs/action/BaseAction '{"goal": {"data": "{}"}}' --feedback`
The goal JSON may override the rosparams (kebab-case: `num-cycles`,
`high-load-kg`, `low-load-kg`, `lift-speed-mps`, `lower-speed-mps`,
`max-lift-distance-m`, `max-lower-distance-m`, `high-confirm-time-s`,
`low-confirm-time-s`); `{}` just uses the parameters in
`config/alars_rope_length_config_defaults.yaml`.

Start the action with the rope slack: if the load cell already reads above
`high_load_kg` when the goal starts, the goal is refused. Safety limits:
the goal fails if the load does not jump within `max_lift_distance_m` above the
start z, or does not drop within `max_lower_distance_m` below it. Cancelling
the action holds the drone in place.
