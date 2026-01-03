# API Reference

## Core Classes

### Trajectory

Represents a drone's flight path as a series of waypoints visited at specific times.

#### Constructor

```python
Trajectory(waypoints: List[Tuple[float, ...]], timings: List[float], drone_id: str = "drone_default")
```

**Parameters:**

- `waypoints`: List of (x, y, z) tuples in meters. Can be 2D (x, y) or 3D (x, y, z).
- `timings`: List of timestamps in seconds corresponding to each waypoint.
- `drone_id`: Unique identifier for the drone.

#### Methods

##### get_mission_window() -> Tuple[float, float]

Returns the time interval [t_start, t_end] for this mission.

**Returns:** Tuple of (start_time, end_time) in seconds.

##### interpolate_position(t: float) -> Optional[Tuple[float, float, float]]

Gets drone position at time t via linear interpolation between waypoints.

**Parameters:**

- `t`: Query time in seconds.

**Returns:** (x, y, z) tuple at time t, or None if t is outside mission window.

##### get_distance_at_time(other: Trajectory, t: float) -> Optional[float]

Gets Euclidean distance between this trajectory and another at time t.

**Parameters:**

- `other`: Another Trajectory object to measure distance to.
- `t`: Query time in seconds.

**Returns:** Euclidean distance in meters, or None if either trajectory is out of bounds at t.

##### compute_ttc(other: Trajectory, t: float) -> Optional[float]

Computes Time-to-Collision (TTC) at time t.

**Parameters:**

- `other`: Another Trajectory object.
- `t`: Query time in seconds.

**Returns:** TTC in seconds, or None if cannot compute.

##### get_trajectory_bounds() -> Tuple[float, float, float, float, float, float]

Gets 3D bounding box of trajectory.

**Returns:** (x_min, x_max, y_min, y_max, z_min, z_max)

##### create_delayed_trajectory(delay_seconds: float) -> Trajectory

Creates a new trajectory with delayed timings.

**Parameters:**

- `delay_seconds`: Time delay to add to all timings.

**Returns:** New Trajectory with shifted timings.

##### create_altitude_offset_trajectory(delta_z: float) -> Trajectory

Creates a new trajectory with altitude offset.

**Parameters:**

- `delta_z`: Altitude change to add to all waypoints.

**Returns:** New Trajectory with modified altitudes.

##### create_lateral_offset_trajectory(delta_x: float, delta_y: float) -> Trajectory

Creates a new trajectory with lateral offset (rerouting).

**Parameters:**

- `delta_x`: X offset to add to all waypoints.
- `delta_y`: Y offset to add to all waypoints.

**Returns:** New Trajectory with lateral shift.

### DeconflictionEngine

Main deconfliction query engine for UAV mission safety verification.

#### Constructor

```python
DeconflictionEngine(safety_radius: float = 5.0, dt: float = 0.1)
```

**Parameters:**

- `safety_radius`: Minimum safe distance in meters. Default: 5.0m.
- `dt`: Time sampling interval in seconds. Default: 0.1s (10 Hz).

#### Methods

##### query_mission_safety(primary_mission: Trajectory, simulated_flights: List[Trajectory]) -> Dict

Queries whether a primary mission is safe given simulated flight schedules.

**Parameters:**

- `primary_mission`: Primary drone's planned trajectory.
- `simulated_flights`: List of other drones' trajectories in airspace.

**Returns:** Dict with safety assessment.

##### query_mission_with_margins(primary_mission: Trajectory, simulated_flights: List[Trajectory]) -> Dict

Extended query that includes detailed separation margins.

**Parameters:**

- `primary_mission`: Primary drone's trajectory.
- `simulated_flights`: List of simulated trajectories.

**Returns:** Same as query_mission_safety(), but with margin information.

##### set_safety_radius(radius: float)

Updates the safety radius parameter.

**Parameters:**

- `radius`: New safety radius in meters.

##### set_dt(dt: float)

Updates the time sampling interval.

**Parameters:**

- `dt`: New time sampling interval in seconds.

## Functions

### check_spatial_conflict(traj_primary: Trajectory, traj_simulated: Trajectory, safety_radius: float = 5.0, dt: float = 0.1) -> Dict

Checks if two trajectories violate the safety radius at any point in time.

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `traj_simulated`: Simulated drone's trajectory to check against.
- `safety_radius`: Minimum safe distance in meters. Default: 5.0m.
- `dt`: Time sampling interval in seconds. Default: 0.1s (10 Hz).

**Returns:** Dict with conflict details.

### check_multi_drone_conflicts(traj_primary: Trajectory, traj_simulated_list: List[Trajectory], safety_radius: float = 5.0, dt: float = 0.1) -> List[Dict]

Checks primary trajectory against multiple simulated drones.

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `traj_simulated_list`: List of simulated drone trajectories.
- `safety_radius`: Minimum safe distance in meters.
- `dt`: Time sampling interval in seconds.

**Returns:** List of conflict dicts (one per simulated drone).

### bounding_boxes_separated_by_more_than(bounds_a: Tuple[float, float, float, float, float, float], bounds_b: Tuple[float, float, float, float, float, float], distance: float) -> bool

Checks if two 3D bounding boxes are separated by more than the given distance.

**Parameters:**

- `bounds_a`: (x_min, x_max, y_min, y_max, z_min, z_max) for box A
- `bounds_b`: Same for box B
- `distance`: Minimum separation distance

**Returns:** True if boxes are separated by more than distance, False otherwise.

### get_closest_approach_time(traj_a: Trajectory, traj_b: Trajectory, dt: float = 0.1) -> Optional[Tuple[Optional[float], float, Optional[Tuple[float, float, float]]]]

Finds the time and distance of closest approach between two trajectories.

**Parameters:**

- `traj_a`: First trajectory.
- `traj_b`: Second trajectory.
- `dt`: Time sampling interval in seconds.

**Returns:** Tuple of (time_of_closest_approach, min_distance, closest_location) or None.

### compute_separation_margins(traj_primary: Trajectory, traj_simulated: Trajectory, safety_radius: float = 5.0, dt: float = 0.1) -> Dict

Computes detailed separation margins (spatial and temporal).

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `traj_simulated`: Simulated drone's trajectory.
- `safety_radius`: Minimum safe distance in meters.
- `dt`: Time sampling interval in seconds.

**Returns:** Dict with margin information.
