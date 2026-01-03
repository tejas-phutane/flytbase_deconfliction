# Tutorial: Using the FlytBase Deconfliction System

This tutorial provides step-by-step examples of how to use the deconfliction system for various scenarios.

## Basic Setup

First, import the necessary classes:

```python
from core.trajectory import Trajectory
from core.query_engine import DeconflictionEngine
```

## Creating Trajectories

Trajectories are created from waypoints and timings:

```python
# Simple straight-line mission
waypoints = [(0, 0, 10), (100, 0, 10), (100, 100, 10)]
timings = [0.0, 50.0, 100.0]
primary_mission = Trajectory(waypoints, timings, "delivery_drone")
```

## Basic Safety Check

Check if a mission is safe against a single other drone:

```python
# Create traffic drone
traffic_waypoints = [(0, 20, 10), (100, 20, 10)]
traffic_timings = [0.0, 100.0]
traffic_drone = Trajectory(traffic_waypoints, traffic_timings, "traffic_1")

# Initialize engine
engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)

# Check safety
result = engine.query_mission_safety(primary_mission, [traffic_drone])
print(f"Status: {result['status']}")
print(f"Safety Score: {result['overall_safety_score']}")
```

## Multi-Drone Scenarios

Check against multiple drones:

```python
# Create multiple traffic drones
traffic_drones = [
    Trajectory([(0, 20, 10), (100, 20, 10)], [0, 100], "traffic_1"),
    Trajectory([(50, 0, 10), (50, 100, 10)], [0, 100], "traffic_2"),
    Trajectory([(0, 0, 20), (100, 100, 20)], [0, 100], "traffic_3"),  # Different altitude
]

result = engine.query_mission_safety(primary_mission, traffic_drones)
for detail in result['details']:
    print(f"{detail['conflicting_drone_id']}: {detail['status']} (dist: {detail['min_distance']:.1f}m)")
```

## Advanced: Custom Trajectory Creation

Create complex trajectories programmatically:

```python
import numpy as np

# Create a circular trajectory
def create_circle_trajectory(center_x, center_y, radius, altitude, duration, drone_id):
    num_points = 50
    times = np.linspace(0, duration, num_points)
    angles = np.linspace(0, 2*np.pi, num_points)
    waypoints = [
        (center_x + radius * np.cos(angle), center_y + radius * np.sin(angle), altitude)
        for angle in angles
    ]
    return Trajectory(waypoints, times.tolist(), drone_id)

# Create circular mission
circular_mission = create_circle_trajectory(50, 50, 30, 15, 60, "survey_drone")
```

## Performance Optimization

For large-scale scenarios, adjust parameters:

```python
# For high-precision checks
engine.set_dt(0.05)  # 20 Hz sampling

# For fast approximate checks
engine.set_dt(0.5)  # 2 Hz sampling

# Adjust safety radius based on regulations
engine.set_safety_radius(10.0)  # 10m safety buffer
```

## Visualization (Optional)

If matplotlib is available:

```python
from visualization.plotter import plot_trajectories
plot_trajectories(primary_mission, traffic_drones, save_path="mission_plot.png")
```

This tutorial covers the basic usage patterns. For more advanced features, refer to the API reference.
