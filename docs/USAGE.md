# FlytBase Deconfliction System - Usage Guide

## Overview

The FlytBase Deconfliction System is a comprehensive UAV strategic deconfliction service that verifies drone mission safety in shared airspace. This guide provides detailed instructions for installation, configuration, and usage of all system components.

## Table of Contents

- [Installation](#installation)
- [Configuration](#configuration)
- [Running the System](#running-the-system)
- [Generating Scenarios](#generating-scenarios)
- [Validation](#validation)
- [Testing](#testing)
- [Visualization](#visualization)
- [API Usage Examples](#api-usage-examples)
- [Troubleshooting](#troubleshooting)

## Installation

### Prerequisites

- Python 3.8 or higher
- pip package manager
- 4GB RAM minimum (8GB recommended)
- 1GB disk space

### Quick Setup

1. **Clone or download the repository:**

   ```bash
   git clone <repository-url> flytbase_deconfliction
   cd flytbase_deconfliction
   ```

2. **Create virtual environment (recommended):**

   ```bash
   # Linux/macOS
   python3 -m venv venv
   source venv/bin/activate

   # Windows
   python -m venv venv
   venv\Scripts\activate
   ```

3. **Install dependencies:**

   ```bash
   pip install numpy scipy matplotlib pytest pytest-cov pyyaml
   ```

4. **Verify installation:**

   ```bash
   python --version  # Should be 3.8+
   python -c "import numpy, scipy, matplotlib, yaml; print('All dependencies installed')"
   ```

## Configuration

The system is configured via `parameters.yaml` in the root directory. This file contains all tunable parameters organized by category.

### Core Safety Parameters

```yaml
deconfliction_service:
  safety_radius: 5.0          # Minimum safe distance between drones (meters)
  dt: 0.1                     # Time sampling interval (seconds, 10Hz)
  amplitude: 1.0              # Altitude variation amplitude (meters)
  frequency: 0.1              # Altitude variation frequency (Hz)
```

### Rate Limiting and Performance

```yaml
deconfliction_service:
  max_missions_per_query: 1000    # Maximum simulated drones per query
  max_query_rate_per_drone: 100   # Queries per second per drone
  query_timeout_seconds: 5.0      # Abort if query takes longer
```

### Severity Thresholds

```yaml
deconfliction_service:
  critical_threshold_percent: 50  # Critical if min_distance < 50% safety_radius
  warning_threshold_percent: 100  # Warning if min_distance < safety_radius
```

### Visualization Settings

```yaml
visualization:
  enable_matplotlib: true      # Generate static plots
  animation_frame_rate: 10     # FPS for 4D animations
```

### Scalability Options

```yaml
scalability:
  enable_geohashing: false     # Enable spatial partitioning (for 1000+ drones)
  geohash_precision: 5         # Geohash cell size (5 = ~10km cells)
  max_check_distance: 100000   # Only check drones within radius (meters)
  enable_redis_cache: false    # Use Redis for trajectory caching
  enable_prediction: false     # Kalman filter trajectory prediction
```

### Profile Presets

The configuration includes preset profiles for different deployment scenarios:

- **development**: For testing and development
- **small_fleet**: 10-50 drones
- **medium_fleet**: 50-500 drones
- **large_fleet**: 500+ drones

To use a preset:

```bash
export DECONFLICTION_PROFILE=small_fleet
python your_script.py
```

## Running the System

### Basic Usage

The system provides a Python API for deconfliction queries. Here's the basic workflow:

```python
from core.query_engine import DeconflictionEngine
from core.trajectory import Trajectory

# Initialize engine
engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)

# Create primary mission trajectory
primary = Trajectory(
    waypoints=[(0, 0, 10), (100, 0, 10), (100, 100, 10)],
    timings=[0.0, 50.0, 100.0],
    drone_id='delivery_drone'
)

# Create simulated traffic trajectories
traffic = [
    Trajectory([(0, 20, 10), (100, 20, 10)], [0, 100], 'traffic_1'),
    Trajectory([(50, 0, 10), (50, 100, 10)], [0, 100], 'traffic_2'),
]

# Query mission safety
result = engine.query_mission_safety(primary, traffic)

# Check result
if result['status'] == 'clear':
    print("✅ Mission is safe to proceed")
else:
    print("⚠️  Conflict detected - check details")
    print(f"Safety score: {result['overall_safety_score']:.2f}")
    print(f"Recommendation: {result['recommendation']}")
```

## Generating Scenarios

The system includes a comprehensive scenario generator for testing and validation.

### Generate All Scenarios

```bash
python trajectory_generator/trajectory_generator.py
```

This creates 7 predefined scenarios in the `scenarios/` directory:

- **clear.json**: Parallel safe paths
- **head_on.json**: Direct collision course
- **temporal_miss.json**: Same location, different times
- **close_approach.json**: Close parallel paths (warning level)
- **crossing.json**: Crossing paths with conflict
- **complex.json**: Multiple traffic drones
- **3d_altitude.json**: Altitude separation prevents conflict

### Interactive Scenario Viewer

```bash
python trajectory_generator/demo.py
```

This provides an interactive menu to:

- View scenario summaries
- Generate 3D visualizations
- Inspect waypoint data

### Custom Scenario Generation

```python
from trajectory_generator.trajectory_generator import TrajectoryGenerator

gen = TrajectoryGenerator()

# Generate specific scenario
scenario = gen.scenario_head_on()
gen.export_json('custom_head_on', scenario)
```

## Validation

The validation system tests the deconfliction engine against all generated scenarios.

### Run Full Validation

```bash
python validation_script.py
```

This will:

- Load all scenarios from `scenarios/`
- Run deconfliction analysis on each
- Generate validation reports
- Create 3D visualizations for each scenario
- Save results to `results/validation_report.txt`

### Validation Output

The validation report includes:

- Conflict detection accuracy
- Processing time metrics
- Safety score analysis
- Detailed per-scenario results
- Performance benchmarks

### Expected Results

For correctly implemented systems:

- **Accuracy**: >95% conflict detection accuracy
- **Processing Time**: <1 second per scenario
- **Safety Scores**: 1.0 for clear scenarios, <1.0 for conflicts

## Testing

The system includes comprehensive unit tests covering all components.

### Run All Tests

```bash
# Run tests with coverage
pytest test/ -v --cov=core --cov-report=html

# View coverage report
open htmlcov/index.html
```

### Run Specific Test Categories

```bash
# Spatial checks only
pytest test/test_spatial_check.py::TestSpatialCheck -v

# Query engine tests
pytest test/test_spatial_check.py::TestDeconflictionEngine -v

# Trajectory tests
pytest test/test_spatial_check.py::TestTrajectory -v
```

### Test Categories

| Category | Tests | Coverage |
|----------|-------|----------|
| Spatial Checks | 8 | Head-on, parallel, altitude separation |
| Temporal Checks | 3 | Overlap scenarios |
| Edge Cases | 7 | Boundary conditions, 3D/2D, stationary |
| Multi-Drone | 3 | Fleet checks, aggregation |
| Query Engine | 5 | Safety scoring, recommendations |
| Trajectory | 4 | Interpolation, bounds |
| **Total** | **30** | **>95%** |

## Visualization

The system provides multiple visualization options for analyzing deconfliction results.

### 3D Trajectory Visualization

```python
from visualization.visualization_3d import create_3d_visualization, save_visualization

# Create visualization
fig = create_3d_visualization(
    primary_trajectories=[primary],
    simulated_trajectories=traffic,
    conflict_details=result['details'],
    safety_radius=5.0,
    title="Deconfliction Analysis"
)

# Save to file
save_visualization(fig, "deconfliction_analysis.png")

# Display interactively
plt.show()
```

### Animation Generation

```python
# Generate 4D animation (3D + time)
from visualization.visualization_3d import create_animation

anim = create_animation(
    primary_trajectories=[primary],
    simulated_trajectories=traffic,
    conflict_details=result['details'],
    time_range=(0, 100),
    fps=10
)

anim.save('deconfliction_animation.gif')
```

### 4D Spatio-Temporal Animation

The system provides interactive 4D visualizations that animate trajectories over time in 3D space, allowing you to observe the temporal evolution of conflicts and safe separations.

```python
from visualization.visualization_4d import create_4d_visualization

# Create interactive 4D animator
animator = create_4d_visualization(
    primary_trajectories=[primary],
    simulated_trajectories=traffic,
    conflict_details=result['details'],
    time_range=(0, 100),  # Optional: auto-detected if None
    fps=10,               # Frames per second
    safety_radius=5.0     # For conflict zone visualization
)

# Start interactive animation with play/pause controls
animator.animate()
```

**Features:**

- **Interactive Controls**: Play/pause button and time slider for precise navigation
- **Real-time Animation**: Smooth animation showing drone positions evolving over time
- **Conflict Highlighting**: Conflict zones are automatically highlighted during conflict periods
- **Trajectory Traces**: Shows the path taken so far with faded lines
- **Multi-Drone Support**: Handles complex scenarios with multiple primary and traffic drones

**Visualization Elements:**

- **Primary Drones**: Blue points and light blue trajectory traces
- **Traffic Drones**: Red points and light red trajectory traces
- **Conflict Zones**: Orange wireframe spheres around conflict locations (visible during conflicts)
- **Time Display**: Current animation time shown in the plot title

**Integration with Workflow:**

The 4D visualization integrates seamlessly with the deconfliction analysis workflow:

```python
# 1. Run deconfliction analysis
result = engine.query_mission_safety(primary, traffic)

# 2. Create 4D visualization directly from results
animator = create_4d_visualization(
    primary_trajectories=[primary],
    simulated_trajectories=traffic,
    conflict_details=result['details']
)

# 3. Analyze spatio-temporal conflicts interactively
animator.animate()
```

This allows operators to:

- Visualize the exact timing and location of conflicts
- Understand how small timing changes affect safety
- Validate deconfliction recommendations visually
- Debug complex multi-drone scenarios

## API Usage Examples

### Basic Deconfliction Query

```python
from core.query_engine import DeconflictionEngine
from core.trajectory import Trajectory

# Initialize
engine = DeconflictionEngine(safety_radius=5.0)

# Create trajectories
primary = Trajectory(
    waypoints=[(0, 0, 0), (10, 0, 0)],
    timings=[0.0, 10.0],
    drone_id='drone_a'
)

traffic = [
    Trajectory([(5, 3, 0), (5, 3, 0)], [0, 10], 'drone_b'),
]

# Query
result = engine.query_mission_safety(primary, traffic)

# Result structure
{
    'status': 'conflict_detected',
    'primary_drone_id': 'drone_a',
    'num_conflicts': 1,
    'num_critical': 1,
    'num_warnings': 0,
    'overall_safety_score': 0.0,
    'recommendation': 'hold',
    'details': [...],
    'summary': 'Mission drone_a has CRITICAL conflicts...'
}
```

### Multi-Drone Fleet Check

```python
# Large fleet scenario
traffic_fleet = [
    Trajectory([(x, y, 10), (x+50, y, 10)], [0, 50], f'fleet_{i}')
    for i, (x, y) in enumerate([(0, 20), (25, 0), (50, 30), (75, 10)])
]

result = engine.query_mission_safety(primary, traffic_fleet)
print(f"Fleet conflicts: {result['num_conflicts']}")
```

### Trajectory Interpolation

```python
# Create trajectory
traj = Trajectory(
    waypoints=[(0, 0, 0), (10, 0, 0), (10, 10, 0)],
    timings=[0.0, 5.0, 10.0]
)

# Query position at any time
pos_at_2_5s = traj.interpolate_position(2.5)  # (5.0, 0.0, 0.0)
pos_at_7_5s = traj.interpolate_position(7.5)  # (10.0, 5.0, 0.0)

# Mission time bounds
t_start, t_end = traj.get_mission_window()  # (0.0, 10.0)
```

### Custom Safety Parameters

```python
# Different safety radius for different operations
engine_urban = DeconflictionEngine(safety_radius=10.0)  # Urban: more conservative
engine_rural = DeconflictionEngine(safety_radius=3.0)   # Rural: tighter spacing

# Different time sampling for performance
engine_fast = DeconflictionEngine(dt=0.05)    # 20Hz: more precise
engine_perf = DeconflictionEngine(dt=0.5)     # 2Hz: faster
```

## Troubleshooting

### Common Issues

#### Import Errors

**Problem:** `ModuleNotFoundError` when importing core modules

**Solution:**

```bash
# Ensure you're in the project root directory
cd /path/to/flytbase_deconfliction

# Check Python path
python -c "import sys; print(sys.path)"

# Add current directory to path if needed
export PYTHONPATH=$PYTHONPATH:$(pwd)
```

#### Tests Fail with Path Issues

**Problem:** Tests can't find scenario files

**Solution:**

```bash
# Run from project root
cd /path/to/flytbase_deconfliction
pytest test/

# Or set working directory
pytest test/ --rootdir=.
```

### Performance Issues

#### Slow Query Times

**Problem:** Deconfliction queries take too long

**Solutions:**

```yaml
# In parameters.yaml, increase dt for faster processing
deconfliction_service:
  dt: 0.5  # Increase from 0.1 (coarser time sampling)

# Enable bounding box optimization
scalability:
  enable_geohashing: true
  geohash_precision: 4  # Coarser spatial partitioning
```

#### Memory Usage High

**Problem:** Large number of drones causes memory issues

**Solution:**

```yaml
# Limit concurrent queries
deconfliction_service:
  max_missions_per_query: 100  # Reduce from 1000

# Enable caching
scalability:
  enable_redis_cache: true
  redis_ttl_seconds: 300
```

### Validation Failures

#### False Positives/Negatives

**Problem:** Conflict detection accuracy issues

**Debug:**

```python
# Enable detailed logging
import logging
logging.basicConfig(level=logging.DEBUG)

# Check individual conflict detection
from core.spatial_check import check_spatial_conflict
result = check_spatial_conflict(traj1, traj2, safety_radius=5.0)
print(f"Min distance: {result['min_distance']}")
print(f"Time of closest: {result['time_of_closest_approach']}")
```

#### Scenario Loading Errors

**Problem:** JSON scenarios fail to load

**Solution:**

```bash
# Validate JSON syntax
python -m json.tool scenarios/clear.json

# Regenerate scenarios
python trajectory_generator/trajectory_generator.py
```

### Configuration Issues

#### Parameters Not Taking Effect

**Problem:** Configuration changes ignored

**Solution:**

```python
# Check if file is being loaded
import yaml
with open('parameters.yaml') as f:
    config = yaml.safe_load(f)
    print(config['deconfliction_service']['safety_radius'])

# Restart any running services after config changes
```

## Examples

### Complete Workflow Example

```python
#!/usr/bin/env python3
"""
Complete deconfliction workflow example
"""

from core.query_engine import DeconflictionEngine
from core.trajectory import Trajectory
from visualization.visualization_3d import create_3d_visualization, save_visualization

def main():
    # Initialize engine
    engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)

    # Define mission
    primary = Trajectory(
        waypoints=[
            (0, 0, 10),    # Start
            (50, 0, 10),   # Midway
            (50, 50, 10),  # Turn
            (100, 50, 10)  # End
        ],
        timings=[0.0, 25.0, 50.0, 75.0],
        drone_id='delivery_mission'
    )

    # Define traffic (simulated drones)
    traffic = [
        # Crossing traffic
        Trajectory([(0, 30, 10), (100, 30, 10)], [0, 100], 'crossing_drone'),

        # Parallel traffic (safe)
        Trajectory([(0, 15, 10), (100, 15, 10)], [0, 100], 'parallel_drone'),

        # Hovering drone at intersection
        Trajectory([(50, 25, 10), (50, 25, 10)], [0, 100], 'hovering_drone')
    ]

    # Run deconfliction analysis
    print("🔍 Analyzing mission safety...")
    result = engine.query_mission_safety(primary, traffic)

    # Display results
    print(f"Status: {result['status']}")
    print(f"Safety Score: {result['overall_safety_score']:.2f}")
    print(f"Recommendation: {result['recommendation']}")
    print(f"Conflicts: {result['num_conflicts']} "
          f"(Critical: {result['num_critical']}, Warnings: {result['num_warnings']})")

    # Generate visualization
    print("📊 Generating visualization...")
    fig = create_3d_visualization(
        primary_trajectories=[primary],
        simulated_trajectories=traffic,
        conflict_details=result['details'],
        safety_radius=5.0,
        title=f"Mission Analysis: {result['status'].upper()}"
    )

    save_visualization(fig, "mission_analysis.png")
    print("✅ Analysis complete - visualization saved to mission_analysis.png")

if __name__ == "__main__":
    main()
```

### Batch Processing Example

```python
#!/usr/bin/env python3
"""
Batch process multiple scenarios
"""

import json
from pathlib import Path
from core.query_engine import DeconflictionEngine
from core.trajectory import Trajectory

def process_scenario(scenario_file: Path, engine: DeconflictionEngine):
    """Process a single scenario file."""
    with open(scenario_file) as f:
        data = json.load(f)

    # Create trajectories
    primary = Trajectory(
        waypoints=[(wp['x'], wp['y'], wp['z']) for wp in data['primary']['waypoints']],
        timings=[wp['time'] for wp in data['primary']['waypoints']],
        drone_id=data['primary']['drone_id']
    )

    traffic = []
    for drone_data in data['traffic']:
        traj = Trajectory(
            waypoints=[(wp['x'], wp['y'], wp['z']) for wp in drone_data['waypoints']],
            timings=[wp['time'] for wp in drone_data['waypoints']],
            drone_id=drone_data['drone_id']
        )
        traffic.append(traj)

    # Analyze
    result = engine.query_mission_safety(primary, traffic)

    return {
        'scenario': data['scenario'],
        'expected_conflict': data.get('expected_conflict', False),
        'actual_conflict': result['status'] == 'conflict_detected',
        'safety_score': result['overall_safety_score'],
        'processing_time': result.get('processing_time', 0)
    }

def main():
    engine = DeconflictionEngine(safety_radius=5.0)
    scenarios_dir = Path("scenarios")

    results = []
    for scenario_file in scenarios_dir.glob("*.json"):
        if scenario_file.name == "README.json":
            continue

        print(f"Processing {scenario_file.name}...")
        result = process_scenario(scenario_file, engine)
        results.append(result)

        status = "✓" if result['expected_conflict'] == result['actual_conflict'] else "✗"
        print(f"  {status} {result['scenario']}: "
              f"Expected={result['expected_conflict']}, "
              f"Actual={result['actual_conflict']}")

    # Summary
    correct = sum(1 for r in results if r['expected_conflict'] == r['actual_conflict'])
    accuracy = correct / len(results) if results else 0

    print(f"\nBatch processing complete: {accuracy:.1%} accuracy ({correct}/{len(results)})")

if __name__ == "__main__":
    main()
```

This comprehensive usage guide covers all aspects of the FlytBase Deconfliction System. For additional support, refer to the API documentation in `docs/API_REFERENCE.md` or create an issue in the repository.
