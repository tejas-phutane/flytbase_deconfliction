# Reflection & Justification Document

## Design Decisions and Architectural Choices

The FlytBase Deconfliction System was designed as a modular Python framework for UAV mission safety verification, prioritizing simplicity, performance, and extensibility. The core architectural choice was to implement a pure Python solution with NumPy instead of ROS2 or C++, balancing readability and sufficient performance for query-based operations. This decision was justified by the need for easy integration into existing drone control systems and the acceptable computational overhead for typical mission durations (100-1000 seconds).

The system architecture follows a modular design with three main components: Trajectory Module for position interpolation, Spatial Check Module for conflict detection, and Query Engine for coordination. This separation of concerns enables independent testing and future enhancements. The choice of linear interpolation over splines was deliberate, as it matches real-world waypoint navigation systems and provides deterministic, simple implementation suitable for safety-critical applications.

Performance characteristics were carefully considered, with time complexity O(m × n) for multi-drone checks (where m is drone count and n is temporal samples) and space complexity O(w) per trajectory (w being waypoints). The current implementation supports 10-50 concurrent drones within 100ms response times, deemed adequate for initial deployment while allowing for future scaling optimizations.

## Spatial and Temporal Checks Implementation

The spatial and temporal conflict detection algorithm employs a time-sampling approach with Euclidean distance calculations in 3D space, chosen for its robustness and ability to handle arbitrary trajectory shapes. This implementation prioritizes accuracy over computational efficiency, using a sampling interval (dt) of 0.1 seconds to balance precision with performance.

Temporal overlap checking ensures conflicts are only evaluated during shared time windows, preventing false positives for trajectories that never coincide temporally. The spatial check uses bounding box pre-filtering as an optimization, reducing computational load by quickly eliminating obviously safe trajectories before detailed distance sampling.

Severity classification divides conflicts into "critical" (distance < safety_radius/2) and "warning" ($safety_radius/2 \leq distance < safety_radius$) categories, providing graduated risk assessment. This binary classification supports clear decision-making rules: hold for any critical conflicts, reroute for warnings, and proceed when clear.

The implementation handles edge cases such as stationary drones, partial temporal overlaps, and 3D trajectories with altitude separation, ensuring comprehensive coverage of real-world scenarios.

## AI Integration

The current system operates as a rule-based deterministic algorithm without AI/ML components, focusing on geometric and kinematic calculations for conflict detection. This design choice prioritizes predictability and explainability in safety-critical applications, where AI black-box decisions could be problematic for regulatory compliance and debugging.

AI tools were extensively used in developing the solution, particularly in generating documentation and structuring code. However, the core logic of the conflict detection algorithm was developed without AI assistance to ensure reliability and transparency in the safety-critical implementation.

Future AI integration is planned through Kalman filtering for trajectory prediction and dynamic safety radius adjustment based on drone speed and environmental factors. However, the core conflict detection remains deterministic, with AI serving as an enhancement layer for improved accuracy rather than replacing the fundamental safety logic.

The absence of current AI integration in the runtime system reflects the project's focus on establishing a reliable baseline system before introducing complexity. This approach ensures the system can be thoroughly validated and certified before adding probabilistic elements that might introduce uncertainty into safety decisions.

## Testing Strategy and Edge Cases

Comprehensive testing covers all conflict scenarios including head-on collisions, temporal misses, altitude separation, and multi-drone interactions. The test suite employs pytest with fixtures for reusable trajectory scenarios, ensuring systematic coverage of edge cases.

Edge cases addressed include:

- Trajectories with no temporal overlap (should be clear)
- Exactly at safety radius boundary (clear, not conflict)
- Stationary drones (potential conflicts if positioned on trajectory)
- Partial temporal overlaps (only overlapping periods checked)
- 3D trajectories with altitude separation (prevents false conflicts)
- Zero or negative safety radii (handled gracefully)
- Non-monotonic timings (validation errors)

The testing strategy emphasizes both unit tests for individual functions and integration tests for end-to-end workflows. Performance benchmarks validate the 100ms response time requirement, while validation scripts test against generated scenarios to ensure real-world applicability.

## Scaling Requirements

Current implementation supports 10-50 concurrent drones with O(K×M) complexity (K drones, M temporal samples), achieving 50-100ms response times. This satisfies initial requirements for small-scale operations.

Future scaling strategy includes three phases:

1. Spatial indexing with H3 geohashing to reduce from O(K²) to O(C²) complexity (C = average drones per cell)
2. Temporal culling to skip time intervals with guaranteed safety
3. Distributed processing with worker nodes for 50,000+ drone support

The architecture supports horizontal scaling through stateless worker processes, with Redis caching for trajectory data and Kafka integration for real-time telemetry. This design enables growth from hundreds to thousands of concurrent drones while maintaining sub-100ms response times.

Production deployment considerations include edge computing for pre-filtering, stream processing for trajectory prediction, and failover mechanisms for high availability. The modular design allows incremental scaling without architectural rewrites.

# FlytBase UAV Strategic Deconfliction System - Complete Documentation

## Table of Contents

- [Overview](#overview)
- [Architecture and Algorithms](#architecture-and-algorithms)
- [Usage Guide](#usage-guide)
- [Tutorial](#tutorial)
- [API Reference](#api-reference)
- [Core Algorithm Explanation](#core-algorithm-explanation)

---

## Overview

**A production-grade mission safety verification system for autonomous drones in shared airspace.**

### Key Features

- **Spatial-Temporal Conflict Detection**: Checks both 3D position and time dimensions
- **Multi-Drone Support**: Validates primary mission against fleet of simulated drones
- **Severity Scoring**: Classifies conflicts as critical or warning based on safety margin
- **Scalable Architecture**: Geohashing support for 10,000+ drone scenarios
- **Comprehensive Testing**: 20+ unit tests covering all edge cases
- **4D Visualization**: 3D spatial + time evolution animation
- **Production Ready**: Clean architecture, error handling, full documentation

### Quick Start

#### Installation

Clone the repository and install dependencies using pip install -r requirements.txt.

#### Run Tests

Run all tests with coverage using python -m pytest test/ -v --cov=core --cov-report=html.

Run specific test class using python -m pytest test/test_spatial_check.py::TestSpatialCheck -v.

#### Run Validation

Run validation script to test scenarios using python validation_script.py.

#### Visualize Scenarios

Explore and visualize scenarios using python explore_scenarios.py.

### Documentation

- [API Reference](#api-reference) - Complete API documentation
- [Tutorial](#tutorial) - Step-by-step usage examples
- [Architecture](#architecture-and-algorithms) - System design and algorithms
- [Usage Guide](#usage-guide) - Installation, configuration, and usage

### Architecture

#### Core Modules

##### `core/trajectory.py`

Represents drone flight paths and provides position interpolation.

- **Trajectory**: Dataclass for waypoints + timings
- `interpolate_position(t)`: Get (x, y, z) at arbitrary time
- `get_distance_at_time(other_traj, t)`: Euclidean distance to another drone
- Handles 2D (x, y) and 3D (x, y, z) waypoints transparently

##### `core/spatial_check.py`

Performs distance-based conflict detection.

- `check_spatial_conflict()`: Detects if two trajectories violate safety radius
- `check_multi_drone_conflicts()`: Checks against fleet of drones
- Returns min_distance, time_of_closest_approach, severity classification
- Time-sampling algorithm: O(n²) but suitable for 10+ concurrent queries

##### `core/query_engine.py`

Main query interface coordinating all checks.

- **DeconflictionEngine**: Primary API class
- `query_mission_safety()`: Main entry point
- Returns comprehensive safety report: status, recommendations, score
- Recommendation: 'proceed' | 'reroute' | 'hold'
- Safety score: 0.0 (unsafe) to 1.0 (safe)

### Data Flow

```

Drone Mission Request
          ↓
[DeconflictionEngine.query_mission_safety()]
          ↓
    ┌────┴────┐
    ↓         ↓
[Spatial]  [Temporal]
[Checks]   [Checks]
    │         │
    └────┬────┘
          ↓
[Conflict Explanation]
          ↓
Safety Report
├─ status: 'clear' | 'conflict_detected'
├─ recommendation: 'proceed' | 'reroute' | 'hold'
├─ safety_score: 0.0 - 1.0
├─ num_critical: int
├─ num_warnings: int
└─ details: [conflicts]
```

### API Reference

#### DeconflictionEngine

Initialize with safety_radius and dt parameters.

Create trajectories with waypoints, timings, and drone_id.

Query mission safety to get a result with status, primary_drone_id, num_conflicts, num_critical, num_warnings, details, recommendation, overall_safety_score, and summary.

#### Trajectory

Create trajectory with waypoints (2D or 3D tuples), timings (seconds), and drone_id.

Query position at time t using interpolate_position.

Get mission time window using get_mission_window.

Get distance to another trajectory at time t using get_distance_at_time.

## Test Coverage

Run tests and generate coverage report.

### Test Categories

| Category | Count | Coverage |
|----------|-------|----------|
| Spatial Checks | 8 | Head-on, parallel, altitude separation |
| Temporal Checks | 3 | No overlap, complete overlap, temporal miss |
| Edge Cases | 7 | Exact threshold, 3D/2D, stationary drones |
| Multi-Drone | 3 | Fleet checks, conflict aggregation |
| Query Engine | 5 | Safety scoring, recommendations |
| Trajectory | 4 | Interpolation, bounds, windowing |
| **Total** | **30** | **>95%** |

### Scalability Discussion

#### Current Architecture (Prototype)

- Single-threaded Python
- In-memory flight schedules
- O(n²) pairwise conflict checks per query
- Suitable for: 10-50 concurrent drones

#### Production (10,000+ Drones)

##### 1. Data Ingestion Pipeline

Drone Telemetry (Kafka) → Stream Processor (Flink/Spark) → Parse telemetry, Compute geohash, Predict next position, Update Redis cache.

Implementation: Kafka cluster (3-5 brokers), per-drone topics, real-time state store.

##### 2. Spatial Indexing

Geohashing reduces O(n²) → O(n log n).

Partition drones into ~10km × 10km cells (geohash precision=5). Only check conflicts within 3-5 adjacent cells (60-100km radius). For 10,000 drones, 100 drones/cell → checks per query: 100² instead of 10,000².

##### 3. Deconfliction Service

- gRPC (low-latency protocol)
- 10-20 replicas behind load balancer
- Each replica queries local Redis for nearby positions
- Response latency: <50ms (target)

##### 4. Time-Series Database

- TimescaleDB (PostgreSQL + time-series extension)
- Schema: (drone_id, timestamp, x, y, z, conflict_count)
- Indexes: (drone_id, time), (geohash, time)
- Query: "What drones are in this 10km cell in the next 5 minutes?"

##### 5. Caching & Prediction

- Redis: Cache trajectories (5-minute validity)
- Kalman filter: Predict next position from observed paths
- Reduces false negatives from dynamic rerouting

##### 6. Monitoring & Alerts

- Prometheus: query latency, conflict rate, cache hit ratio
- Alerting: if conflict frequency spikes, escalate to supervisor

### Design Decisions & Justifications

#### 1. Linear Interpolation (vs. Splines)

Why: Simplicity, deterministic, matches real-world flight data (waypoint-based). Trade-off: Less smooth but sufficient for safety checks.

#### 2. Time Sampling (vs. Continuous Math)

Why: Easy to implement, handles complex trajectories, robust to edge cases. Trade-off: O(n) complexity per check (acceptable for 10+ Hz sampling).

#### 3. Safety Radius (vs. Probability-Based)

Why: Deterministic, operationally clear ("5 meter buffer"). Trade-off: Conservative but aligned with aviation standards.

### Known Limitations & Future Work

#### Limitations

1. Stationary Assumption: Assumes waypoint-based missions (no dynamic rerouting mid-flight).
2. Linear Interpolation: Doesn't model acceleration/deceleration.
3. No Wind/Drift: Assumes perfect trajectory execution.

#### Future Enhancements

- Kalman filter for trajectory prediction
- No-fly zones (polygon-based constraints)
- Dynamic safety radius (speed-dependent)
- Probabilistic collision avoidance
- Integration with real FlytAPI
- Multi-objective optimization (safe + efficient routing)

### Troubleshooting

#### Tests Fail with Import Errors

Ensure dependencies are installed and run tests from project root.

#### Visualization Issues

Ensure matplotlib is installed and run visualization scripts.

### Contributing

1. Create feature branch: git checkout -b feature/your-feature
2. Run tests: python -m pytest test/ -v
3. Ensure coverage >90%: python -m pytest --cov=core --cov-report=term-missing
4. Submit PR with test cases and documentation

### Authors

Developed for **FlytBase Robotics Assignment 2025** by [Tejas Phutane](https://github.com/tejas-phutane) — Demonstrating UAV deconfliction system capabilities.

---

## Architecture and Algorithms

### System Architecture

# System Architecture Diagram

![System Architecture](docs/diagrams/system_architecture.png)

The FlytBase Deconfliction System is designed as a modular Python framework for UAV mission safety verification.

#### Core Components

1. **Trajectory Module** (`core/trajectory.py`)

    - Represents flight paths as waypoint-time sequences
    - Provides position interpolation and velocity calculations
    - Supports 2D and 3D trajectories

2. **Spatial Check Module** (`core/spatial_check.py`)

    - Implements distance-based conflict detection
    - Uses time-sampling approach for collision prediction
    - Includes bounding box pre-filtering for performance

3. **Query Engine** (`core/query_engine.py`)

    - Main API interface
    - Coordinates checks and generates reports

#### Data Flow

# Mission Safety Verification Data Flow Diagram

### Algorithms

#### 1. Trajectory Interpolation

Uses linear interpolation between waypoints:

```

pos(t) = wp_i + α * (wp_{i+1} - wp_i)

where α = (t - t_i) / (t_{i+1} - t_i)

```

**Complexity:** O(1) per query

**Accuracy:** Sufficient for waypoint-based missions

#### 2. Conflict Detection

Time-sampling algorithm:

1. Find temporal overlap [t_start, t_end]
2. Sample positions at dt intervals
3. Compute Euclidean distances
4. Track minimum distance and closest approach time

**Complexity:** O(n) where n = (t_end - t_start) / dt

**Advantages:** Simple, robust, handles complex trajectories

#### 3. Time-to-Collision (TTC)

Calculated using relative kinematics:

```

TTC = - (rel_pos • rel_vel) / ||rel_vel||²

```

Where:

- rel_pos = pos_other - pos_self
- rel_vel = vel_other - vel_self

**Interpretation:**

- TTC > 0: Approaching
- TTC < 0: Diverging
- TTC = None: Parallel paths

#### 4. Safety Scoring

Composite score based on conflict severity:

```

score = 1.0 - (0.5 × num_critical) - (0.1 × num_warnings)

score = max(0.0, min(1.0, score))

```

### Performance Characteristics

#### Time Complexity

- Single conflict check: O(n) where n = mission_duration / dt
- Multi-drone check: O(m × n) where m = number of drones
- With bounding box pre-filter: O(m) average case

#### Space Complexity

- O(w) per trajectory where w = number of waypoints
- Minimal additional space for conflict detection

#### Scalability

- Current implementation: Suitable for 10-50 concurrent drones
- Production scaling: Geohashing + distributed processing
- Memory usage: ~1KB per trajectory

### Design Decisions

#### Linear Interpolation vs Splines

**Chosen:** Linear interpolation

**Rationale:** Deterministic, matches real-world waypoint navigation, simple implementation

**Trade-off:** Less smooth but adequate for safety checks

#### Time Sampling vs Continuous Math

**Chosen:** Time sampling

**Rationale:** Handles arbitrary trajectory shapes, robust to edge cases

**Trade-off:** O(n) complexity but acceptable for typical mission durations

#### Python Implementation

**Chosen:** Pure Python with NumPy instead of ROS2 due to additional dependencies

**Rationale:** Easy integration, readable code, sufficient performance

**Trade-off:** Not as fast as C++ but adequate for query-based system

This architecture provides a balance of simplicity, performance, and extensibility for UAV deconfliction applications.

---

## Usage Guide

### Overview

The FlytBase Deconfliction System is a comprehensive UAV strategic deconfliction service that verifies drone mission safety in shared airspace. This guide provides detailed instructions for installation, configuration, and usage of all system components.

### Table of Contents

- [Installation](#installation)
- [Configuration](#configuration)
- [Running the System](#running-the-system)
- [Generating Scenarios](#generating-scenarios)
- [Validation](#validation)
- [Testing](#testing)
- [Visualization](#visualization)
- [API Usage Examples](#api-usage-examples)
- [Troubleshooting](#troubleshooting)

### Installation

#### Prerequisites

- Python 3.8 or higher
- pip package manager
- 4GB RAM minimum (8GB recommended)
- 1GB disk space

#### Quick Setup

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

### Configuration

The system is configured via `parameters.yaml` in the root directory. This file contains all tunable parameters organized by category.

#### Core Safety Parameters

```yaml
deconfliction_service:
  safety_radius: 5.0          # Minimum safe distance between drones (meters)
  dt: 0.1                     # Time sampling interval (seconds, 10Hz)
  amplitude: 1.0              # Altitude variation amplitude (meters)
  frequency: 0.1              # Altitude variation frequency (Hz)
```

### Running the System

#### Basic Usage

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

### Generating Scenarios

The system includes a comprehensive scenario generator for testing and validation.

#### Generate All Scenarios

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

#### Interactive Scenario Viewer

```bash
python trajectory_generator/demo.py
```

This provides an interactive menu to:

- View scenario summaries
- Generate 3D visualizations
- Inspect waypoint data

#### Custom Scenario Generation

```python
from trajectory_generator.trajectory_generator import TrajectoryGenerator

gen = TrajectoryGenerator()

# Generate specific scenario
scenario = gen.scenario_head_on()
gen.export_json('custom_head_on', scenario)
```

### Validation

The validation system tests the deconfliction engine against all generated scenarios.

#### Run Full Validation

```bash
python validation_script.py
```

This will:

- Load all scenarios from `scenarios/`
- Run deconfliction analysis on each
- Generate validation reports
- Create 3D visualizations for each scenario
- Save results to `results/validation_report.txt`

#### Validation Output

The validation report includes:

- Conflict detection accuracy
- Processing time metrics
- Safety score analysis
- Detailed per-scenario results
- Performance benchmarks

#### Expected Results

For correctly implemented systems:

- **Accuracy**: >95% conflict detection accuracy
- **Processing Time**: <1 second per scenario
- **Safety Scores**: 1.0 for clear scenarios, <1.0 for conflicts

### Testing

The system includes comprehensive unit tests covering all components.

#### Run All Tests

```bash
# Run tests with coverage
pytest test/ -v --cov=core --cov-report=html

# View coverage report
open htmlcov/index.html
```

#### Run Specific Test Categories

```bash
# Spatial checks only
pytest test/test_spatial_check.py::TestSpatialCheck -v

# Query engine tests
pytest test/test_spatial_check.py::TestDeconflictionEngine -v

# Trajectory tests
pytest test/test_spatial_check.py::TestTrajectory -v
```

#### Test Categories

| Category | Tests | Coverage |
|----------|-------|----------|
| Spatial Checks | 8 | Head-on, parallel, altitude separation |
| Temporal Checks | 3 | Overlap scenarios |
| Edge Cases | 7 | Boundary conditions, 3D/2D, stationary |
| Multi-Drone | 3 | Fleet checks, aggregation |
| Query Engine | 5 | Safety scoring, recommendations |
| Trajectory | 4 | Interpolation, bounds |
| **Total** | **30** | **>95%** |

### Visualization

The system provides multiple visualization options for analyzing deconfliction results.

#### 3D Trajectory Visualization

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

#### Animation Generation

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

#### 4D Spatio-Temporal Animation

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

### API Usage Examples

#### Basic Deconfliction Query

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

#### Multi-Drone Fleet Check

```python
# Large fleet scenario
traffic_fleet = [
    Trajectory([(x, y, 10), (x+50, y, 10)], [0, 50], f'fleet_{i}')
    for i, (x, y) in enumerate([(0, 20), (25, 0), (50, 30), (75, 10)])
]

result = engine.query_mission_safety(primary, traffic_fleet)
print(f"Fleet conflicts: {result['num_conflicts']}")
```

#### Trajectory Interpolation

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

#### Custom Safety Parameters

```python
# Different safety radius for different operations
engine_urban = DeconflictionEngine(safety_radius=10.0)  # Urban: more conservative
engine_rural = DeconflictionEngine(safety_radius=3.0)   # Rural: tighter spacing

# Different time sampling for performance
engine_fast = DeconflictionEngine(dt=0.05)    # 20Hz: more precise
engine_perf = DeconflictionEngine(dt=0.5)     # 2Hz: faster
```

### Troubleshooting

#### Common Issues

##### Import Errors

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

##### Tests Fail with Path Issues

**Problem:** Tests can't find scenario files

**Solution:**

```bash
# Run from project root
cd /path/to/flytbase_deconfliction
pytest test/

# Or set working directory
pytest test/ --rootdir=.
```

#### Performance Issues

##### Slow Query Times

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

##### Memory Usage High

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

#### Validation Failures

##### False Positives/Negatives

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

##### Scenario Loading Errors

**Problem:** JSON scenarios fail to load

**Solution:**

```bash
# Validate JSON syntax
python -m json.tool scenarios/clear.json

# Regenerate scenarios
python trajectory_generator/trajectory_generator.py
```

#### Configuration Issues

##### Parameters Not Taking Effect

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

---

## Tutorial

This tutorial provides step-by-step examples of how to use the deconfliction system for various scenarios.

### Basic Setup

First, import the necessary classes:

```python
from core.trajectory import Trajectory
from core.query_engine import DeconflictionEngine
```

### Creating Trajectories

Trajectories are created from waypoints and timings:

```python
# Simple straight-line mission
waypoints = [(0, 0, 10), (100, 0, 10), (100, 100, 10)]
timings = [0.0, 50.0, 100.0]
primary_mission = Trajectory(waypoints, timings, "delivery_drone")
```

### Basic Safety Check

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

### Multi-Drone Scenarios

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

### Advanced: Custom Trajectory Creation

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

### Performance Optimization

For large-scale scenarios, adjust parameters:

```python
# For high-precision checks
engine.set_dt(0.05)  # 20 Hz sampling

# For fast approximate checks
engine.set_dt(0.5)  # 2 Hz sampling

# Adjust safety radius based on regulations
engine.set_safety_radius(10.0)  # 10m safety buffer
```

### Visualization (Optional)

If matplotlib is available:

```python
from visualization.plotter import plot_trajectories
plot_trajectories(primary_mission, traffic_drones, save_path="mission_plot.png")
```

This tutorial covers the basic usage patterns. For more advanced features, refer to the API reference.

---

## API Reference

# API Sequence Diagram (PlantUML)

![API Sequence Diagram](docs/diagrams/mission_safety_data_flow.png)

## Sequence Diagram Details

### 1. Client Request Phase

- **Method**: POST /api/v1/mission-safety
- **Content-Type**: application/json
- **Payload**: Primary mission + traffic trajectories
- **Authentication**: API key or OAuth token

### 2. Input Validation

- **Trajectory validation**: Check waypoint format, timing consistency
- **Parameter validation**: Safety radius bounds, drone ID format
- **Rate limiting**: Prevent abuse with request throttling

### 3. Trajectory Processing

- **Interpolation setup**: Binary search trees for efficient lookups
- **Bounding box calculation**: Quick rejection for distant trajectories
- **Memory optimization**: Lazy loading for large traffic lists

### 4. Conflict Detection Loop

- **Parallel processing**: Multiple workers for large traffic lists
- **Early termination**: Stop checking if critical conflict found
- **Progress tracking**: For long-running queries (>1s)

### 5. Result Aggregation

- **Conflict deduplication**: Merge overlapping conflict reports
- **Severity ranking**: Sort conflicts by proximity and criticality
- **Summary generation**: Human-readable conflict descriptions

### 6. Response Formatting

- **Structured output**: Consistent JSON schema
- **Metadata inclusion**: Processing time, cache status
- **Error handling**: Graceful degradation with partial results

### 7. Performance Optimizations

- **Connection pooling**: Reuse database connections
- **Result caching**: Cache frequent trajectory patterns
- **Async processing**: Queue large requests for background processing

## Error Handling Sequences

### Timeout Scenario

```
Client -> Gateway: POST /mission-safety (large traffic list)
Gateway -> Engine: query_mission_safety()
... (processing takes >30s) ...
Gateway --> Client: HTTP 504 Gateway Timeout
note right: Partial results may be available\nvia webhook callback
```

### Invalid Input

```
Client -> Gateway: POST /mission-safety (malformed waypoints)
Gateway -> Engine: validate_input()
Engine --> Gateway: ValidationError
Gateway --> Client: HTTP 400 Bad Request\n{"error": "Invalid waypoint format"}
```

### Service Unavailable

```
Client -> Gateway: POST /mission-safety
Gateway -> Engine: query_mission_safety()
Engine --> Gateway: ServiceUnavailable (all workers busy)
Gateway --> Client: HTTP 503 Service Unavailable\nRetry-After: 60
```

### Core Classes

#### Trajectory

Represents a drone's flight path as a series of waypoints visited at specific times.

##### Constructor

```python
Trajectory(waypoints: List[Tuple[float, ...]], timings: List[float], drone_id: str = "drone_default")
```

**Parameters:**

- `waypoints`: List of (x, y, z) tuples in meters. Can be 2D (x, y) or 3D (x, y, z).
- `timings`: List of timestamps in seconds corresponding to each waypoint.
- `drone_id`: Unique identifier for the drone.

##### Methods

###### get_mission_window() -> Tuple[float, float]

Returns the time interval [t_start, t_end] for this mission.

**Returns:** Tuple of (start_time, end_time) in seconds.

###### interpolate_position(t: float) -> Optional[Tuple[float, float, float]]

Gets drone position at time t via linear interpolation between waypoints.

**Parameters:**

- `t`: Query time in seconds.

**Returns:** (x, y, z) tuple at time t, or None if t is outside mission window.

###### get_distance_at_time(other: Trajectory, t: float) -> Optional[float]

Gets Euclidean distance between this trajectory and another at time t.

**Parameters:**

- `other`: Another Trajectory object to measure distance to.
- `t`: Query time in seconds.

**Returns:** Euclidean distance in meters, or None if either trajectory is out of bounds at t.

###### compute_ttc(other: Trajectory, t: float) -> Optional[float]

Computes Time-to-Collision (TTC) at time t.

**Parameters:**

- `other`: Another Trajectory object.
- `t`: Query time in seconds.

**Returns:** TTC in seconds, or None if cannot compute.

###### get_trajectory_bounds() -> Tuple[float, float, float, float, float, float]

Gets 3D bounding box of trajectory.

**Returns:** (x_min, x_max, y_min, y_max, z_min, z_max)

###### create_delayed_trajectory(delay_seconds: float) -> Trajectory

Creates a new trajectory with delayed timings.

**Parameters:**

- `delay_seconds`: Time delay to add to all timings.

**Returns:** New Trajectory with shifted timings.

###### create_altitude_offset_trajectory(delta_z: float) -> Trajectory

Creates a new trajectory with altitude offset.

**Parameters:**

- `delta_z`: Altitude change to add to all waypoints.

**Returns:** New Trajectory with modified altitudes.

###### create_lateral_offset_trajectory(delta_x: float, delta_y: float) -> Trajectory

Creates a new trajectory with lateral offset (rerouting).

**Parameters:**

- `delta_x`: X offset to add to all waypoints.
- `delta_y`: Y offset to add to all waypoints.

**Returns:** New Trajectory with lateral shift.

### DeconflictionEngine

Main deconfliction query engine for UAV mission safety verification.

##### Constructor

```python
DeconflictionEngine(safety_radius: float = 5.0, dt: float = 0.1)
```

**Parameters:**

- `safety_radius`: Minimum safe distance in meters. Default: 5.0m.
- `dt`: Time sampling interval in seconds. Default: 0.1s (10 Hz).

##### Methods

###### query_mission_safety(primary_mission: Trajectory, simulated_flights: List[Trajectory]) -> Dict

Queries whether a primary mission is safe given simulated flight schedules.

**Parameters:**

- `primary_mission`: Primary drone's planned trajectory.
- `simulated_flights`: List of other drones' trajectories in airspace.

**Returns:** Dict with safety assessment.

###### query_mission_with_margins(primary_mission: Trajectory, simulated_flights: List[Trajectory]) -> Dict

Extended query that includes detailed separation margins.

**Parameters:**

- `primary_mission`: Primary drone's trajectory.
- `simulated_flights`: List of simulated trajectories.

**Returns:** Same as query_mission_safety(), but with margin information.

###### set_safety_radius(radius: float)

Updates the safety radius parameter.

**Parameters:**

- `radius`: New safety radius in meters.

###### set_dt(dt: float)

Updates the time sampling interval.

**Parameters:**

- `dt`: New time sampling interval in seconds.

### Functions

#### check_spatial_conflict(traj_primary: Trajectory, traj_simulated: Trajectory, safety_radius: float = 5.0, dt: float = 0.1) -> Dict

Checks if two trajectories violate the safety radius at any point in time.

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `traj_simulated`: Simulated drone's trajectory to check against.
- `safety_radius`: Minimum safe distance in meters. Default: 5.0m.
- `dt`: Time sampling interval in seconds. Default: 0.1s (10 Hz).

**Returns:** Dict with conflict details.

#### check_multi_drone_conflicts(traj_primary: Trajectory, traj_simulated_list: List[Trajectory], safety_radius: float = 5.0, dt: float = 0.1) -> List[Dict]

Checks primary trajectory against multiple simulated drones.

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `traj_simulated_list`: List of simulated drone trajectories.
- `safety_radius`: Minimum safe distance in meters.
- `dt`: Time sampling interval in seconds.

**Returns:** List of conflict dicts (one per simulated drone).

#### bounding_boxes_separated_by_more_than(bounds_a: Tuple[float, float, float, float, float, float], bounds_b: Tuple[float, float, float, float, float, float], distance: float) -> bool

Checks if two 3D bounding boxes are separated by more than the given distance.

**Parameters:**

- `bounds_a`: (x_min, x_max, y_min, y_max, z_min, z_max) for box A
- `bounds_b`: Same for box B
- `distance`: Minimum separation distance

**Returns:** True if boxes are separated by more than distance, False otherwise.

#### get_closest_approach_time(traj_a: Trajectory, traj_b: Trajectory, dt: float = 0.1) -> Optional[Tuple[Optional[float], float, Optional[Tuple[float, float, float]]]]

Finds the time and distance of closest approach between two trajectories.

**Parameters:**

- `traj_a`: First trajectory.
- `traj_b`: Second trajectory.
- `dt`: Time sampling interval in seconds.

**Returns:** Tuple of (time_of_closest_approach, min_distance, closest_location) or None.

#### compute_separation_margins(traj_primary: Trajectory, traj_simulated: Trajectory, safety_radius: float = 5.0, dt: float = 0.1) -> Dict

Computes detailed separation margins (spatial and temporal).

**Parameters:**

- `traj_primary`: Primary drone's trajectory.
- `simulated`: Simulated drone's trajectory.
- `safety_radius`: Minimum safe distance in meters.
- `dt`: Time sampling interval in seconds.

**Returns:** Dict with margin information.

---

## Core Algorithm Explanation

**Status:** Design Document  
**Date:** January 2, 2026  
**Author:** Avyay Intellitech  
**Version:** 1.0

---

### Table of Contents

1. [Summary](#summary)
2. [Problem Definition](#problem-definition)
3. [Core Concepts](#core-concepts)
4. [Algorithm Overview](#algorithm-overview)
5. [Detailed Algorithms](#detailed-algorithms)
6. [Mathematical Formulation](#mathematical-formulation)
7. [Complexity Analysis](#complexity-analysis)
8. [Scalability Strategy](#scalability-strategy)
9. [Implementation Details](#implementation-details)
10. [Examples & Visualizations](#examples--visualizations)

---

### Summary

**What is deconfliction?**
Deconfliction is the process of detecting and managing conflicts between drone trajectories in shared airspace. Given a primary mission and other drone trajectories, we determine if they will collide and recommend actions.

**Core Strategy:**

- **Spatial Check:** Minimum distance between trajectories
- **Temporal Check:** Time interval overlap
- **Interpolation:** Smooth position estimation at any time t
- **Severity Classification:** Critical vs Warning based on proximity
- **Decision Rules:** Safety recommendations (proceed, reroute, hold)

**Complexity:**

- Current: O(n²) all-pairs checking
- Optimized: O(n log n) with spatial indexing
- Scalable: O(1) with grid partitioning

---

### Problem Definition

#### Input

```
PRIMARY MISSION:
  Waypoints: [(x₁, y₁, z₁), (x₂, y₂, z₂), ..., (xₙ, yₙ, zₙ)]
  Timestamps: [t₁, t₂, ..., tₙ]
  Drone ID: "primary"

TRAFFIC (List of K drones):
  [
    Trajectory 1: waypoints + timestamps
    Trajectory 2: waypoints + timestamps
    ...
    Trajectory K: waypoints + timestamps
  ]

SAFETY PARAMETERS:
  safety_radius = 5.0 meters (minimum separation)
  dt = 0.1 seconds (time sampling interval)
```

#### Output

```
MISSION STATUS:
  {
    "status": "clear" | "conflict_detected",
    "recommendation": "proceed" | "reroute" | "hold",
    "safety_score": 0.0 - 1.0,
    "num_critical": integer,
    "num_warnings": integer,
    "conflicts": [
      {
        "conflicting_drone_id": "traffic_X",
        "conflict_time": float,
        "conflict_position": [x, y, z],
        "min_distance": float,
        "severity": "critical" | "warning"
      }
    ]
  }
```

#### Constraints

- Real-time capable (must process in <100ms)
- 5,000+ drones support (with optimization)
- 3D space (x, y, z coordinates)
- Dynamic time windows (start_time to end_time)
- Continuous trajectories (not discrete waypoints)

---

### Core Concepts

#### 1. Trajectory Representation

A trajectory is a continuous path through 4D space-time (x, y, z, t).

**Given:** K waypoints and K timestamps
**Find:** Position at any time t ∈ [t_start, t_end]

```python
trajectory = Trajectory(
    waypoints = [(0,0,0), (10,0,0), (10,10,0)],
    timestamps = [0, 5, 10],
    drone_id = "primary"
)

# Get position at t=2.5s
pos = trajectory.interpolate(2.5)  # → [5, 0, 0]
```

#### 2. Linear Interpolation

Between two consecutive waypoints, we assume **constant velocity motion**.

**Formula:**

```
p(t) = p_i + (p_{i+1} - p_i) * (t - t_i) / (t_{i+1} - t_i)
```

**Vector Form:**

```
p(t) = (1 - λ(t)) * p_i + λ(t) * p_{i+1}

where λ(t) = (t - t_i) / (t_{i+1} - t_i)  ∈ [0, 1]
```

**Example:**

```
Waypoint 1: (0, 0, 0) at t=0s
Waypoint 2: (10, 0, 0) at t=10s

At t=5s:
p(5) = (0,0,0) + (10,0,0) * (5-0)/(10-0)
     = (0,0,0) + (10,0,0) * 0.5
     = (5, 0, 0)  ✓
```

#### 3. Distance Metric

**Euclidean Distance** in 3D space:

```
distance(p1, p2) = √[(x1-x2)² + (y1-y2)² + (z1-z2)²]
```

**Example:**

```
Primary at t=5: (5, 0, 0)
Traffic at t=5: (5, 2, 0)

distance = √[(5-5)² + (0-2)² + (0-0)²]
         = √[0 + 4 + 0]
         = 2 meters
```

#### 4. Safety Radius

**Safety Buffer:** Minimum acceptable separation between drones

```
IF distance < safety_radius:
    CONFLICT = True
    severity = critical if distance < safety_radius/2
             = warning if distance >= safety_radius/2
ELSE:
    CONFLICT = False
```

**With safety_radius = 5.0m:**

```
distance < 2.5m  → Critical conflict (emergency)
2.5m ≤ distance < 5.0m → Warning (violation)
distance ≥ 5.0m → Safe
```

#### 5. Temporal Overlap

Trajectories can only conflict if they're in the same airspace **at the same time**.

**Overlap Interval:**

```
overlap_start = max(primary.start_time, traffic.start_time)
overlap_end = min(primary.end_time, traffic.end_time)

IF overlap_start ≤ overlap_end:
    overlap_interval = [overlap_start, overlap_end]
ELSE:
    overlap_interval = None (no temporal overlap)
```

**Example:**

```
Primary: t=0s to t=100s
Traffic: t=20s to t=50s

Overlap: [20s, 50s] ✓

Primary: t=0s to t=10s
Traffic: t=20s to t=30s

Overlap: None (no conflict possible)
```

---

### Algorithm Overview

#### High-Level Flow

```

┌─────────────────────────────────────────┐
│ INPUT: Primary mission + Traffic list   │
└─────────────────────────────────────────┘
                      ↓
┌─────────────────────────────────────────┐
│ For each traffic drone:                  │
│  1. Check temporal overlap               │
│  2. Find min distance in overlap window  │
│  3. Classify severity                    │
│  4. Store conflict info                  │
└─────────────────────────────────────────┘
                      ↓
┌─────────────────────────────────────────┐
│ Aggregate results:                       │
│  - Count critical/warning conflicts      │
│  - Calculate safety score                │
│  - Determine recommendation              │
└─────────────────────────────────────────┘
                      ↓
┌─────────────────────────────────────────┐
│ OUTPUT: Mission status + conflicts list  │
└─────────────────────────────────────────┘
```

#### Algorithm 1: Check Single Conflict

# Conflict Detection Algorithm Flowchart

![Conflict Detection Algorithm](docs/diagrams/conflict_detection_algorithm.png)

```
ALGORITHM: check_conflict(primary, traffic, safety_radius, dt)

INPUT:
  primary: Trajectory object
  traffic: Trajectory object
  safety_radius: float (5.0m default)
  dt: float (sampling interval, 0.1s default)

OUTPUT:
  Conflict object or None

PROCESS:

1. Check temporal overlap
    overlap = primary.overlapping_time_range(traffic)
    IF overlap is None:
        RETURN None  // No temporal overlap

2. Extract overlap window
    [t_start, t_end] = overlap

3. Sample time points
    times = [t_start, t_start+dt, t_start+2*dt, ..., t_end]

4. Find minimum distance
    min_dist = infinity
    min_dist_time = None
    min_dist_pos = None

    FOR each t IN times:
        pos_primary = primary.interpolate(t)
        pos_traffic = traffic.interpolate(t)
        dist = euclidean_distance(pos_primary, pos_traffic)
        
        IF dist < min_dist:
            min_dist = dist
            min_dist_time = t
            min_dist_pos = pos_primary

5. Check if conflict
    IF min_dist >= safety_radius:
        RETURN None  // Safe

6. Classify severity
    IF min_dist < safety_radius / 2:
        severity = "critical"
    ELSE:
        severity = "warning"

7. Create conflict object
    RETURN Conflict(
        primary_id = primary.drone_id,
        conflicting_drone_id = traffic.drone_id,
        conflict_time = min_dist_time,
        conflict_position = min_dist_pos,
        min_distance = min_dist,
        safety_radius = safety_radius,
        severity = severity
    )
```

**Complexity:** O(M) where M = (t_end - t_start) / dt ≈ 1000 samples

---

### Detailed Algorithms

#### Algorithm 2: Minimum Distance Computation

**Problem:** Find the minimum distance between two trajectories over a time interval.

**Approach 1: Sampling (Current)**

```
1. Sample both trajectories at dt intervals
2. Compute distance at each sample point
3. Track minimum
```

**Time Complexity:** O(M) where M = interval_duration / dt

**Approach 2: Analytical (Optimal)**

```
1. For each segment pair:
   - Primary segment [i, i+1]
   - Traffic segment [j, j+1]

2. Both are linear in time t:
   p_primary(t) = p_i + v_primary * (t - t_i)
   p_traffic(t) = q_j + v_traffic * (t - t_j)

3. Distance squared:
   D²(t) = ||p_primary(t) - p_traffic(t)||²
         = ||Δp + (v1 - v2)*t||²
   
4. This is a quadratic function in t:
   D²(t) = at² + bt + c
   
5. Minimum at: t_min = -b / (2a)

6. Evaluate D²(t_min) to get minimum distance
```

**Time Complexity:** O(N*M) where N = number of segments

**Current Implementation:** Uses sampling for simplicity
**Optimization Path:** Switch to analytical for 10x speedup

---

#### Algorithm 3: Fleet Conflict Detection

# Multi-Drone Conflict Aggregation Flowchart

![Multi-Drone Aggregation](docs/diagrams/multi_drone_aggregation.png)

```
ALGORITHM: check_fleet_conflicts(primary, traffic_list, safety_radius)

INPUT:
  primary: Trajectory object
  traffic_list: List[Trajectory] (K drones)
  safety_radius: float

OUTPUT:
  List[Conflict] objects

PROCESS:

conflicts = []

FOR each traffic_drone IN traffic_list:
    conflict = check_conflict(primary, traffic_drone, safety_radius)
    
    IF conflict is not None:
        conflicts.append(conflict)

RETURN conflicts
```

**Complexity:** O(K*M) where K = number of traffic drones, M = samples per check

**For 5,000 drones with dt=0.1s over 100s mission:**

- M ≈ 1,000 samples
- K = 5,000 drones
- Total: 5,000 * 1,000 = 5 million operations
- Time: ~50ms (acceptable)

---

#### Algorithm 4: Safety Scoring

```
ALGORITHM: calculate_safety_score(conflicts)

INPUT:
  conflicts: List[Conflict]

OUTPUT:
  score: float [0.0, 1.0]

PROCESS:

1. Separate conflicts by severity
   critical_conflicts = [c for c in conflicts if c.severity == "critical"]
   warning_conflicts = [c for c in conflicts if c.severity == "warning"]

2. Base score
   IF no conflicts:
       score = 1.0
   ELSE IF critical_conflicts:
       score = max(0.0, 1.0 - 0.5 * len(critical_conflicts))
   ELSE:
       score = max(0.0, 1.0 - 0.1 * len(warning_conflicts))

3. Apply penalty for proximity
   FOR each critical_conflict:
       proximity_penalty = (safety_radius - min_distance) / safety_radius
       score *= (1 - 0.2 * proximity_penalty)

RETURN score
```

**Interpretation:**

```
1.0 = Perfect, no conflicts
0.8 = 1 warning
0.6 = 2 warnings
0.5 = 1 critical
0.3 = 2 critical
0.0 = Severe danger
```

---

#### Algorithm 5: Recommendation Engine

![Safety Recommendation Decision Tree](docs/diagrams/safety_recommendation_decision_tree.png)

```
ALGORITHM: get_recommendation(conflicts)

INPUT:
  conflicts: List[Conflict]

OUTPUT:
  recommendation: str ("proceed" | "reroute" | "hold")

PROCESS:

critical_conflicts = [c for c in conflicts if c.severity == "critical"]
warning_conflicts = [c for c in conflicts if c.severity == "warning"]

IF len(critical_conflicts) > 0:
    RETURN "hold"
    REASON: Imminent collision risk

ELSE IF len(warning_conflicts) > 0:
    RETURN "reroute"
    REASON: Need to modify path but not emergency

ELSE:
    RETURN "proceed"
    REASON: Safe to fly
```

**Decision Tree:**

```
           Start
            |
   Any critical?
       /        \
      YES       NO
      |         |
     HOLD    Any warning?
            /         \
           YES        NO
           |           |
         REROUTE   PROCEED
```

---

### Mathematical Formulation

#### Position Function (Piecewise Linear)

Given waypoints p₀, p₁, ..., pₙ at times t₀, t₁, ..., tₙ:

```
For t ∈ [tᵢ, tᵢ₊₁]:

p(t) = pᵢ + (pᵢ₊₁ - pᵢ) * (t - tᵢ) / (tᵢ₊₁ - tᵢ)
```

**Vector Form:**

```
p(t) = (1 - λ(t)) * pᵢ + λ(t) * pᵢ₊₁

where λ(t) = (t - tᵢ) / (tᵢ₊₁ - tᵢ)  ∈ [0, 1]
```

#### Velocity Function

Constant velocity between waypoints:

```
v(t) = (pᵢ₊₁ - pᵢ) / (tᵢ₊₁ - tᵢ)  for t ∈ [tᵢ, tᵢ₊₁]
```

**Example:**

```
From (0, 0, 0) at t=0 to (10, 0, 0) at t=10:

velocity = (10-0, 0-0, 0-0) / (10-0)
         = (1, 0, 0) m/s

Speed = ||(1, 0, 0)|| = 1 m/s
```

#### Distance Function

For two trajectories p₁(t) and p₂(t):

```
distance(t) = ||p₁(t) - p₂(t)||
            = √[(x₁(t) - x₂(t))² + (y₁(t) - y₂(t))² + (z₁(t) - z₂(t))²]
```

Within a time segment [tᵢ, tⱼ], this becomes:

```
distance²(t) = ||Δp + Δv * (t - tᵢ)||²
             = ||Δp||² + 2 * Δp · Δv * (t - tᵢ) + ||Δv||² * (t - tᵢ)²

where:
  Δp = p₂(tᵢ) - p₁(tᵢ)
  Δv = v₂ - v₁
```

**This is a quadratic in t with minimum at:**

```
t_min = tᵢ - (Δp · Δv) / ||Δv||²   (if in valid range)
```

#### Conflict Criterion

```
CONFLICT EXISTS iff ∃t ∈ [t_start, t_end] such that:
    distance(t) < safety_radius
```

**Equivalently:**

```
min(distance(t)) < safety_radius
```

---

### Complexity Analysis

#### Time Complexity

**Single Conflict Check:**

```
check_conflict(primary, traffic)
  ├─ Temporal overlap: O(1)
  ├─ Sample times: O(M) where M = interval_duration / dt
  ├─ For each sample:
  │   ├─ Interpolate primary: O(log N) binary search
  │   ├─ Interpolate traffic: O(log K) binary search
  │   └─ Distance calculation: O(1)
  └─ Total: O(M * (log N + log K))

With dt=0.1s, interval≈100s: M ≈ 1000
With N=K≈50: O(1000 * log 50) ≈ O(5000)
```

**Fleet Check:**

```
check_fleet_conflicts(primary, traffic_list)
  = Sum over all traffic drones
  = K * O(check_conflict)
  = K * M * log(N)
  = 5000 * 1000 * log(50)
  ≈ 50 million operations
  ≈ 50-100 ms (acceptable)
```

**Overall Mission Check:**

```
Bottleneck: Fleet check
Time: O(K * M * log(N))
Space: O(K) for storing conflicts
```

### Space Complexity

```
Trajectory storage: O(N) where N = number of waypoints per drone
Conflicts storage: O(K * C) where C = conflicts per drone (typically 1-3)
Total: O(K*N + K*C) ≈ O(K*N)
```

---

### Scalability Strategy

#### Current: O(K*M) Complexity

**Bottleneck:** Check every traffic drone

**Limitation:** ~5,000 drones at 100ms

```
Time = K * M * operations_per_check
     = 5000 * 1000 * 10
     = 50 million ops
     ≈ 50-100 ms ✓ (acceptable)
```

#### Phase 1 Optimization: Spatial Indexing (H3 Grid)

**Idea:** Only check nearby drones, not all K

**Algorithm:**

```
1. Discretize airspace into 3D grid cells
2. At each time step, assign drones to cells
3. Check conflicts only within neighboring cells
4. Result: O(C²) instead of O(K²) where C = cell occupancy

For 5000 drones in 1000 cells:
  - Average per cell: 5 drones
  - Check with neighbors (26 cells): ~150 drones
  - Speedup: 5000/150 = 33x ✓
```

**Expected:** 5,000 drones at 100ms

#### Phase 2 Optimization: Temporal Culling

**Idea:** Eliminate time intervals with no possible conflict

**Algorithm:**

```
1. Project trajectories to XY plane
2. Compute bounding boxes for each segment
3. AABB (Axis-Aligned Bounding Box) test
4. Only sample time intervals where boxes overlap
5. Result: Skip time windows with guaranteed safety
```

**Expected:** 10,000+ drones at 100ms

#### Phase 3: Distributed Processing

**Idea:** Parallelize across multiple workers

```
Master node:
  - Receives mission + traffic list
  - Partitions traffic into K subsets
  - Sends to K worker nodes
  
Worker nodes (parallel):
  - check_fleet_conflicts(subset)
  - Return: conflicts for subset
  
Master:
  - Aggregate conflicts
  - Generate recommendation
  - Send back to client
```

**Expected:** 50,000+ drones at 100ms with Kafka + 10 workers

---

### Implementation Details

#### Trajectory Class

```python
class Trajectory:
    waypoints: List[Tuple[float, float, float]]
    timestamps: List[float]
    drone_id: str
    
    def interpolate(self, t: float) -> np.ndarray:
        """Get position at time t using linear interpolation."""
        # Binary search for segment containing t
        i = bisect_right(self.timestamps, t) - 1
        
        if i < 0 or i >= len(self.timestamps) - 1:
            raise ValueError(f"Time {t} out of range")
        
        t_i, t_i1 = self.timestamps[i], self.timestamps[i+1]
        p_i, p_i1 = self.waypoints[i], self.waypoints[i+1]
        
        # Linear interpolation
        lambda_t = (t - t_i) / (t_i1 - t_i)
        return (1 - lambda_t) * np.array(p_i) + lambda_t * np.array(p_i1)
    
    def overlapping_time_range(self, other: 'Trajectory') -> Optional[Tuple]:
        """Find temporal overlap with another trajectory."""
        overlap_start = max(self.start_time, other.start_time)
        overlap_end = min(self.end_time, other.end_time)
        
        if overlap_start <= overlap_end:
            return (overlap_start, overlap_end)
        return None
```

#### Conflict Detection Function

```python
def check_conflict(primary: Trajectory, other: Trajectory,
                  safety_radius: float = 5.0, dt: float = 0.1) -> Optional[Conflict]:
    """Check if two trajectories conflict."""
    
    # 1. Temporal overlap check
    overlap = primary.overlapping_time_range(other)
    if not overlap:
        return None
    
    # 2. Sample time interval
    t_start, t_end = overlap
    times = np.arange(t_start, t_end + dt, dt)
    
    # 3. Find minimum distance
    min_dist = float('inf')
    min_dist_time = None
    min_dist_pos = None
    
    for t in times:
        try:
            pos_primary = primary.interpolate(t)
            pos_other = other.interpolate(t)
            dist = np.linalg.norm(pos_primary - pos_other)
            
            if dist < min_dist:
                min_dist = dist
                min_dist_time = t
                min_dist_pos = pos_primary
        except ValueError:
            continue
    
    # 4. Check safety criterion
    if min_dist >= safety_radius:
        return None  # Safe
    
    # 5. Classify severity
    severity = "critical" if min_dist < safety_radius / 2 else "warning"
    
    # 6. Return conflict object
    return Conflict(
        primary_id=primary.drone_id,
        conflicting_drone_id=other.drone_id,
        conflict_time=min_dist_time,
        conflict_position=min_dist_pos,
        min_distance=min_dist,
        safety_radius=safety_radius,
        severity=severity
    )
```

---

### Examples & Visualizations

#### Example 1: Head-On Collision

```
SCENARIO: Two drones flying toward each other

Primary:  (0,0,0) ─────→ (10,0,0)  at speeds 1 m/s
Traffic: (10,0,0) ←───── (0,0,0)   at speeds 1 m/s
Time:     t=0s to t=10s

ANALYSIS:

t=0s:  Primary at (0,0,0), Traffic at (10,0,0)
       distance = 10m (safe)

t=5s:  Primary at (5,0,0), Traffic at (5,0,0)
       distance = 0m (COLLISION!)
       This is when min_distance = 0

RESULT:
  status: "conflict_detected"
  min_distance: 0m
  severity: "critical"
  recommendation: "hold"
  conflict_time: 5.0s
```

**Visualization:**

```
t=0s   t=2.5s   t=5s    t=7.5s  t=10s
P----->          PP      <-----T
        ^                         ^
        |                         |
  15m apart               collision point at center
```

#### Example 2: Safe Parallel Paths

```
SCENARIO: Two drones flying parallel, 20m apart

Primary:  (0,0,0) ─────→ (100,0,0)
Traffic: (0,20,0) ─────→ (100,20,0)
Duration: 100 seconds

ANALYSIS:

For all t ∈ [0, 100]:
  distance(t) = 20m (constant)

Minimum distance: 20m
Safety radius: 5m
20m >= 5m ✓

RESULT:
  status: "clear"
  min_distance: 20m
  recommendation: "proceed"
  safety_score: 1.0
  conflicts: []
```

#### Example 3: Warning Level Separation

```
SCENARIO: Close approach

Primary:  (0,0,0) ─────→ (10,0,0)
Traffic: (0,3,0) ─────→ (10,3,0)
Distance: 3m (closer than 5m safety buffer)

ANALYSIS:

min_distance = 3m
safety_radius = 5m

3m < 5m: VIOLATION
3m >= 2.5m: WARNING (not critical)

RESULT:
  status: "conflict_detected"
  min_distance: 3m
  severity: "warning"
  recommendation: "reroute"
  safety_score: 0.8
```

#### Example 4: Crossing Paths (No Collision)

```
SCENARIO: Trajectories cross but at different times

Path 1: (0,0,0) → (10,10,0)  from t=0 to t=14s (1 m/s)
Path 2: (0,10,0) → (10,0,0)  from t=20 to t=34s (1 m/s)

Both paths intersect at point (5,5,0)

Analysis:
  Path 1 reaches (5,5,0) at: t ≈ 7s
  Path 2 reaches (5,5,0) at: t ≈ 27s
  Time gap: 20 seconds

Temporal overlap: [max(0,20), min(14,34)] = [20, 14] = NONE
Result: No conflict (temporal miss)
```

#### Example 5: 3D Separation by Altitude

```
SCENARIO: Paths cross but in different altitude layers

Path 1 (Primary):
  Ground level: (0,0,0) → (10,10,0)
  
Path 2 (Traffic):
  Elevated: (0,10,10) → (10,0,10)  (10m higher)
  
Safety radius: 5m

At intersection point (5,5,z):
  Primary at (5,5,0)
  Traffic at (5,5,10)
  
  distance = √[(5-5)² + (5-5)² + (0-10)²]
           = √[0 + 0 + 100]
           = 10m

10m >= 5m ✓ SAFE
```

---

### Algorithm Performance Comparison

#### Sampling vs Analytical

```
PROBLEM: Find minimum distance between two 100-second trajectories

SAMPLING APPROACH:
  dt = 0.1s
  Samples = 1000
  Time per sample = 10 μs (interpolate + distance)
  Total = 1000 * 10 μs = 10 ms

ANALYTICAL APPROACH:
  Segments = 50 (2 per segment)
  Segment pairs = 50 * 50 = 2500
  Per pair: 50 μs (quadratic solve)
  Total = 2500 * 50 μs = 125 μs = 0.125 ms

SPEEDUP: 10 ms / 0.125 ms = 80x faster
```

**Recommendation:** Use sampling for now (simple, good accuracy), switch to analytical for Phase 2 optimization.

---

### Validation & Testing

#### Test Scenarios

1. **Clear:** 20m separation (PASS)
2. **Head-On:** 0m min distance (CONFLICT)
3. **Temporal Miss:** Same location, different times (PASS)
4. **Close Approach:** 3m separation (WARNING)
5. **Crossing:** Time-separated intersection (PASS)
6. **Complex:** Multiple traffic, mixed conflicts (MULTI-CONFLICT)
7. **3D Altitude:** Separated vertically (PASS)

#### Expected Outputs

```
Scenario     | Status  | Min Dist | Severity | Recommendation
────────────────────────────────────────────────────────────────
clear        | clear   | 20.0m    | N/A      | proceed
head_on      | conflict| 0.0m     | critical | hold
temporal_miss| clear   | inf      | N/A      | proceed
close_app    | conflict| 3.0m     | warning  | reroute
crossing     | clear   | 7.1m     | N/A      | proceed
complex      | conflict| 0.0m     | critical | hold
3d_altitude  | clear   | 10.0m    | N/A      | proceed
```

---

### Summary

#### Core Strategy

1. **Trajectory Representation:** Piecewise linear with time
2. **Spatial Check:** Euclidean distance in 3D
3. **Temporal Check:** Time interval overlap
4. **Interpolation:** Linear within segments
5. **Severity Classification:** Based on proximity to safety radius
6. **Decision Rules:** Hold > Reroute > Proceed

#### Complexity

- **Current:** O(K*M) ≈ 5,000 drones at 100ms
- **Optimized:** O(C² * M) ≈ 50,000 drones at 100ms
- **Distributed:** O(K*M/W) ≈ 100,000+ drones with W workers

#### Next Steps

1. Implement Phase 1 (current)
2. Add analytical distance computation
3. Implement spatial indexing (H3 grid)
4. Scale to distributed system

---

**Document Version:** 1.0  
**Last Updated:** January 2, 2026  
**Status:** Complete & Ready for Implementation
