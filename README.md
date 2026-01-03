# FlytBase UAV Strategic Deconfliction System

**A mission safety verification system for autonomous drones in shared airspace.**

## Overview

This Python package implements a **UAV Strategic Deconfliction Service** that acts as the final authority for verifying whether a drone's planned waypoint mission can be safely executed in shared airspace.

### Key Features

- **Spatial-Temporal Conflict Detection**: Checks both 3D position and time dimensions
- **Multi-Drone Support**: Validates primary mission against fleet of simulated drones
- **Severity Scoring**: Classifies conflicts as critical or warning based on safety margin
- **Scalable Architecture**: Geohashing support for 10,000+ drone scenarios
- **Comprehensive Testing**: 20+ unit tests covering all edge cases
- **4D Visualization**: 3D spatial + time evolution animation
- **Production Ready**: Clean architecture, error handling, full documentation

## Quick Start

### Installation

Clone the repository and install dependencies using

```bash
 pip install -r requirements.txt.
```

### Run Tests

Run all tests with coverage using

```bash
python3 -m pytest test/ -v
```

Run specific test class using

```bash
python3 -m pytest test/test_spatial_check.py::TestSpatialCheck -v
```

### Run Validation

Run validation script to test scenarios using

```bash
python3 validation_script.py
```

### Visualize Scenarios

Explore and visualize scenarios interactively:

```bash
python3 explore_scenarios.py
```

Or run specific scenarios in 4D visualization with automated inputs:

- Clear scenario: `echo -e "1\n2" | python3 explore_scenarios.py`
- 3D Altitude scenario: `echo -e "2\n2" | python3 explore_scenarios.py`
- Close Approach scenario: `echo -e "3\n2" | python3 explore_scenarios.py`
- Complex scenario: `echo -e "4\n2" | python3 explore_scenarios.py`
- Crossing scenario: `echo -e "5\n2" | python3 explore_scenarios.py`
- Head-on scenario: `echo -e "6\n2" | python3 explore_scenarios.py`
- Temporal Miss scenario: `echo -e "7\n2" | python3 explore_scenarios.py`

## Documentation

- [API Reference](docs/API_REFERENCE.md) - Complete API documentation
- [Tutorial](docs/TUTORIAL.md) - Step-by-step usage examples
- [Architecture](docs/ARCHITECTURE.md) - System design and algorithms
- [Usage Guide](docs/USAGE.md) - Installation, configuration, and usage

## Architecture

![System Architecture](docs/diagrams/system_architecture.png)

### Core Modules

#### `core/trajectory.py`

Represents drone flight paths and provides position interpolation.

- **Trajectory**: Dataclass for waypoints + timings
- `interpolate_position(t)`: Get (x, y, z) at arbitrary time
- `get_distance_at_time(other_traj, t)`: Euclidean distance to another drone
- Handles 2D (x, y) and 3D (x, y, z) waypoints transparently

#### `core/spatial_check.py`

Performs distance-based conflict detection.

- `check_spatial_conflict()`: Detects if two trajectories violate safety radius
- `check_multi_drone_conflicts()`: Checks against fleet of drones
- Returns min_distance, time_of_closest_approach, severity classification
- Time-sampling algorithm: O(n²) but suitable for 10+ concurrent queries

#### `core/query_engine.py`

Main query interface coordinating all checks.

- **DeconflictionEngine**: Primary API class
- `query_mission_safety()`: Main entry point
- Returns comprehensive safety report: status, recommendations, score
- Recommendation: 'proceed' | 'reroute' | 'hold'
- Safety score: 0.0 (unsafe) to 1.0 (safe)

### Data Flow

![Mission Safety Data Flow](docs/diagrams/mission_safety_data_flow.png)

## API Reference

### DeconflictionEngine

Initialize with safety_radius and dt parameters.

Create trajectories with waypoints, timings, and drone_id.

Query mission safety to get a result with status, primary_drone_id, num_conflicts, num_critical, num_warnings, details, recommendation, overall_safety_score, and summary.

### Trajectory

Create trajectory with waypoints (2D or 3D tuples), timings (seconds), and drone_id.

Query position at time t using interpolate_position.

Get mission time window using get_mission_window.

Get distance to another trajectory at time t using get_distance_at_time.

## Configuration

Edit `parameters.yaml` for safety_radius, dt, max_missions_per_query, visualization settings, and scalability options.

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

## Scalability Discussion

### Current Architecture (Prototype)

- Single-threaded Python
- In-memory flight schedules
- O(n²) pairwise conflict checks per query
- Suitable for: 10-50 concurrent drones

### Production (10,000+ Drones)

#### 1. Data Ingestion Pipeline

Drone Telemetry (Kafka) → Stream Processor (Flink/Spark) → Parse telemetry, Compute geohash, Predict next position, Update Redis cache.

Implementation: Kafka cluster (3-5 brokers), per-drone topics, real-time state store.

#### 2. Spatial Indexing

Geohashing reduces O(n²) → O(n log n).

Partition drones into ~10km × 10km cells (geohash precision=5). Only check conflicts within 3-5 adjacent cells (60-100km radius). For 10,000 drones, 100 drones/cell → checks per query: 100² instead of 10,000².

#### 3. Deconfliction Service

- gRPC (low-latency protocol)
- 10-20 replicas behind load balancer
- Each replica queries local Redis for nearby positions
- Response latency: <50ms (target)

#### 4. Time-Series Database

- TimescaleDB (PostgreSQL + time-series extension)
- Schema: (drone_id, timestamp, x, y, z, conflict_count)
- Indexes: (drone_id, time), (geohash, time)
- Query: "What drones are in this 10km cell in the next 5 minutes?"

#### 5. Caching & Prediction

- Redis: Cache trajectories (5-minute validity)
- Kalman filter: Predict next position from observed paths
- Reduces false negatives from dynamic rerouting

#### 6. Monitoring & Alerts

- Prometheus: query latency, conflict rate, cache hit ratio
- Alerting: if conflict frequency spikes, escalate to supervisor

## Design Decisions & Justifications

### 1. Linear Interpolation (vs. Splines)

Why: Simplicity, deterministic, matches real-world flight data (waypoint-based). Trade-off: Less smooth but sufficient for safety checks.

### 2. Time Sampling (vs. Continuous Math)

Why: Easy to implement, handles complex trajectories, robust to edge cases. Trade-off: O(n) complexity per check (acceptable for 10+ Hz sampling).

### 3. Safety Radius (vs. Probability-Based)

Why: Deterministic, operationally clear ("5 meter buffer"). Trade-off: Conservative but aligned with aviation standards.

## Known Limitations & Future Work

### Limitations

1. Stationary Assumption: Assumes waypoint-based missions (no dynamic rerouting mid-flight).
2. Linear Interpolation: Doesn't model acceleration/deceleration.
3. No Wind/Drift: Assumes perfect trajectory execution.

### Future Enhancements

- Kalman filter for trajectory prediction
- No-fly zones (polygon-based constraints)
- Dynamic safety radius (speed-dependent)
- Probabilistic collision avoidance
- Integration with real FlytAPI
- Multi-objective optimization (safe + efficient routing)

## Troubleshooting

### Tests Fail with Import Errors

Ensure dependencies are installed and run tests from project root.

### Visualization Issues

Ensure matplotlib is installed and run visualization scripts.

## Authors

Developed for **FlytBase Robotics Assignment 2025** by [Tejas Phutane](https://github.com/tejas-phutane) — Demonstrating UAV deconfliction system capabilities.

---

**For questions or issues**, refer to [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) or [docs/USAGE.md](docs/USAGE.md).
