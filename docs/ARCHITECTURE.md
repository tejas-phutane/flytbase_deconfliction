# Architecture and Algorithms

## System Architecture

The FlytBase Deconfliction System is designed as a modular Python framework for UAV mission safety verification.

### Core Components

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

### Data Flow

```

Mission Request
    ↓
Trajectory Creation
    ↓
Spatial Conflict Detection
    ├── Bounding Box Check (fast pre-filter)
    └── Detailed Distance Sampling
    ↓
TTC Calculation
    ↓
Severity Classification
    ↓
Safety Report Generation
```

## Algorithms

### 1. Trajectory Interpolation

Uses linear interpolation between waypoints:

```

pos(t) = wp_i + α * (wp_{i+1} - wp_i)

where α = (t - t_i) / (t_{i+1} - t_i)

```

**Complexity:** O(1) per query

**Accuracy:** Sufficient for waypoint-based missions

### 2. Conflict Detection

Time-sampling algorithm:

1. Find temporal overlap [t_start, t_end]
2. Sample positions at dt intervals
3. Compute Euclidean distances
4. Track minimum distance and closest approach time

**Complexity:** O(n) where n = (t_end - t_start) / dt

**Advantages:** Simple, robust, handles complex trajectories

### 3. Time-to-Collision (TTC)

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

### 4. Safety Scoring

Composite score based on conflict severity:

```

score = 1.0 - (0.5 × num_critical) - (0.1 × num_warnings)

score = max(0.0, min(1.0, score))

```

## Performance Characteristics

### Time Complexity

- Single conflict check: O(n) where n = mission_duration / dt
- Multi-drone check: O(m × n) where m = number of drones
- With bounding box pre-filter: O(m) average case

### Space Complexity

- O(w) per trajectory where w = number of waypoints
- Minimal additional space for conflict detection

### Scalability

- Current implementation: Suitable for 10-50 concurrent drones
- Production scaling: Geohashing + distributed processing
- Memory usage: ~1KB per trajectory

## Design Decisions

### Linear Interpolation vs Splines

**Chosen:** Linear interpolation

**Rationale:** Deterministic, matches real-world waypoint navigation, simple implementation

**Trade-off:** Less smooth but adequate for safety checks

### Time Sampling vs Continuous Math

**Chosen:** Time sampling

**Rationale:** Handles arbitrary trajectory shapes, robust to edge cases

**Trade-off:** O(n) complexity but acceptable for typical mission durations

### Python Implementation

**Chosen:** Pure Python with NumPy instead of ROS2 due to additional dependencies

**Rationale:** Easy integration, readable code, sufficient performance

**Trade-off:** Not as fast as C++ but adequate for query-based system

This architecture provides a balance of simplicity, performance, and extensibility for UAV deconfliction applications.
