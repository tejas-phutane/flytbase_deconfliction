"""
Spatial Check Module - Distance-based conflict detection.

Detects spatial conflicts (distance threshold violations) between drone trajectories.
Performs 3D Euclidean distance checks with configurable safety radius.

Author: FlytBase Deconfliction System
"""

from typing import Dict, List, Optional, Tuple
import numpy as np
from .trajectory import Trajectory
import yaml
from pathlib import Path

# Load configuration
config_path = Path(__file__).parent.parent / 'parameters.yaml'
with open(config_path, 'r') as f:
    config = yaml.safe_load(f)


def check_spatial_conflict(
    traj_primary: Trajectory,
    traj_simulated: Trajectory,
    safety_radius: float = config['deconfliction_service']['safety_radius'],
    dt: float = config['deconfliction_service']['dt']
) -> Dict:
    """
    Check if two trajectories violate the safety radius at any point in time.
    
    Algorithm:
        1. Find temporal overlap between the two missions.
        2. Sample positions at regular time intervals (dt).
        3. Compute Euclidean distance at each sample.
        4. Track minimum distance and time of closest approach.
        5. Classify as 'conflict_detected' if min_distance < safety_radius.
    
    Args:
        traj_primary: Primary drone's trajectory (the one we're checking).
        traj_simulated: Simulated drone's trajectory to check against.
        safety_radius: Minimum safe distance in meters. Default: 5.0m.
        dt: Time sampling interval in seconds. Default: 0.1s (10 Hz).
    
    Returns:
        Dict with keys:
            'status': 'clear' | 'conflict_detected'
            'min_distance': Minimum distance found (float, meters)
            'time_of_closest_approach': Time when min distance occurs (float, seconds) or None
            'conflict_location': Position (x, y, z) of closest approach or None
            'severity': 'critical' (< 50% safety_radius) | 'warning' (< safety_radius) | 'none'
            'conflicting_drone_id': ID of simulated drone
    
    Example:
        >>> primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], "primary")
        >>> sim = Trajectory([(5, -3, 0), (5, 3, 0)], [0, 10], "sim1")
        >>> result = check_spatial_conflict(primary, sim, safety_radius=5.0)
        >>> print(result['status'])  # 'clear' (closest approach ~3m)
    """
    
    t_primary_start, t_primary_end = traj_primary.get_mission_window()
    t_sim_start, t_sim_end = traj_simulated.get_mission_window()
    
    # Find time overlap
    t_overlap_start = max(t_primary_start, t_sim_start)
    t_overlap_end = min(t_primary_end, t_sim_end)
    
    # No overlap in time -> no conflict possible
    if t_overlap_start >= t_overlap_end:
        return {
            'status': 'clear',
            'min_distance': float('inf'),
            'time_of_closest_approach': None,
            'conflict_location': None,
            'severity': 'none',
            'conflicting_drone_id': traj_simulated.drone_id,
            'reason': 'No temporal overlap'
        }
    
    # Sample distances over overlap interval
    min_distance = float('inf')
    time_of_closest = None
    closest_location = None
    min_ttc = float('inf')  # Minimum positive TTC
    ttc_at_closest = None

    t = t_overlap_start
    while t <= t_overlap_end + dt / 2:  # Include endpoint
        if t > t_overlap_end:
            t = t_overlap_end

        dist = traj_primary.get_distance_at_time(traj_simulated, t)
        ttc = traj_primary.compute_ttc(traj_simulated, t)

        if dist is not None and dist < min_distance:
            min_distance = dist
            time_of_closest = t
            closest_location = traj_primary.interpolate_position(t)
            ttc_at_closest = ttc

        # Track minimum positive TTC (approaching scenarios)
        if ttc is not None and 0 < ttc < min_ttc:
            min_ttc = ttc

        if t >= t_overlap_end:
            break
        t += dt
    
    # Determine status and severity
    critical_threshold = config['deconfliction_service']['critical_threshold_percent'] / 100
    warning_threshold = config['deconfliction_service']['warning_threshold_percent'] / 100
    if min_distance < safety_radius * warning_threshold:
        if min_distance < safety_radius * critical_threshold:
            severity = 'critical'
        else:
            severity = 'warning'
        status = 'conflict_detected'
    else:
        severity = 'none'
        status = 'clear'
    
    return {
        'status': status,
        'min_distance': min_distance if min_distance != float('inf') else None,
        'time_of_closest_approach': time_of_closest,
        'conflict_location': closest_location,
        'severity': severity,
        'conflicting_drone_id': traj_simulated.drone_id,
        'reason': 'Spatial conflict detected' if status == 'conflict_detected' else 'No conflict',
        'time_to_collision': min_ttc if min_ttc != float('inf') else None,
        'ttc_at_closest_approach': ttc_at_closest
    }


def bounding_boxes_separated_by_more_than(
    bounds_a: Tuple[float, float, float, float, float, float],
    bounds_b: Tuple[float, float, float, float, float, float],
    distance: float
) -> bool:
    """
    Check if two 3D bounding boxes are separated by more than the given distance.

    Args:
        bounds_a: (x_min, x_max, y_min, y_max, z_min, z_max) for box A
        bounds_b: Same for box B
        distance: Minimum separation distance

    Returns:
        True if boxes are separated by more than distance, False otherwise
    """
    ax_min, ax_max, ay_min, ay_max, az_min, az_max = bounds_a
    bx_min, bx_max, by_min, by_max, bz_min, bz_max = bounds_b

    # Calculate separation in each dimension
    dx = max(ax_min - bx_max, bx_min - ax_max, 0)
    dy = max(ay_min - by_max, by_min - ay_max, 0)
    dz = max(az_min - bz_max, bz_min - az_max, 0)

    # Euclidean distance between boxes
    separation = (dx**2 + dy**2 + dz**2)**0.5

    return separation > distance


def check_multi_drone_conflicts(
    traj_primary: Trajectory,
    traj_simulated_list: List[Trajectory],
    safety_radius: float = config['deconfliction_service']['safety_radius'],
    dt: float = config['deconfliction_service']['dt']
) -> List[Dict]:
    """
    Check primary trajectory against multiple simulated drones.
    
    This is the typical use case: verify a mission against all known flights in airspace.
    
    Args:
        traj_primary: Primary drone's trajectory.
        traj_simulated_list: List of simulated drone trajectories.
        safety_radius: Minimum safe distance in meters.
        dt: Time sampling interval in seconds.
    
    Returns:
        List of conflict dicts (one per simulated drone), each containing:
            'conflicting_drone_id': Simulated drone's ID
            'status': 'clear' | 'conflict_detected'
            'min_distance': Minimum distance found
            'severity': 'critical' | 'warning' | 'none'
            ... (all fields from check_spatial_conflict)
    
    Example:
        >>> primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], "primary")
        >>> sims = [
        ...     Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], "sim1"),
        ...     Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], "sim2")  # Hovering
        ... ]
        >>> conflicts = check_multi_drone_conflicts(primary, sims, safety_radius=2.0)
        >>> for c in conflicts:
        ...     print(f"{c['conflicting_drone_id']}: {c['status']}")
    """
    # Get primary trajectory bounds
    primary_bounds = traj_primary.get_trajectory_bounds()

    conflicts = []
    for sim_traj in traj_simulated_list:
        # Bounding box pre-filter
        sim_bounds = sim_traj.get_trajectory_bounds()
        if bounding_boxes_separated_by_more_than(primary_bounds, sim_bounds, safety_radius):
            # Bounding boxes separated by more than safety_radius, skip detailed check
            conflict = {
                'status': 'clear',
                'min_distance': float('inf'),
                'time_of_closest_approach': None,
                'conflict_location': None,
                'severity': 'none',
                'conflicting_drone_id': sim_traj.drone_id,
                'reason': 'Bounding boxes separated by more than safety_radius',
                'time_to_collision': None,
                'ttc_at_closest_approach': None
            }
        else:
            # Perform detailed spatial conflict check
            conflict = check_spatial_conflict(
                traj_primary,
                sim_traj,
                safety_radius=safety_radius,
                dt=dt
            )
        conflicts.append(conflict)

    return conflicts


def get_closest_approach_time(
    traj_a: Trajectory,
    traj_b: Trajectory,
    dt: float = config['deconfliction_service']['dt']
) -> Optional[Tuple[Optional[float], float, Optional[Tuple[float, float, float]]]]:
    """
    Find the time and distance of closest approach between two trajectories.
    
    Args:
        traj_a: First trajectory.
        traj_b: Second trajectory.
        dt: Time sampling interval in seconds.
    
    Returns:
        Tuple of (time_of_closest_approach, min_distance, closest_location)
        or None if no temporal overlap.
    """
    t_a_start, t_a_end = traj_a.get_mission_window()
    t_b_start, t_b_end = traj_b.get_mission_window()
    
    t_overlap_start = max(t_a_start, t_b_start)
    t_overlap_end = min(t_a_end, t_b_end)
    
    if t_overlap_start >= t_overlap_end:
        return None
    
    min_distance = float('inf')
    time_of_closest = None
    closest_location = None
    
    t = t_overlap_start
    while t <= t_overlap_end + dt / 2:
        if t > t_overlap_end:
            t = t_overlap_end
        
        dist = traj_a.get_distance_at_time(traj_b, t)
        if dist is not None and dist < min_distance:
            min_distance = dist
            time_of_closest = t
            closest_location = traj_a.interpolate_position(t)
        
        if t >= t_overlap_end:
            break
        t += dt
    
    if min_distance == float('inf'):
        return None
    
    return (time_of_closest, min_distance, closest_location)


def compute_separation_margins(
    traj_primary: Trajectory,
    traj_simulated: Trajectory,
    safety_radius: float = config['deconfliction_service']['safety_radius'],
    dt: float = config['deconfliction_service']['dt']
) -> Dict:
    """
    Compute detailed separation margins (spatial and temporal).
    
    Useful for understanding how close a mission comes to conflict.
    
    Args:
        traj_primary: Primary drone's trajectory.
        traj_simulated: Simulated drone's trajectory.
        safety_radius: Minimum safe distance in meters.
        dt: Time sampling interval in seconds.
    
    Returns:
        Dict with:
            'min_distance_margin': min_distance - safety_radius (negative if conflict)
            'margin_percentage': (min_distance / safety_radius) * 100
            'temporal_separation': Min time between closest approach
            'spatial_separation': (x, y, z) vector from primary to simulated at closest approach
    """
    result = check_spatial_conflict(traj_primary, traj_simulated, safety_radius, dt)
    
    min_dist = result['min_distance'] if result['min_distance'] is not None else float('inf')
    margin = min_dist - safety_radius
    margin_pct = (min_dist / safety_radius * 100) if safety_radius > 0 else float('inf')
    
    spatial_sep = None
    if result['conflict_location'] is not None:
        t_closest = result['time_of_closest_approach']
        if t_closest is not None:
            sim_pos = traj_simulated.interpolate_position(t_closest)
            if sim_pos is not None:
                spatial_sep = tuple((np.array(sim_pos, dtype=float) - np.array(result['conflict_location'], dtype=float)).tolist())
    
    return {
        'min_distance_margin': margin,
        'margin_percentage': margin_pct,
        'min_distance': min_dist,
        'time_of_closest_approach': result['time_of_closest_approach'],
        'spatial_separation_vector': spatial_sep,
        'safety_radius': safety_radius,
        'status': result['status'],
        'severity': result['severity']
    }
