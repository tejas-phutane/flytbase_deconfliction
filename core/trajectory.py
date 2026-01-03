"""
Trajectory Module - Waypoint representation and interpolation.

Handles drone trajectory representation, position queries, and time-based interpolation.
Supports 2D (x, y) and 3D (x, y, z) trajectories.

Author: FlytBase Deconfliction System
"""

from dataclasses import dataclass, field
from typing import List, Tuple, Optional
import numpy as np


@dataclass
class Trajectory:
    """
    Represents a drone's flight path as a series of waypoints visited at specific times.
    
    Attributes:
        waypoints: List of (x, y, z) tuples in meters. Can be 2D (x, y) or 3D (x, y, z).
        timings: List of timestamps in seconds corresponding to each waypoint.
        drone_id: Unique identifier for the drone.
    
    Example:
        >>> traj = Trajectory(
        ...     waypoints=[(0, 0, 0), (10, 0, 0), (10, 10, 0)],
        ...     timings=[0.0, 10.0, 20.0],
        ...     drone_id="drone_1"
        ... )
        >>> pos = traj.interpolate_position(5.0)  # Position at t=5s
        >>> print(pos)  # (5.0, 0.0, 0.0)
    """
    
    waypoints: List[Tuple[float, ...]] = field(default_factory=list)
    timings: List[float] = field(default_factory=list)
    drone_id: str = "drone_default"
    
    def __post_init__(self):
        """
        Validate trajectory consistency and format.
        
        Raises:
            AssertionError: If waypoints and timings have mismatched lengths or invalid structure.
        """
        assert len(self.waypoints) == len(self.timings), \
            f"Waypoints ({len(self.waypoints)}) and timings ({len(self.timings)}) mismatch."
        assert len(self.waypoints) >= 2, \
            "At least 2 waypoints required to define a trajectory."
        
        # Validate waypoint dimensions
        dims = set(len(wp) for wp in self.waypoints)
        assert dims <= {2, 3}, \
            f"Waypoints must be 2D (x, y) or 3D (x, y, z), got dimensions: {dims}"
        
        # Ensure all waypoints have same dimension (pad 2D to 3D with z=0)
        self.waypoints = self._normalize_dimensions(self.waypoints)
        
        # Validate timings are sorted
        for i in range(len(self.timings) - 1):
            assert self.timings[i] <= self.timings[i + 1], \
                f"Timings must be monotonically increasing. Got {self.timings}"
    
    @staticmethod
    def _normalize_dimensions(waypoints: List[Tuple[float, ...]]) -> List[Tuple[float, float, float]]:
        """Convert all waypoints to 3D (x, y, z) format."""
        normalized = []
        for wp in waypoints:
            if len(wp) == 2:
                normalized.append((wp[0], wp[1], 0.0))
            else:
                normalized.append(tuple(wp[:3]))
        return normalized
    
    def get_mission_window(self) -> Tuple[float, float]:
        """
        Get the time interval [t_start, t_end] for this mission.
        
        Returns:
            Tuple of (start_time, end_time) in seconds.
        
        Example:
            >>> traj = Trajectory(waypoints=[(0,0,0), (10,0,0)], timings=[5.0, 15.0])
            >>> traj.get_mission_window()
            (5.0, 15.0)
        """
        return (float(self.timings[0]), float(self.timings[-1]))
    
    def is_time_in_window(self, t: float) -> bool:
        """
        Check if time t is within the mission window.
        
        Args:
            t: Query time in seconds.
        
        Returns:
            True if t is between mission start and end, False otherwise.
        """
        t_start, t_end = self.get_mission_window()
        return t_start <= t <= t_end
    
    def interpolate_position(self, t: float) -> Optional[Tuple[float, float, float]]:
        """
        Get drone position at time t via linear interpolation between waypoints.
        
        Uses linear interpolation: for two consecutive waypoints (wp_i, wp_next)
        at times (t_i, t_next), the position at time t is computed as:
            pos(t) = wp_i + α * (wp_next - wp_i), where α = (t - t_i) / (t_next - t_i)
        
        Args:
            t: Query time in seconds.
        
        Returns:
            (x, y, z) tuple at time t, or None if t is outside mission window.
        
        Example:
            >>> traj = Trajectory(
            ...     waypoints=[(0, 0, 0), (10, 0, 0)],
            ...     timings=[0.0, 10.0]
            ... )
            >>> pos = traj.interpolate_position(5.0)
            >>> print(pos)  # (5.0, 0.0, 0.0)
            >>> pos_out = traj.interpolate_position(15.0)
            >>> print(pos_out)  # None (out of bounds)
        """
        t_start, t_end = self.get_mission_window()
        
        # Out of bounds
        if t < t_start or t > t_end:
            return None
        
        # Find two consecutive waypoints bracketing t
        for i in range(len(self.timings) - 1):
            t_i = self.timings[i]
            t_next = self.timings[i + 1]
            
            if t_i <= t <= t_next:
                # Linear interpolation
                if t_next == t_i:
                    # Stationary waypoint (hovering at same position)
                    wp = self.waypoints[i]
                    return (wp[0], wp[1], wp[2])
                
                alpha = (t - t_i) / (t_next - t_i)
                wp_i = np.array(self.waypoints[i], dtype=float)
                wp_next = np.array(self.waypoints[i + 1], dtype=float)
                pos = wp_i + alpha * (wp_next - wp_i)
                
                return tuple(pos)
        
        return None
    
    def get_distance_at_time(self, other: 'Trajectory', t: float) -> Optional[float]:
        """
        Get Euclidean distance between this trajectory and another at time t.
        
        Args:
            other: Another Trajectory object to measure distance to.
            t: Query time in seconds.
        
        Returns:
            Euclidean distance in meters, or None if either trajectory is out of bounds at t.
        
        Example:
            >>> traj1 = Trajectory(waypoints=[(0,0,0), (10,0,0)], timings=[0, 10])
            >>> traj2 = Trajectory(waypoints=[(0,5,0), (10,5,0)], timings=[0, 10])
            >>> dist = traj1.get_distance_at_time(traj2, 5.0)
            >>> print(dist)  # 5.0 (parallel paths, 5m apart)
        """
        pos_self = self.interpolate_position(t)
        pos_other = other.interpolate_position(t)
        
        if pos_self is None or pos_other is None:
            return None
        
        distance = float(np.linalg.norm(
            np.array(pos_self, dtype=float) - np.array(pos_other, dtype=float)
        ))
        return distance
    
    def get_velocity_at_time(self, t: float) -> Optional[Tuple[float, float, float]]:
        """
        Get drone velocity at time t via linear interpolation between waypoints.

        Velocity is constant between waypoints.

        Args:
            t: Query time in seconds.

        Returns:
            (vx, vy, vz) tuple at time t, or None if t is outside mission window.
        """
        t_start, t_end = self.get_mission_window()

        # Out of bounds
        if t < t_start or t > t_end:
            return None

        # Find two consecutive waypoints bracketing t
        for i in range(len(self.timings) - 1):
            t_i = self.timings[i]
            t_next = self.timings[i + 1]

            if t_i <= t <= t_next:
                # Constant velocity between waypoints
                if t_next == t_i:
                    # Stationary (hovering)
                    return (0.0, 0.0, 0.0)

                dt = t_next - t_i
                wp_i = np.array(self.waypoints[i], dtype=float)
                wp_next = np.array(self.waypoints[i + 1], dtype=float)
                vel = (wp_next - wp_i) / dt

                return tuple(vel)

        return None

    def compute_ttc(self, other: 'Trajectory', t: float) -> Optional[float]:
        """
        Compute Time-to-Collision (TTC) at time t.
        
        TTC is the time until collision if both trajectories continue at current velocities.
        Calculated using the formula: TTC = - (rel_pos • rel_vel) / ||rel_vel||²
        
        Interpretation:
        - Positive TTC: drones are approaching, will collide in TTC seconds
        - Negative TTC: drones are diverging, no collision
        - None: parallel paths, no relative velocity, or out of bounds
        
        Args:
            other: Another Trajectory object.
            t: Query time in seconds.
        
        Returns:
            TTC in seconds, or None if cannot compute (e.g., parallel paths, out of bounds).
        
        Example:
            >>> traj1 = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], "drone1")
            >>> traj2 = Trajectory([(5, 5, 0), (5, -5, 0)], [0, 10], "drone2")
            >>> ttc = traj1.compute_ttc(traj2, 5.0)
            >>> print(ttc)  # Positive value if approaching
        """
        pos_self = self.interpolate_position(t)
        pos_other = other.interpolate_position(t)
        vel_self = self.get_velocity_at_time(t)
        vel_other = other.get_velocity_at_time(t)

        if None in [pos_self, pos_other, vel_self, vel_other]:
            return None

        # Relative position and velocity
        rel_pos = np.array(pos_other, dtype=float) - np.array(pos_self, dtype=float)
        rel_vel = np.array(vel_other, dtype=float) - np.array(vel_self, dtype=float)

        # Dot products
        rel_pos_dot_rel_vel = np.dot(rel_pos, rel_vel)
        rel_vel_norm_sq = np.dot(rel_vel, rel_vel)

        if rel_vel_norm_sq == 0:
            # No relative velocity (parallel paths)
            return None

        if rel_pos_dot_rel_vel >= 0:
            # Not approaching (diverging or parallel)
            return None

        # TTC = - (rel_pos • rel_vel) / (rel_vel • rel_vel)
        ttc = -rel_pos_dot_rel_vel / rel_vel_norm_sq

        return float(ttc)

    def get_trajectory_bounds(self) -> Tuple[float, float, float, float, float, float]:
        """
        Get 3D bounding box of trajectory.

        Returns:
            (x_min, x_max, y_min, y_max, z_min, z_max)
        """
        waypoints_array = np.array(self.waypoints, dtype=float)
        return (
            float(np.min(waypoints_array[:, 0])),
            float(np.max(waypoints_array[:, 0])),
            float(np.min(waypoints_array[:, 1])),
            float(np.max(waypoints_array[:, 1])),
            float(np.min(waypoints_array[:, 2])),
            float(np.max(waypoints_array[:, 2])),
        )

    def create_delayed_trajectory(self, delay_seconds: float) -> 'Trajectory':
        """
        Create a new trajectory with delayed timings.

        Args:
            delay_seconds: Time delay to add to all timings.

        Returns:
            New Trajectory with shifted timings.
        """
        new_timings = [t + delay_seconds for t in self.timings]
        return Trajectory(
            waypoints=self.waypoints.copy(),
            timings=new_timings,
            drone_id=f"{self.drone_id}_delayed_{delay_seconds}s"
        )

    def create_altitude_offset_trajectory(self, delta_z: float) -> 'Trajectory':
        """
        Create a new trajectory with altitude offset.

        Args:
            delta_z: Altitude change to add to all waypoints.

        Returns:
            New Trajectory with modified altitudes.
        """
        new_waypoints = [(x, y, z + delta_z) for x, y, z in self.waypoints]
        return Trajectory(
            waypoints=new_waypoints,
            timings=self.timings.copy(),
            drone_id=f"{self.drone_id}_alt_offset_{delta_z}m"
        )

    def create_lateral_offset_trajectory(self, delta_x: float, delta_y: float) -> 'Trajectory':
        """
        Create a new trajectory with lateral offset (rerouting).

        Args:
            delta_x: X offset to add to all waypoints.
            delta_y: Y offset to add to all waypoints.

        Returns:
            New Trajectory with lateral shift.
        """
        new_waypoints = [(x + delta_x, y + delta_y, z) for x, y, z in self.waypoints]
        return Trajectory(
            waypoints=new_waypoints,
            timings=self.timings.copy(),
            drone_id=f"{self.drone_id}_lateral_offset_{delta_x}_{delta_y}"
        )
    
    def __repr__(self) -> str:
        """String representation of trajectory."""
        t_start, t_end = self.get_mission_window()
        return (
            f"Trajectory(drone_id={self.drone_id}, "
            f"waypoints={len(self.waypoints)}, "
            f"t_window=[{t_start:.2f}, {t_end:.2f}])"
        )
