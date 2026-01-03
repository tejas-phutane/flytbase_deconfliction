"""
Query Engine Module - Main deconfliction query interface.

Coordinates spatial and temporal checks, integrates conflict explanations,
and provides the primary interface for mission safety queries.

Author: FlytBase Deconfliction System
"""

from typing import Dict, List, Optional
from .spatial_check import check_multi_drone_conflicts, compute_separation_margins
from .trajectory import Trajectory
import yaml
from pathlib import Path


class DeconflictionEngine:
    """
    Main deconfliction query engine for UAV mission safety verification.

    This class serves as the primary interface for querying whether a drone's
    planned mission can be safely executed in shared airspace. It integrates
    spatial conflict detection and TTC calculations.

    Key Features:
    - Spatial-temporal conflict detection with configurable safety radius
    - Severity classification (critical/warning/none)
    - Safety scoring (0.0 unsafe to 1.0 safe)
    - Multi-drone fleet support with bounding box pre-filtering

    Attributes:
        safety_radius: Minimum safe distance threshold in meters.
        dt: Time sampling interval for collision checks in seconds.

    Example:
        >>> engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)
        >>> primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], "primary")
        >>> simulated = [Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], "sim1")]
        >>> result = engine.query_mission_safety(primary, simulated)
        >>> print(result['status'])  # 'clear'
        >>> print(result['overall_safety_score'])  # 1.0 (fully safe)
    """
    
    def __init__(self, safety_radius: Optional[float] = None, dt: Optional[float] = None):
        """
        Initialize the deconfliction engine.

        Args:
            safety_radius: Minimum safe distance in meters. If None, loaded from config.
            dt: Time sampling interval in seconds. If None, loaded from config.
        """
        # Load configuration
        config_path = Path(__file__).parent.parent / 'parameters.yaml'
        with open(config_path, 'r') as f:
            self.config = yaml.safe_load(f)

        self.safety_radius = safety_radius if safety_radius is not None else self.config['deconfliction_service']['safety_radius']
        self.dt = dt if dt is not None else self.config['deconfliction_service']['dt']
    
    def query_mission_safety(
        self,
        primary_mission: Trajectory,
        simulated_flights: List[Trajectory]
    ) -> Dict:
        """
        Query whether a primary mission is safe given simulated flight schedules.

        This is the main entry point. It performs all deconfliction checks and
        returns a comprehensive safety report.

        Args:
            primary_mission: Primary drone's planned trajectory.
            simulated_flights: List of other drones' trajectories in airspace.

        Returns:
            Dict with keys:
                'status': 'clear' | 'conflict_detected'
                'primary_drone_id': ID of primary drone
                'num_conflicts': Total number of conflicts detected
                'num_critical': Number of critical-severity conflicts
                'num_warnings': Number of warning-severity conflicts
                'details': List of detailed conflict dicts (one per simulated flight)
                'recommendation': 'proceed' | 'hold' | 'reroute'
                'overall_safety_score': Float 0.0 (unsafe) to 1.0 (safe)
                'summary': Human-readable summary string

        Details Format:
            Each item in 'details' contains:
                'conflicting_drone_id': ID of simulated drone
                'status': 'clear' | 'conflict_detected'
                'min_distance': Minimum distance found (meters)
                'time_of_closest_approach': Time when closest (seconds)
                'conflict_location': (x, y, z) position of closest approach
                'severity': 'critical' | 'warning' | 'none'
                'reason': Explanation string
                'time_to_collision': Minimum positive TTC if approaching (seconds), None otherwise
                'ttc_at_closest_approach': TTC at time of closest approach

        Example:
            >>> engine = DeconflictionEngine(safety_radius=5.0)
            >>> primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], "primary")
            >>> sims = [
            ...     Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], "sim1"),  # Safe
            ...     Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], "sim2")    # Hovering at path
            ... ]
            >>> result = engine.query_mission_safety(primary, sims)
            >>> print(f"Status: {result['status']}")
            >>> print(f"Critical: {result['num_critical']}, Warnings: {result['num_warnings']}")
            >>> for detail in result['details']:
            ...     print(f"  {detail['conflicting_drone_id']}: {detail['severity']}")
        """
        
        # Perform spatial conflict checks
        conflicts = check_multi_drone_conflicts(
            primary_mission,
            simulated_flights,
            safety_radius=self.safety_radius,
            dt=self.dt
        )
        
        # Aggregate conflict statistics
        num_critical = 0
        num_warnings = 0
        detailed_conflicts = []
        
        for conflict in conflicts:
            if conflict['status'] == 'conflict_detected':
                if conflict['severity'] == 'critical':
                    num_critical += 1
                elif conflict['severity'] == 'warning':
                    num_warnings += 1
            
            detailed_conflicts.append(conflict)
        
        # Determine overall recommendation
        has_conflict = (num_critical + num_warnings) > 0
        has_critical_conflict = num_critical > 0
        recommendation = self._compute_recommendation(num_critical, num_warnings)

        # Compute safety score
        safety_score = self._compute_safety_score(num_critical, num_warnings)

        # Generate summary
        summary = self._generate_summary(
            has_critical_conflict,
            num_critical,
            num_warnings,
            primary_mission.drone_id
        )

        return {
            'status': 'conflict_detected' if has_conflict else 'clear',
            'primary_drone_id': primary_mission.drone_id,
            'num_conflicts': len([c for c in detailed_conflicts if c['status'] == 'conflict_detected']),
            'num_critical': num_critical,
            'num_warnings': num_warnings,
            'details': detailed_conflicts,
            'recommendation': recommendation,
            'overall_safety_score': safety_score,
            'summary': summary,
            'timestamp': None  # Reserved for future use
        }
    
    def query_mission_with_margins(
        self,
        primary_mission: Trajectory,
        simulated_flights: List[Trajectory]
    ) -> Dict:
        """
        Extended query that includes detailed separation margins.
        
        Useful for understanding how close a mission comes to violations.
        
        Args:
            primary_mission: Primary drone's trajectory.
            simulated_flights: List of simulated trajectories.
        
        Returns:
            Same as query_mission_safety(), but each conflict detail includes:
                'margin': min_distance - safety_radius (negative if conflict)
                'margin_percentage': (min_distance / safety_radius) * 100
        """
        base_result = self.query_mission_safety(primary_mission, simulated_flights)
        
        # Add margin information to each conflict
        enriched_details = []
        for i, conflict in enumerate(base_result['details']):
            margins = compute_separation_margins(
                primary_mission,
                simulated_flights[i],
                self.safety_radius,
                self.dt
            )
            conflict['margin'] = margins['min_distance_margin']
            conflict['margin_percentage'] = margins['margin_percentage']
            conflict['spatial_separation_vector'] = margins['spatial_separation_vector']
            enriched_details.append(conflict)
        
        base_result['details'] = enriched_details
        return base_result
    
    @staticmethod
    def _compute_recommendation(num_critical: int, num_warnings: int) -> str:
        """
        Determine operational recommendation based on conflict counts.
        
        Args:
            num_critical: Number of critical conflicts.
            num_warnings: Number of warning-level conflicts.
        
        Returns:
            'proceed': Safe to execute mission.
            'reroute': Minor conflicts; consider rerouting.
            'hold': Critical conflicts; do not proceed.
        """
        if num_critical > 0:
            return 'hold'
        elif num_warnings > 0:
            return 'reroute'
        else:
            return 'proceed'
    
    @staticmethod
    def _compute_safety_score(num_critical: int, num_warnings: int) -> float:
        """
        Compute overall safety score (0.0 = unsafe, 1.0 = safe).
        
        Scoring:
            - Each critical conflict: -0.5 points
            - Each warning conflict: -0.1 points
            - Clamped to [0.0, 1.0]
        """
        score = 1.0 - (0.5 * num_critical) - (0.1 * num_warnings)
        return max(0.0, min(1.0, score))
    
    @staticmethod
    def _generate_summary(
        has_critical: bool,
        num_critical: int,
        num_warnings: int,
        drone_id: str
    ) -> str:
        """Generate human-readable summary of query result."""
        if has_critical:
            return (f"Mission {drone_id} UNSAFE: {num_critical} critical "
                    f"conflict(s) detected. Do not proceed.")
        elif num_warnings > 0:
            return (f"Mission {drone_id} HAS WARNINGS: {num_warnings} "
                    f"warning(s) detected. Consider rerouting.")
        else:
            return f"Mission {drone_id} is SAFE to execute."
    
    def set_safety_radius(self, radius: float):
        """Update the safety radius parameter."""
        self.safety_radius = radius
    
    def set_dt(self, dt: float):
        """Update the time sampling interval."""
        self.dt = dt

    def __repr__(self) -> str:
        """String representation."""
        return (f"DeconflictionEngine(safety_radius={self.safety_radius}m, "
                f"dt={self.dt}s)")
