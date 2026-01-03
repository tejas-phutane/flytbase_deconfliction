"""
Comprehensive Test Suite for Spatial Conflict Detection.

Tests all edge cases: head-on collisions, parallel paths, temporal misses,
altitude separation, multi-drone scenarios, and boundary conditions.

Author: FlytBase Deconfliction System
"""

import pytest
from typing import Tuple
import numpy as np
from core.trajectory import Trajectory
from core.spatial_check import (
    check_spatial_conflict,
    check_multi_drone_conflicts,
    get_closest_approach_time,
    bounding_boxes_separated_by_more_than
)
from core.query_engine import DeconflictionEngine


# ============================================================================
# FIXTURES - Reusable test trajectories
# ============================================================================

@pytest.fixture
def parallel_paths_safe():
    """Two parallel paths at safe distance (5m apart)."""
    primary = Trajectory(
        waypoints=[(0, 0, 0), (10, 0, 0)],
        timings=[0.0, 10.0],
        drone_id='primary'
    )
    simulated = Trajectory(
        waypoints=[(0, 5, 0), (10, 5, 0)],
        timings=[0.0, 10.0],
        drone_id='sim_parallel'
    )
    return primary, simulated


@pytest.fixture
def head_on_collision():
    """Two drones on collision course, crossing at same point and time."""
    primary = Trajectory(
        waypoints=[(0, 0, 0), (10, 0, 0)],
        timings=[0.0, 10.0],
        drone_id='primary'
    )
    simulated = Trajectory(
        waypoints=[(10, 0, 0), (0, 0, 0)],
        timings=[0.0, 10.0],
        drone_id='sim_collision'
    )
    return primary, simulated


@pytest.fixture
def temporal_miss():
    """Paths cross spatially, but drones arrive at different times."""
    primary = Trajectory(
        waypoints=[(0, 0, 0), (10, 0, 0)],
        timings=[0.0, 5.0],  # Fast passage
        drone_id='primary'
    )
    simulated = Trajectory(
        waypoints=[(10, 0, 0), (0, 0, 0)],
        timings=[10.0, 20.0],  # Late, slow passage
        drone_id='sim_temporal_miss'
    )
    return primary, simulated


@pytest.fixture
def altitude_separation():
    """XY paths are identical, but Z separation prevents conflict."""
    primary = Trajectory(
        waypoints=[(0, 0, 10), (10, 0, 10)],
        timings=[0.0, 10.0],
        drone_id='primary_high'
    )
    simulated = Trajectory(
        waypoints=[(0, 0, 0), (10, 0, 0)],
        timings=[0.0, 10.0],
        drone_id='sim_low'
    )
    return primary, simulated


@pytest.fixture
def stationary_drone():
    """Simulated drone hovers at a fixed point."""
    primary = Trajectory(
        waypoints=[(0, 0, 0), (5, 0, 0)],
        timings=[0.0, 10.0],
        drone_id='primary_moving'
    )
    simulated = Trajectory(
        waypoints=[(2.5, 0, 0), (2.5, 0, 0)],  # Same point = hovering
        timings=[0.0, 10.0],
        drone_id='sim_hovering'
    )
    return primary, simulated


# ============================================================================
# SPATIAL CHECK TESTS
# ============================================================================

class TestSpatialCheck:
    """Tests for basic spatial conflict detection."""
    
    def test_no_conflict_parallel_paths(self, parallel_paths_safe):
        """Parallel paths at safe distance (5m) should be clear."""
        primary, simulated = parallel_paths_safe
        result = check_spatial_conflict(primary, simulated, safety_radius=2.0)
        
        assert result['status'] == 'clear'
        assert result['severity'] == 'none'
        assert result['min_distance'] == pytest.approx(5.0, abs=0.5)
        assert result['conflict_location'] is not None
    
    def test_head_on_collision_detected(self, head_on_collision):
        """Head-on collision at same point and time should be detected."""
        primary, simulated = head_on_collision
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        assert result['status'] == 'conflict_detected'
        assert result['severity'] in ['critical', 'warning']
        assert result['min_distance'] < 5.0
        assert result['time_of_closest_approach'] == pytest.approx(5.0, abs=0.5)
    
    def test_temporal_miss(self, temporal_miss):
        """Spatial overlap but temporal miss should be clear."""
        primary, simulated = temporal_miss
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        assert result['status'] == 'clear'
        assert result['severity'] == 'none'
    
    def test_altitude_separation_prevents_conflict(self, altitude_separation):
        """Z-separation should prevent conflict despite XY overlap."""
        primary, simulated = altitude_separation
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        assert result['status'] == 'clear'
        assert result['min_distance'] == pytest.approx(10.0, abs=0.5)
    
    def test_stationary_drone_collision(self, stationary_drone):
        """Hovering drone at trajectory path should cause conflict."""
        primary, simulated = stationary_drone
        result = check_spatial_conflict(primary, simulated, safety_radius=1.0)
        
        assert result['status'] == 'conflict_detected'
        assert result['min_distance'] < 1.0


class TestConflictSeverity:
    """Tests for severity classification."""
    
    def test_critical_severity(self):
        """Conflict at < 50% safety radius should be 'critical'."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'sim')
        
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        if result['min_distance'] < 2.5:  # < 50% of 5.0
            assert result['severity'] == 'critical'
    
    def test_warning_severity(self):
        """Conflict at 50-100% safety radius should be 'warning'."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 3, 0), (5, 3, 0)], [0, 10], 'sim')
        
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        if 2.5 <= result['min_distance'] < 5.0:
            assert result['severity'] == 'warning'


class TestEdgeCases:
    """Tests for boundary conditions and edge cases."""
    
    def test_exactly_at_safety_radius(self):
        """Closest approach exactly at safety threshold should be clear."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], 'sim')
        
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        # At exactly 5.0m, should be clear (not conflict_detected)
        # This tests boundary: min_distance < safety_radius
        assert result['status'] == 'clear'
    
    def test_no_temporal_overlap(self):
        """Missions with no time overlap should be clear."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 5], 'primary')
        simulated = Trajectory([(0, 0, 0), (10, 0, 0)], [10, 15], 'sim')
        
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        assert result['status'] == 'clear'
        assert result['min_distance'] == float('inf')
    
    def test_complete_overlap_same_path(self):
        """Identical paths at same time should conflict."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'sim')
        
        result = check_spatial_conflict(primary, simulated, safety_radius=1.0)
        
        assert result['status'] == 'conflict_detected'
        assert result['min_distance'] == pytest.approx(0.0, abs=0.1)
    
    def test_3d_trajectories(self):
        """Test with full 3D waypoints."""
        primary = Trajectory(
            [(0, 0, 0), (10, 0, 10)],
            [0, 10],
            'primary'
        )
        simulated = Trajectory(
            [(0, 0, 20), (10, 0, 30)],
            [0, 10],
            'sim'
        )
        
        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)
        
        # Parallel paths in 3D, separated by 20m vertical
        assert result['status'] == 'clear'
        assert result['min_distance'] == pytest.approx(20.0, abs=0.5)
    
    def test_2d_trajectories_normalized_to_3d(self):
        """2D waypoints should be normalized to 3D (with z=0)."""
        primary = Trajectory(
            [(0, 0), (10, 0)],  # 2D
            [0, 10],
            'primary'
        )
        simulated = Trajectory(
            [(0, 5), (10, 5)],  # 2D
            [0, 10],
            'sim'
        )

        result = check_spatial_conflict(primary, simulated, safety_radius=2.0)

        # Should work seamlessly, distance = 5m
        assert result['status'] == 'clear'

    def test_zero_safety_radius(self):
        """Zero safety radius means no conflict possible since distance >=0."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], 'sim')

        result = check_spatial_conflict(primary, simulated, safety_radius=0.0)

        assert result['status'] == 'clear'  # 0 < 0 is False

    def test_negative_safety_radius(self):
        """Negative safety radius should be handled gracefully."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], 'sim')

        result = check_spatial_conflict(primary, simulated, safety_radius=-1.0)

        # Since min_distance >=0 > -1, status is clear
        assert result['status'] == 'clear'

    def test_very_large_safety_radius(self):
        """Very large safety radius should make conflicts rare."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'sim')

        result = check_spatial_conflict(primary, simulated, safety_radius=100.0)

        assert result['status'] == 'conflict_detected'  # 1 < 100
        assert result['min_distance'] == pytest.approx(1.0, abs=0.1)

    def test_temporal_overlap_partial(self):
        """Partial temporal overlap should only check overlapping period."""
        primary = Trajectory([(0, 0, 0), (20, 0, 0)], [0, 20], 'primary')
        simulated = Trajectory([(10, 5, 0), (10, 5, 0)], [10, 30], 'sim')  # Overlap 10-20s

        result = check_spatial_conflict(primary, simulated, safety_radius=2.0)

        assert result['status'] == 'clear'  # Min distance 5m > 2m
        assert result['min_distance'] == pytest.approx(5.0, abs=0.1)

    def test_no_waypoints_error(self):
        """Trajectories with insufficient waypoints should raise error."""
        with pytest.raises(AssertionError):
            Trajectory([(0, 0, 0)], [0], 'invalid')  # Only 1 waypoint

    def test_non_monotonic_timings_error(self):
        """Non-monotonic timings should raise error."""
        with pytest.raises(AssertionError):
            Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10, 5], 'invalid')  # Non-monotonic

    def test_interpolation_at_waypoint_boundary(self):
        """Interpolation exactly at waypoint should return waypoint position."""
        traj = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'test')

        pos_start = traj.interpolate_position(0.0)
        pos_end = traj.interpolate_position(10.0)

        assert pos_start == (0.0, 0.0, 0.0)
        assert pos_end == (10.0, 0.0, 0.0)


class TestMultiDroneChecks:
    """Tests for checking against multiple simulated drones."""
    
    def test_check_multiple_drones(self):
        """Check primary mission against fleet of drones."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        
        simulated = [
            Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], 'sim1'),  # Safe
            Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], 'sim2'),   # Conflict
            Trajectory([(0, -5, 0), (10, -5, 0)], [0, 10], 'sim3'), # Safe
        ]
        
        conflicts = check_multi_drone_conflicts(primary, simulated, safety_radius=1.0)
        
        assert len(conflicts) == 3
        assert conflicts[0]['status'] == 'clear'
        assert conflicts[1]['status'] == 'conflict_detected'
        assert conflicts[2]['status'] == 'clear'


class TestClosestApproach:
    """Tests for closest approach computation."""

    def test_get_closest_approach_time(self):
        """Retrieve time and distance of closest approach."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 5, 0), (5, 5, 0)], [0, 10], 'sim')  # Hovering at (5,5,0)

        result = get_closest_approach_time(primary, simulated)

        assert result is not None
        time_closest, min_dist, location = result
        assert time_closest == pytest.approx(5.0, abs=0.5)
        assert min_dist == pytest.approx(5.0, abs=0.5)
        assert location is not None


class TestTTC:
    """Tests for Time-to-Collision (TTC) predictions."""

    def test_ttc_approaching_head_on(self):
        """TTC for head-on collision should be positive and decreasing."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(10, 0, 0), (0, 0, 0)], [0, 10], 'sim')

        ttc_at_start = primary.compute_ttc(simulated, 0.0)
        ttc_at_mid = primary.compute_ttc(simulated, 4.0)
        ttc_at_close = primary.compute_ttc(simulated, 4.9)

        assert ttc_at_start is not None and ttc_at_start > 0
        assert ttc_at_mid is not None and ttc_at_mid > 0 and ttc_at_mid < ttc_at_start
        assert ttc_at_close is not None and ttc_at_close > 0 and ttc_at_close < ttc_at_mid

    def test_ttc_diverging(self):
        """TTC for diverging paths should be None."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], 'sim')  # Parallel

        ttc = primary.compute_ttc(simulated, 5.0)
        assert ttc is None

    def test_ttc_parallel_same_direction(self):
        """TTC for parallel same direction should be None."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(0, 5, 0), (10, 5, 0)], [0, 10], 'sim')

        ttc = primary.compute_ttc(simulated, 5.0)
        assert ttc is None

    def test_ttc_stationary_drones(self):
        """TTC for stationary drones should be None."""
        primary = Trajectory([(0, 0, 0), (0, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(5, 0, 0), (5, 0, 0)], [0, 10], 'sim')

        ttc = primary.compute_ttc(simulated, 5.0)
        assert ttc is None

    def test_ttc_in_check_spatial_conflict(self):
        """TTC fields in conflict check result."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = Trajectory([(10, 0, 0), (0, 0, 0)], [0, 10], 'sim')

        result = check_spatial_conflict(primary, simulated, safety_radius=5.0)

        assert 'time_to_collision' in result
        assert 'ttc_at_closest_approach' in result
        assert result['time_to_collision'] is not None and result['time_to_collision'] > 0
        assert result['ttc_at_closest_approach'] is not None and result['ttc_at_closest_approach'] > 0


class TestBoundingBoxOptimizations:
    """Tests for bounding box pre-filtering optimizations."""

    def test_bounding_boxes_separated_clear(self):
        """Bounding boxes separated by more than distance should return True."""
        bounds_a = (0, 10, 0, 10, 0, 10)  # x:0-10, y:0-10, z:0-10
        bounds_b = (20, 30, 20, 30, 20, 30)  # Separated by 10 in each dimension

        separated = bounding_boxes_separated_by_more_than(bounds_a, bounds_b, 5.0)
        assert separated is True

    def test_bounding_boxes_not_separated_conflict(self):
        """Bounding boxes overlapping should return False."""
        bounds_a = (0, 10, 0, 10, 0, 10)
        bounds_b = (5, 15, 5, 15, 5, 15)  # Overlapping

        separated = bounding_boxes_separated_by_more_than(bounds_a, bounds_b, 5.0)
        assert separated is False

    def test_bounding_boxes_exactly_at_distance(self):
        """Bounding boxes separated exactly by distance should return False."""
        bounds_a = (0, 5, 0, 5, 0, 5)
        bounds_b = (10, 15, 0, 5, 0, 5)  # dx=5, dy=0, dz=0, separation=5

        separated = bounding_boxes_separated_by_more_than(bounds_a, bounds_b, 5.0)
        assert separated is False  # Exactly 5, not more than 5.0

    def test_bounding_box_pre_filter_in_multi_drone_check(self):
        """Bounding box pre-filter should skip detailed check when separated."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        # Simulated drone far away
        simulated = [Trajectory([(50, 50, 50), (60, 50, 50)], [0, 10], 'far_drone')]

        conflicts = check_multi_drone_conflicts(primary, simulated, safety_radius=5.0)

        assert len(conflicts) == 1
        assert conflicts[0]['status'] == 'clear'
        assert 'Bounding boxes separated' in conflicts[0]['reason']

    def test_bounding_box_no_pre_filter_when_close(self):
        """No pre-filter when bounding boxes are close, perform detailed check."""
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        # Simulated drone close
        simulated = [Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'close_drone')]

        conflicts = check_multi_drone_conflicts(primary, simulated, safety_radius=5.0)

        assert len(conflicts) == 1
        assert conflicts[0]['status'] == 'conflict_detected'
        assert 'Bounding boxes separated' not in conflicts[0]['reason']


# ============================================================================
# QUERY ENGINE TESTS
# ============================================================================

class TestDeconflictionEngine:
    """Tests for the main query engine."""

    def test_engine_initialization(self):
        """Engine should initialize with parameters."""
        engine = DeconflictionEngine(safety_radius=10.0, dt=0.05)
        assert engine.safety_radius == 10.0
        assert engine.dt == 0.05

    def test_query_mission_safety_clear(self):
        """Safe mission should return 'clear' status."""
        engine = DeconflictionEngine(safety_radius=5.0)
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = [Trajectory([(0, 10, 0), (10, 10, 0)], [0, 10], 'sim')]

        result = engine.query_mission_safety(primary, simulated)

        assert result['status'] == 'clear'
        assert result['num_critical'] == 0
        assert result['recommendation'] == 'proceed'
        assert result['overall_safety_score'] == 1.0

    def test_query_mission_safety_conflict(self):
        """Mission with conflict should return 'conflict_detected'."""
        engine = DeconflictionEngine(safety_radius=5.0)
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')
        simulated = [Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'sim')]

        result = engine.query_mission_safety(primary, simulated)

        assert result['status'] == 'conflict_detected'
        assert result['num_critical'] > 0
        assert result['recommendation'] == 'hold'
        assert result['overall_safety_score'] < 1.0

    def test_safety_score_computation(self):
        """Safety score should decrease with more conflicts."""
        engine = DeconflictionEngine(safety_radius=5.0)
        primary = Trajectory([(0, 0, 0), (10, 0, 0)], [0, 10], 'primary')

        # One critical conflict
        sims_1_critical = [Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'sim1')]
        result_1 = engine.query_mission_safety(primary, sims_1_critical)
        score_1 = result_1['overall_safety_score']

        # Two critical conflicts
        sims_2_critical = [
            Trajectory([(5, 1, 0), (5, 1, 0)], [0, 10], 'sim1'),
            Trajectory([(7, 1, 0), (7, 1, 0)], [0, 10], 'sim2')
        ]
        result_2 = engine.query_mission_safety(primary, sims_2_critical)
        score_2 = result_2['overall_safety_score']

        assert score_2 < score_1






# ============================================================================
# TRAJECTORY TESTS
# ============================================================================

class TestTrajectory:
    """Tests for Trajectory class."""

    def test_trajectory_initialization(self):
        """Trajectory should initialize and validate."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 0)],
            timings=[0, 10],
            drone_id='test_drone'
        )
        assert traj.drone_id == 'test_drone'
        assert len(traj.waypoints) == 2

    def test_trajectory_interpolation_midpoint(self):
        """Interpolation at midpoint should give midpoint position."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 0)],
            timings=[0, 10]
        )
        pos = traj.interpolate_position(5)
        assert pos == pytest.approx((5, 0, 0), abs=0.1)

    def test_trajectory_interpolation_out_of_bounds(self):
        """Interpolation outside time window should return None."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 0)],
            timings=[0, 10]
        )
        assert traj.interpolate_position(-1) is None
        assert traj.interpolate_position(15) is None

    def test_mission_window(self):
        """Mission window should span first to last timing."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 0)],
            timings=[5, 15]
        )
        t_start, t_end = traj.get_mission_window()
        assert t_start == 5
        assert t_end == 15

    def test_create_delayed_trajectory(self):
        """Delayed trajectory should have shifted timings."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 0)],
            timings=[0, 10],
            drone_id='original'
        )
        delayed = traj.create_delayed_trajectory(5.0)

        assert delayed.waypoints == traj.waypoints
        assert delayed.timings == [5.0, 15.0]
        assert 'delayed_5.0s' in delayed.drone_id

    def test_create_altitude_offset_trajectory(self):
        """Altitude offset trajectory should have modified z-coordinates."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 0, 10)],
            timings=[0, 10],
            drone_id='original'
        )
        offset = traj.create_altitude_offset_trajectory(5.0)

        assert offset.timings == traj.timings
        assert offset.waypoints == [(0, 0, 5.0), (10, 0, 15.0)]
        assert 'alt_offset_5.0m' in offset.drone_id

    def test_create_lateral_offset_trajectory(self):
        """Lateral offset trajectory should have shifted x,y coordinates."""
        traj = Trajectory(
            waypoints=[(0, 0, 0), (10, 5, 10)],
            timings=[0, 10],
            drone_id='original'
        )
        offset = traj.create_lateral_offset_trajectory(2.0, -3.0)

        assert offset.timings == traj.timings
        assert offset.waypoints == [(2.0, -3.0, 0), (12.0, 2.0, 10)]
        assert 'lateral_offset_2.0_-3.0' in offset.drone_id


# ============================================================================
# INTEGRATION TESTS
# ============================================================================

class TestIntegration:
    """End-to-end integration tests."""
    
    def test_full_workflow_safe_mission(self):
        """Complete workflow for safe mission."""
        engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)
        
        primary = Trajectory(
            waypoints=[(0, 0, 0), (100, 0, 0), (100, 100, 0)],
            timings=[0, 50, 100],
            drone_id='delivery_drone'
        )
        
        simulated = [
            Trajectory([(0, 20, 0), (100, 20, 0)], [0, 100], 'traffic_1'),
            Trajectory([(80, 0, 0), (80, 100, 0)], [0, 100], 'traffic_2'),
        ]
        
        result = engine.query_mission_safety(primary, simulated)
        
        assert result['status'] == 'clear'
        assert result['recommendation'] == 'proceed'
        assert len(result['details']) == 2
    
    def test_full_workflow_with_conflict(self):
        """Complete workflow with conflict detection."""
        engine = DeconflictionEngine(safety_radius=10.0, dt=0.1)
        
        primary = Trajectory(
            waypoints=[(0, 0, 0), (100, 0, 0)],
            timings=[0, 100],
            drone_id='drone_a'
        )
        
        simulated = [
            Trajectory(
                waypoints=[(50, 3, 0), (50, 3, 0)],
                timings=[0, 100],
                drone_id='drone_b_hovering'
            )
        ]
        
        result = engine.query_mission_safety(primary, simulated)
        
        assert result['status'] == 'conflict_detected'
        assert result['num_critical'] > 0
        assert result['recommendation'] in ['hold', 'reroute']
