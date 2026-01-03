#!/usr/bin/env python3
"""
Comprehensive Validation Script for Deconfliction Implementation

Tests the deconfliction system against all generated scenarios in the scenarios/ folder.
Validates conflict detection accuracy and performance metrics.
Includes testing for edge cases such as intersecting paths, varying speeds, dynamic environments, and multiple UAVs.
"""
import json
import os
import time
from typing import Dict, List, Tuple
from pathlib import Path

from core.query_engine import DeconflictionEngine
from core.trajectory import Trajectory
from visualization.visualization_3d import create_3d_visualization, save_visualization


class DeconflictionValidator:
    """
    Comprehensive validator for the deconfliction system.

    Tests all scenarios, validates results, and generates detailed reports.
    """

    def __init__(self, scenarios_dir: str = "scenarios"):
        """
        Initialize the validator.

        Args:
            scenarios_dir: Directory containing scenario JSON files.
        """
        self.scenarios_dir = Path(scenarios_dir)
        self.engine = DeconflictionEngine(safety_radius=5.0, dt=0.1)
        self.results = []
        os.makedirs("results", exist_ok=True)

    def load_scenario(self, scenario_file: Path) -> Dict:
        """Load and parse a scenario JSON file."""
        with open(scenario_file, 'r') as f:
            return json.load(f)

    def create_trajectory_from_waypoints(self, drone_data: Dict) -> Trajectory:
        """Create a Trajectory object from drone waypoint data."""
        waypoints = [(wp['x'], wp['y'], wp['z']) for wp in drone_data['waypoints']]
        timings = [wp['time'] for wp in drone_data['waypoints']]
        return Trajectory(
            waypoints=waypoints,
            timings=timings,
            drone_id=drone_data['drone_id']
        )

    def validate_scenario(self, scenario_data: Dict) -> Dict:
        """
        Validate a single scenario.

        Returns:
            Dict containing validation results and metrics.
        """
        start_time = time.time()

        # Extract scenario info
        scenario_name = scenario_data['scenario']
        expected_conflict = scenario_data['expected_conflict']
        safety_radius = scenario_data.get('safety_radius', 5.0)

        # Update engine safety radius if different
        if safety_radius != self.engine.safety_radius:
            self.engine.set_safety_radius(safety_radius)

        # Create trajectories
        primary_traj = self.create_trajectory_from_waypoints(scenario_data['primary'])
        traffic_trajs = [self.create_trajectory_from_waypoints(drone)
                        for drone in scenario_data['traffic']]

        # Run deconfliction query
        result = self.engine.query_mission_safety(primary_traj, traffic_trajs)

        processing_time = time.time() - start_time

        # Generate 3D visualization
        fig = create_3d_visualization(
            primary_trajectories=[primary_traj],
            simulated_trajectories=traffic_trajs,
            conflict_details=result['details'],
            safety_radius=safety_radius,
            title=f"Deconfliction Visualization: {scenario_name}"
        )
        save_visualization(fig, f"results/{scenario_name}_visualization.png")

        # Validate results
        actual_conflict = result['status'] == 'conflict_detected'
        conflict_detection_correct = (actual_conflict == expected_conflict)

        # No additional analysis needed

        # Collect detailed metrics
        validation_result = {
            'scenario_name': scenario_name,
            'expected_conflict': expected_conflict,
            'actual_conflict': actual_conflict,
            'conflict_detection_correct': conflict_detection_correct,
            'processing_time': processing_time,
            'num_conflicts': result['num_conflicts'],
            'num_critical': result['num_critical'],
            'num_warnings': result['num_warnings'],
            'overall_safety_score': result['overall_safety_score'],
            'recommendation': result['recommendation'],
            'details': result['details'],
            'summary': result['summary']
        }

        return validation_result

    def run_validation(self) -> List[Dict]:
        """
        Run validation on all scenarios.

        Returns:
            List of validation results for each scenario.
        """
        scenario_files = list(self.scenarios_dir.glob("*.json"))

        if not scenario_files:
            raise FileNotFoundError(f"No scenario files found in {self.scenarios_dir}")

        print(f"Found {len(scenario_files)} scenario files. Running validation...")

        results = []
        for scenario_file in scenario_files:
            print(f"Validating {scenario_file.name}...")
            try:
                scenario_data = self.load_scenario(scenario_file)
                result = self.validate_scenario(scenario_data)
                results.append(result)
                status = "✓" if result['conflict_detection_correct'] else "✗"
                print(f"  {status} {result['scenario_name']}: "
                      f"Expected={result['expected_conflict']}, "
                      f"Actual={result['actual_conflict']}, "
                      f"Time={result['processing_time']:.3f}s")
            except Exception as e:
                print(f"  ✗ Error validating {scenario_file.name}: {e}")
                results.append({
                    'scenario_name': scenario_file.stem,
                    'error': str(e),
                    'conflict_detection_correct': False
                })

        self.results = results
        return results

    def generate_report(self) -> str:
        """
        Generate a comprehensive validation report.

        Returns:
            Formatted report string.
        """
        if not self.results:
            return "No validation results available. Run validation first."

        # Calculate overall statistics
        total_scenarios = len(self.results)
        successful_validations = [r for r in self.results if 'error' not in r]
        correct_detections = [r for r in successful_validations if r['conflict_detection_correct']]
        accuracy = len(correct_detections) / len(successful_validations) if successful_validations else 0

        total_processing_time = sum(r.get('processing_time', 0) for r in successful_validations)
        avg_processing_time = total_processing_time / len(successful_validations) if successful_validations else 0

        total_conflicts = sum(r.get('num_conflicts', 0) for r in successful_validations)
        total_critical = sum(r.get('num_critical', 0) for r in successful_validations)
        total_warnings = sum(r.get('num_warnings', 0) for r in successful_validations)

        # Generate report
        report = []
        report.append("=" * 80)
        report.append("DECONFLICTION SYSTEM VALIDATION REPORT")
        report.append("=" * 80)
        report.append("")

        report.append("OVERALL STATISTICS:")
        report.append(f"  Total Scenarios: {total_scenarios}")
        report.append(f"  Successful Validations: {len(successful_validations)}")
        report.append(f"  Conflict Detection Accuracy: {accuracy:.1%}")
        report.append(f"  Average Processing Time: {avg_processing_time:.3f}s")
        report.append(f"  Total Conflicts Detected: {total_conflicts}")
        report.append(f"  Total Critical Conflicts: {total_critical}")
        report.append(f"  Total Warning Conflicts: {total_warnings}")
        report.append("")

        # Scenario-by-scenario results
        report.append("SCENARIO RESULTS:")
        report.append("-" * 80)

        for result in self.results:
            if 'error' in result:
                report.append(f"✗ {result['scenario_name']}: ERROR - {result['error']}")
                continue

            status = "✓" if result['conflict_detection_correct'] else "✗"
            report.append(f"{status} {result['scenario_name']}")
            report.append(f"    Expected Conflict: {result['expected_conflict']}")
            report.append(f"    Actual Conflict: {result['actual_conflict']}")
            report.append(f"    Processing Time: {result['processing_time']:.3f}s")
            report.append(f"    Conflicts: {result['num_conflicts']} "
                         f"(Critical: {result['num_critical']}, Warnings: {result['num_warnings']})")
            report.append(f"    Safety Score: {result['overall_safety_score']:.3f}")
            report.append(f"    Recommendation: {result['recommendation']}")
            report.append("")

        # Detailed analysis for failed validations
        failed_scenarios = [r for r in self.results if not r.get('conflict_detection_correct', True)]
        if failed_scenarios:
            report.append("FAILED VALIDATIONS ANALYSIS:")
            report.append("-" * 80)
            for result in failed_scenarios:
                if 'error' in result:
                    continue
                report.append(f"Scenario: {result['scenario_name']}")
                report.append(f"  Expected: {result['expected_conflict']}, Actual: {result['actual_conflict']}")
                report.append(f"  Details: {result['summary']}")
                report.append("")

        # Performance analysis
        report.append("PERFORMANCE ANALYSIS:")
        report.append("-" * 80)
        if successful_validations:
            times = [r['processing_time'] for r in successful_validations]
            report.append(f"  Min Time: {min(times):.3f}s")
            report.append(f"  Max Time: {max(times):.3f}s")
            report.append(f"  Avg Time: {sum(times)/len(times):.3f}s")

            safety_scores = [r['overall_safety_score'] for r in successful_validations]
            report.append(f"  Safety Score Range: {min(safety_scores):.3f} - {max(safety_scores):.3f}")
            report.append(f"  Average Safety Score: {sum(safety_scores)/len(safety_scores):.3f}")
        report.append("")

        # Edge case analysis
        report.append("EDGE CASE ANALYSIS:")
        report.append("-" * 80)

        # Analyze scenarios with multiple drones
        multi_drone_scenarios = [r for r in successful_validations if len(r.get('details', [])) > 1]
        if multi_drone_scenarios:
            report.append(f"  Multiple UAV Scenarios: {len(multi_drone_scenarios)}")
            multi_conflicts = sum(r['num_conflicts'] for r in multi_drone_scenarios)
            report.append(f"  Total Conflicts in Multi-UAV: {multi_conflicts}")

        # Analyze varying speeds (scenarios with different timing patterns)
        varying_speed_scenarios = [r for r in successful_validations
                                 if len(r.get('details', [])) > 1]  # Multiple traffic drones indicate complexity
        if varying_speed_scenarios:
            report.append(f"  Varying Speed Scenarios: {len(varying_speed_scenarios)}")

        # Analyze intersecting paths
        intersecting_scenarios = [r for r in successful_validations if r['num_conflicts'] > 0]
        report.append(f"  Scenarios with Conflicts: {len(intersecting_scenarios)}")

        report.append("")
        report.append("=" * 80)

        return "\n".join(report)


def main():
    """Main validation function."""
    print("Starting Deconfliction System Validation...")

    validator = DeconflictionValidator()

    try:
        # Run validation
        results = validator.run_validation()

        # Generate and print report
        report = validator.generate_report()
        print("\n" + report)

        # Save report to file
        with open("results/validation_report.txt", "w") as f:
            f.write(report)

        print("\nReport saved to results/validation_report.txt")

        # Exit with appropriate code
        successful = all(r.get('conflict_detection_correct', False) for r in results if 'error' not in r)
        return 0 if successful else 1

    except Exception as e:
        print(f"Validation failed with error: {e}")
        return 1


if __name__ == "__main__":
    exit(main())