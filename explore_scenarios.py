#!/usr/bin/env python3
"""
Interactive Scenario Explorer for UAV Trajectory Deconfliction

This script allows users to interactively explore 3D static plots or 4D spatio-temporal animations
for individual scenarios. Users can select from available scenarios, load the data, run deconfliction
analysis, and choose between static 3D visualization or interactive 4D animation showing
trajectory evolution over time.
"""

import json
import os
from typing import List, Dict, Any
from core.trajectory import Trajectory
from core.query_engine import DeconflictionEngine
from visualization.visualization_3d import create_3d_visualization, show_visualization
from visualization.visualization_4d import create_4d_visualization


def list_scenarios(scenarios_dir: str = "scenarios") -> List[str]:
    """
    List available scenario files.

    Args:
        scenarios_dir: Directory containing scenario JSON files

    Returns:
        List of scenario filenames (without .json extension)
    """
    if not os.path.exists(scenarios_dir):
        print(f"Scenarios directory '{scenarios_dir}' not found.")
        return []

    files = [f for f in os.listdir(scenarios_dir) if f.endswith('.json')]
    return sorted([os.path.splitext(f)[0] for f in files])


def load_scenario(scenario_name: str, scenarios_dir: str = "scenarios") -> Dict[str, Any]:
    """
    Load scenario data from JSON file.

    Args:
        scenario_name: Name of the scenario (without .json extension)
        scenarios_dir: Directory containing scenario files

    Returns:
        Scenario data dictionary
    """
    filepath = os.path.join(scenarios_dir, f"{scenario_name}.json")
    try:
        with open(filepath, 'r') as f:
            return json.load(f)
    except FileNotFoundError:
        print(f"Scenario file '{filepath}' not found.")
        return {}
    except json.JSONDecodeError:
        print(f"Error parsing scenario file '{filepath}'.")
        return {}


def create_trajectory_from_waypoints(drone_data: Dict[str, Any]) -> Trajectory:
    """
    Create a Trajectory object from drone waypoint data.

    Args:
        drone_data: Dictionary containing drone_id and waypoints

    Returns:
        Trajectory object
    """
    waypoints = [(wp['x'], wp['y'], wp['z']) for wp in drone_data['waypoints']]
    timings = [wp['time'] for wp in drone_data['waypoints']]
    return Trajectory(waypoints=waypoints, timings=timings, drone_id=drone_data['drone_id'])


def run_deconfliction_analysis(scenario_data: Dict[str, Any]) -> Dict[str, Any]:
    """
    Run deconfliction analysis on scenario data.

    Args:
        scenario_data: Scenario data dictionary

    Returns:
        Analysis result from DeconflictionEngine
    """
    safety_radius = scenario_data.get('safety_radius', 5.0)

    # Create deconfliction engine
    engine = DeconflictionEngine(safety_radius=safety_radius, dt=0.1)

    # Create primary trajectory
    primary_traj = create_trajectory_from_waypoints(scenario_data['primary'])

    # Create traffic trajectories
    traffic_trajs = [create_trajectory_from_waypoints(drone) for drone in scenario_data['traffic']]

    # Run analysis
    result = engine.query_mission_safety(primary_traj, traffic_trajs)

    return result


def display_scenario_info(scenario_data: Dict[str, Any], analysis_result: Dict[str, Any]):
    """
    Display scenario information and analysis results.

    Args:
        scenario_data: Scenario data dictionary
        analysis_result: Analysis result dictionary
    """
    print(f"\n=== Scenario: {scenario_data['scenario']} ===")
    print(f"Description: {scenario_data['description']}")
    print(f"Time Range: {scenario_data['start_time']} - {scenario_data['end_time']} seconds")
    print(f"Safety Radius: {scenario_data['safety_radius']} meters")
    print(f"Expected Conflict: {scenario_data['expected_conflict']}")
    print()

    print("Primary Drone:")
    print(f"  ID: {scenario_data['primary']['drone_id']}")
    print(f"  Waypoints: {len(scenario_data['primary']['waypoints'])}")
    print()

    print("Traffic Drones:")
    for i, drone in enumerate(scenario_data['traffic'], 1):
        print(f"  {i}. {drone['drone_id']} - {len(drone['waypoints'])} waypoints")
    print()

    print("Analysis Results:")
    print(f"  Status: {analysis_result['status']}")
    print(f"  Critical Conflicts: {analysis_result['num_critical']}")
    print(f"  Warning Conflicts: {analysis_result['num_warnings']}")
    print(f"  Safety Score: {analysis_result['overall_safety_score']:.2f}")
    print(f"  Recommendation: {analysis_result['recommendation']}")
    print()


def create_and_show_visualization(scenario_data: Dict[str, Any], analysis_result: Dict[str, Any], viz_type: str = '3d'):
    """
    Create and display visualization (3D static or 4D animated).

    Args:
        scenario_data: Scenario data dictionary
        analysis_result: Analysis result dictionary
        viz_type: Type of visualization ('3d' or '4d')
    """
    # Create trajectories
    primary_traj = create_trajectory_from_waypoints(scenario_data['primary'])
    traffic_trajs = [create_trajectory_from_waypoints(drone) for drone in scenario_data['traffic']]

    if viz_type == '4d':
        # Create 4D animated visualization
        animator = create_4d_visualization(
            primary_trajectories=[primary_traj],
            simulated_trajectories=traffic_trajs,
            conflict_details=analysis_result['details'],
            safety_radius=scenario_data.get('safety_radius', 5.0)
        )
        # Start animation
        animator.animate()
    else:
        # Create 3D static visualization
        title = f"Scenario: {scenario_data['scenario']} - {scenario_data['description']}"
        fig = create_3d_visualization(
            primary_trajectories=[primary_traj],
            simulated_trajectories=traffic_trajs,
            conflict_details=analysis_result['details'],
            safety_radius=scenario_data.get('safety_radius', 5.0),
            title=title
        )
        # Show visualization
        show_visualization(fig)


def main():
    """Main interactive loop for scenario exploration."""
    print("=== UAV Trajectory Deconfliction Scenario Explorer ===\n")

    # List available scenarios
    scenarios = list_scenarios()
    if not scenarios:
        print("No scenarios found. Please ensure scenario files exist in the 'scenarios' directory.")
        return

    print("Available Scenarios:")
    for i, scenario in enumerate(scenarios, 1):
        print(f"  {i}. {scenario}")
    print()

    # Scenario selection loop
    while True:
        try:
            choice = input("Select a scenario (number) or 'q' to quit: ").strip().lower()
            if choice == 'q':
                print("Goodbye!")
                break

            scenario_idx = int(choice) - 1
            if 0 <= scenario_idx < len(scenarios):
                selected_scenario = scenarios[scenario_idx]
                print(f"\nLoading scenario: {selected_scenario}")
                break
            else:
                print(f"Invalid choice. Please select a number between 1 and {len(scenarios)}.")
        except ValueError:
            print("Invalid input. Please enter a number or 'q' to quit.")

    if choice != 'q':
        # Load scenario data
        scenario_data = load_scenario(selected_scenario)
        if not scenario_data:
            return

        # Run deconfliction analysis
        print("Running deconfliction analysis...")
        analysis_result = run_deconfliction_analysis(scenario_data)

        # Display information
        display_scenario_info(scenario_data, analysis_result)

        # Visualization type selection
        while True:
            print("\nVisualization Options:")
            print("  1. 3D Static Plot")
            print("  2. 4D Interactive Animation (spatio-temporal)")
            viz_choice = input("Select visualization type (1 or 2): ").strip()
            if viz_choice == '1':
                viz_type = '3d'
                print("\nGenerating 3D static visualization...")
                break
            elif viz_choice == '2':
                viz_type = '4d'
                print("\nGenerating 4D interactive animation...")
                break
            else:
                print("Invalid choice. Please select 1 or 2.")

        # Create and show visualization
        create_and_show_visualization(scenario_data, analysis_result, viz_type)

        print("\nVisualization displayed. Close the plot window to continue exploring scenarios.")


if __name__ == "__main__":
    main()