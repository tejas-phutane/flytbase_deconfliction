"""
Demo: Interactive scenario selection and 3D visualization.
"""

import json
import sys
from pathlib import Path
import matplotlib.pyplot as plt

# Add project root to path for imports
sys.path.insert(0, str(Path(__file__).parent.parent))

from core.trajectory import Trajectory
from visualization.visualization_3d import create_3d_visualization


def print_scenario_summary(scenario_file: Path):
    """Print summary of a scenario."""
    with open(scenario_file) as f:
        data = json.load(f)
    
    scenario = data["scenario"]
    primary = data["primary"]["waypoints"]
    traffic = data["traffic"]
    
    print(f"\n{scenario.upper()}")
    print(f"  Description: {data['description']}")
    print(f"  Duration: {primary[0]['time']:.1f}s - {primary[-1]['time']:.1f}s")
    print(f"  Safety radius: {data['safety_radius']}m")
    print(f"  Primary waypoints: {len(primary)}")
    print(f"  Traffic drones: {len(traffic)}")
    print(f"  Expected conflict: {data.get('expected_conflict', 'N/A')}")
    
    # Print first and last waypoints
    print(f"  Primary route:")
    print(f"    Start: ({primary[0]['x']:.0f}, {primary[0]['y']:.0f}, {primary[0]['z']:.0f}) at t={primary[0]['time']:.0f}s")
    print(f"    End:   ({primary[-1]['x']:.0f}, {primary[-1]['y']:.0f}, {primary[-1]['z']:.0f}) at t={primary[-1]['time']:.0f}s")
    
    for i, traffic_traj in enumerate(traffic):
        first = traffic_traj["waypoints"][0]
        last = traffic_traj["waypoints"][-1]
        print(f"  Traffic {i+1} ({traffic_traj['drone_id']}):")
        print(f"    Start: ({first['x']:.0f}, {first['y']:.0f}, {first['z']:.0f}) at t={first['time']:.0f}s")
        print(f"    End:   ({last['x']:.0f}, {last['y']:.0f}, {last['z']:.0f}) at t={last['time']:.0f}s")


def visualize_scenario(scenario_file: Path):
    """Generate and display 3D visualization for a scenario."""
    with open(scenario_file) as f:
        data = json.load(f)

    # Create primary trajectory
    primary_wps = [(wp['x'], wp['y'], wp['z']) for wp in data['primary']['waypoints']]
    primary_times = [wp['time'] for wp in data['primary']['waypoints']]
    primary_traj = Trajectory(
        waypoints=primary_wps,
        timings=primary_times,
        drone_id=data['primary']['drone_id']
    )

    # Create traffic trajectories
    traffic_trajs = []
    for traj_data in data['traffic']:
        wps = [(wp['x'], wp['y'], wp['z']) for wp in traj_data['waypoints']]
        times = [wp['time'] for wp in traj_data['waypoints']]
        traj = Trajectory(
            waypoints=wps,
            timings=times,
            drone_id=traj_data['drone_id']
        )
        traffic_trajs.append(traj)

    # Create visualization
    fig = create_3d_visualization(
        primary_trajectories=[primary_traj],
        simulated_trajectories=traffic_trajs,
        conflict_details=[],  # No conflicts in generated scenarios
        safety_radius=data['safety_radius'],
        title=f"Scenario: {data['scenario'].upper()}"
    )

    # Display the plot
    plt.show()


def main():
    """Interactive scenario selection and visualization."""
    print("="*70)
    print("INTERACTIVE SCENARIO VISUALIZATION")
    print("="*70)

    scenario_dir = Path("./scenarios")

    if not scenario_dir.exists():
        print("❌ scenarios/ directory not found. Run trajectory_generator.py first!")
        return

    scenario_files = sorted(scenario_dir.glob("*.json"))
    scenario_files = [f for f in scenario_files if f.name != "README.json"]

    if not scenario_files:
        print("No scenarios found!")
        return

    print(f"\nFound {len(scenario_files)} scenarios:")
    for i, scenario_file in enumerate(scenario_files, 1):
        print(f"{i}. {scenario_file.stem}")

    print("\nSelect a scenario to view its summary and 3D visualization.")
    print("Enter the number, or 0 to exit.")

    while True:
        try:
            choice = input("\nYour choice: ").strip()
            if choice == '0':
                print("Exiting...")
                break
            idx = int(choice) - 1
            if 0 <= idx < len(scenario_files):
                scenario_file = scenario_files[idx]
                print_scenario_summary(scenario_file)
                print("\nDisplaying 3D visualization...")
                visualize_scenario(scenario_file)
            else:
                print("Invalid choice. Please enter a number between 1 and {}.".format(len(scenario_files)))
        except ValueError:
            print("Invalid input. Please enter a number.")
        except KeyboardInterrupt:
            print("\nExiting...")
            break


if __name__ == "__main__":
    main()