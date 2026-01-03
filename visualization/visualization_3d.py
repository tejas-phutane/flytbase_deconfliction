#!/usr/bin/env python3
"""
3D Visualization Script for UAV Trajectory Deconfliction

Displays UAV trajectories and conflict zones in 3D space.
- Primary drone paths: Blue
- Simulated traffic: Red
- Conflict points: Orange

Author: FlytBase Deconfliction System
"""

import matplotlib.pyplot as plt
import numpy as np
from typing import List, Dict, Optional, Any
from core.trajectory import Trajectory


def plot_trajectory_3d(ax: Any, trajectory: Trajectory, color: str, label: str, linewidth: float = 2.0):
    """
    Plot a single trajectory in 3D space.

    Args:
        ax: Matplotlib 3D axes object
        trajectory: Trajectory object to plot
        color: Color for the trajectory line
        label: Label for the legend
        linewidth: Width of the trajectory line
    """
    waypoints = trajectory.waypoints
    if not waypoints:
        return

    x_vals, y_vals, z_vals = zip(*waypoints)

    ax.plot(x_vals, y_vals, z_vals, color=color, label=label, linewidth=linewidth)

    # Add start and end markers
    ax.scatter(x_vals[0], y_vals[0], z_vals[0], color=color, marker='o', s=50, alpha=0.8)
    ax.scatter(x_vals[-1], y_vals[-1], z_vals[-1], color=color, marker='s', s=50, alpha=0.8)


def plot_conflict_points(ax: Any, conflict_details: List[Dict], safety_radius: float = 5.0):
    """
    Plot conflict points and zones.

    Args:
        ax: Matplotlib 3D axes object
        conflict_details: List of conflict dictionaries from query results
        safety_radius: Safety radius for conflict zone visualization
    """
    conflict_locations = []
    for conflict in conflict_details:
        if conflict['status'] == 'conflict_detected' and conflict['conflict_location']:
            loc = conflict['conflict_location']
            conflict_locations.append(loc)

            # Plot conflict point
            ax.scatter(loc[0], loc[1], loc[2], color='orange', marker='x', s=100,
                      label='Conflict Point' if len(conflict_locations) == 1 else "")

            # Plot conflict zone (sphere around conflict point)
            u, v = np.mgrid[0:2*np.pi:20j, 0:np.pi:10j]
            x = loc[0] + safety_radius * np.cos(u) * np.sin(v)
            y = loc[1] + safety_radius * np.sin(u) * np.sin(v)
            z = loc[2] + safety_radius * np.cos(v)
            ax.plot_surface(x, y, z, color='orange', alpha=0.1, linewidth=0)


def create_3d_visualization(
    primary_trajectories: List[Trajectory],
    simulated_trajectories: List[Trajectory],
    conflict_details: List[Dict],
    safety_radius: float = 5.0,
    title: str = "UAV Trajectory Deconfliction Visualization"
) -> Any:
    """
    Create a comprehensive 3D visualization of UAV trajectories and conflicts.

    Args:
        primary_trajectories: List of primary drone trajectories (blue)
        simulated_trajectories: List of simulated traffic trajectories (red)
        conflict_details: Conflict detection results
        safety_radius: Safety radius for conflict zones
        title: Plot title

    Returns:
        Matplotlib figure object
    """
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection='3d')

    # Plot primary trajectories
    for i, traj in enumerate(primary_trajectories):
        label = f"Primary: {traj.drone_id}" if len(primary_trajectories) == 1 else f"Primary {i+1}"
        plot_trajectory_3d(ax, traj, 'blue', label)

    # Plot simulated traffic
    for i, traj in enumerate(simulated_trajectories):
        label = f"Traffic: {traj.drone_id}" if len(simulated_trajectories) <= 3 else ""
        plot_trajectory_3d(ax, traj, 'red', label)

    # Plot conflict points and zones
    plot_conflict_points(ax, conflict_details, safety_radius)

    # Configure plot
    ax.set_xlabel('X Position (m)')
    ax.set_ylabel('Y Position (m)')
    ax.set_zlabel('Z Position (m)')
    ax.set_title(title)

    # Add legend
    ax.legend(loc='upper left', bbox_to_anchor=(1.05, 1))

    # Set equal aspect ratio
    all_bounds = [traj.get_trajectory_bounds() for traj in primary_trajectories + simulated_trajectories]
    if all_bounds:
        min_x = min(b[0] for b in all_bounds)
        max_x = max(b[1] for b in all_bounds)
        min_y = min(b[2] for b in all_bounds)
        max_y = max(b[3] for b in all_bounds)
        min_z = min(b[4] for b in all_bounds)
        max_z = max(b[5] for b in all_bounds)
        range_x = max_x - min_x
        range_y = max_y - min_y
        range_z = max_z - min_z
        max_range = max(range_x, range_y, range_z)
        center_x = (min_x + max_x) / 2
        center_y = (min_y + max_y) / 2
        center_z = (min_z + max_z) / 2
        ax.set_xlim(center_x - max_range/2, center_x + max_range/2)
        ax.set_ylim(center_y - max_range/2, center_y + max_range/2)
        ax.set_zlim(center_z - max_range/2, center_z + max_range/2)

    return fig


def save_visualization(fig: Any, filename: str, dpi: int = 300):
    """
    Save the visualization to a file.

    Args:
        fig: Matplotlib figure object
        filename: Output filename (should include extension like .png, .pdf)
        dpi: Resolution for raster formats
    """
    fig.savefig(filename, dpi=dpi, bbox_inches='tight')
    plt.close(fig)
    print(f"Visualization saved to {filename}")


def show_visualization(fig: Any):
    """
    Display the visualization interactively.

    Args:
        fig: Matplotlib figure object
    """
    plt.show()


if __name__ == "__main__":
    # Example usage with demo data
    from core.query_engine import DeconflictionEngine

    # Create sample trajectories
    primary = Trajectory(
        waypoints=[(0, 0, 10), (50, 0, 10), (50, 50, 10)],
        timings=[0.0, 25.0, 50.0],
        drone_id="delivery_drone_1"
    )

    simulated = [
        Trajectory(
            waypoints=[(25, 0, 10), (25, 0, 10)],
            timings=[0.0, 50.0],
            drone_id="traffic_drone_a"
        ),
        Trajectory(
            waypoints=[(50, 25, 10), (50, 25, 10)],
            timings=[0.0, 50.0],
            drone_id="traffic_drone_b"
        )
    ]

    # Run deconfliction analysis
    engine = DeconflictionEngine(safety_radius=5.0)
    result = engine.query_mission_safety(primary, simulated)

    # Create visualization
    fig = create_3d_visualization(
        primary_trajectories=[primary],
        simulated_trajectories=simulated,
        conflict_details=result['details'],
        title="UAV Deconfliction Demo"
    )

    # Save and show
    save_visualization(fig, "uav_deconfliction_visualization.png")
    show_visualization(fig)