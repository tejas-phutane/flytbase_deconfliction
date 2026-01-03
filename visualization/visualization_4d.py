#!/usr/bin/env python3
"""
4D Visualization Script for UAV Trajectory Deconfliction
(3D Space + Time Animation)

Displays animated 3D plots showing spatio-temporal evolution of trajectories and conflicts.
- Primary drone paths: Blue
- Simulated traffic: Red
- Conflict points: Orange (highlighted during conflict periods)
- Animation controls: Play/Pause, Time Slider

Author: FlytBase Deconfliction System
"""

import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button, Slider
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from typing import List, Dict, Optional, Any, Tuple
from core.trajectory import Trajectory
import time


class Uav:
    """
    3D UAV model for visualization.
    Represents a quadcopter with body, arms, and propellers.
    """

    def __init__(self, size: float = 2.0, color_body: str = 'blue', color_arms: str = 'black', color_props: str = 'red'):
        """
        Initialize UAV model.

        Args:
            size: Size of the UAV in meters
            color_body: Color of the body
            color_arms: Color of the arms
            color_props: Color of the propellers
        """
        self.size = size
        self.color_body = color_body
        self.color_arms = color_arms
        self.color_props = color_props

        # Body vertices (cube)
        s = size / 2
        self.body_vertices = np.array([
            [-s, -s, -s], [s, -s, -s], [s, s, -s], [-s, s, -s],  # bottom
            [-s, -s, s], [s, -s, s], [s, s, s], [-s, s, s]       # top
        ])

        # Body faces
        self.body_faces = [
            [0, 1, 2, 3],  # bottom
            [4, 5, 6, 7],  # top
            [0, 1, 5, 4],  # front
            [1, 2, 6, 5],  # right
            [2, 3, 7, 6],  # back
            [3, 0, 4, 7]   # left
        ]

        # Arm positions (relative to center)
        arm_length = size * 1.5
        self.arm_positions = np.array([
            [arm_length, 0, 0],   # front
            [-arm_length, 0, 0],  # back
            [0, arm_length, 0],   # right
            [0, -arm_length, 0]   # left
        ])

        # Propeller positions (at arm ends)
        self.prop_positions = self.arm_positions

    def get_model_at_position(self, position: Tuple[float, float, float], yaw: float = 0.0) -> Dict[str, Any]:
        """
        Get the 3D model data transformed to the given position and orientation.

        Args:
            position: (x, y, z) position
            yaw: Rotation around z-axis in radians

        Returns:
            Dict with 'body_faces', 'arm_lines', 'prop_points'
        """
        x, y, z = position

        # Rotation matrix for yaw
        cos_yaw = np.cos(yaw)
        sin_yaw = np.sin(yaw)
        rotation = np.array([
            [cos_yaw, -sin_yaw, 0],
            [sin_yaw, cos_yaw, 0],
            [0, 0, 1]
        ])

        # Transform body vertices
        transformed_body = np.dot(self.body_vertices, rotation.T) + np.array([x, y, z])

        # Transform arm positions
        transformed_arms = np.dot(self.arm_positions, rotation.T) + np.array([x, y, z])
        arm_lines = []
        for arm_end in transformed_arms:
            arm_lines.append(([x, arm_end[0]], [y, arm_end[1]], [z, arm_end[2]]))

        # Transform prop positions
        transformed_props = np.dot(self.prop_positions, rotation.T) + np.array([x, y, z])

        return {
            'body_faces': [transformed_body[face] for face in self.body_faces],
            'arm_lines': arm_lines,
            'prop_points': transformed_props
        }


def interpolate_trajectory_positions(trajectory: Trajectory, time_points: np.ndarray) -> np.ndarray:
    """
    Interpolate positions of a trajectory at given time points.

    Args:
        trajectory: Trajectory object
        time_points: Array of time points to interpolate at

    Returns:
        Array of shape (len(time_points), 3) with (x, y, z) positions
    """
    positions = []
    for t in time_points:
        pos = trajectory.interpolate_position(t)
        if pos is None:
            # If out of bounds, use last known position or None
            positions.append([np.nan, np.nan, np.nan])
        else:
            positions.append(list(pos))
    return np.array(positions)


def find_conflict_time_windows(conflict_details: List[Dict], time_resolution: float = 1.0) -> List[Tuple[float, float]]:
    """
    Extract time windows where conflicts occur.

    Args:
        conflict_details: List of conflict dictionaries
        time_resolution: Time window around conflict to highlight

    Returns:
        List of (start_time, end_time) tuples for conflict periods
    """
    conflict_windows = []
    for conflict in conflict_details:
        if conflict['status'] == 'conflict_detected' and conflict.get('time_of_closest_approach') is not None:
            t_conflict = conflict['time_of_closest_approach']
            # Highlight a window around the conflict time
            start = max(0, t_conflict - time_resolution)
            end = t_conflict + time_resolution
            conflict_windows.append((start, end))
    return conflict_windows


class Trajectory4DAnimator:
    """
    4D trajectory animator with interactive controls.
    """

    def __init__(self,
                 primary_trajectories: List[Trajectory],
                 simulated_trajectories: List[Trajectory],
                 conflict_details: List[Dict],
                 time_range: Optional[Tuple[float, float]] = None,
                 fps: int = 10,
                 safety_radius: float = 5.0):
        """
        Initialize the 4D animator.

        Args:
            primary_trajectories: List of primary drone trajectories
            simulated_trajectories: List of simulated traffic trajectories
            conflict_details: Conflict detection results
            time_range: (t_min, t_max) to animate, auto-detected if None
            fps: Frames per second for animation
            safety_radius: Safety radius for conflict visualization
        """
        self.primary_trajectories = primary_trajectories
        self.simulated_trajectories = simulated_trajectories
        self.conflict_details = conflict_details
        self.fps = fps
        self.safety_radius = safety_radius

        # Determine time range
        if time_range is None:
            all_trajectories = primary_trajectories + simulated_trajectories
            t_starts = [traj.get_mission_window()[0] for traj in all_trajectories]
            t_ends = [traj.get_mission_window()[1] for traj in all_trajectories]
            self.t_min = min(t_starts)
            self.t_max = max(t_ends)
        else:
            self.t_min, self.t_max = time_range

        # Create time points for animation (scaled to 10 seconds total playback time)
        self.time_points = np.linspace(self.t_min, self.t_max, int(10 * self.fps) + 1)

        # Pre-compute positions for all trajectories
        self.primary_positions = [interpolate_trajectory_positions(traj, self.time_points)
                                for traj in primary_trajectories]
        self.simulated_positions = [interpolate_trajectory_positions(traj, self.time_points)
                                  for traj in simulated_trajectories]

        # Initialize UAV models with beautiful colors
        self.primary_uavs = [Uav(size=3.0, color_body='skyblue', color_arms='royalblue', color_props='deepskyblue') for _ in self.primary_trajectories]
        self.simulated_uavs = [Uav(size=3.0, color_body='coral', color_arms='darkred', color_props='tomato') for _ in self.simulated_trajectories]

        # Initialize last positions and orientations to prevent flashing
        self.last_primary_positions = [None] * len(self.primary_trajectories)
        self.last_primary_yaws = [0.0] * len(self.primary_trajectories)
        self.last_simulated_positions = [None] * len(self.simulated_trajectories)
        self.last_simulated_yaws = [0.0] * len(self.simulated_trajectories)


        # Animation state
        self.is_playing = False
        self.current_frame = 0
        self.animation = None
        self._updating_from_slider = False

        # Setup plot
        self._setup_plot()

    def _setup_plot(self):
        """Setup the matplotlib figure and axes."""
        self.fig = plt.figure(figsize=(14, 10))
        self.ax = self.fig.add_subplot(111, projection='3d')

        # Create subplots for controls
        self.fig.subplots_adjust(bottom=0.25)

        # Time slider
        ax_slider = self.fig.add_axes([0.1, 0.1, 0.65, 0.03])
        self.slider = Slider(ax_slider, 'Time', self.t_min, self.t_max, valinit=self.t_min)
        self.slider.on_changed(self._on_slider_change)

        # Play/Pause button
        ax_button = self.fig.add_axes([0.8, 0.1, 0.1, 0.04])
        self.button = Button(ax_button, 'Play')
        self.button.on_clicked(self._toggle_play_pause)

        # Initialize plot elements
        self._init_plot_elements()

        # Set labels and title
        self.ax.set_xlabel('X Position (m)', fontsize=12, fontweight='bold')
        self.ax.set_ylabel('Y Position (m)', fontsize=12, fontweight='bold')
        self.ax.set_zlabel('Z Position (m)', fontsize=12, fontweight='bold')
        self.ax.set_title(f'4D UAV Trajectory Animation (t = {self.t_min:.1f}s)', fontsize=14, fontweight='bold', color='navy')

        # Enable grid
        self.ax.grid(True, alpha=0.3)

        # Set background color
        self.ax.set_facecolor('whitesmoke')

        # Set equal aspect ratio
        self._set_equal_aspect()

    def _init_plot_elements(self):
        """Initialize plot elements for trajectories and conflicts."""
        self.primary_lines = []
        self.primary_uav_artists = []
        self.simulated_lines = []
        self.simulated_uav_artists = []
        self.conflict_spheres = []

        # Primary trajectories (blue)
        for i, (traj, positions, uav) in enumerate(zip(self.primary_trajectories, self.primary_positions, self.primary_uavs)):
            # Full trajectory line (faded)
            line, = self.ax.plot([], [], [], color='dodgerblue', alpha=0.8, linewidth=3,
                                label=f'Primary: {traj.drone_id}')
            self.primary_lines.append(line)

            # UAV model artists
            artists = self._create_uav_artists(uav)
            self.primary_uav_artists.append(artists)

        # Simulated trajectories (red)
        for i, (traj, positions, uav) in enumerate(zip(self.simulated_trajectories, self.simulated_positions, self.simulated_uavs)):
            # Full trajectory line (faded)
            line, = self.ax.plot([], [], [], color='crimson', alpha=0.8, linewidth=3,
                                label=f'Traffic: {traj.drone_id}')
            self.simulated_lines.append(line)

            # UAV model artists
            artists = self._create_uav_artists(uav)
            self.simulated_uav_artists.append(artists)

        # Conflict spheres (initially hidden)
        self.conflict_spheres_data = []
        self.conflict_time_windows = []
        for conflict in self.conflict_details:
            if conflict['status'] == 'conflict_detected' and conflict.get('conflict_location') and conflict.get('time_of_closest_approach'):
                loc = conflict['conflict_location']
                t_conflict = conflict['time_of_closest_approach']
                # Store sphere data for later plotting
                u, v = np.mgrid[0:2*np.pi:10j, 0:np.pi:5j]
                x = loc[0] + self.safety_radius * np.cos(u) * np.sin(v)
                y = loc[1] + self.safety_radius * np.sin(u) * np.sin(v)
                z = loc[2] + self.safety_radius * np.cos(v)
                self.conflict_spheres_data.append((x, y, z))
                # Time window for this conflict
                start = max(0, t_conflict - 1.0)
                end = t_conflict + 1.0
                self.conflict_time_windows.append((start, end))
                # Initially plot with alpha 0
                sphere = self.ax.plot_wireframe(x, y, z, color='orange', alpha=0.0, linewidth=1)
                self.conflict_spheres.append(sphere)

        # Add legend
        self.ax.legend(loc='upper left', bbox_to_anchor=(1.05, 1))

    def _set_equal_aspect(self):
        """Set equal aspect ratio for 3D plot."""
        all_positions = []
        for positions in self.primary_positions + self.simulated_positions:
            valid_positions = positions[~np.isnan(positions).any(axis=1)]
            if len(valid_positions) > 0:
                all_positions.extend(valid_positions)

        if all_positions:
            all_positions = np.array(all_positions)
            x_range = np.ptp(all_positions[:, 0])
            y_range = np.ptp(all_positions[:, 1])
            z_range = np.ptp(all_positions[:, 2])
            max_range = max(x_range, y_range, z_range)

            x_center = (np.min(all_positions[:, 0]) + np.max(all_positions[:, 0])) / 2
            y_center = (np.min(all_positions[:, 1]) + np.max(all_positions[:, 1])) / 2
            z_center = (np.min(all_positions[:, 2]) + np.max(all_positions[:, 2])) / 2

            self.ax.set_xlim(x_center - max_range/2, x_center + max_range/2)
            self.ax.set_ylim(y_center - max_range/2, y_center + max_range/2)
            self.ax.set_zlim(z_center - max_range/2, z_center + max_range/2)

    def _create_uav_artists(self, uav: Uav) -> List[Any]:
        """Create matplotlib artists for a UAV model."""
        # Body: Poly3DCollection
        body = Poly3DCollection([], facecolors=uav.color_body, edgecolors='black', alpha=0.8)
        self.ax.add_collection3d(body)

        # Arms: Line3D objects
        arms = []
        for _ in range(4):  # 4 arms
            arm, = self.ax.plot([], [], [], color=uav.color_arms, linewidth=3, alpha=0.9)
            arm.set_3d_properties(np.empty((0,)))
            arms.append(arm)

        # Props: scatter points
        props = self.ax.scatter([], [], [], c=uav.color_props, s=50, alpha=0.9)
        props.set_offsets(np.empty((0, 2)))
        props.set_3d_properties(np.empty((0,)), zdir='z')

        return [body] + arms + [props]

    def _compute_yaw(self, trajectory: Trajectory, t: float) -> float:
        """Compute yaw angle based on velocity direction."""
        vel = trajectory.get_velocity_at_time(t)
        if vel is None or np.linalg.norm(vel) == 0:
            return 0.0
        # Yaw is the angle of velocity in xy plane
        return np.arctan2(vel[1], vel[0])

    def _update_uav_model(self, uav: Uav, uav_artists: List[Any], position: Tuple[float, float, float], yaw: float):
        """Update the UAV model artists with new position and orientation."""
        body, arm1, arm2, arm3, arm4, props = uav_artists

        # Get model data
        model_data = uav.get_model_at_position(position, yaw)

        # Update body
        body.set_verts(model_data['body_faces'])

        # Update arms
        for arm, arm_data in zip([arm1, arm2, arm3, arm4], model_data['arm_lines']):
            arm.set_data(arm_data[0], arm_data[1])
            arm.set_3d_properties(arm_data[2])

        # Update props
        props.set_offsets(model_data['prop_points'][:, :2])
        props.set_3d_properties(model_data['prop_points'][:, 2], zdir='z')

    def _hide_uav_model(self, uav_artists: List[Any]):
        """Hide the UAV model by setting empty data."""
        body, arm1, arm2, arm3, arm4, props = uav_artists

        # Hide body
        body.set_verts([])

        # Hide arms
        for arm in [arm1, arm2, arm3, arm4]:
            arm.set_data([], [])
            arm.set_3d_properties(np.empty((0,)))

        # Hide props
        props.set_offsets(np.empty((0, 2)))
        props.set_3d_properties(np.empty((0,)), zdir='z')

    def _update_plot(self, frame: int):
        """Update plot for given frame."""
        t = self.time_points[frame]

        # Update title with current time
        self.ax.set_title(f'4D UAV Trajectory Animation (t = {t:.1f}s)')

        # Update primary trajectories
        for i, (line, uav_artists, positions, traj, uav) in enumerate(zip(self.primary_lines, self.primary_uav_artists, self.primary_positions, self.primary_trajectories, self.primary_uavs)):
            # Update trajectory line up to current time
            valid_indices = ~np.isnan(positions[:frame+1]).any(axis=1)
            if np.any(valid_indices):
                valid_positions = positions[:frame+1][valid_indices]
                line.set_data(valid_positions[:, 0], valid_positions[:, 1])
                line.set_3d_properties(valid_positions[:, 2])

            # Update UAV model
            if frame < len(positions) and not np.isnan(positions[frame]).any():
                pos = positions[frame]
                yaw = self._compute_yaw(traj, t)
                self._update_uav_model(uav, uav_artists, pos, yaw)
                self.last_primary_positions[i] = pos
                self.last_primary_yaws[i] = yaw
            elif self.last_primary_positions[i] is not None:
                pos = self.last_primary_positions[i]
                yaw = self.last_primary_yaws[i]
                self._update_uav_model(uav, uav_artists, pos, yaw)
            else:
                self._hide_uav_model(uav_artists)

        # Update simulated trajectories
        for i, (line, uav_artists, positions, traj, uav) in enumerate(zip(self.simulated_lines, self.simulated_uav_artists, self.simulated_positions, self.simulated_trajectories, self.simulated_uavs)):
            # Update trajectory line up to current time
            valid_indices = ~np.isnan(positions[:frame+1]).any(axis=1)
            if np.any(valid_indices):
                valid_positions = positions[:frame+1][valid_indices]
                line.set_data(valid_positions[:, 0], valid_positions[:, 1])
                line.set_3d_properties(valid_positions[:, 2])

            # Update UAV model
            if frame < len(positions) and not np.isnan(positions[frame]).any():
                pos = positions[frame]
                yaw = self._compute_yaw(traj, t)
                self._update_uav_model(uav, uav_artists, pos, yaw)
                self.last_simulated_positions[i] = pos
                self.last_simulated_yaws[i] = yaw
            elif self.last_simulated_positions[i] is not None:
                pos = self.last_simulated_positions[i]
                yaw = self.last_simulated_yaws[i]
                self._update_uav_model(uav, uav_artists, pos, yaw)
            else:
                self._hide_uav_model(uav_artists)

        # Update conflict highlighting per sphere
        for i, sphere in enumerate(self.conflict_spheres):
            start, end = self.conflict_time_windows[i]
            alpha = 0.7 if start <= t <= end else 0.0
            sphere.set_alpha(alpha)

        # Update slider
        self._updating_from_slider = True
        self.slider.set_val(t)
        self._updating_from_slider = False

        # Collect all artists for blitting
        all_artists = self.primary_lines + self.simulated_lines + self.conflict_spheres
        for uav_group in self.primary_uav_artists + self.simulated_uav_artists:
            all_artists.extend(uav_group)
        return all_artists

    def _on_slider_change(self, val):
        """Handle slider value change."""
        if self._updating_from_slider:
            return
        self._updating_from_slider = True
        # Find closest frame
        frame = np.argmin(np.abs(self.time_points - val))
        self.current_frame = frame
        self._update_plot(frame)
        self.fig.canvas.draw_idle()
        self._updating_from_slider = False

    def _toggle_play_pause(self, event):
        """Toggle play/pause state."""
        self.is_playing = not self.is_playing
        if self.is_playing:
            self.button.label.set_text('Pause')
            self._start_animation()
        else:
            self.button.label.set_text('Play')
            if self.animation is not None:
                self.animation.event_source.stop()

    def _start_animation(self):
        """Start the animation."""
        if self.animation is None:
            self.animation = animation.FuncAnimation(
                self.fig, self._update_plot, frames=len(self.time_points),
                interval=1000/self.fps, blit=False, repeat=True
            )
        else:
            self.animation.event_source.start()

    def animate(self):
        """Start the interactive animation."""
        # Initial plot update
        self._update_plot(0)

        # Show the plot
        plt.show()


def create_4d_visualization(
    primary_trajectories: List[Trajectory],
    simulated_trajectories: List[Trajectory],
    conflict_details: List[Dict],
    time_range: Optional[Tuple[float, float]] = None,
    fps: int = 10,
    safety_radius: float = 5.0
) -> Trajectory4DAnimator:
    """
    Create a 4D visualization animator.

    Args:
        primary_trajectories: List of primary drone trajectories
        simulated_trajectories: List of simulated traffic trajectories
        conflict_details: Conflict detection results
        time_range: Time range to animate (auto-detected if None)
        fps: Frames per second
        safety_radius: Safety radius for conflict zones

    Returns:
        Trajectory4DAnimator instance
    """
    return Trajectory4DAnimator(
        primary_trajectories, simulated_trajectories, conflict_details,
        time_range, fps, safety_radius
    )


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

    # Create 4D visualization
    animator = create_4d_visualization(
        primary_trajectories=[primary],
        simulated_trajectories=simulated,
        conflict_details=result['details'],
        fps=5  # Slower for demo
    )

    # Start animation
    animator.animate()