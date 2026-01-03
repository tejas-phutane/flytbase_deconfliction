"""
Trajectory Generator - Generates drone trajectories for different scenarios.
Exports to JSON format with waypoints and timestamps.
"""

from dataclasses import dataclass
from typing import List, Tuple, Dict
import numpy as np
import json
from pathlib import Path
import yaml


@dataclass
class Waypoint:
    """Single trajectory waypoint."""
    x: float
    y: float
    z: float
    time: float


@dataclass
class TrajectoryConfig:
    """Configuration for trajectory generation."""
    drone_id: str
    start_pos: Tuple[float, float, float]
    end_pos: Tuple[float, float, float]
    start_time: float
    end_time: float
    num_waypoints: int = 50


class TrajectoryGenerator:
    """Generate drone trajectories."""

    def __init__(self, output_dir: str = "./scenarios"):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(exist_ok=True)

        # Load configuration from parameters.yaml
        config_path = Path(__file__).parent.parent / 'parameters.yaml'
        with open(config_path, 'r') as f:
            self.config = yaml.safe_load(f)
    
    def create_linear_trajectory(self, config: TrajectoryConfig) -> List[Waypoint]:
        """Create linear trajectory from start to end."""
        times = np.linspace(config.start_time, config.end_time, config.num_waypoints)
        x = np.linspace(config.start_pos[0], config.end_pos[0], config.num_waypoints)
        y = np.linspace(config.start_pos[1], config.end_pos[1], config.num_waypoints)
        amplitude = self.config['deconfliction_service']['amplitude']
        frequency = self.config['deconfliction_service']['frequency']
        z = np.linspace(config.start_pos[2], config.end_pos[2], config.num_waypoints) + amplitude * np.sin(2 * np.pi * frequency * times)
        z = np.maximum(0, z)

        return [
            Waypoint(x=float(xi), y=float(yi), z=float(zi), time=float(ti))
            for xi, yi, zi, ti in zip(x, y, z, times)
        ]
    
    def scenario_clear(self) -> Dict:
        """Clear mission - parallel safe paths."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(100, 0, 10),
            start_time=0, end_time=100, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(0, 20, 10), end_pos=(100, 20, 10),
                start_time=0, end_time=100, num_waypoints=50
            )),
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_2",
                start_pos=(50, 0, 10), end_pos=(50, 100, 10),
                start_time=0, end_time=100, num_waypoints=50
            ))
        ]
        
        return {
            "scenario": "clear",
            "description": "Clear mission - parallel safe paths",
            "start_time": 0, "end_time": 100, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": False,
            "primary": primary, "traffic": traffic
        }
    
    def scenario_head_on(self) -> Dict:
        """Head-on collision."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(10, 0, 10),
            start_time=0, end_time=10, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(10, 0, 10), end_pos=(0, 0, 10),
                start_time=0, end_time=10, num_waypoints=50
            ))
        ]
        
        return {
            "scenario": "head_on",
            "description": "Head-on collision",
            "start_time": 0, "end_time": 10, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": True,
            "expected_conflict_time": 5.0,
            "expected_conflict_position": [5.0, 0.0, 0.0],
            "primary": primary, "traffic": traffic
        }
    
    def scenario_temporal_miss(self) -> Dict:
        """Same location, different times."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(10, 0, 10),
            start_time=0, end_time=10, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(5, 0, 10), end_pos=(5, 0, 10),
                start_time=20, end_time=20, num_waypoints=2
            ))
        ]
        
        return {
            "scenario": "temporal_miss",
            "description": "Same location at different times",
            "start_time": 0, "end_time": 20, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": False,
            "primary": primary, "traffic": traffic
        }
    
    def scenario_close_approach(self) -> Dict:
        """Close parallel paths - warning level."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(10, 0, 10),
            start_time=0, end_time=10, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(0, 3, 10), end_pos=(10, 3, 10),
                start_time=0, end_time=10, num_waypoints=50
            ))
        ]
        
        return {
            "scenario": "close_approach",
            "description": "Close parallel paths - warning level",
            "start_time": 0, "end_time": 10, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": True,
            "expected_severity": "warning",
            "primary": primary, "traffic": traffic
        }
    
    def scenario_crossing(self) -> Dict:
        """Crossing paths."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(10, 10, 10),
            start_time=0, end_time=14, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(0, 10, 10), end_pos=(10, 0, 10),
                start_time=0, end_time=14, num_waypoints=50
            ))
        ]
        
        return {
            "scenario": "crossing",
            "description": "Crossing paths - conflict at center",
            "start_time": 0, "end_time": 14, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": True,
            "expected_conflict_position": [5.0, 5.0, 0.0],
            "primary": primary, "traffic": traffic
        }
    
    def scenario_complex(self) -> Dict:
        """Multiple traffic with mixed conflicts."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 10), end_pos=(100, 100, 10),
            start_time=0, end_time=141, num_waypoints=100
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(0, 50, 10), end_pos=(100, 50, 10),
                start_time=0, end_time=100, num_waypoints=50
            )),
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_2",
                start_pos=(50, 0, 10), end_pos=(50, 100, 10),
                start_time=0, end_time=141, num_waypoints=100
            )),
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_3",
                start_pos=(100, 0, 10), end_pos=(0, 100, 10),
                start_time=0, end_time=141, num_waypoints=100
            ))
        ]
        
        return {
            "scenario": "complex",
            "description": "Multiple traffic with mixed conflicts",
            "start_time": 0, "end_time": 141, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": True,
            "primary": primary, "traffic": traffic
        }
    
    def scenario_3d_altitude(self) -> Dict:
        """3D separation using altitude."""
        primary = self.create_linear_trajectory(TrajectoryConfig(
            drone_id="primary",
            start_pos=(0, 0, 0), end_pos=(10, 10, 0),
            start_time=0, end_time=14, num_waypoints=50
        ))
        
        traffic = [
            self.create_linear_trajectory(TrajectoryConfig(
                drone_id="traffic_1",
                start_pos=(0, 10, 10), end_pos=(10, 0, 10),
                start_time=0, end_time=14, num_waypoints=50
            ))
        ]
        
        return {
            "scenario": "3d_altitude",
            "description": "Crossing paths separated by altitude",
            "start_time": 0, "end_time": 14, "safety_radius": self.config['deconfliction_service']['safety_radius'],
            "expected_conflict": False,
            "primary": primary, "traffic": traffic
        }
    
    def generate_all(self) -> Dict[str, Dict]:
        """Generate all scenarios."""
        return {
            "clear": self.scenario_clear(),
            "head_on": self.scenario_head_on(),
            "temporal_miss": self.scenario_temporal_miss(),
            "close_approach": self.scenario_close_approach(),
            "crossing": self.scenario_crossing(),
            "complex": self.scenario_complex(),
            "3d_altitude": self.scenario_3d_altitude(),
        }
    
    def waypoints_to_dict(self, waypoints: List[Waypoint]) -> List[Dict]:
        """Convert waypoints to dictionaries."""
        return [{"x": wp.x, "y": wp.y, "z": wp.z, "time": wp.time} for wp in waypoints]
    
    def export_json(self, scenario_name: str, scenario: Dict) -> str:
        """Export scenario to JSON."""
        filepath = self.output_dir / f"{scenario_name}.json"
        
        json_data = {
            "scenario": scenario["scenario"],
            "description": scenario["description"],
            "start_time": scenario["start_time"],
            "end_time": scenario["end_time"],
            "safety_radius": scenario["safety_radius"],
            "expected_conflict": scenario.get("expected_conflict", None),
            "primary": {
                "drone_id": "primary",
                "waypoints": self.waypoints_to_dict(scenario["primary"])
            },
            "traffic": [
                {
                    "drone_id": f"traffic_{i+1}",
                    "waypoints": self.waypoints_to_dict(traj)
                }
                for i, traj in enumerate(scenario["traffic"])
            ]
        }
        
        with open(filepath, 'w') as f:
            json.dump(json_data, f, indent=2)
        
        return str(filepath)
    
    def export_all(self, scenarios: Dict[str, Dict]) -> Dict[str, str]:
        """Export all scenarios."""
        exported = {}
        for name, scenario in scenarios.items():
            exported[name] = self.export_json(name, scenario)
        return exported


if __name__ == "__main__":
    print("="*70)
    print("TRAJECTORY GENERATOR")
    print("="*70)
    
    gen = TrajectoryGenerator(output_dir="./scenarios")
    
    print("\n[1] Generating scenarios...")
    scenarios = gen.generate_all()
    print(f"✅ Generated {len(scenarios)} scenarios")
    
    print("\n[2] Exporting to JSON...")
    exports = gen.export_all(scenarios)
    
    print("\n" + "="*70)
    print("SCENARIOS GENERATED")
    print("="*70)
    
    for name, filepath in exports.items():
        scenario = scenarios[name]
        print(f"\n{name.upper()}")
        print(f"  File: {filepath}")
        print(f"  Description: {scenario['description']}")
        print(f"  Duration: {scenario['start_time']:.0f}s - {scenario['end_time']:.0f}s")
        print(f"  Primary waypoints: {len(scenario['primary'])}")
        print(f"  Traffic drones: {len(scenario['traffic'])}")
        print(f"  Expected conflict: {scenario.get('expected_conflict', 'N/A')}")
    
    print("\n" + "="*70)
    print("✅ All scenarios exported to ./scenarios/")
    print("="*70)