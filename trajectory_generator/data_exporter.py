"""
Export scenarios to various formats: CSV, YAML
"""

import json
import csv
from pathlib import Path
from typing import Dict, List


class Exporter:
    """Export scenarios to multiple formats."""
    
    def __init__(self, output_dir: str = "./exports"):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(exist_ok=True)
    
    def export_csv(self, scenario_name: str, scenario: Dict) -> str:
        """Export to CSV format."""
        filepath = self.output_dir / f"{scenario_name}.csv"
        
        with open(filepath, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['drone_id', 'x', 'y', 'z', 'time'])
            
            # Primary
            for wp in scenario["primary"]:
                writer.writerow(['primary', wp.x, wp.y, wp.z, wp.time])
            
            # Traffic
            for i, traffic_traj in enumerate(scenario["traffic"]):
                drone_id = f"traffic_{i+1}"
                for wp in traffic_traj:
                    writer.writerow([drone_id, wp.x, wp.y, wp.z, wp.time])
        
        return str(filepath)
    
    def export_yaml(self, scenario_name: str, scenario: Dict) -> str:
        """Export to YAML format."""
        try:
            import yaml
        except ImportError:
            print(f"⚠️  PyYAML not installed. Skipping YAML export.")
            return None
        
        filepath = self.output_dir / f"{scenario_name}.yaml"
        
        yaml_data = {
            "scenario": scenario["scenario"],
            "description": scenario["description"],
            "primary": [
                {"x": wp.x, "y": wp.y, "z": wp.z, "time": wp.time}
                for wp in scenario["primary"]
            ],
            "traffic": [
                [{"x": wp.x, "y": wp.y, "z": wp.z, "time": wp.time}
                 for wp in traj]
                for traj in scenario["traffic"]
            ]
        }
        
        with open(filepath, 'w') as f:
            yaml.dump(yaml_data, f, default_flow_style=False)
        
        return str(filepath)


if __name__ == "__main__":
    import sys
    sys.path.insert(0, '.')
    from trajectory_generator import TrajectoryGenerator, Waypoint
    
    print("="*70)
    print("DATA EXPORTER")
    print("="*70)
    
    # Load scenarios
    print("\n[1] Loading scenarios from JSON...")
    gen = TrajectoryGenerator(output_dir="./scenarios")
    
    scenarios_json = {}
    for json_file in Path("./scenarios").glob("*.json"):
        if json_file.name != "README.json":
            with open(json_file) as f:
                data = json.load(f)
                scenarios_json[data["scenario"]] = data
    
    print(f"✅ Loaded {len(scenarios_json)} scenarios")
    
    # Convert JSON back to scenario format
    scenarios = {}
    for name, data in scenarios_json.items():
        primary = [Waypoint(x=wp['x'], y=wp['y'], z=wp['z'], time=wp['time'])
                  for wp in data['primary']['waypoints']]
        traffic = [
            [Waypoint(x=wp['x'], y=wp['y'], z=wp['z'], time=wp['time'])
             for wp in traj['waypoints']]
            for traj in data['traffic']
        ]
        scenarios[name] = {
            "scenario": name,
            "description": data["description"],
            "primary": primary,
            "traffic": traffic
        }
    
    # Export
    exporter = Exporter(output_dir="./exports")
    
    print("\n[2] Exporting to CSV...")
    for name, scenario in scenarios.items():
        filepath = exporter.export_csv(name, scenario)
        print(f"✅ {name} → {filepath}")
    
    print("\n[3] Exporting to YAML...")
    for name, scenario in scenarios.items():
        filepath = exporter.export_yaml(name, scenario)
        if filepath:
            print(f"✅ {name} → {filepath}")
    
    print("\n" + "="*70)
    print("✅ All exports complete!")
    print("="*70)