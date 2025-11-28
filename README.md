# Leo Rover Sand Terrain Simulation

A Gazebo Sim Harmonic simulation environment for testing mobile robots on planetary terrain with real-time wheel track visualization.

## Packages

This repository contains three ROS 2 packages:

- **gz_link_tracks_plugin**: Gazebo Sim plugins for wheel track visualization using OGRE 2 texture manipulation
- **leo_description**: Leo Rover URDF/XACRO robot description with rocker-bogie suspension
- **leo_sand_gazebo**: Simulation worlds, terrain models, and launch files

## Quick Start

```bash
# Build all packages
cd ~/track_ws
colcon build --packages-select gz_link_tracks_plugin leo_description leo_sand_gazebo
source install/setup.bash

# Launch the simulation
ros2 launch leo_sand_gazebo leo_sand_world.launch.py

# Control the robot (in another terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Wheel Track Visualization

The simulation includes a wheel track visualization system that renders tire marks on the terrain as the robot moves. For detailed setup and usage instructions, see:

- **[User Guide: docs/link_tracks_plugin.md](docs/link_tracks_plugin.md)** - Complete setup, usage, and troubleshooting guide
- [gz_link_tracks_plugin/README.md](gz_link_tracks_plugin/README.md) - Developer documentation

## Simulation Environments

- **leo_sand.sdf**: Mars-like sand terrain (50x50m) with DART physics
- **moon.sdf**: Lunar terrain (80x80m) with reduced gravity

## Requirements

- ROS 2 Jazzy
- Gazebo Sim Harmonic (gz-sim8)
- DART physics engine (for heightmap terrain)

## License

Apache License 2.0
