# Link Tracks Plugin - User Guide

This guide explains how to use the Link Tracks plugin system for visualizing wheel tracks on heightmap terrain in Gazebo Sim Harmonic with ROS 2 Jazzy.

## Overview

The Link Tracks plugin system provides real-time visualization of wheel tracks as a robot moves across terrain. It consists of two plugins that work together:

**LinkTracksSystem** (Server Plugin): Runs on the physics server, monitors wheel link positions, computes UV coordinates on the heightmap, and publishes track data via gz-transport.

**LinkTracksGui** (GUI Plugin): Runs on the GUI side, receives track UV coordinates, and manipulates the terrain texture using OGRE 2 to create visual indentations where the wheels have traveled.

## 1. Setup and Build

### Required Dependencies

The following packages are required (typically installed with ROS 2 Jazzy and Gazebo Sim Harmonic):

- ROS 2 Jazzy
- Gazebo Sim Harmonic (gz-sim8)
- gz-gui8
- gz-rendering8 with OGRE 2 backend
- gz-transport13
- gz-msgs10
- gz-math7
- gz-plugin2
- gz-common5

### Building the Plugin

From your ROS 2 workspace:

```bash
# Navigate to your workspace
cd ~/track_ws

# Build the plugin package
colcon build --packages-select gz_link_tracks_plugin

# Source the workspace
source install/setup.bash
```

You may see status messages during the build about OGRE HlmsTerra:

```
-- LinkTracksGui: OGRE HlmsTerra headers not found (expected on ROS 2 Jazzy)
-- LinkTracksGui: Wheel tracks will render using PBS material binding instead
```

This is normal on ROS 2 Jazzy systems. The plugin will still work correctly using PBS (Physically Based Shading) materials instead of the specialized Terra terrain materials.

### Building All Packages

To build the complete simulation environment:

```bash
colcon build --packages-select gz_link_tracks_plugin leo_description leo_sand_gazebo
source install/setup.bash
```

## 2. How to Enable and Use the Plugins

### Server Plugin (LinkTracksSystem)

The server plugin is configured in the terrain model's SDF file. In the leo_sand_gazebo package, it's already configured in `models/sand_terrain/model.sdf`:

```xml
<plugin filename="libLinkTracksSystem.so"
        name="gz::sim::systems::LinkTracksSystem">
  <link_name_0>wheel_FL_link</link_name_0>
  <link_name_1>wheel_FR_link</link_name_1>
  <link_name_2>wheel_RL_link</link_name_2>
  <link_name_3>wheel_RR_link</link_name_3>
  <min_dist_thresh>0.03</min_dist_thresh>
  <heightmap_size>50 50 1</heightmap_size>
  <heightmap_position>0 0 0</heightmap_position>
</plugin>
```

#### Server Plugin Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `link_name_N` | string | (required) | Name of wheel link N (0-indexed). Specify multiple links. |
| `min_dist_thresh` | double | 0.05 | Minimum distance (meters) before adding a new track point |
| `draw_enabled` | bool | true | Initial draw state |
| `heightmap_size` | Vector3d | "129 129 10" | Size of heightmap in world coordinates (x, y, z) |
| `heightmap_position` | Vector3d | "0 0 0" | Center position of heightmap |

**Important**: The `link_name_N` values must match the actual link names in your robot's URDF/SDF. For the Leo Rover, these are `wheel_FL_link`, `wheel_FR_link`, `wheel_RL_link`, and `wheel_RR_link`.

### GUI Plugin (LinkTracksGui)

The GUI plugin must be loaded in the Gazebo GUI. There are two ways to do this:

#### Option A: Manual Loading via GUI

1. Launch Gazebo with your world
2. In the Gazebo GUI, click the plugin icon (puzzle piece) in the top-right
3. Search for "LinkTracksGui" and click to add it
4. The plugin will start receiving track data immediately

#### Option B: Using a GUI Config File

A pre-configured GUI config file is provided at `leo_sand_gazebo/gui/link_tracks_gui.config`:

```xml
<plugin filename="LinkTracksGui" name="gz::sim::LinkTracksGui">
  <texture_size>1024</texture_size>
  <track_width>4.5</track_width>
  <track_depth>1.0</track_depth>
  <track_exponent>2.0</track_exponent>
</plugin>
```

To use it with a direct Gazebo command:

```bash
gz sim -r leo_sand.sdf --gui-config path/to/link_tracks_gui.config
```

#### GUI Plugin Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `texture_name` | string | "wheelTracks" | Name of texture unit in heightmap material |
| `texture_size` | int | 1024 | Size of track texture in pixels (64-4096) |
| `track_width` | double | 4.5 | Width of track indentations in texture pixels |
| `track_depth` | double | 1.0 | Depth of track indentations (0.0-1.0) |
| `track_exponent` | double | 2.0 | Exponent for track falloff curve |

### Adapting for Other Robots

To use the plugin with a different robot:

1. Identify your robot's wheel link names from the URDF/SDF
2. Update the `<link_name_N>` parameters in the terrain model's plugin configuration
3. Ensure the `heightmap_size` and `heightmap_position` match your terrain geometry

## 3. How to Run

### Using ROS 2 Launch (Recommended)

The easiest way to run the simulation is using the provided launch file:

```bash
# Source your workspace
source ~/track_ws/install/setup.bash

# Launch the simulation
ros2 launch leo_sand_gazebo leo_sand_world.launch.py
```

This will:
- Start Gazebo Sim with the leo_sand world
- Spawn the Leo Rover robot
- Start the ROS-Gazebo bridge for topics like `/cmd_vel`, `/odom`, etc.

After launching, manually load the LinkTracksGui plugin via the GUI (Option A above).

### Using Direct Gazebo Command

For debugging or standalone use:

```bash
# Set environment variables for plugin discovery
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:~/track_ws/install/gz_link_tracks_plugin/lib/gz-sim-8/plugins
export GZ_GUI_PLUGIN_PATH=$GZ_GUI_PLUGIN_PATH:~/track_ws/install/gz_link_tracks_plugin/lib/gz-gui-8/plugins

# Set model path for terrain models
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:~/track_ws/install/leo_sand_gazebo/share/leo_sand_gazebo/models

# Launch Gazebo
gz sim -r ~/track_ws/install/leo_sand_gazebo/share/leo_sand_gazebo/worlds/leo_sand.sdf
```

### Controlling the Robot

Once the simulation is running, you can control the robot:

```bash
# Using ROS 2 teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel

# Or publish velocity commands directly
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}, angular: {z: 0.0}}' -1
```

## 4. What to Expect

### Expected Terminal Output

When the plugins load successfully, you should see messages like:

**From LinkTracksSystem (server side):**
```
[Msg] LinkTracksSystem: Configured to track 4 links
[Msg] LinkTracksSystem: Link 0: wheel_FL_link
[Msg] LinkTracksSystem: Link 1: wheel_FR_link
[Msg] LinkTracksSystem: Link 2: wheel_RL_link
[Msg] LinkTracksSystem: Link 3: wheel_RR_link
[Msg] LinkTracksSystem: Heightmap size: 50 50 1
[Msg] LinkTracksSystem: Publishing track points to /gz/link_tracks/track_point
```

**From LinkTracksGui (GUI side):**
```
[Msg] LinkTracksGui: Subscribed to [/gz/link_tracks/track_point]
[Msg] LinkTracksGui: Subscribed to [/gz/link_tracks/clear_cmd]
[Msg] LinkTracksGui: Configuration complete.
[Msg] LinkTracksGui: Texture size: 1024, Track width: 4.5, Track depth: 1.0
[Msg] LinkTracksGui: Initialized CPU track texture buffer (1024x1024)
[Msg] LinkTracksGui: Created OGRE 2 GPU texture (1024x1024)
[Msg] LinkTracksGui: Created OGRE 2 staging texture for CPU-to-GPU uploads
[Msg] LinkTracksGui: Bound wheel tracks texture to PBS datablock [sand_terrain_material]
```

If HlmsTerra is not available (normal on ROS 2 Jazzy):
```
[Wrn] LinkTracksGui: OGRE HlmsTerra headers not available; skipping Terra binding
```

### Expected Visual Behavior

When the robot moves across the terrain:

1. **Track Appearance**: Dark indentations appear on the terrain surface where the wheels have traveled
2. **Real-time Updates**: Tracks appear immediately as the robot moves
3. **Persistent Tracks**: Tracks remain visible until cleared
4. **Track Shape**: Each track mark is a circular depression with smooth falloff edges

The tracks are rendered as darker areas on the terrain texture, simulating the visual effect of wheels compressing sand or soil.

### Runtime Control

You can control the track visualization at runtime using gz-transport topics:

```bash
# Disable track drawing
gz topic -t /gz/link_tracks/draw_enable -m gz.msgs.Boolean -p 'data: false'

# Enable track drawing
gz topic -t /gz/link_tracks/draw_enable -m gz.msgs.Boolean -p 'data: true'

# Clear all tracks
gz topic -t /gz/link_tracks/clear -m gz.msgs.Empty -p ''
```

## 5. Troubleshooting

### Tracks Not Appearing

**Check plugin loading**: Look for the initialization messages in the terminal. If you don't see "LinkTracksSystem: Configured to track N links", the server plugin isn't loading.

**Verify link names**: The link names in the plugin configuration must exactly match the robot's URDF link names. Common issues:
- Missing namespace prefix (e.g., `leo_rover::wheel_FL_link` vs `wheel_FL_link`)
- Typos in link names
- Robot not spawned yet when plugin initializes

**Check heightmap bounds**: Ensure the robot is within the heightmap area defined by `heightmap_size` and `heightmap_position`. Tracks only appear when wheels are within these bounds.

**Verify GUI plugin is loaded**: The LinkTracksGui plugin must be loaded in the Gazebo GUI. Check for "LinkTracksGui: Subscribed to" messages.

### OGRE HlmsTerra Warnings

The following messages are **expected** on ROS 2 Jazzy and do not indicate a problem:

```
CMake Warning: OGRE HlmsTerra headers not found in .../Hlms/Terra
-- LinkTracksGui: OGRE HlmsTerra headers not found (expected on ROS 2 Jazzy)
-- LinkTracksGui: Wheel tracks will render using PBS material binding instead
```

The plugin automatically falls back to PBS (Physically Based Shading) materials, which work correctly for track visualization. HlmsTerra is an optional enhancement for systems that have it installed.

### Plugin Not Found

If you see errors about plugins not being found:

1. Ensure you've sourced your workspace: `source ~/track_ws/install/setup.bash`
2. Verify the plugins were built: check for `libLinkTracksSystem.so` and `libLinkTracksGui.so` in the install directory
3. Set the plugin path environment variables (see "Using Direct Gazebo Command" section)

### Verifying Plugin Load via Topics

You can verify the plugins are communicating by listing active topics:

```bash
gz topic -l | grep link_tracks
```

Expected output:
```
/gz/link_tracks/clear
/gz/link_tracks/clear_cmd
/gz/link_tracks/draw_enable
/gz/link_tracks/track_point
```

To see track points being published:
```bash
gz topic -e -t /gz/link_tracks/track_point
```

### Performance Issues

If the simulation runs slowly:

- Reduce `texture_size` (e.g., 512 instead of 1024)
- Increase `min_dist_thresh` to reduce track point frequency
- Reduce `track_width` for faster drawing

## Topics Reference

| Topic | Message Type | Direction | Description |
|-------|--------------|-----------|-------------|
| `/gz/link_tracks/track_point` | gz.msgs.Vector2d | System -> GUI | UV coordinates for new track points |
| `/gz/link_tracks/clear_cmd` | gz.msgs.Empty | System -> GUI | Command to clear all tracks |
| `/gz/link_tracks/draw_enable` | gz.msgs.Boolean | User -> System | Enable/disable track drawing |
| `/gz/link_tracks/clear` | gz.msgs.Empty | User -> System | Request to clear tracks |

## File Locations

| File | Description |
|------|-------------|
| `gz_link_tracks_plugin/src/LinkTracksSystem.cc` | Server plugin implementation |
| `gz_link_tracks_plugin/src/LinkTracksGui.cc` | GUI plugin implementation |
| `gz_link_tracks_plugin/include/LinkTracksSystem.hh` | Server plugin header |
| `gz_link_tracks_plugin/include/LinkTracksGui.hh` | GUI plugin header |
| `leo_sand_gazebo/models/sand_terrain/model.sdf` | Terrain model with plugin configuration |
| `leo_sand_gazebo/worlds/leo_sand.sdf` | World file that includes the terrain |
| `leo_sand_gazebo/gui/link_tracks_gui.config` | GUI config for auto-loading LinkTracksGui |

## See Also

- [gz_link_tracks_plugin/README.md](../gz_link_tracks_plugin/README.md) - Developer documentation
- [leo_sand_gazebo/WHEEL_TRACKS.md](../leo_sand_gazebo/WHEEL_TRACKS.md) - Legacy wheel tracks documentation
- [Gazebo Sim Documentation](https://gazebosim.org/docs)
- [OGRE 2 Rendering](https://www.ogre3d.org/)
