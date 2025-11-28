# Gazebo Sim Link Tracks Plugin

A Gazebo Sim Harmonic (v8) plugin system that visualizes wheel tracks on heightmap terrain using OGRE 2 texture manipulation. This plugin tracks the positions of specified wheel links and draws persistent indentations in the terrain texture to show where the wheels have traveled.

This is a port of the original Gazebo Classic `LinkTracksPlugin` to Gazebo Sim Harmonic, using a two-plugin architecture to handle the separation between server-side physics and GUI-side rendering.

> **For end-user documentation** including setup, usage, and troubleshooting, see [docs/link_tracks_plugin.md](../docs/link_tracks_plugin.md).

## Architecture

The plugin consists of two components:

1. **LinkTracksSystem** (Server System Plugin): Runs on the server side, tracks wheel link positions via the Entity Component System (ECS), computes UV coordinates on the heightmap, and publishes track data via gz-transport.

2. **LinkTracksGui** (GUI Plugin): Runs on the GUI side, receives track UV coordinates, and manipulates the heightmap texture using gz-rendering/OGRE 2 to create visual indentations.

## Features

- Track multiple wheel links simultaneously
- OGRE 2 texture-based track visualization (indentations in terrain)
- Configurable track width, depth, and falloff curve
- Enable/disable drawing at runtime via Gazebo transport topics
- Clear tracks on demand
- Two-plugin architecture for proper server/GUI separation

## Requirements

- Gazebo Sim Harmonic (gz-sim8)
- gz-gui8
- gz-rendering8
- CMake 3.10.2 or higher
- C++17 compatible compiler

## Building

```bash
cd gz_link_tracks_plugin
mkdir build
cd build
cmake ..
make
```

## Installation

After building, you can install the plugins:

```bash
sudo make install
```

Or set the environment variables to include the build directory:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:/path/to/gz_link_tracks_plugin/build
export GZ_GUI_PLUGIN_PATH=$GZ_GUI_PLUGIN_PATH:/path/to/gz_link_tracks_plugin/build
```

## Usage

### Step 1: Add the System Plugin to Your Model

Add the server-side system plugin to your model's SDF file:

```xml
<model name="my_robot">
  <!-- ... model definition ... -->
  
  <plugin filename="libLinkTracksSystem.so"
          name="gz::sim::systems::LinkTracksSystem">
    <link_name_0>front_left_wheel_link</link_name_0>
    <link_name_1>front_right_wheel_link</link_name_1>
    <link_name_2>rear_left_wheel_link</link_name_2>
    <link_name_3>rear_right_wheel_link</link_name_3>
    <min_dist_thresh>0.03</min_dist_thresh>
    <heightmap_size>129 129 10</heightmap_size>
    <heightmap_position>0 0 0</heightmap_position>
  </plugin>
</model>
```

### Step 2: Add the GUI Plugin to Your GUI Config

Add the GUI plugin to your Gazebo GUI configuration file (e.g., `gui.config`):

```xml
<plugin filename="LinkTracksGui" name="gz::sim::LinkTracksGui">
  <texture_size>1024</texture_size>
  <track_width>4.5</track_width>
  <track_depth>1.0</track_depth>
  <track_exponent>2.0</track_exponent>
</plugin>
```

Or load it dynamically from the Gazebo GUI menu.

## System Plugin Parameters (LinkTracksSystem)

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `link_name_N` | string | (required) | Name of wheel link N (0-indexed). Multiple links can be specified. |
| `min_dist_thresh` | double | 0.05 | Minimum distance before adding new track point |
| `draw_enabled` | bool | true | Initial draw state |
| `heightmap_size` | Vector3d | "129 129 10" | Size of heightmap in world coordinates (x, y, z) |
| `heightmap_position` | Vector3d | "0 0 0" | Center position of heightmap |

## GUI Plugin Parameters (LinkTracksGui)

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `texture_name` | string | "wheelTracks" | Name of texture unit in heightmap material |
| `texture_size` | int | 1024 | Size of track texture in pixels |
| `track_width` | double | 4.5 | Width of track indentations in texture pixels |
| `track_depth` | double | 1.0 | Depth of track indentations (0.0-1.0) |
| `track_exponent` | double | 2.0 | Exponent for track falloff curve |

## Runtime Control

### Enable/Disable Drawing

Publish a boolean message to enable or disable track drawing:

```bash
# Disable drawing
gz topic -t /gz/link_tracks/draw_enable -m gz.msgs.Boolean -p 'data: false'

# Enable drawing
gz topic -t /gz/link_tracks/draw_enable -m gz.msgs.Boolean -p 'data: true'
```

### Clear All Tracks

Publish an empty message to clear all tracks:

```bash
gz topic -t /gz/link_tracks/clear -m gz.msgs.Empty -p ''
```

## Topics

| Topic | Message Type | Direction | Description |
|-------|--------------|-----------|-------------|
| `/gz/link_tracks/track_point` | gz.msgs.Vector2d | System -> GUI | UV coordinates for new track points |
| `/gz/link_tracks/clear_cmd` | gz.msgs.Empty | System -> GUI | Command to clear all tracks |
| `/gz/link_tracks/draw_enable` | gz.msgs.Boolean | User -> System | Enable/disable track drawing |
| `/gz/link_tracks/clear` | gz.msgs.Empty | User -> System | Request to clear tracks |

## Implementation Notes

The GUI plugin maintains a CPU-side pixel buffer that stores the track texture data. The texture uses a grayscale format where white (255) represents no tracks and darker values represent deeper indentations.

Track indentations are drawn as spherical depressions using the formula:
```
depth = min((PI/2 - acos(min(radius/dentRadius, 1.0))) / (PI/2), 1.0)
color = (depth^exponent * trackDepth + (1.0 - trackDepth)) * 255
```

For full OGRE 2 texture integration with the heightmap material, additional work may be needed to:
1. Access the heightmap's Ogre::HlmsTerraDatablock
2. Create a dynamic TextureGpu via TextureGpuManager
3. Assign the texture to the appropriate texture unit
4. Update the GPU texture using staging buffers

The current implementation provides the CPU-side track computation and buffer management. The actual GPU texture binding depends on the specific heightmap material setup.

## License

Apache License 2.0
