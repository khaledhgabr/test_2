# Gazebo Sim Mesh Tracks Plugin

A Gazebo Sim Harmonic (v8) plugin system that visualizes wheel tracks on **mesh-based terrain** (STL/DAE files) using OGRE 2 texture manipulation. This plugin tracks the positions of specified wheel links and draws persistent track marks in a texture overlay applied to the mesh terrain material.

This plugin is designed specifically for mesh terrain (as opposed to heightmap terrain) and includes debug image saving functionality for development and testing.

## Overview

The mesh tracks plugin provides real-time wheel track visualization on mesh-based terrain surfaces. Unlike heightmap-based solutions, this plugin works with arbitrary mesh geometry commonly used for realistic terrain models exported from 3D modeling software.

### Key Features

- Track multiple wheel links simultaneously
- OGRE 2 PBS material-based track visualization
- Works with mesh terrain (STL, DAE, OBJ files)
- Configurable track width, depth, and falloff curve
- Enable/disable drawing at runtime via Gazebo transport topics
- Clear tracks on demand
- **Debug image saving** for development and testing
- Two-plugin architecture for proper server/GUI separation

## Architecture

The plugin consists of two components that communicate via gz-transport:

```
┌─────────────────────────────────────────────────────────────────┐
│                     Gazebo Sim Server                           │
│  ┌─────────────────────────────────────────────────────────┐   │
│  │              MeshTracksSystem (System Plugin)            │   │
│  │  - Monitors wheel link positions via ECS                 │   │
│  │  - Computes UV coordinates from world positions          │   │
│  │  - Publishes track points to /gz/mesh_tracks/track_point │   │
│  └─────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────┘
                              │
                              │ gz-transport
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                      Gazebo Sim GUI                             │
│  ┌─────────────────────────────────────────────────────────┐   │
│  │               MeshTracksGui (GUI Plugin)                 │   │
│  │  - Receives track UV coordinates                         │   │
│  │  - Draws track marks into CPU texture buffer             │   │
│  │  - Uploads texture to GPU via OGRE 2 staging buffers     │   │
│  │  - Binds texture to mesh PBS material as detail overlay  │   │
│  │  - Saves debug images periodically (optional)            │   │
│  └─────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────┘
```

## Requirements

- Gazebo Sim Harmonic (gz-sim8)
- gz-gui8
- gz-rendering8 with OGRE 2 support
- gz-common5 with graphics component
- CMake 3.10.2 or higher
- C++17 compatible compiler

## Building

### Standard Build

```bash
cd gz_mesh_tracks_plugin
mkdir build
cd build
cmake ..
make
```

### Build with ROS 2 Workspace

If using with a ROS 2 workspace:

```bash
cd ~/your_ws
colcon build --packages-select gz_mesh_tracks_plugin
source install/setup.bash
```

## Installation

After building, you can install the plugins system-wide:

```bash
sudo make install
```

Or set environment variables to include the build directory:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:/path/to/gz_mesh_tracks_plugin/build
export GZ_GUI_PLUGIN_PATH=$GZ_GUI_PLUGIN_PATH:/path/to/gz_mesh_tracks_plugin/build
```

## Usage

### Step 1: Add the System Plugin to Your Model

Add the server-side system plugin to your mesh terrain model's SDF file. The plugin should be attached to the model containing the mesh terrain:

```xml
<model name="lunar_surface0">
  <static>true</static>
  <link name="lunar_surface0_link">
    <visual name="lunar_surface0_visual">
      <geometry>
        <mesh>
          <uri>meshes/visual/lunar_surface0.obj</uri>
        </mesh>
      </geometry>
      <material>
        <pbr>
          <metal>
            <albedo_map>materials/textures/lunar_surface_color.png</albedo_map>
            <roughness_map>materials/textures/lunar_surface_roughness.png</roughness_map>
            <normal_map>materials/textures/lunar_surface_normal.png</normal_map>
          </metal>
        </pbr>
      </material>
    </visual>
    <collision name="lunar_surface0_collision">
      <geometry>
        <mesh>
          <uri>meshes/collision/lunar_surface0.stl</uri>
        </mesh>
      </geometry>
    </collision>
  </link>

  <!-- Mesh Tracks System Plugin -->
  <plugin filename="libMeshTracksSystem.so"
          name="gz::sim::systems::MeshTracksSystem">
    <link_name_0>wheel_FL_link</link_name_0>
    <link_name_1>wheel_FR_link</link_name_1>
    <link_name_2>wheel_RL_link</link_name_2>
    <link_name_3>wheel_RR_link</link_name_3>
    <min_dist_thresh>0.03</min_dist_thresh>
    <mesh_bounds_min>-25 -25 0</mesh_bounds_min>
    <mesh_bounds_max>25 25 10</mesh_bounds_max>
    <mesh_position>0 0 0</mesh_position>
  </plugin>
</model>
```

### Step 2: Add the GUI Plugin to Your GUI Config

Add the GUI plugin to your Gazebo GUI configuration file. This can be done in several ways:

#### Option A: In the world SDF file

```xml
<world name="my_world">
  <!-- World plugins and models... -->
  
  <gui fullscreen="0">
    <plugin filename="MeshTracksGui" name="gz::sim::MeshTracksGui">
      <texture_size>1024</texture_size>
      <track_width>4.5</track_width>
      <track_depth>1.0</track_depth>
      <track_exponent>2.0</track_exponent>
      <mesh_visual_name>lunar_surface</mesh_visual_name>
      <save_debug_images>true</save_debug_images>
      <debug_image_path>/tmp/mesh_tracks</debug_image_path>
      <debug_image_interval>100</debug_image_interval>
    </plugin>
  </gui>
</world>
```

#### Option B: In a separate GUI config file

Create a file `gui.config`:

```xml
<?xml version="1.0"?>
<plugin filename="MeshTracksGui" name="gz::sim::MeshTracksGui">
  <texture_size>1024</texture_size>
  <track_width>4.5</track_width>
  <track_depth>1.0</track_depth>
  <mesh_visual_name>lunar_surface</mesh_visual_name>
  <save_debug_images>false</save_debug_images>
</plugin>
```

Then load it with:

```bash
gz sim --gui-config gui.config world.sdf
```

#### Option C: Load dynamically from Gazebo GUI menu

Use the Gazebo GUI plugin menu to load `MeshTracksGui` at runtime.

## Plugin Parameters

### System Plugin Parameters (MeshTracksSystem)

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `link_name_N` | string | (required) | Name of wheel link N (0-indexed). Supports up to 16 links. |
| `min_dist_thresh` | double | 0.05 | Minimum distance (meters) before adding new track point |
| `draw_enabled` | bool | true | Initial draw state |
| `mesh_bounds_min` | Vector3d | "-25 -25 0" | Minimum corner of mesh bounding box in world coordinates |
| `mesh_bounds_max` | Vector3d | "25 25 10" | Maximum corner of mesh bounding box in world coordinates |
| `mesh_position` | Vector3d | "0 0 0" | Position offset of mesh center |

### GUI Plugin Parameters (MeshTracksGui)

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `texture_size` | int | 1024 | Size of track texture in pixels (64-4096) |
| `track_width` | double | 4.5 | Width of track marks in texture pixels |
| `track_depth` | double | 1.0 | Intensity of track marks (0.0-1.0) |
| `track_exponent` | double | 2.0 | Exponent for track falloff curve |
| `mesh_visual_name` | string | "lunar_surface" | Name pattern to match mesh visuals for texture binding |
| `save_debug_images` | bool | false | Enable saving debug images |
| `debug_image_path` | string | "/tmp/mesh_tracks" | Directory path to save debug images |
| `debug_image_interval` | int | 100 | Interval in frames between debug image saves |

## Runtime Control

### Enable/Disable Drawing

Publish a boolean message to enable or disable track drawing:

```bash
# Disable drawing
gz topic -t /gz/mesh_tracks/draw_enable -m gz.msgs.Boolean -p 'data: false'

# Enable drawing
gz topic -t /gz/mesh_tracks/draw_enable -m gz.msgs.Boolean -p 'data: true'
```

### Clear All Tracks

Publish an empty message to clear all tracks:

```bash
gz topic -t /gz/mesh_tracks/clear -m gz.msgs.Empty -p ''
```

## Topics

| Topic | Message Type | Direction | Description |
|-------|--------------|-----------|-------------|
| `/gz/mesh_tracks/track_point` | gz.msgs.Vector2d | System -> GUI | UV coordinates for new track points |
| `/gz/mesh_tracks/clear_cmd` | gz.msgs.Empty | System -> GUI | Command to clear all tracks |
| `/gz/mesh_tracks/draw_enable` | gz.msgs.Boolean | User -> System | Enable/disable track drawing |
| `/gz/mesh_tracks/clear` | gz.msgs.Empty | User -> System | Request to clear tracks |

## Debug Image Saving

The plugin includes a debug image saving feature that periodically saves the track texture to PNG files. This is useful for:

- Debugging track visualization issues
- Creating time-lapse visualizations of robot movement
- Verifying UV mapping correctness
- Documenting robot path coverage

### Enabling Debug Images

Set `<save_debug_images>true</save_debug_images>` in the GUI plugin configuration.

### Debug Image Output

Debug images are saved as grayscale PNG files:
- White pixels (255) = no tracks
- Dark pixels = track marks (darker = deeper)

Files are named sequentially: `mesh_tracks_000000.png`, `mesh_tracks_000001.png`, etc.

### Example Debug Workflow

1. Enable debug images in configuration
2. Run simulation with robot moving on terrain
3. Check `/tmp/mesh_tracks/` for saved images
4. Use images to verify track placement and UV mapping

## Visual Behavior in Gazebo

When the plugin is working correctly, you should observe:

1. **Console Messages**: On startup, you'll see messages like:
   ```
   [Msg] MeshTracksSystem: Configuring for model [lunar_surface0]
   [Msg] MeshTracksSystem: Added link [wheel_FL_link]
   [Msg] MeshTracksGui: Created OGRE 2 GPU texture (1024x1024)
   [Msg] MeshTracksGui: Bound wheel tracks texture to PBS datablock [lunar_surface]
   ```

2. **Track Visualization**: As the robot moves, dark track marks appear on the mesh terrain surface following the wheel paths.

3. **Debug Images**: If enabled, PNG files appear in the configured directory showing the accumulated track pattern.

## Troubleshooting

### Tracks Not Appearing

1. **Check material binding**: Look for the message "Bound wheel tracks texture to PBS datablock". If not present, the `mesh_visual_name` pattern may not match your terrain material.

2. **Verify mesh bounds**: Ensure `mesh_bounds_min` and `mesh_bounds_max` correctly encompass your terrain mesh.

3. **Check link names**: Verify wheel link names match exactly (case-sensitive).

### Material Not Found

If you see "Could not find mesh material matching pattern", try:
- Adjusting `mesh_visual_name` to match your terrain model name
- Checking that your mesh uses PBR materials

### Debug Images Not Saving

1. Verify the debug image path exists and is writable
2. Check console for error messages about directory creation
3. Ensure `save_debug_images` is set to `true`

## Implementation Notes

### UV Mapping

The plugin uses bounding box-based UV mapping:
```
u = (worldX - meshBoundsMin.X) / (meshBoundsMax.X - meshBoundsMin.X)
v = (worldY - meshBoundsMin.Y) / (meshBoundsMax.Y - meshBoundsMin.Y)
```

This assumes the mesh texture is mapped to cover the XY plane of the bounding box.

### Track Rendering Algorithm

Track marks are rendered as spherical indentations using:
```
depth = min((PI/2 - acos(min(radius/dentRadius, 1.0))) / (PI/2), 1.0)
color = (depth^exponent * trackDepth + (1.0 - trackDepth)) * 255
```

### Texture Blending

The track texture is bound to the mesh material's DETAIL0 slot with multiply blending, creating a darkening effect where tracks are drawn.

## Differences from Heightmap-Based Plugin

| Feature | gz_link_tracks_plugin | gz_mesh_tracks_plugin |
|---------|----------------------|----------------------|
| Terrain Type | Heightmap | Mesh (STL/DAE/OBJ) |
| UV Mapping | Heightmap-based | Bounding box-based |
| Material Binding | Terra/PBS datablocks | PBS datablocks only |
| Debug Images | No | Yes |
| Topics Prefix | `/gz/link_tracks/` | `/gz/mesh_tracks/` |

## License

Apache License 2.0
