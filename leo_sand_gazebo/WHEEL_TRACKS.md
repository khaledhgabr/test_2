# Wheel Tracks Visualization

> **Note**: For Gazebo Sim Harmonic (v8), the recommended plugin system is `LinkTracksSystem` + `LinkTracksGui` from the `gz_link_tracks_plugin` package. See [docs/link_tracks_plugin.md](../docs/link_tracks_plugin.md) for the current user guide.

This document describes the legacy wheel tracks visualization system (`LeoWheelTracksPlugin`) implemented in the Leo Rover Gazebo simulation.

## Overview

The wheel tracks plugin (`leo_gz::LeoWheelTracksPlugin`) provides real-time tracking of tire marks as the Leo Rover moves across the terrain. The plugin:

- Tracks the position of all four wheels (FL, FR, RL, RR)
- Generates a dynamic texture representing wheel tracks
- Updates the texture as the robot moves
- Saves debug PNG images for verification
- Uploads texture data to GPU for real-time rendering (OGRE2)

## Configuration

The plugin is configured in [leo_sand.sdf](./worlds/leo_sand.sdf) with the following parameters:

```xml
<plugin filename="libleo_gz_wheel_tracks_plugin.so" name="leo_gz::LeoWheelTracksPlugin">
  <!-- Track the four wheels of Leo Rover -->
  <link_name>leo_rover::wheel_FL_link</link_name>
  <link_name>leo_rover::wheel_FR_link</link_name>
  <link_name>leo_rover::wheel_RL_link</link_name>
  <link_name>leo_rover::wheel_RR_link</link_name>

  <!-- Texture configuration -->
  <texture_name>wheelTracks</texture_name>
  <texture_size>1024 1024</texture_size>
  <terrain_size>50 50</terrain_size>

  <!-- Track visual parameters -->
  <track_width>8.0</track_width>          <!-- Width of track marks in pixels -->
  <track_depth>0.8</track_depth>          <!-- Depth/intensity of tracks (0.0-1.0) -->
  <track_exponent>2.0</track_exponent>    <!-- Shape exponent for track profile -->

  <!-- Update parameters -->
  <min_distance_threshold>0.01</min_distance_threshold>  <!-- Minimum movement before recording -->
  <update_rate>30.0</update_rate>         <!-- Updates per second -->

  <enabled>true</enabled>
</plugin>
```

### Parameter Descriptions

- **link_name**: Names of links to track (typically wheel links). Can be specified multiple times.
- **texture_name**: Name of the texture sampler used in terrain shaders (default: "wheelTracks")
- **texture_size**: Resolution of the track texture (width height) in pixels (default: 512 512)
- **terrain_size**: Physical size of the terrain in world units (X Y) (default: 50 50)
- **track_width**: Width of individual track marks in texture pixels (default: 4.5)
- **track_depth**: Intensity of track marks, 0.0 (invisible) to 1.0 (maximum) (default: 1.0)
- **track_exponent**: Shape exponent for track profile, affects how sharp vs. smooth tracks appear (default: 2.0)
- **min_distance_threshold**: Minimum movement in meters before a new track is drawn (default: 0.02)
- **update_rate**: How often to update the track texture in Hz (default: 30.0)
- **enabled**: Whether to enable tracking on startup (default: true)

## Technical Details

### Texture Generation

The plugin maintains an in-memory texture (1024x1024 by default) that represents the terrain surface with wheel tracks:

- **White (255)**: No tracks, clean terrain
- **Gray (128-254)**: Partial track visibility
- **Black (0)**: Deepest tracks

The texture is updated using CPU-side drawing with a spherical indentation profile:
- Each track mark is drawn as a circular depression
- Multiple passes blend overlapping tracks smoothly
- Sub-pixel positioning provides smooth animation

### GPU Upload

The plugin safely uploads the CPU-side texture to the OGRE2 rendering engine when available:
- Real-time visualization in Gazebo GUI (when OGRE is initialized)
- Direct texture memory access for efficient updates
- Integration with existing Gazebo rendering system
- Graceful fallback to CPU-side tracking if OGRE initialization is deferred
- Safe null-pointer checking prevents crashes

### Debug Output

The plugin saves debug PNG images to `/tmp/wheel_tracks_debug.png` (every 60 updates by default) showing the current track texture state.

## Using the Plugin

### 1. Run the Simulation

```bash
./launch_with_source_gazebo.sh
```

This launches Gazebo with the wheel tracks plugin enabled.

### 2. Move the Robot

Use the Gazebo GUI or ROS commands to move the robot:

```bash
# Using ROS topic
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.5}, angular: {z: 0.0}}' -1

# Or use the provided test script
python3 /tmp/test_wheel_tracks.py
```

### 3. View Track Results

The plugin generates debug images at `/tmp/wheel_tracks_debug.png`:

```bash
# View the track texture
eog /tmp/wheel_tracks_debug.png

# Or in the terminal
file /tmp/wheel_tracks_debug.png
```

## Customization

### Adjusting Track Appearance

Modify parameters in `leo_sand.sdf`:

- **Wider tracks**: Increase `<track_width>` (8.0 → 12.0)
- **Deeper tracks**: Increase `<track_depth>` (0.8 → 1.0)
- **Sharper tracks**: Increase `<track_exponent>` (2.0 → 3.0)
- **More frequent updates**: Increase `<update_rate>` (30.0 → 60.0)

### High-Resolution Tracking

For detailed tracks:

```xml
<texture_size>2048 2048</texture_size>
<track_width>16.0</track_width>
```

**Note**: Higher resolution increases memory usage and GPU upload time.

## Implementation Files

- **Plugin Source**: [WheelTracksPlugin.cpp](../../leo_gz_plugins/src/WheelTracksPlugin.cpp)
- **Plugin Header**: [WheelTracksPlugin.hpp](../../leo_gz_plugins/include/leo_gz/WheelTracksPlugin.hpp)
- **World Configuration**: [leo_sand.sdf](./worlds/leo_sand.sdf)
- **Shaders**: [terrain_tracks.frag](./shaders/terrain_tracks.frag), [terrain_tracks.vert](./shaders/terrain_tracks.vert)
- **Materials**: [ground_with_tracks.material](./materials/scripts/ground_with_tracks.material)

## Troubleshooting

### Tracks Not Appearing

1. **Check plugin loading**: Look for "LeoWheelTracksPlugin: Tracking 4 links" in the console
2. **Verify link names**: Ensure wheel link names match your URDF
3. **Check terrain size**: Make sure wheel positions fall within terrain bounds
4. **Verify texture size**: Ensure texture_size is reasonable (512-2048 typical)

### Low Performance

- Reduce `<update_rate>` (e.g., 30.0 → 15.0)
- Reduce `<texture_size>` (e.g., 1024 → 512)
- Reduce `<track_width>` (e.g., 8.0 → 4.0)

### No PNG Output

Check:
- Write permissions to `/tmp/` directory
- Console messages for GPU upload errors
- Plugin enabled: `<enabled>true</enabled>`

## Future Enhancements

Potential improvements to the wheel tracks system:

- [ ] Terrain material modification for realistic visual blending
- [ ] Height-based track generation using terrain heightmaps
- [ ] Multi-material track layers (dust, sand displacement)
- [ ] Track fade-over-time simulation
- [ ] Surface type detection (hard vs. soft terrain)
- [ ] Real-time track rendering in Gazebo GUI without external shaders
- [ ] ROS service to save/load track states

## References

- **Gazebo Sim Documentation**: https://gazebosim.org/
- **OGRE 2 Rendering**: https://www.ogre3d.org/
- **Leo Rover**: https://www.leorover.tech/

## See Also

- [Leo Description](../../leo_description/README.md) - Robot URDF and meshes
- [Leo GZ Plugins](../../leo_gz_plugins/README.md) - Plugin development guide
