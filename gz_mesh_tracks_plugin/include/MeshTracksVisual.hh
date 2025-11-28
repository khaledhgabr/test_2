// Copyright (C) 2024 Mesh-based wheel track visualization for Gazebo Sim Harmonic
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// This implementation is inspired by the WavesVisual plugin from asv_wave_sim
// (https://github.com/srmainwaring/asv_wave_sim) which is licensed under GPL-3.0.
// The patterns for SceneUpdate event handling and dynamic visual creation are
// adapted from that project.

#ifndef GZ_SIM_SYSTEMS_MESH_TRACKS_VISUAL_HH_
#define GZ_SIM_SYSTEMS_MESH_TRACKS_VISUAL_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{

// Forward declaration
class MeshTracksVisualPrivate;

/// \brief A system plugin for rendering wheel tracks on mesh terrain.
///
/// This plugin follows the pattern established by asv_wave_sim's WavesVisual
/// plugin, using SceneUpdate events to perform rendering operations in the
/// correct thread context.
///
/// The plugin creates a dynamic texture overlay that displays wheel tracks
/// on terrain surfaces. It receives track point data from MeshTracksSystem
/// via gz-transport and renders them as persistent marks on the terrain.
///
/// ## System Parameters
///
/// - `<texture_size>` (int, optional): Size of the track texture in pixels.
///   Default: 1024
///
/// - `<track_width>` (double, optional): Width of track marks in texture
///   pixels. Default: 4.5
///
/// - `<track_depth>` (double, optional): Intensity of track marks (0-1).
///   Default: 1.0
///
/// - `<track_exponent>` (double, optional): Exponent for track falloff curve.
///   Default: 2.0
///
/// - `<terrain_visual_name>` (string, optional): Name pattern to match terrain
///   visuals for texture binding. Default: "terrain"
///
/// - `<create_overlay>` (bool, optional): Whether to create a separate overlay
///   visual for tracks instead of modifying terrain material. Default: false
///
/// ## Example Usage
///
/// ```xml
/// <plugin filename="libMeshTracksVisual.so"
///         name="gz::sim::systems::MeshTracksVisual">
///   <texture_size>1024</texture_size>
///   <track_width>4.5</track_width>
///   <track_depth>1.0</track_depth>
///   <terrain_visual_name>lunar_surface</terrain_visual_name>
/// </plugin>
/// ```
class MeshTracksVisual
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
public:
  /// \brief Constructor
  MeshTracksVisual();

  /// \brief Destructor
  ~MeshTracksVisual() override;

  // Documentation inherited
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &_eventMgr) override;

  // Documentation inherited
  void PreUpdate(const UpdateInfo &_info,
                 EntityComponentManager &_ecm) override;

private:
  /// \brief Private data pointer
  std::unique_ptr<MeshTracksVisualPrivate> dataPtr;
};

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_SYSTEMS_MESH_TRACKS_VISUAL_HH_
