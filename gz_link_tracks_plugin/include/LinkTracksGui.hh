// Copyright (C) 2022 Open Source Robotics Foundation
// Copyright (C) 2024 Ported to Gazebo Sim Harmonic with OGRE 2 texture support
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

#ifndef GZ_SIM_GUI_LINK_TRACKS_GUI_HH_
#define GZ_SIM_GUI_LINK_TRACKS_GUI_HH_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/sim/Export.hh>    
#include <gz/sim/gui/GuiSystem.hh>
#include <gz/transport/Node.hh>
#include <gz/math/Vector2.hh>
#include <gz/msgs/vector2d.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Image.hh>

// Forward declarations for OGRE 2 types
namespace Ogre
{
  class TextureGpu;
  class StagingTexture;
  class HlmsDatablock;
  class HlmsTerraDatablock;
  class HlmsPbsDatablock;
  class Root;
  class SceneManager;
  class TextureGpuManager;
}

namespace gz
{
namespace sim
{

/// \brief GUI plugin that renders wheel tracks as texture indentations on
/// heightmap terrain using OGRE 2.
///
/// This plugin works in conjunction with LinkTracksSystem (server-side) which
/// publishes wheel track UV coordinates. This GUI plugin receives those
/// coordinates and draws indentations into a dynamic texture that is applied
/// to the heightmap material.
///
/// ## GUI Plugin Parameters
///
/// - `<texture_name>` (string, optional): Name of the texture unit in the
///   heightmap material to modify. Default: "wheelTracks"
///
/// - `<texture_size>` (int, optional): Size of the track texture in pixels.
///   Default: 1024
///
/// - `<track_width>` (double, optional): Width of track indentations in
///   texture pixels. Default: 4.5
///
/// - `<track_depth>` (double, optional): Depth of track indentations (0-1).
///   Default: 1.0
///
/// - `<track_exponent>` (double, optional): Exponent for track falloff curve.
///   Default: 2.0
///
/// ## Example Usage in GUI config
///
/// ```xml
/// <plugin filename="LinkTracksGui" name="gz::sim::LinkTracksGui">
///   <texture_size>1024</texture_size>
///   <track_width>4.5</track_width>
///   <track_depth>1.0</track_depth>
/// </plugin>
/// ```
class GZ_SIM_VISIBLE LinkTracksGui : public gz::sim::GuiSystem
{
  Q_OBJECT

public:
  /// \brief Constructor
  LinkTracksGui();

  /// \brief Destructor
  ~LinkTracksGui() override;

  /// \brief Load configuration from XML
  void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

  /// \brief Update callback called each simulation iteration
  void Update(const UpdateInfo &_info,
              EntityComponentManager &_ecm) override;

  /// \brief Event filter for render events
  bool eventFilter(QObject *_obj, QEvent *_event) override;

private:
  /// \brief Initialize the track texture
  /// \return True if texture was successfully created or already exists
  bool InitTexture();

  /// \brief Initialize OGRE 2 GPU texture and bind to heightmap material
  /// \return True if GPU texture was successfully created
  bool InitOgre2Texture();

  /// \brief Upload CPU pixel buffer to GPU texture using staging buffer
  void UploadTextureToGpu();

  /// \brief Find and bind texture to heightmap material
  /// \return True if material was found and texture was bound
  bool BindTextureToHeightmapMaterial();

  /// \brief Draw a track indentation at the given UV coordinates
  /// \param[in] _uv UV coordinates (0-1 range)
  void Draw(const gz::math::Vector2d &_uv);

  /// \brief Clear all tracks (reset texture to white)
  void ClearTracks();

  /// \brief Callback for track point messages from server plugin
  /// \param[in] _msg UV coordinate message
  void OnTrackPoint(const gz::msgs::Vector2d &_msg);

  /// \brief Callback for clear command from server plugin
  /// \param[in] _msg Empty message
  void OnClearCmd(const gz::msgs::Empty &_msg);

  /// \brief Render callback
  void OnRender();

  /// \brief Transport node
  gz::transport::Node node;

  /// \brief Pointer to the rendering scene
  gz::rendering::ScenePtr scene{nullptr};

  /// \brief Name of texture unit in heightmap material
  std::string textureName{"wheelTracks"};

  /// \brief Size of track texture in pixels
  unsigned int textureSize{1024};

  /// \brief Width of track indentations in texture pixels
  double trackWidth{4.5};

  /// \brief Depth of track indentations (0-1)
  double trackDepth{1.0};

  /// \brief Exponent for track falloff curve
  double trackExponent{2.0};

  /// \brief CPU-side pixel buffer for track texture
  std::vector<uint8_t> pixelBuffer;

  /// \brief Queue of pending track points to draw
  std::vector<gz::math::Vector2d> pendingTrackPoints;

  /// \brief Mutex for thread-safe access to pending track points
  std::mutex trackPointsMutex;

  /// \brief Flag indicating texture needs to be updated on GPU
  bool textureNeedsUpdate{false};

  /// \brief Flag indicating tracks should be cleared
  bool clearRequested{false};

  /// \brief Whether the texture has been initialized
  bool textureInitialized{false};

  /// \brief Whether the plugin has been initialized
  bool initialized{false};

  /// \brief Whether OGRE 2 GPU texture has been initialized
  bool ogre2TextureInitialized{false};

  /// \brief Whether texture is bound to heightmap material
  bool textureBoundToMaterial{false};

  /// \brief OGRE 2 GPU texture for wheel tracks
  Ogre::TextureGpu *ogreTexture{nullptr};

  /// \brief OGRE 2 staging texture for CPU-to-GPU uploads
  Ogre::StagingTexture *ogreStagingTexture{nullptr};

  /// \brief OGRE 2 texture manager
  Ogre::TextureGpuManager *ogreTextureManager{nullptr};

  /// \brief Name of the heightmap visual to find
  std::string heightmapVisualName{"sand_terrain"};

  /// \brief Name of the terrain model to search for
  std::string terrainModelName{"sand_terrain"};
};

}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_GUI_LINK_TRACKS_GUI_HH_
