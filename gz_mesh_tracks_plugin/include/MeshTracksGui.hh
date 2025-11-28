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

#ifndef GZ_SIM_GUI_MESH_TRACKS_GUI_HH_
#define GZ_SIM_GUI_MESH_TRACKS_GUI_HH_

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
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderTypes.hh>

// Forward declarations for OGRE 2 types
namespace Ogre
{
  class TextureGpu;
  class StagingTexture;
  class HlmsDatablock;
  class HlmsPbsDatablock;
  class Root;
  class SceneManager;
  class TextureGpuManager;
}

namespace gz
{
namespace sim
{

/// \brief GUI plugin that renders wheel tracks as texture overlays on
/// mesh-based terrain using OGRE 2.
///
/// This plugin works in conjunction with MeshTracksSystem (server-side) which
/// publishes wheel track UV coordinates. This GUI plugin receives those
/// coordinates and draws track marks into a dynamic texture that is applied
/// to the mesh material as an overlay.
///
/// Unlike the heightmap-based LinkTracksGui, this plugin:
/// - Targets mesh-based terrain materials (PBS datablocks)
/// - Uses detail map blending for track overlay
/// - Supports saving debug images of the track texture
///
/// ## GUI Plugin Parameters
///
/// - `<texture_size>` (int, optional): Size of the track texture in pixels.
///   Default: 1024
///
/// - `<track_width>` (double, optional): Width of track marks in
///   texture pixels. Default: 4.5
///
/// - `<track_depth>` (double, optional): Intensity of track marks (0-1).
///   Default: 1.0
///
/// - `<track_exponent>` (double, optional): Exponent for track falloff curve.
///   Default: 2.0
///
/// - `<mesh_visual_name>` (string, optional): Name pattern to match mesh
///   visuals for texture binding. Default: "lunar_surface"
///
/// - `<save_debug_images>` (bool, optional): Enable saving debug images.
///   Default: false
///
/// - `<debug_image_path>` (string, optional): Path to save debug images.
///   Default: "/tmp/mesh_tracks"
///
/// - `<debug_image_interval>` (int, optional): Interval in frames between
///   debug image saves. Default: 100
///
/// ## Example Usage in GUI config
///
/// ```xml
/// <plugin filename="MeshTracksGui" name="gz::sim::MeshTracksGui">
///   <texture_size>1024</texture_size>
///   <track_width>4.5</track_width>
///   <track_depth>1.0</track_depth>
///   <mesh_visual_name>lunar_surface</mesh_visual_name>
///   <save_debug_images>true</save_debug_images>
///   <debug_image_path>/tmp/mesh_tracks</debug_image_path>
/// </plugin>
/// ```
class GZ_SIM_VISIBLE MeshTracksGui : public gz::sim::GuiSystem
{
  Q_OBJECT

public:
  /// \brief Constructor
  MeshTracksGui();

  /// \brief Destructor
  ~MeshTracksGui() override;

  /// \brief Load configuration from XML
  void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

  /// \brief Update callback called each simulation iteration
  void Update(const UpdateInfo &_info,
              EntityComponentManager &_ecm) override;

  /// \brief Event filter for GUI render events.
  bool eventFilter(QObject *_obj, QEvent *_event) override;

public slots:
  /// \brief Slot to save current track texture as debug image
  void SaveDebugImage();

  /// \brief Slot to clear all tracks
  void ClearTracksSlot();

private:
  /// \brief Initialize the track texture
  /// \return True if texture was successfully created or already exists
  bool InitTexture();

  /// \brief Initialize OGRE 2 GPU texture and bind to mesh material
  /// \return True if GPU texture was successfully created
  bool InitOgre2Texture();

  /// \brief Upload CPU pixel buffer to GPU texture using staging buffer
  void UploadTextureToGpu();

  /// \brief Configure PBS datablock to sample the dynamic texture.
  bool ConfigureDatablock(Ogre::HlmsPbsDatablock *_pbs,
                          const std::string &_debugName);

  /// \brief Locate the terrain visual by name.
  bool LocateTerrainVisual();

  /// \brief Find and bind texture to mesh material
  /// \return True if material was found and texture was bound
  bool BindTextureToMeshMaterial();

  /// \brief Draw a track mark at the given UV coordinates
  /// \param[in] _uv UV coordinates (0-1 range)
  void Draw(const gz::math::Vector2d &_uv);

  /// \brief Clear all tracks (reset texture to white)
  void ClearTracks();

  /// \brief Save the current track texture to a file for debugging
  /// \param[in] _filename Output filename (PNG format)
  /// \return True if save was successful
  bool SaveTextureToFile(const std::string &_filename);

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

  /// \brief Cached terrain visual
  gz::rendering::VisualPtr terrainVisual{nullptr};

  /// \brief Avoid spamming warnings before terrain visual exists
  bool terrainLookupWarned{false};

  /// \brief Size of track texture in pixels
  unsigned int textureSize{1024};

  /// \brief Width of track marks in texture pixels
  double trackWidth{4.5};

  /// \brief Intensity of track marks (0-1)
  double trackDepth{1.0};

  /// \brief Exponent for track falloff curve
  double trackExponent{2.0};

  /// \brief Name pattern to match mesh visuals
  std::string meshVisualName{"terrain_visual"};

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

  /// \brief Whether texture is bound to mesh material
  bool textureBoundToMaterial{false};

  /// \brief OGRE 2 GPU texture for wheel tracks
  Ogre::TextureGpu *ogreTexture{nullptr};

  /// \brief OGRE 2 staging texture for CPU-to-GPU uploads
  Ogre::StagingTexture *ogreStagingTexture{nullptr};

  /// \brief OGRE 2 texture manager
  Ogre::TextureGpuManager *ogreTextureManager{nullptr};

  /// \brief Enable saving debug images
  bool saveDebugImages{false};

  /// \brief Path to save debug images
  std::string debugImagePath{"/tmp/mesh_tracks"};

  /// \brief Interval in frames between debug image saves
  unsigned int debugImageInterval{100};

  /// \brief Frame counter for debug image saving
  unsigned int frameCounter{0};

  /// \brief Counter for debug image filenames
  unsigned int debugImageCounter{0};

  /// \brief Total number of track points drawn
  unsigned int totalTrackPoints{0};
};

}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_GUI_MESH_TRACKS_GUI_HH_
