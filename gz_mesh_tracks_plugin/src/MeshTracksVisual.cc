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

#include "MeshTracksVisual.hh"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/common/Profiler.hh>
#include <gz/plugin/Register.hh>

#include <gz/rendering/Material.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/sim/Util.hh>

#include <gz/transport/Node.hh>

#include <gz/msgs/empty.pb.h>
#include <gz/msgs/vector2d.pb.h>

#include <sdf/Element.hh>

// OGRE 2 specific headers for GPU texture management
#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif
#include <OgreRoot.h>
#include <OgreSceneManager.h>
#include <OgreRenderSystem.h>
#include <OgreTextureGpuManager.h>
#include <OgreTextureGpu.h>
#include <OgreStagingTexture.h>
#include <OgrePixelFormatGpu.h>
#include <OgreTextureBox.h>
#include <OgreHlmsManager.h>
#include <OgreHlmsPbs.h>
#include <OgreHlmsPbsDatablock.h>
#include <OgreItem.h>
#include <OgreSubItem.h>
#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

// gz-rendering OGRE 2 specific headers
#include <gz/rendering/ogre2/Ogre2Scene.hh>
#include <gz/rendering/ogre2/Ogre2RenderEngine.hh>
#include <gz/rendering/ogre2/Ogre2Mesh.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{

class MeshTracksVisualPrivate
{
public:
  /// \brief Destructor
  ~MeshTracksVisualPrivate();

  /// \brief All rendering operations must happen within this call
  /// This is called from the SceneUpdate event in the render thread
  void OnUpdate();

  /// \brief Callback for track point messages from MeshTracksSystem
  /// \param[in] _msg UV coordinate message
  void OnTrackPoint(const gz::msgs::Vector2d &_msg);

  /// \brief Callback for clear command
  /// \param[in] _msg Empty message
  void OnClearCmd(const gz::msgs::Empty &_msg);

  /// \brief Initialize the CPU-side texture buffer
  /// \return True if successful
  bool InitTexture();

  /// \brief Initialize OGRE 2 GPU texture
  /// \return True if successful
  bool InitOgre2Texture();

  /// \brief Upload CPU pixel buffer to GPU texture
  void UploadTextureToGpu();

  /// \brief Find and bind texture to terrain material
  /// \return True if successful
  bool BindTextureToTerrainMaterial();

  /// \brief Locate the terrain visual by name pattern
  /// \return True if found
  bool LocateTerrainVisual();

  /// \brief Configure PBS datablock to use the track texture
  /// \param[in] _pbs PBS datablock to configure
  /// \param[in] _debugName Name for debug logging
  /// \return True if successful
  bool ConfigureDatablock(Ogre::HlmsPbsDatablock *_pbs,
                          const std::string &_debugName);

  /// \brief Draw a track mark at the given UV coordinates
  /// \param[in] _uv UV coordinates (0-1 range)
  void Draw(const gz::math::Vector2d &_uv);

  /// \brief Clear all tracks (reset texture to white)
  void ClearTracks();

  /// \brief Save debug image of current track texture
  /// Adapted from NASA's LinkTracksPlugin::SaveImage pattern
  void SaveDebugImage();

  /// \brief Draw a test pattern to verify texture binding
  /// This helps diagnose whether the issue is with texture generation or material binding
  void DrawTestPattern();

  /// \brief Name of the world
  std::string worldName;

  /// \brief Name of visual this plugin is attached to
  std::string visualName;

  /// \brief Pointer to visual
  rendering::VisualPtr visual;

  /// \brief Entity id of the visual
  Entity entity{kNullEntity};

  /// \brief Pointer to scene
  rendering::ScenePtr scene;

  /// \brief Cached terrain visual
  rendering::VisualPtr terrainVisual;

  /// \brief Current sim time
  std::chrono::steady_clock::duration currentSimTime;

  /// \brief Size of track texture in pixels
  unsigned int textureSize{1024};

  /// \brief Width of track marks in texture pixels
  double trackWidth{4.5};

  /// \brief Intensity of track marks (0-1)
  double trackDepth{1.0};

  /// \brief Exponent for track falloff curve
  double trackExponent{2.0};

  /// \brief Name pattern to match terrain visuals
  std::string terrainVisualName{"terrain"};

  /// \brief Whether to create a separate overlay visual
  bool createOverlay{false};

  /// \brief Update rate in Hz for GPU texture uploads
  double updateRateHz{30.0};

  /// \brief Detail map weight for track visibility (0.0-1.0)
  double detailMapWeight{1.0};

  /// \brief Enable debug mode for extensive logging
  bool debugMode{false};

  /// \brief Enable saving debug images of the track texture
  bool saveDebugImages{false};

  /// \brief Path for debug image output
  std::string debugImagePath{"/tmp"};

  /// \brief Interval for saving debug images (in frames)
  unsigned int debugImageInterval{100};

  /// \brief Frame counter for debug image saving
  unsigned int frameCounter{0};

  /// \brief Enable drawing a test pattern to verify texture binding
  bool drawTestPattern{false};

  /// \brief Whether test pattern has been drawn
  bool testPatternDrawn{false};

  /// \brief Last time texture was uploaded to GPU
  std::chrono::steady_clock::duration lastUploadTime{0};

  /// \brief Number of track points received
  unsigned int trackPointsReceived{0};

  /// \brief Number of GPU uploads performed
  unsigned int uploadCount{0};

  /// \brief Whether scene has been retrieved
  bool sceneRetrieved{false};

  /// \brief CPU-side pixel buffer for track texture
  std::vector<uint8_t> pixelBuffer;

  /// \brief Queue of pending track points to draw
  std::vector<gz::math::Vector2d> pendingTrackPoints;

  /// \brief Flag indicating texture needs to be updated on GPU
  bool textureNeedsUpdate{false};

  /// \brief Flag indicating tracks should be cleared
  bool clearRequested{false};

  /// \brief Whether the CPU texture has been initialized
  bool textureInitialized{false};

  /// \brief Whether OGRE 2 GPU texture has been initialized
  bool ogre2TextureInitialized{false};

  /// \brief Whether texture is bound to terrain material
  bool textureBoundToMaterial{false};

  /// \brief Avoid spamming warnings before terrain visual exists
  bool terrainLookupWarned{false};

  /// \brief OGRE 2 GPU texture for wheel tracks
  Ogre::TextureGpu *ogreTexture{nullptr};

  /// \brief OGRE 2 staging texture for CPU-to-GPU uploads
  Ogre::StagingTexture *ogreStagingTexture{nullptr};

  /// \brief OGRE 2 texture manager
  Ogre::TextureGpuManager *ogreTextureManager{nullptr};

  /// \brief Total number of track points drawn
  unsigned int totalTrackPoints{0};

  /// \brief Mutex to protect sim time and track point updates
  std::mutex mutex;

  /// \brief Transport node
  transport::Node node;

  /// \brief Connection to pre-render event callback
  gz::common::ConnectionPtr connection{nullptr};
};

MeshTracksVisual::MeshTracksVisual()
    : System(), dataPtr(std::make_unique<MeshTracksVisualPrivate>())
{
  gzmsg << "MeshTracksVisual: constructing" << std::endl;
}

MeshTracksVisual::~MeshTracksVisual()
{
  gzmsg << "MeshTracksVisual: destructing" << std::endl;
}

void MeshTracksVisual::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &_eventMgr)
{
  GZ_PROFILE("MeshTracksVisual::Configure");

  gzmsg << "MeshTracksVisual: ========================================" << std::endl;
  gzmsg << "MeshTracksVisual: CONFIGURING PLUGIN" << std::endl;
  gzmsg << "MeshTracksVisual: ========================================" << std::endl;

  auto sdf = const_cast<sdf::Element *>(_sdf.get());

  this->dataPtr->entity = _entity;
  auto nameComp = _ecm.Component<components::Name>(_entity);
  if (nameComp)
  {
    this->dataPtr->visualName = nameComp->Data();
    gzmsg << "MeshTracksVisual: attached to entity [" << this->dataPtr->visualName
          << "] (ID: " << _entity << ")" << std::endl;
  }

  if (sdf->HasElement("texture_size"))
  {
    this->dataPtr->textureSize = sdf->Get<unsigned int>("texture_size");
    this->dataPtr->textureSize = std::max(this->dataPtr->textureSize, 64u);
    this->dataPtr->textureSize = std::min(this->dataPtr->textureSize, 4096u);
  }

  if (sdf->HasElement("track_width"))
  {
    this->dataPtr->trackWidth = sdf->Get<double>("track_width");
    this->dataPtr->trackWidth = std::max(this->dataPtr->trackWidth, 0.5);
  }

  if (sdf->HasElement("track_depth"))
  {
    this->dataPtr->trackDepth = sdf->Get<double>("track_depth");
    this->dataPtr->trackDepth = std::max(0.0, std::min(1.0, this->dataPtr->trackDepth));
  }

  if (sdf->HasElement("track_exponent"))
  {
    this->dataPtr->trackExponent = sdf->Get<double>("track_exponent");
    this->dataPtr->trackExponent = std::max(this->dataPtr->trackExponent, 0.1);
  }

  if (sdf->HasElement("terrain_visual_name"))
  {
    this->dataPtr->terrainVisualName = sdf->Get<std::string>("terrain_visual_name");
  }

  if (sdf->HasElement("create_overlay"))
  {
    this->dataPtr->createOverlay = sdf->Get<bool>("create_overlay");
  }

  if (sdf->HasElement("update_rate_hz"))
  {
    this->dataPtr->updateRateHz = sdf->Get<double>("update_rate_hz");
    this->dataPtr->updateRateHz = std::max(1.0, std::min(120.0, this->dataPtr->updateRateHz));
  }

  if (sdf->HasElement("detail_map_weight"))
  {
    this->dataPtr->detailMapWeight = sdf->Get<double>("detail_map_weight");
    this->dataPtr->detailMapWeight = std::max(0.1, std::min(1.0, this->dataPtr->detailMapWeight));
  }

  if (sdf->HasElement("debug_mode"))
  {
    this->dataPtr->debugMode = sdf->Get<bool>("debug_mode");
  }

  if (sdf->HasElement("save_debug_images"))
  {
    this->dataPtr->saveDebugImages = sdf->Get<bool>("save_debug_images");
  }

  if (sdf->HasElement("debug_image_path"))
  {
    this->dataPtr->debugImagePath = sdf->Get<std::string>("debug_image_path");
  }

  if (sdf->HasElement("debug_image_interval"))
  {
    this->dataPtr->debugImageInterval = sdf->Get<unsigned int>("debug_image_interval");
    this->dataPtr->debugImageInterval = std::max(this->dataPtr->debugImageInterval, 1u);
  }

  if (sdf->HasElement("draw_test_pattern"))
  {
    this->dataPtr->drawTestPattern = sdf->Get<bool>("draw_test_pattern");
  }

  this->dataPtr->connection =
      _eventMgr.Connect<gz::sim::events::SceneUpdate>(
      std::bind(&MeshTracksVisualPrivate::OnUpdate, this->dataPtr.get()));

  _ecm.Each<components::World, components::Name>(
    [&](const Entity &,
        const components::World *,
        const components::Name *_name) -> bool
    {
      this->dataPtr->worldName = _name->Data();
      return false;
    });

  std::string trackTopic = "/gz/mesh_tracks/track_point";
  this->dataPtr->node.Subscribe(trackTopic,
      &MeshTracksVisualPrivate::OnTrackPoint, this->dataPtr.get());
  gzmsg << "MeshTracksVisual: subscribed to [" << trackTopic << "]" << std::endl;

  std::string clearTopic = "/gz/mesh_tracks/clear_cmd";
  this->dataPtr->node.Subscribe(clearTopic,
      &MeshTracksVisualPrivate::OnClearCmd, this->dataPtr.get());
  gzmsg << "MeshTracksVisual: subscribed to [" << clearTopic << "]" << std::endl;

  gzmsg << "MeshTracksVisual: ----------------------------------------" << std::endl;
  gzmsg << "MeshTracksVisual: Configuration parameters:" << std::endl;
  gzmsg << "MeshTracksVisual:   texture_size = " << this->dataPtr->textureSize << std::endl;
  gzmsg << "MeshTracksVisual:   track_width = " << this->dataPtr->trackWidth << std::endl;
  gzmsg << "MeshTracksVisual:   track_depth = " << this->dataPtr->trackDepth << std::endl;
  gzmsg << "MeshTracksVisual:   track_exponent = " << this->dataPtr->trackExponent << std::endl;
  gzmsg << "MeshTracksVisual:   terrain_visual_name = [" << this->dataPtr->terrainVisualName << "]" << std::endl;
  gzmsg << "MeshTracksVisual:   update_rate_hz = " << this->dataPtr->updateRateHz << std::endl;
  gzmsg << "MeshTracksVisual:   detail_map_weight = " << this->dataPtr->detailMapWeight << std::endl;
  gzmsg << "MeshTracksVisual:   debug_mode = " << (this->dataPtr->debugMode ? "true" : "false") << std::endl;
  gzmsg << "MeshTracksVisual:   save_debug_images = " << (this->dataPtr->saveDebugImages ? "true" : "false") << std::endl;
  gzmsg << "MeshTracksVisual:   debug_image_path = [" << this->dataPtr->debugImagePath << "]" << std::endl;
  gzmsg << "MeshTracksVisual:   draw_test_pattern = " << (this->dataPtr->drawTestPattern ? "true" : "false") << std::endl;
  gzmsg << "MeshTracksVisual: ----------------------------------------" << std::endl;
  gzmsg << "MeshTracksVisual: Configuration complete, waiting for SceneUpdate events" << std::endl;
}

void MeshTracksVisual::PreUpdate(
    const UpdateInfo &_info,
    EntityComponentManager &)
{
  GZ_PROFILE("MeshTracksVisual::PreUpdate");
  std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
  this->dataPtr->currentSimTime = _info.simTime;
}

MeshTracksVisualPrivate::~MeshTracksVisualPrivate()
{
  // Clean up OGRE 2 resources
  if (this->ogreTextureManager)
  {
    if (this->ogreStagingTexture)
    {
      this->ogreTextureManager->removeStagingTexture(this->ogreStagingTexture);
      this->ogreStagingTexture = nullptr;
    }

    if (this->ogreTexture)
    {
      this->ogreTextureManager->destroyTexture(this->ogreTexture);
      this->ogreTexture = nullptr;
    }
  }

  this->ogreTextureManager = nullptr;
  gzmsg << "MeshTracksVisualPrivate: cleaned up OGRE 2 resources" << std::endl;
}

void MeshTracksVisualPrivate::OnUpdate()
{
  std::lock_guard<std::mutex> lock(this->mutex);

  if (!this->scene)
  {
    this->scene = rendering::sceneFromFirstRenderEngine();
    if (this->scene && !this->sceneRetrieved)
    {
      this->sceneRetrieved = true;
      gzmsg << "MeshTracksVisual: ========================================" << std::endl;
      gzmsg << "MeshTracksVisual: SCENE RETRIEVED FROM RENDER ENGINE" << std::endl;
      gzmsg << "MeshTracksVisual: Scene name: " << this->scene->Name() << std::endl;
      gzmsg << "MeshTracksVisual: Visual count: " << this->scene->VisualCount() << std::endl;
      gzmsg << "MeshTracksVisual: ========================================" << std::endl;

      if (this->debugMode)
      {
        gzmsg << "MeshTracksVisual: DEBUG MODE - Listing all visuals in scene:" << std::endl;
        auto rootVis = this->scene->RootVisual();
        std::list<std::pair<rendering::NodePtr, int>> nodes;
        nodes.push_back({rootVis, 0});

        while (!nodes.empty())
        {
          auto [n, depth] = nodes.front();
          nodes.pop_front();

          if (n)
          {
            auto vis = std::dynamic_pointer_cast<rendering::Visual>(n);
            if (vis)
            {
              std::string indent(depth * 2, ' ');
              std::string visName = vis->Name();
              unsigned int geomCount = vis->GeometryCount();

              gzmsg << "MeshTracksVisual: " << indent << "- [" << visName << "]"
                    << " (geometries: " << geomCount << ")" << std::endl;

              if (visName.find(this->terrainVisualName) != std::string::npos)
              {
                gzmsg << "MeshTracksVisual: " << indent << "  ^^^ MATCHES terrain_visual_name pattern!" << std::endl;
              }
            }

            for (unsigned int i = 0; i < n->ChildCount(); ++i)
              nodes.push_back({n->ChildByIndex(i), depth + 1});
          }
        }
        gzmsg << "MeshTracksVisual: ========================================" << std::endl;
      }
    }
  }

  if (!this->scene)
    return;

  if (!this->textureInitialized)
  {
    if (!InitTexture())
      return;
  }

  if (!this->ogre2TextureInitialized)
  {
    if (!InitOgre2Texture())
      return;
  }

  if (!this->textureBoundToMaterial && this->ogre2TextureInitialized)
  {
    if (!BindTextureToTerrainMaterial())
    {
      static unsigned int bindAttempts = 0;
      bindAttempts++;
      if (bindAttempts % 100 == 1)
      {
        gzwarn << "MeshTracksVisual: Still trying to bind texture to terrain material "
               << "(attempt " << bindAttempts << ")" << std::endl;
      }
    }
  }

  if (this->clearRequested)
  {
    ClearTracks();
    this->clearRequested = false;
    this->textureNeedsUpdate = true;
  }

  // Draw test pattern if enabled (helps diagnose texture binding issues)
  if (this->drawTestPattern && this->textureInitialized && !this->testPatternDrawn)
  {
    DrawTestPattern();
  }

  if (!this->pendingTrackPoints.empty())
  {
    size_t pointCount = this->pendingTrackPoints.size();
    for (const auto &uv : this->pendingTrackPoints)
    {
      Draw(uv);
      this->totalTrackPoints++;
    }

    if (this->debugMode || this->totalTrackPoints % 50 == 0)
    {
      gzmsg << "MeshTracksVisual: Drew " << pointCount << " track points "
            << "(total: " << this->totalTrackPoints << ", received: "
            << this->trackPointsReceived << ")" << std::endl;
    }

    this->textureNeedsUpdate = true;
    this->pendingTrackPoints.clear();
  }

  if (this->textureNeedsUpdate && this->ogre2TextureInitialized)
  {
    double updatePeriodNs = 1e9 / this->updateRateHz;
    auto timeSinceLastUpload = this->currentSimTime - this->lastUploadTime;
    double timeSinceLastUploadNs = static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(timeSinceLastUpload).count());

    if (this->lastUploadTime.count() == 0 || timeSinceLastUploadNs >= updatePeriodNs)
    {
      UploadTextureToGpu();
      this->lastUploadTime = this->currentSimTime;
      this->textureNeedsUpdate = false;
      this->uploadCount++;

      if (this->debugMode && this->uploadCount % 10 == 0)
      {
        gzmsg << "MeshTracksVisual: GPU texture upload #" << this->uploadCount << std::endl;
      }
    }
  }

  // Save debug image periodically if enabled
  // Adapted from NASA's LinkTracksPlugin pattern of saving debug images
  this->frameCounter++;
  if (this->saveDebugImages && this->textureInitialized &&
      this->frameCounter >= this->debugImageInterval &&
      (this->totalTrackPoints > 0 || this->testPatternDrawn))
  {
    SaveDebugImage();
    this->frameCounter = 0;
  }
}

void MeshTracksVisualPrivate::OnTrackPoint(const gz::msgs::Vector2d &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->pendingTrackPoints.push_back(gz::math::Vector2d(_msg.x(), _msg.y()));
  this->trackPointsReceived++;

  if (this->debugMode && this->trackPointsReceived % 20 == 0)
  {
    gzmsg << "MeshTracksVisual: Received track point UV(" << _msg.x() << ", " << _msg.y()
          << ") - total received: " << this->trackPointsReceived << std::endl;
  }
}

void MeshTracksVisualPrivate::OnClearCmd(const gz::msgs::Empty &)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->clearRequested = true;
}

bool MeshTracksVisualPrivate::InitTexture()
{
  if (this->textureInitialized)
  {
    return true;
  }

  if (!this->scene)
  {
    return false;
  }

  // Initialize CPU-side pixel buffer (grayscale, 8-bit)
  size_t bufferSize = static_cast<size_t>(this->textureSize) * this->textureSize;
  this->pixelBuffer.resize(bufferSize);

  // Initialize to white (no tracks)
  std::memset(this->pixelBuffer.data(), 255, bufferSize);

  gzmsg << "MeshTracksVisual: initialized CPU track texture buffer ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  this->textureInitialized = true;
  return true;
}

bool MeshTracksVisualPrivate::InitOgre2Texture()
{
  if (this->ogre2TextureInitialized)
  {
    return true;
  }

  if (!this->scene)
  {
    return false;
  }

  // Downcast to Ogre2Scene to access OGRE 2 internals
  // This pattern is similar to how asv_wave_sim accesses Ogre2 internals
  auto ogre2Scene = std::dynamic_pointer_cast<gz::rendering::Ogre2Scene>(
      this->scene);
  if (!ogre2Scene)
  {
    gzerr << "MeshTracksVisual: scene is not an Ogre2Scene, cannot create GPU texture"
          << std::endl;
    return false;
  }

  Ogre::SceneManager *sceneManager = ogre2Scene->OgreSceneManager();
  if (!sceneManager)
  {
    gzerr << "MeshTracksVisual: Ogre2 scene manager unavailable" << std::endl;
    return false;
  }

  Ogre::RenderSystem *renderSystem = sceneManager->getDestinationRenderSystem();
  if (!renderSystem)
  {
    gzerr << "MeshTracksVisual: Ogre render system unavailable" << std::endl;
    return false;
  }

  this->ogreTextureManager = renderSystem->getTextureGpuManager();
  if (!this->ogreTextureManager)
  {
    gzerr << "MeshTracksVisual: OGRE TextureGpuManager not available" << std::endl;
    return false;
  }

  // Create a dynamic GPU texture for wheel tracks
  static std::atomic<uint64_t> textureCounter{0};
  std::string textureName = "MeshTracksTexture_" +
      std::to_string(textureCounter.fetch_add(1, std::memory_order_relaxed));

  this->ogreTexture = this->ogreTextureManager->createTexture(
      textureName,
      Ogre::GpuPageOutStrategy::Discard,
      Ogre::TextureFlags::ManualTexture,
      Ogre::TextureTypes::Type2D);

  if (!this->ogreTexture)
  {
    gzerr << "MeshTracksVisual: failed to create OGRE GPU texture" << std::endl;
    return false;
  }

  // Set texture resolution and format
  this->ogreTexture->setResolution(this->textureSize, this->textureSize);
  this->ogreTexture->setPixelFormat(Ogre::PFG_RGBA8_UNORM);
  this->ogreTexture->setNumMipmaps(1);

  // Schedule transition to resident (GPU memory)
  this->ogreTexture->scheduleTransitionTo(Ogre::GpuResidency::Resident);

  // Wait for the texture to be ready
  this->ogreTexture->waitForData();

  gzmsg << "MeshTracksVisual: created OGRE 2 GPU texture ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  // Create a staging texture for efficient CPU-to-GPU uploads
  this->ogreStagingTexture = this->ogreTextureManager->getStagingTexture(
      this->textureSize, this->textureSize, 1, 1,
      Ogre::PFG_RGBA8_UNORM);

  if (!this->ogreStagingTexture)
  {
    gzerr << "MeshTracksVisual: failed to create OGRE staging texture" << std::endl;
    return false;
  }

  gzmsg << "MeshTracksVisual: created OGRE 2 staging texture for CPU-to-GPU uploads"
        << std::endl;

  this->ogre2TextureInitialized = true;

  // Perform initial upload of the white texture
  UploadTextureToGpu();

  return true;
}

void MeshTracksVisualPrivate::UploadTextureToGpu()
{
  if (!this->ogre2TextureInitialized || !this->ogreStagingTexture ||
      !this->ogreTexture)
  {
    return;
  }

  // Start mapping the staging texture for writing
  this->ogreStagingTexture->startMapRegion();

  // Get the texture box for the entire texture
  Ogre::TextureBox texBox = this->ogreStagingTexture->mapRegion(
      this->textureSize, this->textureSize, 1, 1, Ogre::PFG_RGBA8_UNORM);

  // Copy CPU pixel buffer (grayscale) to staging texture as RGBA
  const uint8_t *srcData = this->pixelBuffer.data();
  uint8_t *dstData = static_cast<uint8_t*>(texBox.data);

  for (unsigned int y = 0; y < this->textureSize; ++y)
  {
    const size_t srcRowOffset = static_cast<size_t>(y) * this->textureSize;
    uint8_t *dstRow = dstData + y * texBox.bytesPerRow;

    for (unsigned int x = 0; x < this->textureSize; ++x)
    {
      const uint8_t value = srcData[srcRowOffset + x];
      const size_t dstIdx = static_cast<size_t>(x) * 4;
      dstRow[dstIdx + 0] = value;
      dstRow[dstIdx + 1] = value;
      dstRow[dstIdx + 2] = value;
      dstRow[dstIdx + 3] = 255;
    }
  }

  // Finish mapping and upload to GPU
  this->ogreStagingTexture->stopMapRegion();

  // Upload from staging texture to GPU texture
  this->ogreStagingTexture->upload(texBox, this->ogreTexture, 0, nullptr, nullptr, false);

  // Notify that the texture data has changed
  this->ogreTexture->notifyDataIsReady();
}

bool MeshTracksVisualPrivate::LocateTerrainVisual()
{
  if (this->terrainVisual || !this->scene)
    return this->terrainVisual != nullptr;

  if (this->terrainVisualName.empty())
  {
    gzerr << "MeshTracksVisual: terrain_visual_name is empty!" << std::endl;
    return false;
  }

  this->terrainVisual = this->scene->VisualByName(this->terrainVisualName);
  if (this->terrainVisual)
  {
    gzmsg << "MeshTracksVisual: ========================================" << std::endl;
    gzmsg << "MeshTracksVisual: FOUND TERRAIN VISUAL (exact match)" << std::endl;
    gzmsg << "MeshTracksVisual: Name: [" << this->terrainVisualName << "]" << std::endl;
    gzmsg << "MeshTracksVisual: Geometry count: " << this->terrainVisual->GeometryCount() << std::endl;
    gzmsg << "MeshTracksVisual: ========================================" << std::endl;
    return true;
  }

  auto rootVis = this->scene->RootVisual();
  std::list<rendering::NodePtr> nodes;
  nodes.push_back(rootVis);

  while (!nodes.empty())
  {
    auto n = nodes.front();
    nodes.pop_front();

    if (n)
    {
      auto vis = std::dynamic_pointer_cast<rendering::Visual>(n);
      if (vis)
      {
        std::string visName = vis->Name();
        if (visName.find(this->terrainVisualName) != std::string::npos)
        {
          this->terrainVisual = vis;
          gzmsg << "MeshTracksVisual: ========================================" << std::endl;
          gzmsg << "MeshTracksVisual: FOUND TERRAIN VISUAL (partial match)" << std::endl;
          gzmsg << "MeshTracksVisual: Name: [" << visName << "]" << std::endl;
          gzmsg << "MeshTracksVisual: Pattern: [" << this->terrainVisualName << "]" << std::endl;
          gzmsg << "MeshTracksVisual: Geometry count: " << vis->GeometryCount() << std::endl;
          gzmsg << "MeshTracksVisual: ========================================" << std::endl;
          return true;
        }
      }

      for (unsigned int i = 0; i < n->ChildCount(); ++i)
        nodes.push_back(n->ChildByIndex(i));
    }
  }

  if (!this->terrainLookupWarned)
  {
    gzwarn << "MeshTracksVisual: ========================================" << std::endl;
    gzwarn << "MeshTracksVisual: TERRAIN VISUAL NOT FOUND!" << std::endl;
    gzwarn << "MeshTracksVisual: Looking for: [" << this->terrainVisualName << "]" << std::endl;
    gzwarn << "MeshTracksVisual: Total visuals in scene: " << this->scene->VisualCount() << std::endl;
    gzwarn << "MeshTracksVisual: ========================================" << std::endl;
    gzwarn << "MeshTracksVisual: Set <debug_mode>true</debug_mode> to see all visuals" << std::endl;
    this->terrainLookupWarned = true;
  }
  return false;
}

bool MeshTracksVisualPrivate::BindTextureToTerrainMaterial()
{
  if (!this->scene || !this->ogre2TextureInitialized || !this->ogreTexture)
    return false;

  if (!this->LocateTerrainVisual())
    return false;

  auto target = this->terrainVisual;
  const unsigned int geometryCount = target->GeometryCount();

  gzmsg << "MeshTracksVisual: Attempting to bind texture to terrain [" << target->Name()
        << "] with " << geometryCount << " geometries" << std::endl;

  bool anyPbsFound = false;

  for (unsigned int geomIdx = 0; geomIdx < geometryCount; ++geomIdx)
  {
    auto geometry = target->GeometryByIndex(geomIdx);
    auto meshGeometry = std::dynamic_pointer_cast<gz::rendering::Mesh>(geometry);
    if (!meshGeometry)
    {
      gzmsg << "MeshTracksVisual:   Geometry " << geomIdx << ": not a mesh, skipping" << std::endl;
      continue;
    }

    auto ogre2Mesh =
        std::dynamic_pointer_cast<gz::rendering::Ogre2Mesh>(meshGeometry);
    if (!ogre2Mesh)
    {
      gzmsg << "MeshTracksVisual:   Geometry " << geomIdx << ": not an Ogre2Mesh, skipping" << std::endl;
      continue;
    }

    auto item = dynamic_cast<Ogre::Item *>(ogre2Mesh->OgreObject());
    if (!item)
    {
      gzmsg << "MeshTracksVisual:   Geometry " << geomIdx << ": no Ogre::Item, skipping" << std::endl;
      continue;
    }

    gzmsg << "MeshTracksVisual:   Geometry " << geomIdx << ": Ogre::Item with "
          << item->getNumSubItems() << " sub-items" << std::endl;

    for (size_t subIdx = 0; subIdx < item->getNumSubItems(); ++subIdx)
    {
      Ogre::SubItem *subItem = item->getSubItem(subIdx);
      if (!subItem)
        continue;

      auto datablock = subItem->getDatablock();
      if (!datablock)
      {
        gzmsg << "MeshTracksVisual:     Sub-item " << subIdx << ": no datablock" << std::endl;
        continue;
      }

      gzmsg << "MeshTracksVisual:     Sub-item " << subIdx << ": datablock type = "
            << datablock->mType << " (PBS = " << Ogre::HLMS_PBS << ")" << std::endl;

      auto pbsDatablock =
          dynamic_cast<Ogre::HlmsPbsDatablock *>(datablock);
      if (!pbsDatablock)
      {
        gzmsg << "MeshTracksVisual:     Sub-item " << subIdx << ": NOT a PBS datablock" << std::endl;
        continue;
      }

      anyPbsFound = true;
      std::string debugName = target->Name() + "::geom[" + std::to_string(geomIdx) +
          "]::submesh[" + std::to_string(subIdx) + "]";

      if (this->ConfigureDatablock(pbsDatablock, debugName))
      {
        gzmsg << "MeshTracksVisual: ========================================" << std::endl;
        gzmsg << "MeshTracksVisual: TEXTURE SUCCESSFULLY BOUND!" << std::endl;
        gzmsg << "MeshTracksVisual: Target: " << debugName << std::endl;
        gzmsg << "MeshTracksVisual: Detail map weight: " << this->detailMapWeight << std::endl;
        gzmsg << "MeshTracksVisual: ========================================" << std::endl;
        return true;
      }
    }
  }

  if (!anyPbsFound)
  {
    gzwarn << "MeshTracksVisual: ========================================" << std::endl;
    gzwarn << "MeshTracksVisual: NO PBS DATABLOCK FOUND ON TERRAIN!" << std::endl;
    gzwarn << "MeshTracksVisual: The terrain material may be using a different HLMS type" << std::endl;
    gzwarn << "MeshTracksVisual: (e.g., Terra, Unlit, or custom). Track texture binding" << std::endl;
    gzwarn << "MeshTracksVisual: requires a PBS (Physically Based Shading) material." << std::endl;
    gzwarn << "MeshTracksVisual: ========================================" << std::endl;
  }

  return this->textureBoundToMaterial;
}

bool MeshTracksVisualPrivate::ConfigureDatablock(Ogre::HlmsPbsDatablock *_pbs,
                                                  const std::string &_debugName)
{
  if (!_pbs || !this->ogreTexture)
    return false;

  // Log the datablock name for debugging
  gzmsg << "MeshTracksVisual: Configuring datablock [" << _pbs->getName().getFriendlyText()
        << "] for " << _debugName << std::endl;

  // Set the detail map texture - this should trigger shader variant recompilation
  // if the datablock was created without detail maps
  _pbs->setTexture(Ogre::PBSM_DETAIL0, this->ogreTexture);
  
  // Configure detail map blending - MULTIPLY mode darkens the base texture
  _pbs->setDetailMapBlendMode(0, Ogre::PBSM_BLEND_MULTIPLY);
  
  // Set detail map weight for track visibility
  _pbs->setDetailMapWeight(0, static_cast<float>(this->detailMapWeight));
  
  // Use UV set 0 (same as the base texture)
  _pbs->setTextureUvSource(Ogre::PBSM_DETAIL0, 0u);
  
  // No offset, scale 1:1 with the terrain UVs
  _pbs->setDetailMapOffsetScale(0, Ogre::Vector4(0.0f, 0.0f, 1.0f, 1.0f));

  // Note: setTexture() and other public setters internally mark the datablock
  // as dirty and should trigger shader variant updates when needed

  gzmsg << "MeshTracksVisual: Configured PBS datablock for " << _debugName << std::endl;
  gzmsg << "MeshTracksVisual:   - Datablock: " << _pbs->getName().getFriendlyText() << std::endl;
  gzmsg << "MeshTracksVisual:   - Detail map slot: PBSM_DETAIL0" << std::endl;
  gzmsg << "MeshTracksVisual:   - Blend mode: MULTIPLY" << std::endl;
  gzmsg << "MeshTracksVisual:   - Weight: " << this->detailMapWeight << std::endl;
  gzmsg << "MeshTracksVisual:   - UV source: 0" << std::endl;

  this->textureBoundToMaterial = true;
  return true;
}

void MeshTracksVisualPrivate::Draw(const gz::math::Vector2d &_uv)
{
  if (!this->textureInitialized)
  {
    return;
  }

  const int halfSize = static_cast<int>((this->trackWidth + 2.0) * 0.5);
  const int boxSize = halfSize * 2;

  // Convert UV to texture coordinates
  const double x_real = _uv.X() * this->textureSize + 0.5;
  const double y_real = _uv.Y() * this->textureSize + 0.5;

  const int x = static_cast<int>(x_real);
  const int y = static_cast<int>(y_real);

  // Fractional part for sub-pixel accuracy
  const double x_frac = x_real - static_cast<double>(x);
  const double y_frac = y_real - static_cast<double>(y);

  // Check bounds
  if (x - halfSize < 0 || x + halfSize >= static_cast<int>(this->textureSize) ||
      y - halfSize < 0 || y + halfSize >= static_cast<int>(this->textureSize))
  {
    return;
  }

  const double PIo2 = M_PI / 2.0;
  const double dentRadius = this->trackWidth * 0.5;

  // Paint a spherical indentation (track mark)
  for (int j = 0; j < boxSize; j++)
  {
    const double texY = static_cast<double>(j - halfSize) + (1.0 - y_frac);
    for (int i = 0; i < boxSize; i++)
    {
      const double texX = static_cast<double>(i - halfSize) + (1.0 - x_frac);
      const double texRadius = std::sqrt(texX * texX + texY * texY);
      const double depth = std::min(
          (PIo2 - std::acos(std::min(texRadius / dentRadius, 1.0))) / PIo2, 1.0);

      // Calculate pixel index
      int px = x - halfSize + i;
      int py = y - halfSize + j;
      size_t idx = static_cast<size_t>(py) * this->textureSize + static_cast<size_t>(px);

      if (idx < this->pixelBuffer.size())
      {
        const uint8_t oldColor = this->pixelBuffer[idx];
        const uint8_t newColor = static_cast<uint8_t>(
            (std::pow(depth, this->trackExponent) * this->trackDepth +
             (1.0 - this->trackDepth)) * 255.999);

        // Blend: take minimum (darker = deeper track)
        this->pixelBuffer[idx] = std::min(oldColor, newColor);
      }
    }
  }
}

void MeshTracksVisualPrivate::ClearTracks()
{
  if (!this->textureInitialized)
  {
    return;
  }

  // Reset to white (no tracks)
  std::memset(this->pixelBuffer.data(), 255, this->pixelBuffer.size());
  this->totalTrackPoints = 0;
  this->testPatternDrawn = false;
  gzmsg << "MeshTracksVisual: cleared all tracks" << std::endl;
}

void MeshTracksVisualPrivate::SaveDebugImage()
{
  if (!this->textureInitialized || this->pixelBuffer.empty())
  {
    return;
  }

  // Adapted from NASA's LinkTracksPlugin::SaveImage pattern
  // Save to a single file that gets overwritten (not multiple files)
  std::string filename = this->debugImagePath + "/mesh_tracks_debug.png";

  // Create an RGBA image from our grayscale buffer
  std::vector<unsigned char> rgbaBuffer(this->textureSize * this->textureSize * 4);
  for (size_t i = 0; i < this->pixelBuffer.size(); ++i)
  {
    uint8_t value = this->pixelBuffer[i];
    rgbaBuffer[i * 4 + 0] = value;
    rgbaBuffer[i * 4 + 1] = value;
    rgbaBuffer[i * 4 + 2] = value;
    rgbaBuffer[i * 4 + 3] = 255;
  }

  gz::common::Image image;
  image.SetFromData(rgbaBuffer.data(), this->textureSize, this->textureSize,
                    gz::common::Image::RGBA_INT8);
  image.SavePNG(filename);

  gzmsg << "MeshTracksVisual: Saved debug image to [" << filename << "] "
        << "(total track points: " << this->totalTrackPoints << ")" << std::endl;
}

void MeshTracksVisualPrivate::DrawTestPattern()
{
  if (!this->textureInitialized || this->testPatternDrawn)
  {
    return;
  }

  gzmsg << "MeshTracksVisual: Drawing test pattern to verify texture binding..." << std::endl;

  // Draw a grid pattern and diagonal lines to verify:
  // 1. The texture is being generated correctly
  // 2. The texture is bound to the terrain material
  // 3. The UV mapping is correct

  // Draw border (10 pixels wide)
  const int borderWidth = 10;
  for (unsigned int y = 0; y < this->textureSize; ++y)
  {
    for (unsigned int x = 0; x < this->textureSize; ++x)
    {
      size_t idx = static_cast<size_t>(y) * this->textureSize + x;
      if (x < static_cast<unsigned int>(borderWidth) ||
          x >= this->textureSize - borderWidth ||
          y < static_cast<unsigned int>(borderWidth) ||
          y >= this->textureSize - borderWidth)
      {
        this->pixelBuffer[idx] = 0;  // Black border
      }
    }
  }

  // Draw diagonal lines from corners
  for (unsigned int i = 0; i < this->textureSize; ++i)
  {
    // Top-left to bottom-right diagonal
    size_t idx1 = static_cast<size_t>(i) * this->textureSize + i;
    if (idx1 < this->pixelBuffer.size())
      this->pixelBuffer[idx1] = 64;  // Dark gray

    // Top-right to bottom-left diagonal
    size_t idx2 = static_cast<size_t>(i) * this->textureSize + (this->textureSize - 1 - i);
    if (idx2 < this->pixelBuffer.size())
      this->pixelBuffer[idx2] = 64;  // Dark gray
  }

  // Draw center cross
  unsigned int center = this->textureSize / 2;
  for (unsigned int i = 0; i < this->textureSize; ++i)
  {
    // Horizontal line
    size_t idx1 = static_cast<size_t>(center) * this->textureSize + i;
    if (idx1 < this->pixelBuffer.size())
      this->pixelBuffer[idx1] = 128;  // Medium gray

    // Vertical line
    size_t idx2 = static_cast<size_t>(i) * this->textureSize + center;
    if (idx2 < this->pixelBuffer.size())
      this->pixelBuffer[idx2] = 128;  // Medium gray
  }

  // Draw four distinct markers at UV positions (0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)
  // These represent where 4 wheels might be if the robot is centered
  const double markerPositions[4][2] = {
    {0.25, 0.25}, {0.75, 0.25}, {0.25, 0.75}, {0.75, 0.75}
  };

  for (int m = 0; m < 4; ++m)
  {
    int cx = static_cast<int>(markerPositions[m][0] * this->textureSize);
    int cy = static_cast<int>(markerPositions[m][1] * this->textureSize);
    int radius = 20;

    for (int dy = -radius; dy <= radius; ++dy)
    {
      for (int dx = -radius; dx <= radius; ++dx)
      {
        if (dx * dx + dy * dy <= radius * radius)
        {
          int px = cx + dx;
          int py = cy + dy;
          if (px >= 0 && px < static_cast<int>(this->textureSize) &&
              py >= 0 && py < static_cast<int>(this->textureSize))
          {
            size_t idx = static_cast<size_t>(py) * this->textureSize + static_cast<size_t>(px);
            this->pixelBuffer[idx] = 0;  // Black circles
          }
        }
      }
    }
  }

  this->testPatternDrawn = true;
  this->textureNeedsUpdate = true;

  gzmsg << "MeshTracksVisual: Test pattern drawn - look for:" << std::endl;
  gzmsg << "MeshTracksVisual:   - Black border around the terrain" << std::endl;
  gzmsg << "MeshTracksVisual:   - Diagonal lines from corners" << std::endl;
  gzmsg << "MeshTracksVisual:   - Center cross" << std::endl;
  gzmsg << "MeshTracksVisual:   - Four black circles at UV (0.25,0.25), (0.75,0.25), (0.25,0.75), (0.75,0.75)" << std::endl;
  gzmsg << "MeshTracksVisual: If you don't see this pattern on the terrain, the texture binding is not working!" << std::endl;
}

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::MeshTracksVisual,
              gz::sim::System,
              gz::sim::systems::MeshTracksVisual::ISystemConfigure,
              gz::sim::systems::MeshTracksVisual::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::MeshTracksVisual,
                    "gz::sim::systems::MeshTracksVisual")
