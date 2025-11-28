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

#include "MeshTracksGui.hh"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <functional>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/plugin/Register.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/ogre2/Ogre2Mesh.hh>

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
#include <OgreMesh2.h>
#include <OgreSubMesh2.h>
#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

// gz-rendering OGRE 2 specific headers
#include <gz/rendering/ogre2/Ogre2Scene.hh>
#include <gz/rendering/ogre2/Ogre2RenderEngine.hh>

namespace gz
{
namespace sim
{

MeshTracksGui::MeshTracksGui()
{
}

MeshTracksGui::~MeshTracksGui()
{
  // Clean up OGRE 2 resources
  if (this->ogreTextureManager)
  {
    // Release staging texture back to the manager
    if (this->ogreStagingTexture)
    {
      this->ogreTextureManager->removeStagingTexture(this->ogreStagingTexture);
      this->ogreStagingTexture = nullptr;
    }

    // Destroy the GPU texture
    if (this->ogreTexture)
    {
      this->ogreTextureManager->destroyTexture(this->ogreTexture);
      this->ogreTexture = nullptr;
    }
  }

  this->ogreTextureManager = nullptr;
  gzmsg << "MeshTracksGui: Cleaned up OGRE 2 resources" << std::endl;
}

void MeshTracksGui::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
  if (this->title.empty())
    this->title = "Mesh Tracks Visualization";

  // Parse configuration
  if (_pluginElem)
  {
    if (auto elem = _pluginElem->FirstChildElement("texture_size"))
    {
      elem->QueryUnsignedText(&this->textureSize);
      this->textureSize = std::max(this->textureSize, 64u);
      this->textureSize = std::min(this->textureSize, 4096u);
    }

    if (auto elem = _pluginElem->FirstChildElement("track_width"))
    {
      elem->QueryDoubleText(&this->trackWidth);
      this->trackWidth = std::max(this->trackWidth, 0.5);
    }

    if (auto elem = _pluginElem->FirstChildElement("track_depth"))
    {
      elem->QueryDoubleText(&this->trackDepth);
      this->trackDepth = std::max(0.0, std::min(1.0, this->trackDepth));
    }

    if (auto elem = _pluginElem->FirstChildElement("track_exponent"))
    {
      elem->QueryDoubleText(&this->trackExponent);
      this->trackExponent = std::max(this->trackExponent, 0.1);
    }

    if (auto elem = _pluginElem->FirstChildElement("mesh_visual_name"))
    {
      this->meshVisualName = elem->GetText();
    }

    if (auto elem = _pluginElem->FirstChildElement("save_debug_images"))
    {
      bool value = false;
      elem->QueryBoolText(&value);
      this->saveDebugImages = value;
    }

    if (auto elem = _pluginElem->FirstChildElement("debug_image_path"))
    {
      this->debugImagePath = elem->GetText();
    }

    if (auto elem = _pluginElem->FirstChildElement("debug_image_interval"))
    {
      elem->QueryUnsignedText(&this->debugImageInterval);
      this->debugImageInterval = std::max(this->debugImageInterval, 1u);
    }
  }

  // Create debug image directory if needed
  if (this->saveDebugImages)
  {
    try
    {
      std::filesystem::create_directories(this->debugImagePath);
      gzmsg << "MeshTracksGui: Debug images will be saved to ["
            << this->debugImagePath << "]" << std::endl;
    }
    catch (const std::exception &e)
    {
      gzerr << "MeshTracksGui: Failed to create debug image directory: "
            << e.what() << std::endl;
      this->saveDebugImages = false;
    }
  }

  // Subscribe to track point messages from server plugin
  std::string trackTopic = "/gz/mesh_tracks/track_point";
  this->node.Subscribe(trackTopic, &MeshTracksGui::OnTrackPoint, this);
  gzmsg << "MeshTracksGui: Subscribed to [" << trackTopic << "]" << std::endl;

  // Subscribe to clear command
  std::string clearTopic = "/gz/mesh_tracks/clear_cmd";
  this->node.Subscribe(clearTopic, &MeshTracksGui::OnClearCmd, this);
  gzmsg << "MeshTracksGui: Subscribed to [" << clearTopic << "]" << std::endl;

  gzmsg << "MeshTracksGui: Configuration complete." << std::endl;
  gzmsg << "MeshTracksGui: Texture size: " << this->textureSize
        << ", Track width: " << this->trackWidth
        << ", Track depth: " << this->trackDepth << std::endl;
  gzmsg << "MeshTracksGui: Mesh visual name pattern: " << this->meshVisualName
        << std::endl;

  // Install GUI event filter so OnRender runs every render frame.
  auto mainWin = gz::gui::App()->findChild<gz::gui::MainWindow *>();
  if (mainWin)
    mainWin->installEventFilter(this);
}

void MeshTracksGui::Update(const UpdateInfo &/*_info*/,
                            EntityComponentManager &/*_ecm*/)
{
  // Main update logic is handled in OnRender
}

bool MeshTracksGui::eventFilter(QObject *_obj, QEvent *_event)
{
  if (_event->type() == gz::gui::events::Render::kType)
    this->OnRender();

  return QObject::eventFilter(_obj, _event);
}

void MeshTracksGui::OnRender()
{
  // Get the scene
  if (this->scene == nullptr)
  {
    this->scene = gz::rendering::sceneFromFirstRenderEngine();
    if (this->scene == nullptr)
    {
      return;
    }
  }

  // Initialize CPU-side texture buffer if needed
  if (!this->textureInitialized)
  {
    if (!InitTexture())
    {
      return;
    }
  }

  // Initialize OGRE 2 GPU texture if not done yet
  if (!this->ogre2TextureInitialized)
  {
    if (!InitOgre2Texture())
    {
      return;
    }
  }

  // Try to bind texture to mesh material if not done yet
  if (!this->textureBoundToMaterial && this->ogre2TextureInitialized)
  {
    BindTextureToMeshMaterial();
  }

  // Handle clear request
  if (this->clearRequested)
  {
    ClearTracks();
    this->clearRequested = false;
    this->textureNeedsUpdate = true;
  }

  // Process pending track points
  {
    std::lock_guard<std::mutex> lock(this->trackPointsMutex);
    for (const auto &uv : this->pendingTrackPoints)
    {
      Draw(uv);
      this->totalTrackPoints++;
    }
    if (!this->pendingTrackPoints.empty())
    {
      this->textureNeedsUpdate = true;
    }
    this->pendingTrackPoints.clear();
  }

  // Upload texture to GPU if there are changes
  if (this->textureNeedsUpdate && this->ogre2TextureInitialized)
  {
    UploadTextureToGpu();
    this->textureNeedsUpdate = false;
  }

  // Save debug image periodically if enabled
  this->frameCounter++;
  if (this->saveDebugImages &&
      this->frameCounter >= this->debugImageInterval &&
      this->totalTrackPoints > 0)
  {
    SaveDebugImage();
    this->frameCounter = 0;
  }
}

bool MeshTracksGui::InitTexture()
{
  if (this->textureInitialized)
  {
    return true;
  }

  if (this->scene == nullptr)
  {
    return false;
  }

  // Initialize CPU-side pixel buffer (grayscale, 8-bit)
  size_t bufferSize = this->textureSize * this->textureSize;
  this->pixelBuffer.resize(bufferSize);

  // Initialize to white (no tracks)
  std::memset(this->pixelBuffer.data(), 255, bufferSize);

  gzmsg << "MeshTracksGui: Initialized CPU track texture buffer ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  this->textureInitialized = true;
  return true;
}

bool MeshTracksGui::InitOgre2Texture()
{
  if (this->ogre2TextureInitialized)
  {
    return true;
  }

  if (this->scene == nullptr)
  {
    return false;
  }

  // Downcast to Ogre2Scene to access OGRE 2 internals
  auto ogre2Scene = std::dynamic_pointer_cast<gz::rendering::Ogre2Scene>(
      this->scene);
  if (!ogre2Scene)
  {
    gzerr << "MeshTracksGui: Scene is not an Ogre2Scene, cannot create GPU texture"
          << std::endl;
    return false;
  }

  Ogre::SceneManager *sceneManager = ogre2Scene->OgreSceneManager();
  if (!sceneManager)
  {
    gzerr << "MeshTracksGui: Ogre2 scene manager unavailable" << std::endl;
    return false;
  }

  Ogre::RenderSystem *renderSystem = sceneManager->getDestinationRenderSystem();
  if (!renderSystem)
  {
    gzerr << "MeshTracksGui: Ogre render system unavailable" << std::endl;
    return false;
  }

  this->ogreTextureManager = renderSystem->getTextureGpuManager();
  if (!this->ogreTextureManager)
  {
    gzerr << "MeshTracksGui: OGRE TextureGpuManager not available" << std::endl;
    return false;
  }

  // Create a dynamic GPU texture for wheel tracks
  // Using RGBA texture so multiply blending does not zero color channels
  static std::atomic<uint64_t> textureCounter{0};
  std::string textureName = "MeshWheelTracksTexture_" +
      std::to_string(textureCounter.fetch_add(1, std::memory_order_relaxed));

  this->ogreTexture = this->ogreTextureManager->createTexture(
      textureName,
      Ogre::GpuPageOutStrategy::Discard,
      Ogre::TextureFlags::ManualTexture,
      Ogre::TextureTypes::Type2D);

  if (!this->ogreTexture)
  {
    gzerr << "MeshTracksGui: Failed to create OGRE GPU texture" << std::endl;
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

  gzmsg << "MeshTracksGui: Created OGRE 2 GPU texture ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  // Create a staging texture for efficient CPU-to-GPU uploads
  this->ogreStagingTexture = this->ogreTextureManager->getStagingTexture(
      this->textureSize, this->textureSize, 1, 1,
      Ogre::PFG_RGBA8_UNORM);

  if (!this->ogreStagingTexture)
  {
    gzerr << "MeshTracksGui: Failed to create OGRE staging texture" << std::endl;
    return false;
  }

  gzmsg << "MeshTracksGui: Created OGRE 2 staging texture for CPU-to-GPU uploads"
        << std::endl;

  this->ogre2TextureInitialized = true;

  // Perform initial upload of the white texture
  UploadTextureToGpu();

  return true;
}

void MeshTracksGui::UploadTextureToGpu()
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

bool MeshTracksGui::BindTextureToMeshMaterial()
{
  if (!this->scene || !this->ogre2TextureInitialized || !this->ogreTexture)
    return false;

  if (!this->LocateTerrainVisual())
    return false;

  auto target = this->terrainVisual;
  const unsigned int geometryCount = target->GeometryCount();
  for (unsigned int geomIdx = 0; geomIdx < geometryCount; ++geomIdx)
  {
    auto geometry = target->GeometryByIndex(geomIdx);
    auto meshGeometry = std::dynamic_pointer_cast<gz::rendering::Mesh>(geometry);
    if (!meshGeometry)
      continue;

    auto ogre2Mesh =
        std::dynamic_pointer_cast<gz::rendering::Ogre2Mesh>(meshGeometry);
    if (!ogre2Mesh)
      continue;

    auto item = dynamic_cast<Ogre::Item *>(ogre2Mesh->OgreObject());
    if (!item)
      continue;

    for (size_t subIdx = 0; subIdx < item->getNumSubItems(); ++subIdx)
    {
      Ogre::SubItem *subItem = item->getSubItem(subIdx);
      if (!subItem)
        continue;

      auto pbsDatablock =
          dynamic_cast<Ogre::HlmsPbsDatablock *>(subItem->getDatablock());
      if (!pbsDatablock)
        continue;

      std::string debugName = target->Name() + "::submesh[" +
          std::to_string(subIdx) + "]";
      if (this->ConfigureDatablock(pbsDatablock, debugName))
        return true;
    }
  }

  if (!this->textureBoundToMaterial)
  {
    gzwarn << "MeshTracksGui: Terrain visual [" << target->Name()
           << "] has no PBS datablock to bind wheel tracks texture." << std::endl;
  }
  return this->textureBoundToMaterial;
}

bool MeshTracksGui::ConfigureDatablock(Ogre::HlmsPbsDatablock *_pbs,
                                       const std::string &_debugName)
{
  if (!_pbs || !this->ogreTexture)
    return false;

  // Log the datablock name for debugging
  gzmsg << "MeshTracksGui: Configuring datablock [" << _pbs->getName().getFriendlyText()
        << "] for " << _debugName << std::endl;

  // Set the detail map texture - this should trigger shader variant recompilation
  // if the datablock was created without detail maps
  _pbs->setTexture(Ogre::PBSM_DETAIL0, this->ogreTexture);
  
  // Configure detail map blending - MULTIPLY mode darkens the base texture
  _pbs->setDetailMapBlendMode(0, Ogre::PBSM_BLEND_MULTIPLY);
  
  // Set detail map weight - 1.0 for full effect, tracks will darken the terrain
  // where wheels have passed
  _pbs->setDetailMapWeight(0, 1.0f);
  
  // Use UV set 0 (same as the base texture)
  _pbs->setTextureUvSource(Ogre::PBSM_DETAIL0, 0u);
  
  // No offset, scale 1:1 with the terrain UVs
  _pbs->setDetailMapOffsetScale(0, Ogre::Vector4(0.0f, 0.0f, 1.0f, 1.0f));

  // Note: setTexture() and other public setters internally mark the datablock
  // as dirty and should trigger shader variant updates when needed

  gzmsg << "MeshTracksGui: ========================================" << std::endl;
  gzmsg << "MeshTracksGui: TEXTURE BOUND TO DATABLOCK" << std::endl;
  gzmsg << "MeshTracksGui: Target: " << _debugName << std::endl;
  gzmsg << "MeshTracksGui: Datablock: " << _pbs->getName().getFriendlyText() << std::endl;
  gzmsg << "MeshTracksGui: Detail map slot: PBSM_DETAIL0" << std::endl;
  gzmsg << "MeshTracksGui: Blend mode: MULTIPLY" << std::endl;
  gzmsg << "MeshTracksGui: Weight: 1.0" << std::endl;
  gzmsg << "MeshTracksGui: ========================================" << std::endl;

  this->textureBoundToMaterial = true;
  return true;
}

bool MeshTracksGui::LocateTerrainVisual()
{
  if (this->terrainVisual || !this->scene)
    return this->terrainVisual != nullptr;

  if (this->meshVisualName.empty())
    return false;

  // Try direct name lookup first
  this->terrainVisual = this->scene->VisualByName(this->meshVisualName);
  if (this->terrainVisual)
  {
    gzmsg << "MeshTracksGui: Located terrain visual [" << this->meshVisualName
          << "]" << std::endl;
    return true;
  }

  // Try searching by partial name match if direct lookup fails
  unsigned int visualCount = this->scene->VisualCount();
  gzmsg << "MeshTracksGui: Searching " << visualCount << " visuals for ["
        << this->meshVisualName << "]" << std::endl;

  for (unsigned int i = 0; i < visualCount; ++i)
  {
    auto visual = this->scene->VisualByIndex(i);
    if (visual)
    {
      std::string visualName = visual->Name();
      gzmsg << "  - Visual " << i << ": " << visualName << std::endl;

      // Check for exact match
      if (visualName == this->meshVisualName)
      {
        this->terrainVisual = visual;
        gzmsg << "MeshTracksGui: Located terrain visual [" << this->meshVisualName
              << "]" << std::endl;
        return true;
      }

      // Check for partial match (in case it's a scoped name)
      if (visualName.find(this->meshVisualName) != std::string::npos)
      {
        this->terrainVisual = visual;
        gzmsg << "MeshTracksGui: Located terrain visual [" << visualName
              << "] (partial match for [" << this->meshVisualName << "])"
              << std::endl;
        return true;
      }
    }
  }

  if (!this->terrainLookupWarned)
  {
    gzwarn << "MeshTracksGui: Unable to find terrain visual named ["
           << this->meshVisualName << "]" << std::endl;
    this->terrainLookupWarned = true;
  }
  return false;
}

void MeshTracksGui::Draw(const gz::math::Vector2d &_uv)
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
      size_t idx = static_cast<size_t>(py * this->textureSize + px);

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

void MeshTracksGui::ClearTracks()
{
  if (!this->textureInitialized)
  {
    return;
  }

  // Reset to white (no tracks)
  std::memset(this->pixelBuffer.data(), 255, this->pixelBuffer.size());
  this->totalTrackPoints = 0;
  gzmsg << "MeshTracksGui: Cleared all tracks" << std::endl;
}

void MeshTracksGui::ClearTracksSlot()
{
  this->clearRequested = true;
}

bool MeshTracksGui::SaveTextureToFile(const std::string &_filename)
{
  if (!this->textureInitialized || this->pixelBuffer.empty())
  {
    gzerr << "MeshTracksGui: Cannot save texture - not initialized" << std::endl;
    return false;
  }

  try
  {
    // Use gz::common::Image to save the texture as PNG
    gz::common::Image image;
    image.SetFromData(
        this->pixelBuffer.data(),
        this->textureSize,
        this->textureSize,
        gz::common::Image::L_INT8);

    image.SavePNG(_filename);
    gzmsg << "MeshTracksGui: Saved debug image to [" << _filename << "]"
          << " (total track points: " << this->totalTrackPoints << ")"
          << std::endl;
    return true;
  }
  catch (const std::exception &e)
  {
    gzerr << "MeshTracksGui: Exception saving debug image: " << e.what()
          << std::endl;
    return false;
  }
}

void MeshTracksGui::SaveDebugImage()
{
  if (!this->saveDebugImages || !this->textureInitialized)
  {
    return;
  }

  std::string filename = this->debugImagePath + "/mesh_tracks_current.png";
  SaveTextureToFile(filename);
}

void MeshTracksGui::OnTrackPoint(const gz::msgs::Vector2d &_msg)
{
  std::lock_guard<std::mutex> lock(this->trackPointsMutex);
  this->pendingTrackPoints.push_back(gz::math::Vector2d(_msg.x(), _msg.y()));
}


void MeshTracksGui::OnClearCmd(const gz::msgs::Empty &/*_msg*/)
{
  this->clearRequested = true;
}

}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::MeshTracksGui,
              gz::sim::GuiSystem,
              gz::gui::Plugin)
