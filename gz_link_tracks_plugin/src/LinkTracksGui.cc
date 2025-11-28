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

#include "LinkTracksGui.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/plugin/Register.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Heightmap.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/RenderEngine.hh>

// OGRE 2 specific headers for GPU texture management
#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif
#include <OgreRoot.h>
#include <OgreSceneManager.h>
#include <OgreTextureGpuManager.h>
#include <OgreTextureGpu.h>
#include <OgreStagingTexture.h>
#include <OgrePixelFormatGpu.h>
#include <OgreTextureBox.h>
#include <OgreHlmsManager.h>
#include <OgreHlmsPbs.h>
#include <OgreHlmsPbsDatablock.h>
#ifdef HAVE_OGRE_TERRA
#include <OgreHlmsTerra.h>
#include <OgreHlmsTerraDatablock.h>
#endif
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

LinkTracksGui::LinkTracksGui()
{
}

LinkTracksGui::~LinkTracksGui()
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
  gzmsg << "LinkTracksGui: Cleaned up OGRE 2 resources" << std::endl;
}

void LinkTracksGui::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
  if (this->title.empty())
    this->title = "Link Tracks Visualization";

  // Parse configuration
  if (_pluginElem)
  {
    if (auto elem = _pluginElem->FirstChildElement("texture_name"))
    {
      this->textureName = elem->GetText();
    }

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
  }

  // Subscribe to track point messages from server plugin
  std::string trackTopic = "/gz/link_tracks/track_point";
  this->node.Subscribe(trackTopic, &LinkTracksGui::OnTrackPoint, this);
  gzmsg << "LinkTracksGui: Subscribed to [" << trackTopic << "]" << std::endl;

  // Subscribe to clear command
  std::string clearTopic = "/gz/link_tracks/clear_cmd";
  this->node.Subscribe(clearTopic, &LinkTracksGui::OnClearCmd, this);
  gzmsg << "LinkTracksGui: Subscribed to [" << clearTopic << "]" << std::endl;

  gzmsg << "LinkTracksGui: Configuration complete." << std::endl;
  gzmsg << "LinkTracksGui: Texture size: " << this->textureSize
        << ", Track width: " << this->trackWidth
        << ", Track depth: " << this->trackDepth << std::endl;

  // Install event filter for render events
  gz::gui::App()->findChild<gz::gui::MainWindow *>()->installEventFilter(this);
}

void LinkTracksGui::Update(const UpdateInfo &/*_info*/,
                            EntityComponentManager &/*_ecm*/)
{
  // Main update logic is handled in OnRender
}

bool LinkTracksGui::eventFilter(QObject *_obj, QEvent *_event)
{
  if (_event->type() == gz::gui::events::Render::kType)
  {
    this->OnRender();
  }
  return QObject::eventFilter(_obj, _event);
}

void LinkTracksGui::OnRender()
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

  // Try to bind texture to heightmap material if not done yet
  if (!this->textureBoundToMaterial && this->ogre2TextureInitialized)
  {
    BindTextureToHeightmapMaterial();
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
}

bool LinkTracksGui::InitTexture()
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

  gzmsg << "LinkTracksGui: Initialized CPU track texture buffer ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  this->textureInitialized = true;
  return true;
}

bool LinkTracksGui::InitOgre2Texture()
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
    gzerr << "LinkTracksGui: Scene is not an Ogre2Scene, cannot create GPU texture"
          << std::endl;
    return false;
  }

  // Get OGRE 2 Root and TextureGpuManager
  Ogre::Root *ogreRoot = Ogre::Root::getSingletonPtr();
  if (!ogreRoot)
  {
    gzerr << "LinkTracksGui: OGRE Root not available" << std::endl;
    return false;
  }

  this->ogreTextureManager = ogreRoot->getRenderSystem()->getTextureGpuManager();
  if (!this->ogreTextureManager)
  {
    gzerr << "LinkTracksGui: OGRE TextureGpuManager not available" << std::endl;
    return false;
  }

  // Create a dynamic GPU texture for wheel tracks
  // Using PFG_R8_UNORM for single-channel grayscale texture
  this->ogreTexture = this->ogreTextureManager->createTexture(
      "WheelTracksTexture",
      Ogre::GpuPageOutStrategy::Discard,
      Ogre::TextureFlags::ManualTexture,
      Ogre::TextureTypes::Type2D);

  if (!this->ogreTexture)
  {
    gzerr << "LinkTracksGui: Failed to create OGRE GPU texture" << std::endl;
    return false;
  }

  // Set texture resolution and format
  this->ogreTexture->setResolution(this->textureSize, this->textureSize);
  this->ogreTexture->setPixelFormat(Ogre::PFG_R8_UNORM);
  this->ogreTexture->setNumMipmaps(1);

  // Schedule transition to resident (GPU memory)
  this->ogreTexture->scheduleTransitionTo(Ogre::GpuResidency::Resident);

  // Wait for the texture to be ready
  this->ogreTexture->waitForData();

  gzmsg << "LinkTracksGui: Created OGRE 2 GPU texture ("
        << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  // Create a staging texture for efficient CPU-to-GPU uploads
  this->ogreStagingTexture = this->ogreTextureManager->getStagingTexture(
      this->textureSize, this->textureSize, 1, 1,
      Ogre::PFG_R8_UNORM);

  if (!this->ogreStagingTexture)
  {
    gzerr << "LinkTracksGui: Failed to create OGRE staging texture" << std::endl;
    return false;
  }

  gzmsg << "LinkTracksGui: Created OGRE 2 staging texture for CPU-to-GPU uploads"
        << std::endl;

  this->ogre2TextureInitialized = true;

  // Perform initial upload of the white texture
  UploadTextureToGpu();

  return true;
}

void LinkTracksGui::UploadTextureToGpu()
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
      this->textureSize, this->textureSize, 1, 1, Ogre::PFG_R8_UNORM);

  // Copy CPU pixel buffer to staging texture
  // The staging texture uses row pitch which may differ from texture width
  const uint8_t *srcData = this->pixelBuffer.data();
  uint8_t *dstData = static_cast<uint8_t*>(texBox.data);

  for (unsigned int y = 0; y < this->textureSize; ++y)
  {
    std::memcpy(
        dstData + y * texBox.bytesPerRow,
        srcData + y * this->textureSize,
        this->textureSize);
  }

  // Finish mapping and upload to GPU
  this->ogreStagingTexture->stopMapRegion();

  // Upload from staging texture to GPU texture
  this->ogreStagingTexture->upload(texBox, this->ogreTexture, 0, nullptr, nullptr, false);

  // Notify that the texture data has changed
  this->ogreTexture->notifyDataIsReady();
}

bool LinkTracksGui::BindTextureToHeightmapMaterial()
{
  if (!this->ogre2TextureInitialized || !this->ogreTexture)
  {
    return false;
  }

  // Get OGRE 2 Root
  Ogre::Root *ogreRoot = Ogre::Root::getSingletonPtr();
  if (!ogreRoot)
  {
    return false;
  }

  // Get the HLMS manager to access materials
  Ogre::HlmsManager *hlmsManager = ogreRoot->getHlmsManager();
  if (!hlmsManager)
  {
    gzerr << "LinkTracksGui: HLMS Manager not available" << std::endl;
    return false;
  }

#ifdef HAVE_OGRE_TERRA
  // Try to find Terra HLMS (used for heightmap terrain)
  Ogre::HlmsTerra *hlmsTerra = dynamic_cast<Ogre::HlmsTerra*>(
      hlmsManager->getHlms(Ogre::HLMS_USER0));

  if (hlmsTerra)
  {
    // Search for terrain datablocks
    const Ogre::Hlms::HlmsDatablockMap &datablocks = hlmsTerra->getDatablockMap();
    for (auto &pair : datablocks)
    {
      Ogre::HlmsTerraDatablock *terraDatablock =
          static_cast<Ogre::HlmsTerraDatablock*>(pair.second.datablock);

      if (terraDatablock)
      {
        // Bind our wheel tracks texture to the detail map slot
        // Using TERRA_DETAIL0 as the overlay texture slot
        terraDatablock->setTexture(Ogre::TERRA_DETAIL0, this->ogreTexture);

        gzmsg << "LinkTracksGui: Bound wheel tracks texture to Terra datablock ["
              << terraDatablock->getName().getFriendlyText() << "]" << std::endl;

        this->textureBoundToMaterial = true;
        return true;
      }
    }
  }
#else
  static bool terraWarningPrinted = false;
  if (!terraWarningPrinted)
  {
    gzwarn << "LinkTracksGui: OGRE HlmsTerra headers not available; "
           << "skipping Terra binding" << std::endl;
    terraWarningPrinted = true;
  }
#endif

  // If Terra HLMS not found, try PBS HLMS (standard PBR materials)
  Ogre::HlmsPbs *hlmsPbs = dynamic_cast<Ogre::HlmsPbs*>(
      hlmsManager->getHlms(Ogre::HLMS_PBS));

  if (hlmsPbs)
  {
    // Search through all PBS datablocks for heightmap-related materials
    const Ogre::Hlms::HlmsDatablockMap &datablocks = hlmsPbs->getDatablockMap();
    for (auto &pair : datablocks)
    {
      Ogre::HlmsPbsDatablock *pbsDatablock =
          static_cast<Ogre::HlmsPbsDatablock*>(pair.second.datablock);

      if (pbsDatablock)
      {
        std::string datablockName = pbsDatablock->getName().getFriendlyText();

        // Look for terrain/sand/heightmap related materials
        if (datablockName.find("sand") != std::string::npos ||
            datablockName.find("terrain") != std::string::npos ||
            datablockName.find("heightmap") != std::string::npos ||
            datablockName.find("ground") != std::string::npos)
        {
          // Bind our wheel tracks texture to the detail map slot
          // Using PBSM_DETAIL0 as the overlay texture slot for blending
          pbsDatablock->setTexture(Ogre::PBSM_DETAIL0, this->ogreTexture);

          // Set detail map blend mode to multiply for darkening effect
          pbsDatablock->setDetailMapBlendMode(0, Ogre::PBSM_BLEND_MULTIPLY);

          // Set detail map weight to control track visibility
          pbsDatablock->setDetailMapWeight(0, 1.0f);

          gzmsg << "LinkTracksGui: Bound wheel tracks texture to PBS datablock ["
                << datablockName << "]" << std::endl;

          this->textureBoundToMaterial = true;
          return true;
        }
      }
    }
  }

  // Alternative approach: Search scene for heightmap visuals and modify their materials
  if (this->scene)
  {
    for (unsigned int i = 0; i < this->scene->VisualCount(); ++i)
    {
      auto visual = this->scene->VisualByIndex(i);
      if (!visual)
        continue;

      std::string visualName = visual->Name();

      // Check if this is a terrain/heightmap visual
      if (visualName.find("terrain") != std::string::npos ||
          visualName.find("sand") != std::string::npos ||
          visualName.find("heightmap") != std::string::npos)
      {
        // Get the material from the visual
        auto material = visual->Material();
        if (material)
        {
          gzmsg << "LinkTracksGui: Found terrain visual [" << visualName
                << "] with material" << std::endl;

          // For gz-rendering materials, we need to access the underlying OGRE material
          // This is a fallback approach if HLMS datablocks aren't found
        }
      }

      // Also check for heightmap geometry
      for (unsigned int g = 0; g < visual->GeometryCount(); ++g)
      {
        auto geom = visual->GeometryByIndex(g);
        auto heightmap = std::dynamic_pointer_cast<gz::rendering::Heightmap>(geom);
        if (heightmap)
        {
          gzmsg << "LinkTracksGui: Found heightmap geometry in visual ["
                << visualName << "]" << std::endl;
        }
      }
    }
  }

  // If we haven't bound to any material yet, log a warning
  gzwarn << "LinkTracksGui: Could not find heightmap material to bind texture. "
         << "Texture is created but not yet bound to terrain." << std::endl;

  return false;
}

void LinkTracksGui::Draw(const gz::math::Vector2d &_uv)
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

  // Paint a spherical indentation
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

void LinkTracksGui::ClearTracks()
{
  if (!this->textureInitialized)
  {
    return;
  }

  // Reset to white (no tracks)
  std::memset(this->pixelBuffer.data(), 255, this->pixelBuffer.size());
  gzmsg << "LinkTracksGui: Cleared all tracks" << std::endl;
}

void LinkTracksGui::OnTrackPoint(const gz::msgs::Vector2d &_msg)
{
  std::lock_guard<std::mutex> lock(this->trackPointsMutex);
  this->pendingTrackPoints.push_back(gz::math::Vector2d(_msg.x(), _msg.y()));
}

void LinkTracksGui::OnClearCmd(const gz::msgs::Empty &/*_msg*/)
{
  this->clearRequested = true;
}

}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::LinkTracksGui,
              gz::sim::GuiSystem,
              gz::gui::Plugin)
