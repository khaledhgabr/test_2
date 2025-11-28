// Copyright (C) 2024
// Track Overlay Visual System Plugin
// Renders wheel tracks as a shader-based overlay on terrain
// Inspired by asv_wave_sim's approach but implemented independently

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/common/Profiler.hh>

#include <gz/plugin/Register.hh>

#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/ShaderParams.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Geometry.hh>
#include <gz/rendering/Mesh.hh>

#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/sim/Util.hh>

#include <gz/transport/Node.hh>

#include <gz/msgs/vector2d.pb.h>
#include <gz/msgs/empty.pb.h>

#include <sdf/Element.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{

class TrackOverlayVisualPrivate
{
public:
  ~TrackOverlayVisualPrivate();

  void OnUpdate();

  void OnTrackPoint(const gz::msgs::Vector2d &_msg);
  void OnClearCmd(const gz::msgs::Empty &_msg);

  void CreateOverlayVisual();
  void CreateShaderMaterial();
  void InitTextures();
  void UpdateTextures();
  void Draw(const gz::math::Vector2d &_uv);
  void ClearTracks();
  void SaveDebugImage();

  std::string worldName;
  std::string terrainVisualName{"terrain_visual"};

  rendering::VisualPtr terrainVisual;
  rendering::VisualPtr overlayVisual;
  rendering::MaterialPtr overlayMaterial;
  rendering::ScenePtr scene;

  Entity entity{kNullEntity};

  gz::math::Vector3d meshBoundsMin{-50, -50, 0};
  gz::math::Vector3d meshBoundsMax{50, 50, 0};
  gz::math::Vector3d meshPosition{0, 0, 0};

  std::string vertexShaderUri;
  std::string fragmentShaderUri;
  std::string baseTextureUri;
  std::string modelPath;

  unsigned int textureSize{1024};
  double trackWidth{4.5};
  double trackDepth{1.0};
  double trackExponent{2.0};
  float trackStrength{0.6f};
  double overlayHeight{0.01};

  std::vector<uint8_t> pixelBuffer;
  bool textureInitialized{false};
  bool textureDirty{false};

  std::mutex mutex;
  std::vector<gz::math::Vector2d> pendingTrackPoints;
  unsigned int totalTrackPoints{0};

  transport::Node node;
  gz::common::ConnectionPtr connection{nullptr};

  bool saveDebugImages{false};
  std::string debugImagePath{"/tmp/mesh_tracks"};
  unsigned int debugImageInterval{30};
  unsigned int frameCount{0};

  bool overlayCreated{false};
  bool initialized{false};
};

TrackOverlayVisualPrivate::~TrackOverlayVisualPrivate()
{
  if (this->overlayVisual)
  {
    this->overlayVisual->Destroy();
    this->overlayVisual.reset();
  }
}

class TrackOverlayVisual : public System,
                           public ISystemConfigure,
                           public ISystemPreUpdate
{
public:
  TrackOverlayVisual();
  ~TrackOverlayVisual() override;

  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &_eventMgr) override;

  void PreUpdate(const UpdateInfo &_info,
                 EntityComponentManager &_ecm) override;

private:
  std::unique_ptr<TrackOverlayVisualPrivate> dataPtr;
};

TrackOverlayVisual::TrackOverlayVisual()
    : System(), dataPtr(std::make_unique<TrackOverlayVisualPrivate>())
{
  gzmsg << "TrackOverlayVisual: constructing" << std::endl;
}

TrackOverlayVisual::~TrackOverlayVisual()
{
  gzmsg << "TrackOverlayVisual: destructing" << std::endl;
}

void TrackOverlayVisual::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &_eventMgr)
{
  GZ_PROFILE("TrackOverlayVisual::Configure");

  gzmsg << "TrackOverlayVisual: configuring" << std::endl;

  auto sdf = const_cast<sdf::Element *>(_sdf.get());

  this->dataPtr->entity = _entity;

  if (sdf->HasElement("terrain_visual_name"))
    this->dataPtr->terrainVisualName = sdf->Get<std::string>("terrain_visual_name");

  if (sdf->HasElement("texture_size"))
    this->dataPtr->textureSize = sdf->Get<unsigned int>("texture_size");

  if (sdf->HasElement("track_width"))
    this->dataPtr->trackWidth = sdf->Get<double>("track_width");

  if (sdf->HasElement("track_depth"))
    this->dataPtr->trackDepth = sdf->Get<double>("track_depth");

  if (sdf->HasElement("track_exponent"))
    this->dataPtr->trackExponent = sdf->Get<double>("track_exponent");

  if (sdf->HasElement("track_strength"))
    this->dataPtr->trackStrength = static_cast<float>(sdf->Get<double>("track_strength"));

  if (sdf->HasElement("overlay_height"))
    this->dataPtr->overlayHeight = sdf->Get<double>("overlay_height");

  if (sdf->HasElement("mesh_bounds_min"))
  {
    this->dataPtr->meshBoundsMin = sdf->Get<gz::math::Vector3d>("mesh_bounds_min");
  }

  if (sdf->HasElement("mesh_bounds_max"))
  {
    this->dataPtr->meshBoundsMax = sdf->Get<gz::math::Vector3d>("mesh_bounds_max");
  }

  if (sdf->HasElement("mesh_position"))
  {
    this->dataPtr->meshPosition = sdf->Get<gz::math::Vector3d>("mesh_position");
  }

  if (sdf->HasElement("save_debug_images"))
    this->dataPtr->saveDebugImages = sdf->Get<bool>("save_debug_images");

  if (sdf->HasElement("debug_image_path"))
    this->dataPtr->debugImagePath = sdf->Get<std::string>("debug_image_path");

  if (sdf->HasElement("debug_image_interval"))
    this->dataPtr->debugImageInterval = sdf->Get<unsigned int>("debug_image_interval");

  if (sdf->HasElement("vertex_shader"))
    this->dataPtr->vertexShaderUri = sdf->Get<std::string>("vertex_shader");

  if (sdf->HasElement("fragment_shader"))
    this->dataPtr->fragmentShaderUri = sdf->Get<std::string>("fragment_shader");

  if (sdf->HasElement("base_texture"))
    this->dataPtr->baseTextureUri = sdf->Get<std::string>("base_texture");

  auto modelEntity = topLevelModel(_entity, _ecm);
  if (modelEntity != kNullEntity)
  {
    auto pathComp = _ecm.ComponentData<components::SourceFilePath>(modelEntity);
    if (pathComp.has_value())
      this->dataPtr->modelPath = pathComp.value();
  }

  this->dataPtr->connection =
      _eventMgr.Connect<gz::sim::events::SceneUpdate>(
      std::bind(&TrackOverlayVisualPrivate::OnUpdate, this->dataPtr.get()));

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
      &TrackOverlayVisualPrivate::OnTrackPoint, this->dataPtr.get());
  gzmsg << "TrackOverlayVisual: subscribing to [" << trackTopic << "]" << std::endl;

  std::string clearTopic = "/gz/mesh_tracks/clear_cmd";
  this->dataPtr->node.Subscribe(clearTopic,
      &TrackOverlayVisualPrivate::OnClearCmd, this->dataPtr.get());
  gzmsg << "TrackOverlayVisual: subscribing to [" << clearTopic << "]" << std::endl;

  gzmsg << "TrackOverlayVisual: configuration complete" << std::endl;
  gzmsg << "TrackOverlayVisual:   terrain_visual_name: " << this->dataPtr->terrainVisualName << std::endl;
  gzmsg << "TrackOverlayVisual:   texture_size: " << this->dataPtr->textureSize << std::endl;
  gzmsg << "TrackOverlayVisual:   track_strength: " << this->dataPtr->trackStrength << std::endl;
  gzmsg << "TrackOverlayVisual:   mesh_bounds_min: " << this->dataPtr->meshBoundsMin << std::endl;
  gzmsg << "TrackOverlayVisual:   mesh_bounds_max: " << this->dataPtr->meshBoundsMax << std::endl;
}

void TrackOverlayVisual::PreUpdate(const UpdateInfo &/*_info*/,
                                   EntityComponentManager &/*_ecm*/)
{
  GZ_PROFILE("TrackOverlayVisual::PreUpdate");
}

void TrackOverlayVisualPrivate::OnUpdate()
{
  std::lock_guard<std::mutex> lock(this->mutex);

  if (!this->scene)
  {
    this->scene = rendering::sceneFromFirstRenderEngine();
    if (this->scene)
    {
      gzmsg << "TrackOverlayVisual: retrieved scene from render engine" << std::endl;
    }
  }

  if (!this->scene)
    return;

  if (!this->terrainVisual)
  {
    unsigned int visualCount = this->scene->VisualCount();
    for (unsigned int i = 0; i < visualCount; ++i)
    {
      auto visual = this->scene->VisualByIndex(i);
      if (visual && visual->Name().find(this->terrainVisualName) != std::string::npos)
      {
        this->terrainVisual = visual;
        gzmsg << "TrackOverlayVisual: found terrain visual [" << visual->Name() << "]" << std::endl;
        break;
      }
    }
  }

  if (!this->terrainVisual)
    return;

  if (!this->overlayCreated)
  {
    this->CreateOverlayVisual();
    this->overlayCreated = true;
  }

  if (!this->textureInitialized)
  {
    this->InitTextures();
  }

  if (!this->pendingTrackPoints.empty())
  {
    for (const auto &uv : this->pendingTrackPoints)
    {
      this->Draw(uv);
    }
    this->totalTrackPoints += this->pendingTrackPoints.size();
    this->pendingTrackPoints.clear();
    this->textureDirty = true;
  }

  if (this->textureDirty)
  {
    this->UpdateTextures();
    this->textureDirty = false;
  }

  this->frameCount++;
  if (this->saveDebugImages && this->frameCount % this->debugImageInterval == 0)
  {
    this->SaveDebugImage();
  }
}

void TrackOverlayVisualPrivate::CreateOverlayVisual()
{
  gzmsg << "TrackOverlayVisual: creating overlay visual" << std::endl;

  double minX = this->meshBoundsMin.X() + this->meshPosition.X();
  double maxX = this->meshBoundsMax.X() + this->meshPosition.X();
  double minY = this->meshBoundsMin.Y() + this->meshPosition.Y();
  double maxY = this->meshBoundsMax.Y() + this->meshPosition.Y();
  double z = this->meshPosition.Z() + this->overlayHeight;

  double width = maxX - minX;
  double height = maxY - minY;
  double centerX = (minX + maxX) / 2.0;
  double centerY = (minY + maxY) / 2.0;

  gzmsg << "TrackOverlayVisual: overlay bounds: [" << minX << ", " << minY << "] to [" << maxX << ", " << maxY << "]" << std::endl;
  gzmsg << "TrackOverlayVisual: overlay size: " << width << " x " << height << std::endl;

  this->overlayVisual = this->scene->CreateVisual();
  if (!this->overlayVisual)
  {
    gzerr << "TrackOverlayVisual: failed to create overlay visual" << std::endl;
    return;
  }

  auto plane = this->scene->CreatePlane();
  if (!plane)
  {
    gzerr << "TrackOverlayVisual: failed to create plane geometry" << std::endl;
    return;
  }

  this->overlayVisual->AddGeometry(plane);
  this->overlayVisual->SetLocalPosition(centerX, centerY, z);
  this->overlayVisual->SetLocalScale(width, height, 1.0);

  this->CreateShaderMaterial();

  if (this->overlayMaterial)
  {
    this->overlayVisual->SetMaterial(this->overlayMaterial);
  }

  auto parent = this->terrainVisual->Parent();
  if (parent)
  {
    parent->AddChild(this->overlayVisual);
  }
  else
  {
    this->scene->RootVisual()->AddChild(this->overlayVisual);
  }

  this->overlayVisual->SetVisible(true);

  gzmsg << "TrackOverlayVisual: overlay visual created successfully" << std::endl;
}

void TrackOverlayVisualPrivate::CreateShaderMaterial()
{
  gzmsg << "TrackOverlayVisual: creating shader material" << std::endl;

  this->overlayMaterial = this->scene->CreateMaterial();
  if (!this->overlayMaterial)
  {
    gzerr << "TrackOverlayVisual: failed to create material" << std::endl;
    return;
  }

  this->overlayMaterial->SetAmbient(0.76, 0.70, 0.50);
  this->overlayMaterial->SetDiffuse(0.76, 0.70, 0.50);
  this->overlayMaterial->SetSpecular(0.1, 0.1, 0.1);
  this->overlayMaterial->SetShininess(10);
  this->overlayMaterial->SetTransparency(0.0);

  if (!this->vertexShaderUri.empty() && !this->fragmentShaderUri.empty())
  {
    std::string vsPath = gz::common::findFile(this->vertexShaderUri);
    std::string fsPath = gz::common::findFile(this->fragmentShaderUri);

    if (!vsPath.empty() && !fsPath.empty())
    {
      gzmsg << "TrackOverlayVisual: setting vertex shader: " << vsPath << std::endl;
      gzmsg << "TrackOverlayVisual: setting fragment shader: " << fsPath << std::endl;

      this->overlayMaterial->SetVertexShader(vsPath);
      this->overlayMaterial->SetFragmentShader(fsPath);

      auto params = this->overlayMaterial->FragmentShaderParams();
      if (params)
      {
        (*params)["trackStrength"] = this->trackStrength;
      }

      if (!this->baseTextureUri.empty())
      {
        std::string texPath = gz::common::findFile(this->baseTextureUri);
        if (!texPath.empty())
        {
          gzmsg << "TrackOverlayVisual: setting base texture: " << texPath << std::endl;
          (*params)["baseTexture"].SetTexture(texPath,
              rendering::ShaderParam::ParamType::PARAM_TEXTURE, 0u);
        }
      }
    }
    else
    {
      gzwarn << "TrackOverlayVisual: shader files not found, using default material" << std::endl;
    }
  }
  else
  {
    gzmsg << "TrackOverlayVisual: no custom shaders specified, using default material" << std::endl;
    this->overlayMaterial->SetDiffuse(0.6, 0.55, 0.4);
  }

  gzmsg << "TrackOverlayVisual: shader material created" << std::endl;
}

void TrackOverlayVisualPrivate::InitTextures()
{
  gzmsg << "TrackOverlayVisual: initializing textures (" << this->textureSize << "x" << this->textureSize << ")" << std::endl;

  this->pixelBuffer.resize(this->textureSize * this->textureSize, 255);

  // Create debug directory if it doesn't exist
  if (!this->debugImagePath.empty())
  {
    std::string mkdirCmd = "mkdir -p " + this->debugImagePath;
    int result = system(mkdirCmd.c_str());
    if (result != 0)
    {
      gzwarn << "TrackOverlayVisual: failed to create debug directory: " << this->debugImagePath << std::endl;
    }
  }

  this->textureInitialized = true;
  this->textureDirty = true;

  gzmsg << "TrackOverlayVisual: textures initialized" << std::endl;
}

void TrackOverlayVisualPrivate::UpdateTextures()
{
  if (!this->textureInitialized || !this->overlayMaterial)
    return;

  // Convert grayscale track mask to RGBA for material texture
  // White (255) = no track, darker values = track marks
  std::vector<uint8_t> rgbaBuffer(this->textureSize * this->textureSize * 4);
  
  for (size_t i = 0; i < this->pixelBuffer.size(); ++i)
  {
    uint8_t gray = this->pixelBuffer[i];
    // Apply track strength: interpolate between sand color and darkened sand
    // Sand color: RGB(194, 178, 128) = (0.76, 0.70, 0.50) * 255
    float trackFactor = (255.0f - gray) / 255.0f * this->trackStrength;
    uint8_t r = static_cast<uint8_t>(194 * (1.0f - trackFactor * 0.5f));
    uint8_t g = static_cast<uint8_t>(178 * (1.0f - trackFactor * 0.5f));
    uint8_t b = static_cast<uint8_t>(128 * (1.0f - trackFactor * 0.5f));
    
    rgbaBuffer[i * 4 + 0] = r;
    rgbaBuffer[i * 4 + 1] = g;
    rgbaBuffer[i * 4 + 2] = b;
    rgbaBuffer[i * 4 + 3] = 255;  // Fully opaque
  }

  // Save the RGBA buffer as a temporary texture file and apply to material
  // This is a workaround since gz-rendering doesn't expose direct texture upload
  try
  {
    std::string texturePath = this->debugImagePath + "/track_overlay_texture.png";
    
    gz::common::Image image;
    image.SetFromData(
        rgbaBuffer.data(),
        this->textureSize,
        this->textureSize,
        gz::common::Image::RGBA_INT8);
    image.SavePNG(texturePath);
    
    // Apply the texture to the material
    this->overlayMaterial->SetTexture(texturePath);
    
    gzmsg << "TrackOverlayVisual: updated track texture (" 
          << this->totalTrackPoints << " track points)" << std::endl;
  }
  catch (const std::exception &e)
  {
    gzerr << "TrackOverlayVisual: failed to update texture: " << e.what() << std::endl;
  }
}

void TrackOverlayVisualPrivate::Draw(const gz::math::Vector2d &_uv)
{
  if (!this->textureInitialized)
    return;

  const int halfSize = static_cast<int>((this->trackWidth + 2.0) * 0.5);
  const int boxSize = halfSize * 2;

  const double x_real = _uv.X() * this->textureSize + 0.5;
  const double y_real = _uv.Y() * this->textureSize + 0.5;

  const int x = static_cast<int>(x_real);
  const int y = static_cast<int>(y_real);

  const double x_frac = x_real - static_cast<double>(x);
  const double y_frac = y_real - static_cast<double>(y);

  if (x - halfSize < 0 || x + halfSize >= static_cast<int>(this->textureSize) ||
      y - halfSize < 0 || y + halfSize >= static_cast<int>(this->textureSize))
  {
    return;
  }

  const double PIo2 = M_PI / 2.0;
  const double dentRadius = this->trackWidth * 0.5;

  for (int j = 0; j < boxSize; j++)
  {
    const double texY = static_cast<double>(j - halfSize) + (1.0 - y_frac);
    for (int i = 0; i < boxSize; i++)
    {
      const double texX = static_cast<double>(i - halfSize) + (1.0 - x_frac);
      const double texRadius = std::sqrt(texX * texX + texY * texY);
      const double depth = std::min(
          (PIo2 - std::acos(std::min(texRadius / dentRadius, 1.0))) / PIo2, 1.0);

      int px = x - halfSize + i;
      int py = y - halfSize + j;
      size_t idx = static_cast<size_t>(py * this->textureSize + px);

      if (idx < this->pixelBuffer.size())
      {
        const uint8_t oldColor = this->pixelBuffer[idx];
        const uint8_t newColor = static_cast<uint8_t>(
            (std::pow(depth, this->trackExponent) * this->trackDepth +
             (1.0 - this->trackDepth)) * 255.999);

        this->pixelBuffer[idx] = std::min(oldColor, newColor);
      }
    }
  }
}

void TrackOverlayVisualPrivate::ClearTracks()
{
  if (!this->textureInitialized)
    return;

  std::memset(this->pixelBuffer.data(), 255, this->pixelBuffer.size());
  this->totalTrackPoints = 0;
  this->textureDirty = true;
  gzmsg << "TrackOverlayVisual: cleared all tracks" << std::endl;
}

void TrackOverlayVisualPrivate::SaveDebugImage()
{
  if (!this->textureInitialized || this->pixelBuffer.empty())
    return;

  try
  {
    gz::common::Image image;
    image.SetFromData(
        this->pixelBuffer.data(),
        this->textureSize,
        this->textureSize,
        gz::common::Image::L_INT8);

    std::string filename = this->debugImagePath + "/track_overlay_debug.png";
    image.SavePNG(filename);
    gzmsg << "TrackOverlayVisual: saved debug image to [" << filename << "]"
          << " (total track points: " << this->totalTrackPoints << ")"
          << std::endl;
  }
  catch (const std::exception &e)
  {
    gzerr << "TrackOverlayVisual: exception saving debug image: " << e.what()
          << std::endl;
  }
}

void TrackOverlayVisualPrivate::OnTrackPoint(const gz::msgs::Vector2d &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->pendingTrackPoints.push_back(gz::math::Vector2d(_msg.x(), _msg.y()));
}

void TrackOverlayVisualPrivate::OnClearCmd(const gz::msgs::Empty &/*_msg*/)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->ClearTracks();
}

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::TrackOverlayVisual,
              gz::sim::System,
              gz::sim::systems::TrackOverlayVisual::ISystemConfigure,
              gz::sim::systems::TrackOverlayVisual::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::TrackOverlayVisual,
                   "gz::sim::systems::TrackOverlayVisual")
