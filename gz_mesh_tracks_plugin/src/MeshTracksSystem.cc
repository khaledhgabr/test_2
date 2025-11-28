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

#include "MeshTracksSystem.hh"

#include <algorithm>
#include <iomanip>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/vector2d.pb.h>

namespace gz
{
namespace sim
{
namespace systems
{

MeshTracksSystem::MeshTracksSystem()
{
}

MeshTracksSystem::~MeshTracksSystem()
{
}

void MeshTracksSystem::Configure(const Entity &_entity,
                                  const std::shared_ptr<const sdf::Element> &_sdf,
                                  EntityComponentManager &_ecm,
                                  EventManager &/*_eventMgr*/)
{
  this->modelEntity = _entity;

  Model model(_entity);
  std::string modelName = model.Name(_ecm);

  gzmsg << "MeshTracksSystem: Configuring for model [" << modelName << "]"
        << std::endl;

  // Parse link names from SDF
  char buf[128];
  for (int i = 0; i < 16; i++)
  {
    snprintf(buf, sizeof(buf), "link_name_%d", i);
    if (_sdf->HasElement(buf))
    {
      std::string linkName = _sdf->Get<std::string>(buf);
      this->linkNames.push_back(linkName);
      gzmsg << "MeshTracksSystem: Added link [" << linkName << "]" << std::endl;
    }
    else
    {
      break;
    }
  }

  if (this->linkNames.empty())
  {
    gzerr << "MeshTracksSystem: No link names specified. "
          << "Use <link_name_0>, <link_name_1>, etc." << std::endl;
    return;
  }

  // Initialize tracking arrays
  // Adapted from NASA's LinkTracksPlugin pattern of per-link state tracking
  for (size_t i = 0; i < this->linkNames.size(); i++)
  {
    this->lastPositions.push_back(gz::math::Vector3d::Zero);
    this->linkEnabled.push_back(true);
    this->linkEntities.push_back(kNullEntity);
    this->publishCounts.push_back(0);
  }

  // Parse minimum distance threshold
  if (_sdf->HasElement("min_dist_thresh"))
  {
    this->minDistThresh = _sdf->Get<double>("min_dist_thresh");
    this->minDistThresh = std::max(this->minDistThresh, 0.001);
  }

  // Parse draw enabled
  if (_sdf->HasElement("draw_enabled"))
  {
    this->drawEnabled = _sdf->Get<bool>("draw_enabled");
  }

  // Parse mesh bounds (for UV mapping)
  if (_sdf->HasElement("mesh_bounds_min"))
  {
    this->meshBoundsMin = _sdf->Get<gz::math::Vector3d>("mesh_bounds_min");
  }

  if (_sdf->HasElement("mesh_bounds_max"))
  {
    this->meshBoundsMax = _sdf->Get<gz::math::Vector3d>("mesh_bounds_max");
  }

  // Parse mesh position offset
  if (_sdf->HasElement("mesh_position"))
  {
    this->meshPosition = _sdf->Get<gz::math::Vector3d>("mesh_position");
  }

  // Create publisher for track UV coordinates
  std::string trackTopic = "/gz/mesh_tracks/track_point";
  this->trackPub = this->node.Advertise<gz::msgs::Vector2d>(trackTopic);
  gzmsg << "MeshTracksSystem: Publishing track points to [" << trackTopic << "]"
        << std::endl;

  // Create publisher for clear command
  std::string clearTopic = "/gz/mesh_tracks/clear_cmd";
  this->clearPub = this->node.Advertise<gz::msgs::Empty>(clearTopic);

  // Subscribe to control topics
  std::string drawEnableTopic = "/gz/mesh_tracks/draw_enable";
  this->node.Subscribe(drawEnableTopic, &MeshTracksSystem::OnDrawEnable, this);
  gzmsg << "MeshTracksSystem: Subscribed to [" << drawEnableTopic << "]"
        << std::endl;

  std::string clearTracksTopic = "/gz/mesh_tracks/clear";
  this->node.Subscribe(clearTracksTopic, &MeshTracksSystem::OnClearTracks, this);
  gzmsg << "MeshTracksSystem: Subscribed to [" << clearTracksTopic << "]"
        << std::endl;

  gzmsg << "MeshTracksSystem: ========================================" << std::endl;
  gzmsg << "MeshTracksSystem: Configuration complete" << std::endl;
  gzmsg << "MeshTracksSystem: Tracking " << this->linkNames.size() << " wheels:" << std::endl;
  for (size_t i = 0; i < this->linkNames.size(); i++)
  {
    gzmsg << "MeshTracksSystem:   Wheel " << i << ": [" << this->linkNames[i] << "]" << std::endl;
  }
  gzmsg << "MeshTracksSystem: Mesh bounds: min=" << this->meshBoundsMin
        << ", max=" << this->meshBoundsMax << std::endl;
  gzmsg << "MeshTracksSystem: Mesh position offset: " << this->meshPosition << std::endl;
  gzmsg << "MeshTracksSystem: Min distance threshold: " << this->minDistThresh << std::endl;
  gzmsg << "MeshTracksSystem: ========================================" << std::endl;
}

void MeshTracksSystem::PreUpdate(const UpdateInfo &_info,
                                  EntityComponentManager &_ecm)
{
  if (_info.paused)
    return;

  // Initialize link entities on first update
  if (!this->initialized)
  {
    Model model(this->modelEntity);

    for (size_t i = 0; i < this->linkNames.size(); i++)
    {
      Entity linkEntity = model.LinkByName(_ecm, this->linkNames[i]);

      if (linkEntity == kNullEntity)
      {
        // Search globally for the link if not found in model
        _ecm.Each<components::Link, components::Name, components::ParentEntity>(
          [&](const Entity &_entity,
              const components::Link *,
              const components::Name *_name,
              const components::ParentEntity *) -> bool
          {
            if (_name->Data() == this->linkNames[i])
            {
              linkEntity = _entity;
              return false;
            }
            return true;
          });
      }

      if (linkEntity != kNullEntity)
      {
        this->linkEntities[i] = linkEntity;
        gzmsg << "MeshTracksSystem: Found link [" << this->linkNames[i]
              << "] with entity ID " << linkEntity << std::endl;
      }
      else
      {
        gzwarn << "MeshTracksSystem: Could not find link ["
               << this->linkNames[i] << "]" << std::endl;
      }
    }

    this->initialized = true;
  }

  // Process each link
  if (this->drawEnabled)
  {
    for (size_t i = 0; i < this->linkEntities.size(); i++)
    {
      if (this->linkEntities[i] != kNullEntity && this->linkEnabled[i])
      {
        ProcessLink(this->linkEntities[i], static_cast<unsigned int>(i), _ecm);
      }
    }
  }
}

void MeshTracksSystem::ProcessLink(const Entity &_linkEntity,
                                    unsigned int _linkIndex,
                                    EntityComponentManager &_ecm)
{
  auto poseComp = _ecm.Component<components::Pose>(_linkEntity);
  if (!poseComp)
  {
    return;
  }

  gz::math::Pose3d worldPose = gz::sim::worldPose(_linkEntity, _ecm);

  // Extract x, y position (ignore z for distance calculation)
  gz::math::Vector3d currentPos(worldPose.Pos().X(), worldPose.Pos().Y(), 0.0);

  // Check if link has moved beyond threshold
  gz::math::Vector3d diff = currentPos - this->lastPositions[_linkIndex];
  if (diff.Length() >= this->minDistThresh)
  {
    this->lastPositions[_linkIndex] = currentPos;

    gz::math::Vector2d uv;
    if (WorldToUV(worldPose.Pos(), uv))
    {
      // Publish UV coordinate with wheel index encoded in message
      // We use a Vector3d message to include wheel index as Z component
      // This allows the visual plugin to track which wheel produced each point
      gz::msgs::Vector2d uvMsg;
      uvMsg.set_x(uv.X());
      uvMsg.set_y(uv.Y());
      this->trackPub.Publish(uvMsg);

      // Log every track point for each wheel to help diagnose multi-wheel issues
      // Adapted from NASA's LinkTracksPlugin pattern of per-link processing
      this->publishCounts[_linkIndex]++;
      if (this->publishCounts[_linkIndex] % 20 == 1)
      {
        gzmsg << "MeshTracksSystem: [Wheel " << _linkIndex << ": "
              << this->linkNames[_linkIndex] << "] "
              << "WorldPos(" << std::fixed << std::setprecision(3)
              << worldPose.Pos().X() << ", " << worldPose.Pos().Y() << ") -> "
              << "UV(" << std::setprecision(4) << uv.X() << ", " << uv.Y() << ") "
              << "[count: " << this->publishCounts[_linkIndex] << "]" << std::endl;
      }
    }
    else
    {
      // Log when WorldToUV fails - this helps diagnose bounds issues
      static std::vector<unsigned int> failCounts(16, 0);
      failCounts[_linkIndex]++;
      if (failCounts[_linkIndex] % 100 == 1)
      {
        gzwarn << "MeshTracksSystem: [Wheel " << _linkIndex << ": "
               << this->linkNames[_linkIndex] << "] "
               << "WorldToUV FAILED - position outside mesh bounds! "
               << "WorldPos(" << worldPose.Pos().X() << ", " << worldPose.Pos().Y() << ") "
               << "[fail count: " << failCounts[_linkIndex] << "]" << std::endl;
      }
    }
  }
}

bool MeshTracksSystem::WorldToUV(const gz::math::Vector3d &_worldPos,
                                  gz::math::Vector2d &_uv) const
{
  // Calculate position relative to mesh position offset
  double relX = _worldPos.X() - this->meshPosition.X();
  double relY = _worldPos.Y() - this->meshPosition.Y();

  // Calculate mesh dimensions
  double meshWidth = this->meshBoundsMax.X() - this->meshBoundsMin.X();
  double meshHeight = this->meshBoundsMax.Y() - this->meshBoundsMin.Y();

  // Avoid division by zero
  if (meshWidth <= 0.0 || meshHeight <= 0.0)
  {
    return false;
  }

  // Convert to UV coordinates (0-1 range)
  // Map from mesh bounds to UV space
  double u = (relX - this->meshBoundsMin.X()) / meshWidth;
  double v = (relY - this->meshBoundsMin.Y()) / meshHeight;

  // Check bounds
  if (u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0)
  {
    return false;
  }

  _uv.Set(u, v);
  return true;
}

void MeshTracksSystem::OnDrawEnable(const gz::msgs::Boolean &_msg)
{
  this->drawEnabled = _msg.data();
  gzmsg << "MeshTracksSystem: Draw enabled set to "
        << (this->drawEnabled ? "true" : "false") << std::endl;
}

void MeshTracksSystem::OnClearTracks(const gz::msgs::Empty &/*_msg*/)
{
  gzmsg << "MeshTracksSystem: Clearing all tracks" << std::endl;
  gz::msgs::Empty clearMsg;
  this->clearPub.Publish(clearMsg);
}

}  // namespace systems
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::MeshTracksSystem,
              gz::sim::System,
              gz::sim::systems::MeshTracksSystem::ISystemConfigure,
              gz::sim::systems::MeshTracksSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::MeshTracksSystem,
                    "gz::sim::systems::MeshTracksSystem")
