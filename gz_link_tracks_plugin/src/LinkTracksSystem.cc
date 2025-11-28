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

#include "LinkTracksSystem.hh"

#include <algorithm>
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

LinkTracksSystem::LinkTracksSystem()
{
}

LinkTracksSystem::~LinkTracksSystem()
{
}

void LinkTracksSystem::Configure(const Entity &_entity,
                                  const std::shared_ptr<const sdf::Element> &_sdf,
                                  EntityComponentManager &_ecm,
                                  EventManager &/*_eventMgr*/)
{
  this->modelEntity = _entity;

  Model model(_entity);
  std::string modelName = model.Name(_ecm);

  gzmsg << "LinkTracksSystem: Configuring for model [" << modelName << "]"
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
      gzmsg << "LinkTracksSystem: Added link [" << linkName << "]" << std::endl;
    }
    else
    {
      break;
    }
  }

  if (this->linkNames.empty())
  {
    gzerr << "LinkTracksSystem: No link names specified. "
          << "Use <link_name_0>, <link_name_1>, etc." << std::endl;
    return;
  }

  // Initialize tracking arrays
  for (size_t i = 0; i < this->linkNames.size(); i++)
  {
    this->lastPositions.push_back(gz::math::Vector3d::Zero);
    this->linkEnabled.push_back(true);
    this->linkEntities.push_back(kNullEntity);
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

  // Parse heightmap size
  if (_sdf->HasElement("heightmap_size"))
  {
    this->heightmapSize = _sdf->Get<gz::math::Vector3d>("heightmap_size");
  }

  // Parse heightmap position
  if (_sdf->HasElement("heightmap_position"))
  {
    this->heightmapPosition = _sdf->Get<gz::math::Vector3d>("heightmap_position");
  }

  // Create publisher for track UV coordinates
  std::string trackTopic = "/gz/link_tracks/track_point";
  this->trackPub = this->node.Advertise<gz::msgs::Vector2d>(trackTopic);
  gzmsg << "LinkTracksSystem: Publishing track points to [" << trackTopic << "]"
        << std::endl;

  // Create publisher for clear command
  std::string clearTopic = "/gz/link_tracks/clear_cmd";
  this->clearPub = this->node.Advertise<gz::msgs::Empty>(clearTopic);

  // Subscribe to control topics
  std::string drawEnableTopic = "/gz/link_tracks/draw_enable";
  this->node.Subscribe(drawEnableTopic, &LinkTracksSystem::OnDrawEnable, this);
  gzmsg << "LinkTracksSystem: Subscribed to [" << drawEnableTopic << "]"
        << std::endl;

  std::string clearTracksTopic = "/gz/link_tracks/clear";
  this->node.Subscribe(clearTracksTopic, &LinkTracksSystem::OnClearTracks, this);
  gzmsg << "LinkTracksSystem: Subscribed to [" << clearTracksTopic << "]"
        << std::endl;

  gzmsg << "LinkTracksSystem: Configuration complete. "
        << "Tracking " << this->linkNames.size() << " links." << std::endl;
  gzmsg << "LinkTracksSystem: Heightmap size: " << this->heightmapSize
        << ", position: " << this->heightmapPosition << std::endl;
}

void LinkTracksSystem::PreUpdate(const UpdateInfo &_info,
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
        gzmsg << "LinkTracksSystem: Found link [" << this->linkNames[i]
              << "] with entity ID " << linkEntity << std::endl;
      }
      else
      {
        gzwarn << "LinkTracksSystem: Could not find link ["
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

void LinkTracksSystem::ProcessLink(const Entity &_linkEntity,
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

    // Transform to UV coordinates
    gz::math::Vector2d uv;
    if (WorldToUV(worldPose.Pos(), uv))
    {
      // Publish UV coordinate for GUI plugin to draw
      gz::msgs::Vector2d uvMsg;
      uvMsg.set_x(uv.X());
      uvMsg.set_y(uv.Y());
      this->trackPub.Publish(uvMsg);
    }
  }
}

bool LinkTracksSystem::WorldToUV(const gz::math::Vector3d &_worldPos,
                                  gz::math::Vector2d &_uv) const
{
  // Calculate position relative to heightmap center
  double relX = _worldPos.X() - this->heightmapPosition.X();
  double relY = _worldPos.Y() - this->heightmapPosition.Y();

  // Convert to UV coordinates (0-1 range)
  // Heightmap is centered, so we need to offset by half the size
  double u = (relX + this->heightmapSize.X() * 0.5) / this->heightmapSize.X();
  double v = (relY + this->heightmapSize.Y() * 0.5) / this->heightmapSize.Y();

  // Check bounds
  if (u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0)
  {
    return false;
  }

  _uv.Set(u, v);
  return true;
}

void LinkTracksSystem::OnDrawEnable(const gz::msgs::Boolean &_msg)
{
  this->drawEnabled = _msg.data();
  gzmsg << "LinkTracksSystem: Draw enabled set to "
        << (this->drawEnabled ? "true" : "false") << std::endl;
}

void LinkTracksSystem::OnClearTracks(const gz::msgs::Empty &/*_msg*/)
{
  gzmsg << "LinkTracksSystem: Clearing all tracks" << std::endl;
  gz::msgs::Empty clearMsg;
  this->clearPub.Publish(clearMsg);
}

}  // namespace systems
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::LinkTracksSystem,
              gz::sim::System,
              gz::sim::systems::LinkTracksSystem::ISystemConfigure,
              gz::sim::systems::LinkTracksSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::LinkTracksSystem,
                    "gz::sim::systems::LinkTracksSystem")
