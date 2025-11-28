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

#ifndef GZ_SIM_SYSTEMS_LINK_TRACKS_SYSTEM_HH_
#define GZ_SIM_SYSTEMS_LINK_TRACKS_SYSTEM_HH_

#include <memory>
#include <string>
#include <vector>

#include <gz/sim/System.hh>
#include <gz/sim/Entity.hh>
#include <gz/transport/Node.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/vector2d.pb.h>

namespace gz
{
namespace sim
{
namespace systems
{

/// \brief Server-side system plugin that tracks wheel link positions and
/// publishes track UV coordinates for the GUI plugin to render.
///
/// This plugin works in conjunction with LinkTracksGui to visualize wheel
/// tracks as texture indentations on heightmap terrain using OGRE 2.
///
/// ## System Parameters
///
/// - `<link_name_N>` (string, required): Name of wheel link N (0-indexed).
///   Multiple links can be specified (link_name_0, link_name_1, etc.)
///
/// - `<min_dist_thresh>` (double, optional): Minimum distance the link must
///   move before adding a new track point. Default: 0.05
///
/// - `<draw_enabled>` (bool, optional): Initial draw state. Default: true
///
/// - `<heightmap_size>` (Vector3d, optional): Size of the heightmap in world
///   coordinates (x, y, z). Default: "129 129 10"
///
/// - `<heightmap_position>` (Vector3d, optional): Position of heightmap center.
///   Default: "0 0 0"
///
/// ## Example Usage
///
/// ```xml
/// <plugin filename="libLinkTracksSystem.so"
///         name="gz::sim::systems::LinkTracksSystem">
///   <link_name_0>front_left_wheel_link</link_name_0>
///   <link_name_1>front_right_wheel_link</link_name_1>
///   <min_dist_thresh>0.03</min_dist_thresh>
///   <heightmap_size>129 129 10</heightmap_size>
/// </plugin>
/// ```
class LinkTracksSystem
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
public:
  /// \brief Constructor
  LinkTracksSystem();

  /// \brief Destructor
  ~LinkTracksSystem() override;

  // Documentation inherited
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &_eventMgr) override;

  // Documentation inherited
  void PreUpdate(const UpdateInfo &_info,
                 EntityComponentManager &_ecm) override;

private:
  /// \brief Process a single link and publish track data if moved
  /// \param[in] _linkEntity The link entity
  /// \param[in] _linkIndex Index of the link in our tracking arrays
  /// \param[in] _ecm Entity component manager
  void ProcessLink(const Entity &_linkEntity,
                   unsigned int _linkIndex,
                   EntityComponentManager &_ecm);

  /// \brief Transform world position to UV coordinates on heightmap
  /// \param[in] _worldPos World position (x, y)
  /// \param[out] _uv UV coordinates (0-1 range)
  /// \return True if position is within heightmap bounds
  bool WorldToUV(const gz::math::Vector3d &_worldPos,
                 gz::math::Vector2d &_uv) const;

  /// \brief Callback for draw enable topic
  /// \param[in] _msg Boolean message
  void OnDrawEnable(const gz::msgs::Boolean &_msg);

  /// \brief Callback for clear tracks topic
  /// \param[in] _msg Empty message
  void OnClearTracks(const gz::msgs::Empty &_msg);

  /// \brief Transport node
  gz::transport::Node node;

  /// \brief Publisher for track UV coordinates
  gz::transport::Node::Publisher trackPub;

  /// \brief Publisher for clear command
  gz::transport::Node::Publisher clearPub;

  /// \brief Model entity this plugin is attached to
  Entity modelEntity{kNullEntity};

  /// \brief Names of links to track
  std::vector<std::string> linkNames;

  /// \brief Entity IDs of tracked links
  std::vector<Entity> linkEntities;

  /// \brief Last known positions of each link (x, y only)
  std::vector<gz::math::Vector3d> lastPositions;

  /// \brief Whether drawing is enabled for each link
  std::vector<bool> linkEnabled;

  /// \brief Global draw enable flag
  bool drawEnabled{true};

  /// \brief Minimum distance threshold for adding new points
  double minDistThresh{0.05};

  /// \brief Heightmap size in world coordinates
  gz::math::Vector3d heightmapSize{129.0, 129.0, 10.0};

  /// \brief Heightmap center position
  gz::math::Vector3d heightmapPosition{0.0, 0.0, 0.0};

  /// \brief Whether the plugin has been initialized
  bool initialized{false};
};

}  // namespace systems
}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_SYSTEMS_LINK_TRACKS_SYSTEM_HH_
