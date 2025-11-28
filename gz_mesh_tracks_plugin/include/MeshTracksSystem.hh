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

#ifndef GZ_SIM_SYSTEMS_MESH_TRACKS_SYSTEM_HH_
#define GZ_SIM_SYSTEMS_MESH_TRACKS_SYSTEM_HH_

#include <memory>
#include <string>
#include <vector>

#include <gz/sim/System.hh>
#include <gz/sim/Entity.hh>
#include <gz/transport/Node.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/AxisAlignedBox.hh>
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
/// publishes track UV coordinates for the GUI plugin to render on mesh terrain.
///
/// This plugin works in conjunction with MeshTracksGui to visualize wheel
/// tracks as texture overlays on mesh-based terrain (STL/DAE files).
///
/// Unlike the heightmap-based LinkTracksSystem, this plugin:
/// - Works with arbitrary mesh terrain geometry
/// - Uses bounding box-based UV mapping for mesh surfaces
/// - Supports configurable mesh bounds for accurate UV projection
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
/// - `<mesh_bounds_min>` (Vector3d, optional): Minimum corner of mesh bounding
///   box in world coordinates. Default: "-25 -25 0"
///
/// - `<mesh_bounds_max>` (Vector3d, optional): Maximum corner of mesh bounding
///   box in world coordinates. Default: "25 25 10"
///
/// - `<mesh_position>` (Vector3d, optional): Position offset of mesh center.
///   Default: "0 0 0"
///
/// ## Example Usage
///
/// ```xml
/// <plugin filename="libMeshTracksSystem.so"
///         name="gz::sim::systems::MeshTracksSystem">
///   <link_name_0>front_left_wheel_link</link_name_0>
///   <link_name_1>front_right_wheel_link</link_name_1>
///   <min_dist_thresh>0.03</min_dist_thresh>
///   <mesh_bounds_min>-25 -25 0</mesh_bounds_min>
///   <mesh_bounds_max>25 25 10</mesh_bounds_max>
/// </plugin>
/// ```
class MeshTracksSystem
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
public:
  /// \brief Constructor
  MeshTracksSystem();

  /// \brief Destructor
  ~MeshTracksSystem() override;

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

  /// \brief Transform world position to UV coordinates on mesh surface
  /// \param[in] _worldPos World position (x, y, z)
  /// \param[out] _uv UV coordinates (0-1 range)
  /// \return True if position is within mesh bounds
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

  /// \brief Mesh bounding box minimum corner
  gz::math::Vector3d meshBoundsMin{-25.0, -25.0, 0.0};

  /// \brief Mesh bounding box maximum corner
  gz::math::Vector3d meshBoundsMax{25.0, 25.0, 10.0};

  /// \brief Mesh position offset
  gz::math::Vector3d meshPosition{0.0, 0.0, 0.0};

  /// \brief Whether the plugin has been initialized
  bool initialized{false};

  /// \brief Per-wheel publish counts for diagnostic logging
  /// Adapted from NASA's LinkTracksPlugin pattern of per-link tracking
  std::vector<unsigned int> publishCounts;
};

}  // namespace systems
}  // namespace sim
}  // namespace gz

#endif  // GZ_SIM_SYSTEMS_MESH_TRACKS_SYSTEM_HH_
