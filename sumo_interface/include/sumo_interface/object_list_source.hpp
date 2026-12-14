// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <rclcpp/rclcpp.hpp>
#include <route_planning_msgs/msg/route.hpp>

#include <sumo_interface/utils.hpp>

namespace sumo_interface {

/**
 * @brief 2D pose in sumo_map or in another frame
 */
struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/**
 * @brief 2D point in sumo_map or in another frame
 */
struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

/**
 * @brief Expresses a pose given in sumo_map in a frame with the given pose in sumo_map
 */
Pose2D toFrame(const Pose2D& frame, const Pose2D& pose);

/**
 * @brief Expresses a point given in a frame with the given pose in sumo_map in sumo_map, inverse of toFrame
 */
Point2D fromFrame(const Pose2D& frame, const Point2D& point);

/**
 * @brief Configured pose of an object list source, with its position either in WGS84 or in sumo_map
 */
struct SourcePose {
  bool is_wgs84 = false;   ///< whether the position is given by latitude and longitude instead of x and y
  double latitude = 0.0;   ///< WGS84 latitude in deg
  double longitude = 0.0;  ///< WGS84 longitude in deg
  double x = 0.0;          ///< x in sumo_map in m
  double y = 0.0;          ///< y in sumo_map in m
  double yaw = 0.0;        ///< direction of the x axis of the source frame in deg, counter-clockwise from east (x of sumo_map)
};

/**
 * @brief Field of view of an object list source, given in the source frame
 */
struct PerceptionRegion {
  enum class Shape { CIRCULAR, POLYGONAL };
  Shape shape = Shape::CIRCULAR;
  double radius = 0.0;           ///< radius of a circular region in m
  std::vector<Point2D> polygon;  ///< nodes of a polygonal region in m

  /**
   * @brief Whether a point given in the source frame lies within the region
   */
  bool contains(double x, double y) const;

  /**
   * @brief Boundary of the region in the source frame; a circle is approximated by a regular polygon
   */
  std::vector<Point2D> outline() const;

  /**
   * @brief Boundary of the region in the source frame as ROS polygon (see outline)
   */
  geometry_msgs::msg::Polygon toPolygonMsg() const;

  /**
   * @brief Region as perception region shape of a CPM sensor information container
   *
   * The CPM conversion gives perceived objects as offsets from the CPM's reference position, the origin of the source
   * frame, along the axes of the UTM grid, which are those of sumo_map. The shape uses the same coordinates: a circle
   * is centred on the reference position, and the nodes of a polygon are rotated from the source frame into sumo_map.
   *
   * @param yaw orientation of the source frame in sumo_map in rad
   * @return the shape, or std::nullopt if the polygon has more nodes than a CPM can carry
   */
  std::optional<etsi_its_cpm_ts_msgs::msg::Shape> toCpmShape(double yaw) const;
};

/**
 * @brief Roadside unit or connected vehicle that publishes the SUMO vehicles within its perception region
 */
struct ObjectListSource {
  enum class Type { RSU, VEHICLE };

  // Configuration
  std::string name;  ///< also the TF frame, the topic namespace and, for connected vehicles, the SUMO vehicle ID
  Type type = Type::RSU;
  SourcePose configured_pose;    ///< pose of a roadside unit or spawn pose of a connected vehicle
  utils::EgoSpawnPose pose;      ///< configured_pose in SUMO coordinates, resolved once SUMO runs
  std::string vehicle_type;      ///< SUMO vehicle type of a connected vehicle
  uint32_t etsi_station_id = 0;  ///< ETSI ITS station ID, for connected vehicles also their ID in perception_msgs
  PerceptionRegion perception_region;

  // Outputs, configured per source or else by the parameter of the same name for all sources
  bool enable_etsi_its_messages = true;     ///< ~/<source-name>/cpm, and ~/<source-name>/cam of a connected vehicle
  bool publish_perception_regions = false;  ///< ~/<source-name>/perception_region
  bool visualize = true;                    ///< draw the source and its perception region in the SUMO GUI
  bool publish_route = false;               ///< ~/<source-name>/route of a connected vehicle
  bool route_requests = false;              ///< ~/<source-name>/request_route etc. of a connected vehicle

  // Pose of the source frame in sumo_map; roadside units are always available, connected vehicles while in the network
  bool available = false;
  Pose2D pose_in_map;

  // Connected vehicle state
  double yaw_rate = 0.0;                  ///< estimated from the change of heading between object list cycles
  std::optional<double> last_pose_time;   ///< time of the last pose update in s
  double next_spawn_time = 0.0;           ///< simulation time of the next spawn attempt in s
  double next_route_check_time = 0.0;     ///< simulation time of the next check of the route length ahead in s
  bool region_drawn = false;              ///< whether the perception region follows the vehicle in the SUMO GUI
  std::optional<double> last_route_time;  ///< time of the last published route in s

  // Publishers
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr object_list_pub;
  rclcpp::Publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr cpm_pub;
  rclcpp::Publisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_pub;                       ///< connected vehicles only
  rclcpp::Publisher<perception_msgs::msg::EgoData>::SharedPtr ego_data_pub;                ///< connected vehicles only
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr perception_region_pub;  ///< if enabled
  rclcpp::Publisher<route_planning_msgs::msg::Route>::SharedPtr route_pub;                 ///< connected vehicles only
  std::vector<rclcpp::ServiceBase::SharedPtr> route_request_services;  ///< ~/<source-name>/request_route etc. if enabled
};

/**
 * @brief Whether a source name can be used as TF frame, topic namespace and SUMO vehicle ID
 */
bool isValidSourceName(const std::string& name);

/**
 * @brief Default ETSI ITS station ID of a station: the lower 32 bit of the hash of its name, i.e. of the object ID of a
 *        SUMO vehicle with that ID
 */
uint32_t defaultEtsiStationId(const std::string& name);

/**
 * @brief Checks that a configured ETSI ITS station ID lies within the range of the standard
 *
 * @throws std::invalid_argument if the ID lies outside [0, 4294967295]
 */
uint32_t toEtsiStationId(int64_t value);

/**
 * @brief Requests SUMO to insert a connected vehicle at its spawn pose, from where SUMO drives it
 *
 * @return whether the vehicle was added; it enters the network once SUMO can insert it
 */
bool spawnConnectedVehicle(const ObjectListSource& source, const rclcpp::Logger& logger);

/**
 * @brief Largest set of nodes of a directed graph that all reach each other (largest strongly connected component)
 *
 * Used to choose the destinations of connected vehicles: routes between these edges never leave them, so a connected
 * vehicle never ends up in a part of the network that it cannot leave, such as a road leaving the map.
 *
 * @param successors successors of each node; successors that are no key of the map are ignored
 * @return the nodes of the component in ascending order; one of them if several are equally large, empty if the graph is
 */
std::vector<std::string> largestStronglyConnectedComponent(const std::map<std::string, std::vector<std::string>>& successors);

/**
 * @brief The SUMO network as directed graph for a vehicle class, as input for largestStronglyConnectedComponent
 *
 * @return the non-internal edges with a lane that allows the class, each with the edges the class can drive to next
 */
std::map<std::string, std::vector<std::string>> edgeSuccessors(const std::string& vehicle_class);

/**
 * @brief Route from an edge to a reachable random one of the given edges, trying up to 20 of them
 *
 * @param skip whether an edge must not be picked, e.g. because it is already on the route
 * @return route from from to the picked edge, nullopt if none of the tried edges was reachable
 */
std::optional<std::vector<std::string>> routeToRandomEdge(const std::string& from,
                                                          const std::vector<std::string>& edges,
                                                          const std::string& vehicle_type,
                                                          std::mt19937& rng,
                                                          const std::function<bool(const std::string&)>& skip);

/**
 * @brief Extends the route of a connected vehicle by routes to random destinations while it is shorter than required
 *
 * The planned route is kept and extended at its end, so that the vehicle keeps its plan.
 *
 * @param vehicle_id SUMO vehicle ID
 * @param edges candidate destination edges
 * @param rng random number generator for choosing the destinations
 * @param min_length_ahead length of the route ahead of the vehicle that is required in m
 * @return false if the route needed an extension but no reachable destination was found
 */
bool extendConnectedVehicleRoute(const std::string& vehicle_id,
                                 const std::vector<std::string>& edges,
                                 std::mt19937& rng,
                                 double min_length_ahead);

/**
 * @brief Shows a roadside unit in the SUMO GUI: a marker at its position, an arrow along the x axis of its frame and
 *        its perception region, as translucent area below the roads and outline above them
 *
 * @param color RGBA color of the marker and the arrow; the perception region is drawn translucently in this color
 * @throws libsumo::TraCIException if a shape cannot be added, e.g. because its ID is already taken
 */
void drawRoadsideUnit(const ObjectListSource& source, const std::vector<int64_t>& color);

/**
 * @brief Shows the perception region of a connected vehicle in the SUMO GUI, which SUMO moves along with the vehicle
 *
 * @param vehicle_pose current pose of the vehicle in sumo_map, which is the origin of the source frame
 * @param color RGBA color in which the perception region is drawn translucently
 * @throws libsumo::TraCIException if the polygons cannot be added or attached to the vehicle
 */
void drawConnectedVehicleRegion(const ObjectListSource& source, const Pose2D& vehicle_pose, const std::vector<int64_t>& color);

/**
 * @brief Removes the perception region of a connected vehicle from the SUMO GUI, unless SUMO already removed it along
 *        with the vehicle
 */
void removeConnectedVehicleRegion(const ObjectListSource& source);

}  // namespace sumo_interface
