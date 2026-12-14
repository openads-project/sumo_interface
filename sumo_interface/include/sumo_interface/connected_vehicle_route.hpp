// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <route_planning_msgs/msg/route.hpp>

#include <sumo_interface/object_list_source.hpp>

namespace sumo_interface {

/**
 * @brief Configuration of the routes published by connected vehicles
 */
struct RouteConfig {
  double sampling_distance = 1.0;  ///< distance between route elements along the suggested lanes in m
  double length_ahead = 300.0;     ///< length of the published route ahead of the vehicle in m
  double length_behind = 20.0;     ///< length of the published route behind the vehicle in m
};

/**
 * @brief Length of the SUMO route a connected vehicle needs ahead: the published route plus a lookahead for planning
 *        its lanes
 */
double requiredRouteLengthAhead(const RouteConfig& config);

/**
 * @brief Length of a polyline
 */
double polylineLength(const std::vector<Point2D>& polyline);

/**
 * @brief Length of a polyline up to each of its points, starting with 0 at the first point
 */
std::vector<double> cumulativeLengths(const std::vector<Point2D>& polyline);

/**
 * @brief Point and direction at a distance along a polyline, clamped to its ends
 */
Pose2D poseOnPolyline(const std::vector<Point2D>& polyline, double offset);

/**
 * @brief Point and direction at a distance along a polyline, clamped to its ends, found by binary search
 *
 * @param cumulative_lengths cumulativeLengths of the polyline
 */
Pose2D poseOnPolyline(const std::vector<Point2D>& polyline, const std::vector<double>& cumulative_lengths, double offset);

/**
 * @brief Lanes of an edge on the route, as input for planLanes
 */
struct EdgeLanes {
  int lane_count = 0;                     ///< drivable lanes, indexed from right to left
  std::vector<std::vector<int>> targets;  ///< per lane: lanes of the next edge it connects to, in order of preference
};

/**
 * @brief Lanes the vehicle uses on an edge of its route
 */
struct LanePlanStep {
  int entry = 0;         ///< lane in which the vehicle enters the edge
  int exit = 0;          ///< lane in which the vehicle leaves the edge
  int target = -1;       ///< lane of the next edge, -1 on the last edge
  int target_link = -1;  ///< index of the target within EdgeLanes::targets of the exit lane
};

/**
 * @brief Plans the lanes along a sequence of edges with as few lane changes as possible: the vehicle keeps its lane
 *        as long as it leads to the end of the sequence, and changes to the closest suitable lane otherwise
 *
 * @param edges edges of the route, each connected to the next one
 * @param entry_lane lane of the vehicle on the first edge
 * @return one step per edge; fewer than edges if the sequence cannot be followed to its end
 */
std::vector<LanePlanStep> planLanes(const std::vector<EdgeLanes>& edges, int entry_lane);

/**
 * @brief Regulatory element that a SUMO link state implies for the approaching vehicle
 */
struct LinkRegulation {
  uint8_t type = 0;
  uint8_t meta_value = 0;
  bool is_traffic_light = false;
};

/**
 * @brief Maps a SUMO link state (e.g. 'G' green, 'r' red, 'M' major, 'm' minor, 's' stop) to a regulatory element
 *
 * @return nullopt if the state implies no regulatory element
 */
std::optional<LinkRegulation> regulationOfLinkState(char state);

/**
 * @brief Maps a SUMO link direction ('s', 'l', 'L', 'r', 'R', 't') to the suggested turn signal
 */
uint8_t turnSignalOfLinkDirection(const std::string& direction);

/**
 * @brief Type of a lane boundary given whether it may be crossed from its left side and from its right side
 */
uint8_t laneBoundaryType(bool crossing_from_left_allowed, bool crossing_from_right_allowed);

/**
 * @brief Builds the routes of connected vehicles in sumo_map from their SUMO routes and the SUMO network
 *
 * The route follows the lanes the vehicle will use, planned on the edges of its SUMO route. It is sampled every
 * RouteConfig::sampling_distance at fixed distances driven by the vehicle (s), from RouteConfig::length_behind behind
 * to RouteConfig::length_ahead ahead of the vehicle. Each route element contains the drivable lanes of the edge, or
 * the lane through the junction, with lane boundaries, speed limits and the regulatory elements of the junctions.
 */
class ConnectedVehicleRouteBuilder {
 public:
  /// Creates a builder for routes with the given sampling and length
  explicit ConnectedVehicleRouteBuilder(const RouteConfig& config);

  /**
   * @brief Builds the route of a SUMO vehicle
   *
   * @param stamp stamp of the route
   * @param clock_offset added to the SUMO time to obtain the ROS time, for the validity of traffic light states
   * @throws libsumo::TraCIException or std::runtime_error if the route cannot be built
   */
  route_planning_msgs::msg::Route build(const std::string& vehicle_id,
                                        const builtin_interfaces::msg::Time& stamp,
                                        const rclcpp::Duration& clock_offset);

 private:
  struct Link {
    std::string to_lane;                 ///< normal lane the link leads to
    std::vector<std::string> via_lanes;  ///< internal lanes through the junction
    std::string direction;               ///< SUMO link direction
  };

  struct Lane {
    std::string id;
    std::string edge;
    int index = 0;  ///< SUMO index, 0 is the rightmost lane
    std::vector<Point2D> shape;
    std::vector<double> cumulative_lengths;  ///< length of the shape up to each of its points
    double length = 0.0;                     ///< SUMO length, which positions on the lane refer to
    double width = 0.0;
    double max_speed = 0.0;
    std::vector<std::string> allowed;
    std::vector<std::string> disallowed;
    std::vector<std::string> change_left;   ///< vehicle classes that may change to the left neighbor
    std::vector<std::string> change_right;  ///< vehicle classes that may change to the right neighbor
    std::vector<Link> links;

    /// Length of the shape, which offsets along the lane refer to
    double shapeLength() const { return cumulative_lengths.empty() ? 0.0 : cumulative_lengths.back(); }
    /// Pose on the shape at an offset from its start
    Pose2D poseAt(double offset) const { return poseOnPolyline(shape, cumulative_lengths, offset); }
  };

  struct Segment;

  /// Lane from the SUMO network, cached after its first use
  const Lane& lane(const std::string& lane_id);
  /// Lanes of an edge that the vehicle class may use, from right to left, cached after their first use
  const std::vector<const Lane*>& drivableLanes(const std::string& edge, const std::string& vehicle_class);
  /// Traffic light controlling a link from a lane, empty if none
  std::string trafficLightOfLink(const std::string& from_lane, const Link& link);

  RouteConfig config_;
  std::map<std::string, Lane> lanes_;                                 // never erased, so pointers to its lanes stay valid
  std::map<std::string, std::vector<const Lane*>> drivable_lanes_;    // per edge and vehicle class
  std::optional<std::map<std::string, std::string>> traffic_lights_;  // traffic light per controlled link
};

}  // namespace sumo_interface
