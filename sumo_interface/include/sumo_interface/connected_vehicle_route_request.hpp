// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <plan_route_action_client/srv/request_route.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sumo_interface/object_list_source.hpp>

namespace sumo_interface {

using RouteRequest = plan_route_action_client::srv::RequestRoute::Request;

/**
 * @brief Checks a route request like plan_route_action_client: known mode and, for the waypoint modes, nonempty arrays
 *        of equal length, valid WGS84 latitudes and longitudes (the altitude is ignored), wait times of -1 or >= 0 and
 *        a final waypoint with a wait time
 *
 * @return error message, or nullopt if the request is valid
 */
std::optional<std::string> validateRouteRequest(const RouteRequest& request);

/**
 * @brief Name of a route request mode, e.g. "LOOP"
 */
std::string routeRequestModeName(uint8_t mode);

/**
 * @brief Closest point of a polyline to a point
 */
struct PolylineProjection {
  double distance = 0.0;  ///< distance between the point and the polyline
  double offset = 0.0;    ///< distance along the polyline to the closest point
};

/**
 * @brief Projects a point onto a polyline
 *
 * @return infinite distance if the polyline is empty
 */
PolylineProjection projectOntoPolyline(const std::vector<Point2D>& polyline, const Point2D& point);

/**
 * @brief Appends a path to a route, leaving out the first edge of the path if the route already ends with it
 *
 * Consecutive legs of a route share the edge between them, which the route contains once.
 */
void appendPath(std::vector<std::string>& route, const std::vector<std::string>& path);

/**
 * @brief Whether a vehicle is parked at a stop, e.g. at the destination of a route request; it is not on a lane then
 */
bool isParking(const std::string& vehicle_id);

/**
 * @brief Waypoint of a route request matched to a lane of the SUMO network
 */
struct MatchedWaypoint {
  std::string edge;
  int lane_index = 0;
  double pos = 0.0;       ///< position on the lane in m (SUMO length)
  double distance = 0.0;  ///< distance between the waypoint and the lane in m
};

/**
 * @brief Changes the routes of connected vehicles on request (plan_route_action_client/srv/RequestRoute)
 *
 * - MODE_ROUTE: drives through the waypoints, stopping at those with a wait time >= 0, and parks at the last waypoint
 *   until the next request or cancellation.
 * - MODE_LOOP: drives through the waypoints and then again from the first one, indefinitely.
 * - MODE_RANDOM: drives to a random destination and parks there.
 * - MODE_RANDOM_CONTINUOUS and without request: drives to random destinations (see extendConnectedVehicleRoute).
 *
 * Waypoints are matched to the closest lanes usable by the vehicle class; if a waypoint lies on no lane, e.g. between
 * the two directions of a road, all edges with a lane within max_waypoint_distance are candidates and the one giving
 * the shortest route is chosen. SUMO drives the vehicle along the route and executes the stops; this class plans the
 * route, extends loops and tracks the progress for the status.
 *
 * All methods call libsumo and must be called between simulation steps.
 */
class ConnectedVehicleRouteRequests {
 public:
  /**
   * @param max_waypoint_distance maximum distance between a waypoint and a lane it is matched to in m
   * @param min_length_ahead length of the route ahead of a looping vehicle below which it is extended in m
   */
  ConnectedVehicleRouteRequests(double max_waypoint_distance, double min_length_ahead, const rclcpp::Logger& logger);

  /**
   * @brief Prepares the network data of a vehicle class
   *
   * @param successors edges usable by the class and the edges they lead to
   */
  void addVehicleClass(const std::string& vehicle_class, const std::map<std::string, std::vector<std::string>>& successors);

  /**
   * @brief Enables route requests for a connected vehicle
   */
  void addVehicle(const std::string& vehicle_id, const std::string& vehicle_type);

  /**
   * @brief Handles a route request, replacing the current one
   *
   * A request for a vehicle in the network is planned and applied at once; a request for a vehicle that is not in the
   * network is applied once it is.
   *
   * @param destinations candidate destinations of the random modes
   * @param message result or error message
   * @return whether the request was accepted
   */
  bool request(const std::string& vehicle_id,
               const RouteRequest& request,
               const std::vector<std::string>& destinations,
               std::mt19937& rng,
               std::string& message);

  /**
   * @brief Cancels the current request: the vehicle drives to random destinations again
   *
   * @param message result or error message
   * @return whether a request was canceled, i.e. false if none was active
   */
  bool cancel(const std::string& vehicle_id, std::string& message);

  /**
   * @brief Status of the vehicle's request as "key=value; ...", e.g. "status=RUNNING; active=true; mode=LOOP; ..."
   */
  std::string status(const std::string& vehicle_id) const;

  /**
   * @brief Updates a vehicle in the network, regularly but at most once per simulation step: applies a pending
   *        request, extends a loop and tracks the progress
   *
   * @return whether the route is to be extended to random destinations, i.e. without request or in
   *         MODE_RANDOM_CONTINUOUS (also for vehicles without route requests)
   */
  bool update(const std::string& vehicle_id, const std::vector<std::string>& destinations, std::mt19937& rng);

  /**
   * @brief Notes that a vehicle left the network, so that its request is planned again once it is respawned
   */
  void vehicleLeft(const std::string& vehicle_id);

 private:
  struct LaneGeometry {
    std::string edge;
    int index = 0;
    std::vector<Point2D> shape;
    double shape_length = 0.0;
    double length = 0.0;  ///< SUMO length, which positions on the lane refer to
    double width = 0.0;
    Point2D min, max;  ///< bounding box of the shape
  };

  struct Network {
    std::vector<LaneGeometry> lanes;
    std::map<std::string, std::vector<std::string>> successors;
    std::map<std::string, std::vector<int>> lanes_of_edge;  ///< usable lane indices per edge, right to left
  };

  /// Visit of a waypoint planned on the vehicle's route
  struct Visit {
    std::size_t waypoint = 0;   ///< index of the waypoint in the request
    int64_t route_index = 0;    ///< absolute index of its edge in the route (see VehicleState::route_offset)
    bool stop_pending = false;  ///< whether the SUMO stop of the waypoint still has to be added
  };

  enum class Status { IDLE, PLANNING, RUNNING, WAITING, SUCCEEDED, FAILED };
  static constexpr std::array<const char*, 6> STATUS_NAMES = {"IDLE", "PLANNING", "RUNNING", "WAITING", "SUCCEEDED", "FAILED"};

  struct VehicleState {
    std::string vehicle_type;
    std::string vehicle_class;
    std::optional<uint8_t> mode;             ///< mode of the current request, nullopt without request
    std::vector<MatchedWaypoint> waypoints;  ///< matched waypoints, for MODE_RANDOM the destination
    std::vector<double> wait_times;
    bool needs_apply = false;                 ///< whether the request still has to be planned and applied
    std::size_t next_waypoint = 0;            ///< waypoint to plan from when the request is applied (again)
    std::vector<std::string> cycle;           ///< MODE_LOOP: route from the last waypoint through all waypoints
    std::vector<std::size_t> cycle_indices;   ///< MODE_LOOP: index of each waypoint within cycle
    std::vector<Visit> visits;                ///< planned waypoint visits that are not passed yet, in route order
    int64_t route_offset = 0;                 ///< absolute index of the first edge of the SUMO route
    std::optional<std::size_t> last_reached;  ///< waypoint reached last
    std::optional<double> stopped_since;      ///< simulation time at which the vehicle stopped
    double wait_end_time = 0.0;               ///< simulation time at which the wait at the current stop ends
    Status status = Status::IDLE;
    std::string message;  ///< reason of a failure
  };

  /// Position from which a route is planned
  struct Start {
    std::vector<std::string> prefix;  ///< edges up to the start edge, beginning with the vehicle's current route edge
    std::string edge;
    double pos = 0.0;
  };

  /// Route between two positions
  struct Leg {
    std::vector<std::string> edges;  ///< from the edge of the first position to the edge of the second one
    double cost = 0.0;
  };

  /// Route through waypoints with the index of each waypoint's edge in it
  struct Plan {
    std::vector<std::string> edges;
    std::vector<std::size_t> indices;  ///< per planned waypoint
  };

  /// State of a vehicle with route requests, nullptr if route requests are not enabled for it
  VehicleState* state(const std::string& vehicle_id);

  /// State of a vehicle with route requests, nullptr if route requests are not enabled for it
  const VehicleState* state(const std::string& vehicle_id) const;

  /// Network data of a vehicle class; throws std::runtime_error if the class was not added
  const Network& network(const std::string& vehicle_class) const;

  /// Candidate lanes for a WGS84 waypoint, closest first; throws std::runtime_error if there is none
  std::vector<MatchedWaypoint> candidates(
      const Network& network, const std::string& vehicle_class, double latitude, double longitude, std::size_t index) const;

  /// Route from one position to another, nullopt if unreachable
  static std::optional<Leg> leg(const Network& network,
                                const std::string& vehicle_type,
                                const std::string& from_edge,
                                double from_pos,
                                const std::string& to_edge,
                                double to_pos);

  /// Chooses one candidate per waypoint giving the cheapest route, from the start if given; throws std::runtime_error
  static std::vector<MatchedWaypoint> chooseCandidates(const Network& network,
                                                       const std::string& vehicle_type,
                                                       const std::vector<std::vector<MatchedWaypoint>>& candidates,
                                                       const std::optional<Start>& start);

  /// Plans the route from the start through waypoints[first...]; throws std::runtime_error
  static Plan planRoute(const Network& network,
                        const std::string& vehicle_type,
                        const Start& start,
                        const std::vector<MatchedWaypoint>& waypoints,
                        std::size_t first);

  /// Plans the loop from the last waypoint through all waypoints; throws std::runtime_error
  static Plan planCycle(const Network& network, const std::string& vehicle_type, const std::vector<MatchedWaypoint>& waypoints);

  /// Random reachable destination at the end of an edge, nullopt if none was found
  static std::optional<MatchedWaypoint> randomDestination(const Network& network,
                                                          const std::string& vehicle_type,
                                                          const Start& start,
                                                          const std::vector<std::string>& destinations,
                                                          std::mt19937& rng);

  /// Current position of a vehicle in the network as start of a route
  static Start currentStart(const std::string& vehicle_id);

  /// Resumes a stopped vehicle and removes all its stops
  void clearStops(const std::string& vehicle_id) const;

  /// Replaces the vehicle's route by the start prefix only, from which it is extended to random destinations
  static void truncateRoute(const std::string& vehicle_id, const Start& start);

  /**
   * @brief Plans and applies the request of a vehicle in the network
   *
   * @param warnings stops that could not be added
   * @throws std::runtime_error if the route cannot be planned; the vehicle is unchanged then
   */
  void apply(const std::string& vehicle_id,
             VehicleState& vehicle,
             const std::vector<std::string>& destinations,
             std::mt19937& rng,
             std::string& warnings);

  /// Visit of a waypoint at an absolute route index, with a pending stop if the waypoint needs one
  static Visit visit(const VehicleState& vehicle, std::size_t waypoint, int64_t route_index);

  /**
   * @brief Adds the pending stops in route order, as far as possible
   *
   * SUMO places a stop at the next occurrence of its edge in the route, so a stop is only added once the route ahead of
   * the vehicle passes its edge no more before the waypoint.
   */
  void addStops(const std::string& vehicle_id, VehicleState& vehicle, std::string& warnings) const;

  /// Appends one more loop to the route while it is shorter than required
  void extendLoop(const std::string& vehicle_id, VehicleState& vehicle);

  /// Removes the visits that the vehicle passed and updates the status
  void updateProgress(const std::string& vehicle_id, VehicleState& vehicle);

  /// Whether the vehicle is in the network and on its route
  static bool isInNetwork(const std::string& vehicle_id);

  /// Length of the route ahead of the vehicle in m, without junctions, summed only until it reaches limit
  double routeLengthAhead(const std::string& vehicle_id, double limit) const;

  /// Length of an edge in m (of its first lane), cached
  double edgeLength(const std::string& edge) const;

  double max_waypoint_distance_;
  double min_length_ahead_;
  rclcpp::Logger logger_;
  std::map<std::string, Network> networks_;  // per vehicle class
  std::map<std::string, VehicleState> vehicles_;
  mutable std::map<std::string, double> edge_lengths_;
};

}  // namespace sumo_interface
