// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <sumo_interface/connected_vehicle_route_request.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

#include <libsumo/libsumo.h>

#include <sumo_interface/connected_vehicle_route.hpp>
#include <sumo_interface/utils.hpp>

namespace sumo_interface {

namespace {

constexpr double PARKING_DURATION = 1e7;        // s, parking at the destination of a request until the next request
constexpr std::size_t MAX_CANDIDATES = 4;       // candidate edges per waypoint
constexpr int MAX_LOOP_EXTENSIONS = 10;         // loops appended per simulation step
constexpr double POSITION_TOLERANCE = 1.0;      // m before a waypoint from which it counts as reached
constexpr double MIN_STOP_POSITION = 0.1;       // m from the start of a lane, as SUMO stops need a positive length
constexpr double DESTINATION_END_OFFSET = 1.0;  // m before the end of the edge of a random destination
constexpr int STOP_STATE_STOPPED = 1;           // bits of libsumo::Vehicle::getStopState
constexpr int STOP_STATE_PARKING = 2;

std::string waypointName(std::size_t index) { return "Waypoint " + std::to_string(index); }

std::string unreachableMessage(std::size_t index, bool from_vehicle) {
  return waypointName(index) + " cannot be reached from " +
         (from_vehicle ? std::string("the vehicle position.") : "waypoint " + std::to_string(index - 1) + ".");
}

bool isWaypointMode(uint8_t mode) { return mode == RouteRequest::MODE_ROUTE || mode == RouteRequest::MODE_LOOP; }

/// Whether the vehicle parks at the last waypoint until the next request
bool holdsAtDestination(uint8_t mode) { return mode == RouteRequest::MODE_ROUTE || mode == RouteRequest::MODE_RANDOM; }

}  // namespace

std::optional<std::string> validateRouteRequest(const RouteRequest& request) {
  if (request.mode > RouteRequest::MODE_RANDOM_CONTINUOUS) return "Unknown route planning mode.";
  if (!isWaypointMode(request.mode)) return std::nullopt;  // the random modes ignore waypoints and wait times
  if (request.waypoints.empty() || request.waypoints.size() != request.wait_times.size()) {
    return "Waypoints and wait times must be nonempty arrays of equal length.";
  }
  for (std::size_t i = 0; i < request.waypoints.size(); ++i) {
    const auto& point = request.waypoints[i];
    // The altitude is not used, so it may be NaN, which GeoPoint uses for an unknown altitude
    if (!std::isfinite(point.latitude) || !std::isfinite(point.longitude) || std::abs(point.latitude) > 90.0 ||
        std::abs(point.longitude) > 180.0) {
      return waypointName(i) + " has invalid WGS84 coordinates.";
    }
    const float wait = request.wait_times[i];
    if (!std::isfinite(wait) || (wait < 0.0F && wait != -1.0F)) {
      return "Wait times must be -1 (intermediate waypoint) or finite and nonnegative.";
    }
  }
  if (request.wait_times.back() < 0.0F) return "The final waypoint must be a destination.";
  return std::nullopt;
}

std::string routeRequestModeName(uint8_t mode) {
  switch (mode) {
    case RouteRequest::MODE_ROUTE:
      return "ROUTE";
    case RouteRequest::MODE_LOOP:
      return "LOOP";
    case RouteRequest::MODE_RANDOM:
      return "RANDOM";
    case RouteRequest::MODE_RANDOM_CONTINUOUS:
      return "RANDOM_CONTINUOUS";
    default:
      return "UNKNOWN";
  }
}

PolylineProjection projectOntoPolyline(const std::vector<Point2D>& polyline, const Point2D& point) {
  PolylineProjection best{std::numeric_limits<double>::infinity(), 0.0};
  if (polyline.size() == 1) return PolylineProjection{std::hypot(point.x - polyline[0].x, point.y - polyline[0].y), 0.0};
  double offset = 0.0;
  for (std::size_t i = 1; i < polyline.size(); ++i) {
    const Point2D& a = polyline[i - 1];
    const double dx = polyline[i].x - a.x;
    const double dy = polyline[i].y - a.y;
    const double squared_length = dx * dx + dy * dy;
    const double fraction =
        squared_length > 0.0 ? std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / squared_length, 0.0, 1.0) : 0.0;
    const double distance = std::hypot(a.x + fraction * dx - point.x, a.y + fraction * dy - point.y);
    const double length = std::sqrt(squared_length);
    if (distance < best.distance) best = PolylineProjection{distance, offset + fraction * length};
    offset += length;
  }
  return best;
}

void appendPath(std::vector<std::string>& route, const std::vector<std::string>& path) {
  auto begin = path.begin();
  if (!route.empty() && begin != path.end() && *begin == route.back()) ++begin;
  route.insert(route.end(), begin, path.end());
}

bool isParking(const std::string& vehicle_id) { return (libsumo::Vehicle::getStopState(vehicle_id) & STOP_STATE_PARKING) != 0; }

ConnectedVehicleRouteRequests::ConnectedVehicleRouteRequests(double max_waypoint_distance,
                                                             double min_length_ahead,
                                                             const rclcpp::Logger& logger)
    : max_waypoint_distance_(max_waypoint_distance), min_length_ahead_(min_length_ahead), logger_(logger) {}

void ConnectedVehicleRouteRequests::addVehicleClass(const std::string& vehicle_class,
                                                    const std::map<std::string, std::vector<std::string>>& successors) {
  if (networks_.count(vehicle_class) > 0) return;
  Network network;
  network.successors = successors;
  for (const auto& entry : successors) {
    const std::string& edge = entry.first;
    for (int index = 0; index < libsumo::Edge::getLaneNumber(edge); ++index) {
      const std::string lane_id = edge + "_" + std::to_string(index);
      if (!utils::laneAllowsVehicleClass(lane_id, vehicle_class)) continue;
      LaneGeometry lane;
      lane.edge = edge;
      lane.index = index;
      for (const auto& position : libsumo::Lane::getShape(lane_id).value) lane.shape.push_back(Point2D{position.x, position.y});
      if (lane.shape.empty()) continue;
      lane.shape_length = polylineLength(lane.shape);
      lane.length = libsumo::Lane::getLength(lane_id);
      lane.width = libsumo::Lane::getWidth(lane_id);
      lane.min = lane.max = lane.shape.front();
      for (const auto& point : lane.shape) {
        lane.min = Point2D{std::min(lane.min.x, point.x), std::min(lane.min.y, point.y)};
        lane.max = Point2D{std::max(lane.max.x, point.x), std::max(lane.max.y, point.y)};
      }
      network.lanes_of_edge[edge].push_back(index);
      network.lanes.push_back(std::move(lane));
    }
  }
  RCLCPP_INFO(logger_, "Route requests: %zu lanes of %zu edges usable by vehicle class '%s'", network.lanes.size(),
              network.lanes_of_edge.size(), vehicle_class.c_str());
  networks_.emplace(vehicle_class, std::move(network));
}

void ConnectedVehicleRouteRequests::addVehicle(const std::string& vehicle_id, const std::string& vehicle_type) {
  VehicleState vehicle;
  vehicle.vehicle_type = vehicle_type;
  vehicle.vehicle_class = libsumo::VehicleType::getVehicleClass(vehicle_type);
  vehicles_[vehicle_id] = std::move(vehicle);
}

ConnectedVehicleRouteRequests::VehicleState* ConnectedVehicleRouteRequests::state(const std::string& vehicle_id) {
  const auto vehicle = vehicles_.find(vehicle_id);
  return vehicle != vehicles_.end() ? &vehicle->second : nullptr;
}

const ConnectedVehicleRouteRequests::VehicleState* ConnectedVehicleRouteRequests::state(const std::string& vehicle_id) const {
  const auto vehicle = vehicles_.find(vehicle_id);
  return vehicle != vehicles_.end() ? &vehicle->second : nullptr;
}

const ConnectedVehicleRouteRequests::Network& ConnectedVehicleRouteRequests::network(const std::string& vehicle_class) const {
  const auto network = networks_.find(vehicle_class);
  if (network == networks_.end()) {
    throw std::runtime_error("No network data for vehicle class '" + vehicle_class + "'.");
  }
  return network->second;
}

bool ConnectedVehicleRouteRequests::isInNetwork(const std::string& vehicle_id) {
  const auto ids = libsumo::Vehicle::getIDList();
  return std::find(ids.begin(), ids.end(), vehicle_id) != ids.end() && libsumo::Vehicle::getRouteIndex(vehicle_id) >= 0;
}

double ConnectedVehicleRouteRequests::edgeLength(const std::string& edge) const {
  const auto cached = edge_lengths_.find(edge);
  if (cached != edge_lengths_.end()) return cached->second;
  return edge_lengths_.emplace(edge, libsumo::Lane::getLength(edge + "_0")).first->second;
}

std::vector<MatchedWaypoint> ConnectedVehicleRouteRequests::candidates(
    const Network& network, const std::string& vehicle_class, double latitude, double longitude, std::size_t index) const {
  libsumo::TraCIPosition position;
  try {
    position = libsumo::Simulation::convertGeo(longitude, latitude, true);
  } catch (const libsumo::TraCIException& ex) {
    throw std::runtime_error("Cannot convert " + waypointName(index) + " to SUMO coordinates: " + ex.what());
  }
  const Point2D point{position.x, position.y};

  // Closest lane per edge, among the lanes containing the waypoint and among those within the maximum distance
  std::map<std::string, MatchedWaypoint> inside, near;
  for (const auto& lane : network.lanes) {
    if (point.x < lane.min.x - max_waypoint_distance_ || point.x > lane.max.x + max_waypoint_distance_ ||
        point.y < lane.min.y - max_waypoint_distance_ || point.y > lane.max.y + max_waypoint_distance_) {
      continue;
    }
    const auto projection = projectOntoPolyline(lane.shape, point);
    if (projection.distance > max_waypoint_distance_) continue;
    MatchedWaypoint match;
    match.edge = lane.edge;
    match.lane_index = lane.index;
    match.distance = projection.distance;
    // Positions on lanes refer to their SUMO length, which may differ from the length of their shape
    match.pos = lane.shape_length > 0.0 ? std::clamp(projection.offset * lane.length / lane.shape_length, 0.0, lane.length) : 0.0;
    auto& matches = projection.distance <= 0.5 * lane.width ? inside : near;
    const auto existing = matches.find(lane.edge);
    if (existing == matches.end() || match.distance < existing->second.distance) matches[lane.edge] = match;
  }

  const auto& chosen = inside.empty() ? near : inside;
  if (chosen.empty()) {
    std::ostringstream message;
    message << waypointName(index) << " is not within " << max_waypoint_distance_ << " m of a lane usable by vehicle class '"
            << vehicle_class << "'.";
    throw std::runtime_error(message.str());
  }
  std::vector<MatchedWaypoint> result;
  for (const auto& entry : chosen) result.push_back(entry.second);
  std::sort(result.begin(), result.end(),
            [](const MatchedWaypoint& a, const MatchedWaypoint& b) { return a.distance < b.distance; });
  if (result.size() > MAX_CANDIDATES) result.resize(MAX_CANDIDATES);
  return result;
}

std::optional<ConnectedVehicleRouteRequests::Leg> ConnectedVehicleRouteRequests::leg(const Network& network,
                                                                                     const std::string& vehicle_type,
                                                                                     const std::string& from_edge,
                                                                                     double from_pos,
                                                                                     const std::string& to_edge,
                                                                                     double to_pos) {
  const auto findRoute = [&vehicle_type](const std::string& from, const std::string& to) -> std::optional<Leg> {
    try {
      const auto route = libsumo::Simulation::findRoute(from, to, vehicle_type);
      if (route.edges.empty()) return std::nullopt;
      return Leg{route.edges, route.cost};
    } catch (const libsumo::TraCIException&) {
      return std::nullopt;
    }
  };

  if (from_edge == to_edge && to_pos >= from_pos) return Leg{{from_edge}, 0.0};
  if (from_edge != to_edge) return findRoute(from_edge, to_edge);

  // Back to a position behind on the same edge: leave the edge and return to it
  const auto successors = network.successors.find(from_edge);
  if (successors == network.successors.end()) return std::nullopt;
  std::optional<Leg> best;
  std::set<std::string> tried;
  for (const auto& next : successors->second) {
    if (!tried.insert(next).second) continue;
    const auto route = findRoute(next, to_edge);
    if (!route || (best && route->cost >= best->cost)) continue;
    Leg loop;
    loop.edges = {from_edge};
    loop.edges.insert(loop.edges.end(), route->edges.begin(), route->edges.end());
    loop.cost = route->cost;
    best = std::move(loop);
  }
  return best;
}

std::vector<MatchedWaypoint> ConnectedVehicleRouteRequests::chooseCandidates(
    const Network& network,
    const std::string& vehicle_type,
    const std::vector<std::vector<MatchedWaypoint>>& candidates,
    const std::optional<Start>& start) {
  // Dynamic programming over the candidates of consecutive waypoints; ties keep the closer candidate
  const std::size_t n = candidates.size();
  constexpr double UNREACHABLE = std::numeric_limits<double>::infinity();
  std::vector<std::vector<double>> cost(n);
  std::vector<std::vector<int>> previous(n);
  for (std::size_t i = 0; i < n; ++i) {
    cost[i].assign(candidates[i].size(), UNREACHABLE);
    previous[i].assign(candidates[i].size(), -1);
    for (std::size_t c = 0; c < candidates[i].size(); ++c) {
      const auto& to = candidates[i][c];
      if (i == 0) {
        if (!start) {
          cost[0][c] = 0.0;
        } else if (const auto route = leg(network, vehicle_type, start->edge, start->pos, to.edge, to.pos)) {
          cost[0][c] = route->cost;
        }
        continue;
      }
      for (std::size_t p = 0; p < candidates[i - 1].size(); ++p) {
        if (cost[i - 1][p] == UNREACHABLE) continue;
        const auto& from = candidates[i - 1][p];
        const auto route = leg(network, vehicle_type, from.edge, from.pos, to.edge, to.pos);
        if (route && cost[i - 1][p] + route->cost < cost[i][c]) {
          cost[i][c] = cost[i - 1][p] + route->cost;
          previous[i][c] = static_cast<int>(p);
        }
      }
    }
    if (std::all_of(cost[i].begin(), cost[i].end(), [](double value) { return value == UNREACHABLE; })) {
      throw std::runtime_error(unreachableMessage(i, i == 0));
    }
  }

  std::vector<MatchedWaypoint> chosen(n);
  int c = static_cast<int>(std::min_element(cost[n - 1].begin(), cost[n - 1].end()) - cost[n - 1].begin());
  for (std::size_t i = n; i-- > 0;) {
    chosen[i] = candidates[i][static_cast<std::size_t>(c)];
    c = previous[i][static_cast<std::size_t>(c)];
  }
  return chosen;
}

ConnectedVehicleRouteRequests::Plan ConnectedVehicleRouteRequests::planRoute(const Network& network,
                                                                             const std::string& vehicle_type,
                                                                             const Start& start,
                                                                             const std::vector<MatchedWaypoint>& waypoints,
                                                                             std::size_t first) {
  Plan plan;
  plan.edges = start.prefix;
  plan.edges.push_back(start.edge);
  std::string edge = start.edge;
  double pos = start.pos;
  for (std::size_t i = first; i < waypoints.size(); ++i) {
    const auto route = leg(network, vehicle_type, edge, pos, waypoints[i].edge, waypoints[i].pos);
    if (!route) throw std::runtime_error(unreachableMessage(i, i == first));
    appendPath(plan.edges, route->edges);
    plan.indices.push_back(plan.edges.size() - 1);
    edge = waypoints[i].edge;
    pos = waypoints[i].pos;
  }
  return plan;
}

ConnectedVehicleRouteRequests::Plan ConnectedVehicleRouteRequests::planCycle(const Network& network,
                                                                             const std::string& vehicle_type,
                                                                             const std::vector<MatchedWaypoint>& waypoints) {
  const auto& last = waypoints.back();
  // If all waypoints lie on one edge, the loop has to leave the edge to return to the first waypoint
  const bool single_edge = std::all_of(waypoints.begin(), waypoints.end(),
                                       [&last](const MatchedWaypoint& waypoint) { return waypoint.edge == last.edge; });
  Plan cycle;
  cycle.edges = {last.edge};
  std::string edge = last.edge;
  double pos = single_edge ? std::numeric_limits<double>::infinity() : last.pos;
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const auto route = leg(network, vehicle_type, edge, pos, waypoints[i].edge, waypoints[i].pos);
    if (!route) {
      throw std::runtime_error(i == 0 ? std::string("The first waypoint cannot be reached from the last waypoint.")
                                      : unreachableMessage(i, false));
    }
    appendPath(cycle.edges, route->edges);
    cycle.indices.push_back(cycle.edges.size() - 1);
    edge = waypoints[i].edge;
    pos = waypoints[i].pos;
  }
  return cycle;
}

std::optional<MatchedWaypoint> ConnectedVehicleRouteRequests::randomDestination(const Network& network,
                                                                                const std::string& vehicle_type,
                                                                                const Start& start,
                                                                                const std::vector<std::string>& destinations,
                                                                                std::mt19937& rng) {
  const auto route = routeToRandomEdge(start.edge, destinations, vehicle_type, rng, [&network](const std::string& edge) {
    const auto lanes = network.lanes_of_edge.find(edge);
    return lanes == network.lanes_of_edge.end() || lanes->second.empty();
  });
  if (!route) return std::nullopt;
  MatchedWaypoint destination;
  destination.edge = route->back();
  destination.lane_index = network.lanes_of_edge.at(destination.edge).front();  // rightmost usable lane
  const std::string lane_id = destination.edge + "_" + std::to_string(destination.lane_index);
  destination.pos = std::max(0.0, libsumo::Lane::getLength(lane_id) - DESTINATION_END_OFFSET);
  return destination;
}

ConnectedVehicleRouteRequests::Start ConnectedVehicleRouteRequests::currentStart(const std::string& vehicle_id) {
  const auto route = libsumo::Vehicle::getRoute(vehicle_id);
  const int index = libsumo::Vehicle::getRouteIndex(vehicle_id);
  if (index < 0 || index >= static_cast<int>(route.size())) throw std::runtime_error("The vehicle is not on its route.");
  const auto route_index = static_cast<std::size_t>(index);

  Start start;
  const std::string road = libsumo::Vehicle::getRoadID(vehicle_id);
  if (utils::isInternalEdge(road)) {
    // On a junction, the route index still refers to the edge before it: plan from the edge after the junction
    if (route_index + 1 >= route.size()) throw std::runtime_error("The vehicle is on a junction at the end of its route.");
    start.prefix = {route[route_index]};
    start.edge = route[route_index + 1];
    return start;
  }
  start.edge = route[route_index];
  const double pos = libsumo::Vehicle::getLanePosition(vehicle_id);
  if (road == start.edge && pos != libsumo::INVALID_DOUBLE_VALUE) {
    start.pos = pos;
  } else if ((libsumo::Vehicle::getStopState(vehicle_id) & STOP_STATE_STOPPED) != 0) {
    // Parked vehicles are not on a lane; they are at their current stop
    const auto stops = libsumo::Vehicle::getStops(vehicle_id, 1);
    if (!stops.empty()) start.pos = stops.front().endPos;
  }
  return start;
}

void ConnectedVehicleRouteRequests::clearStops(const std::string& vehicle_id) const {
  if ((libsumo::Vehicle::getStopState(vehicle_id) & STOP_STATE_STOPPED) != 0) libsumo::Vehicle::resume(vehicle_id);
  for (std::size_t n = libsumo::Vehicle::getStops(vehicle_id).size(); n > 0; --n) {
    try {
      libsumo::Vehicle::replaceStop(vehicle_id, static_cast<int>(n - 1), "");  // an empty edge removes the stop
    } catch (const libsumo::TraCIException& ex) {
      RCLCPP_WARN(logger_, "Cannot remove stop %zu of connected vehicle '%s': %s", n - 1, vehicle_id.c_str(), ex.what());
    }
  }
}

void ConnectedVehicleRouteRequests::truncateRoute(const std::string& vehicle_id, const Start& start) {
  auto edges = start.prefix;
  edges.push_back(start.edge);
  libsumo::Vehicle::setRoute(vehicle_id, edges);
}

void ConnectedVehicleRouteRequests::apply(const std::string& vehicle_id,
                                          VehicleState& vehicle,
                                          const std::vector<std::string>& destinations,
                                          std::mt19937& rng,
                                          std::string& warnings) {
  const uint8_t mode = vehicle.mode.value();
  const Network& net = network(vehicle.vehicle_class);
  const Start start = currentStart(vehicle_id);

  // Plan first, so that the vehicle is unchanged if planning fails
  std::optional<Plan> plan;
  std::size_t first = 0;
  if (mode == RouteRequest::MODE_RANDOM && vehicle.waypoints.empty()) {
    const auto destination = randomDestination(net, vehicle.vehicle_type, start, destinations, rng);
    if (!destination) throw std::runtime_error("No reachable random destination found.");
    vehicle.waypoints = {*destination};
    vehicle.wait_times = {0.0};
  }
  if (mode != RouteRequest::MODE_RANDOM_CONTINUOUS) {
    const std::size_t n = vehicle.waypoints.size();
    // From the next waypoint; a finished route keeps its destination, a loop that passed all waypoints starts over
    if (mode == RouteRequest::MODE_LOOP) {
      first = vehicle.next_waypoint < n ? vehicle.next_waypoint : 0;
    } else {
      first = std::min(vehicle.next_waypoint, n - 1);
    }
    plan = planRoute(net, vehicle.vehicle_type, start, vehicle.waypoints, first);
  }

  try {
    clearStops(vehicle_id);
    vehicle.visits.clear();
    vehicle.route_offset = 0;
    vehicle.last_reached.reset();
    vehicle.stopped_since.reset();
    if (!plan) {
      truncateRoute(vehicle_id, start);  // extended to random destinations in the next update
    } else {
      libsumo::Vehicle::setRoute(vehicle_id, plan->edges);
      // SUMO keeps the passed edges in front of the new route, so the route index of the first planned edge remains
      vehicle.route_offset = -static_cast<int64_t>(libsumo::Vehicle::getRouteIndex(vehicle_id));
      for (std::size_t k = 0; k < plan->indices.size(); ++k) {
        vehicle.visits.push_back(visit(vehicle, first + k, static_cast<int64_t>(plan->indices[k])));
      }
      addStops(vehicle_id, vehicle, warnings);
    }
    vehicle.next_waypoint = first;
    vehicle.needs_apply = false;
    vehicle.status = Status::RUNNING;
    vehicle.message.clear();
  } catch (const libsumo::TraCIException& ex) {
    vehicle.needs_apply = false;
    vehicle.status = Status::FAILED;
    vehicle.message = std::string("Cannot change the route in SUMO: ") + ex.what();
  }
}

ConnectedVehicleRouteRequests::Visit ConnectedVehicleRouteRequests::visit(const VehicleState& vehicle,
                                                                          std::size_t waypoint,
                                                                          int64_t route_index) {
  const bool destination = holdsAtDestination(vehicle.mode.value()) && waypoint + 1 == vehicle.waypoints.size();
  return Visit{waypoint, route_index, destination || vehicle.wait_times[waypoint] >= 0.0};
}

void ConnectedVehicleRouteRequests::addStops(const std::string& vehicle_id, VehicleState& vehicle, std::string& warnings) const {
  const auto pending =
      std::find_if(vehicle.visits.begin(), vehicle.visits.end(), [](const Visit& visit) { return visit.stop_pending; });
  if (pending == vehicle.visits.end()) return;
  const auto route = libsumo::Vehicle::getRoute(vehicle_id);
  const int64_t current = libsumo::Vehicle::getRouteIndex(vehicle_id);
  if (current < 0) return;

  const bool hold = holdsAtDestination(vehicle.mode.value());
  for (auto visit = pending; visit != vehicle.visits.end(); ++visit) {
    if (!visit->stop_pending) continue;
    const auto& waypoint = vehicle.waypoints[visit->waypoint];
    const int64_t index = visit->route_index - vehicle.route_offset;  // in the SUMO route
    if (index < current || index >= static_cast<int64_t>(route.size())) {
      visit->stop_pending = false;  // passed or not on the route
      continue;
    }
    // Stops have to be added in route order, so the later ones wait as well
    if (std::find(route.begin() + current, route.begin() + index, waypoint.edge) != route.begin() + index) break;

    visit->stop_pending = false;
    const bool destination = hold && visit->waypoint + 1 == vehicle.waypoints.size();
    const double pos = std::min(std::max(waypoint.pos, MIN_STOP_POSITION), edgeLength(waypoint.edge));
    try {
      // The destination is a parking stop off the lane, so that the other vehicles can pass
      libsumo::Vehicle::setStop(vehicle_id, waypoint.edge, pos, waypoint.lane_index,
                                destination ? PARKING_DURATION : vehicle.wait_times[visit->waypoint],
                                destination ? libsumo::STOP_PARKING : libsumo::STOP_DEFAULT);
    } catch (const libsumo::TraCIException& ex) {
      warnings += " Cannot stop at waypoint " + std::to_string(visit->waypoint) + ": " + ex.what();
    }
  }
}

double ConnectedVehicleRouteRequests::routeLengthAhead(const std::string& vehicle_id, double limit) const {
  // Sums the edge lengths, as getDrivingDistance measures to the first occurrence of an edge, which is not the end of a
  // route that passes an edge repeatedly
  const auto route = libsumo::Vehicle::getRoute(vehicle_id);
  const int index = libsumo::Vehicle::getRouteIndex(vehicle_id);
  if (index < 0 || index >= static_cast<int>(route.size())) return 0.0;
  double length = 0.0;
  const double pos = libsumo::Vehicle::getLanePosition(vehicle_id);
  if (libsumo::Vehicle::getRoadID(vehicle_id) == route[static_cast<std::size_t>(index)] && pos != libsumo::INVALID_DOUBLE_VALUE) {
    length = std::max(0.0, edgeLength(route[static_cast<std::size_t>(index)]) - pos);
  }
  for (std::size_t i = static_cast<std::size_t>(index) + 1; i < route.size() && length < limit; ++i) {
    length += edgeLength(route[i]);
  }
  return length;
}

void ConnectedVehicleRouteRequests::extendLoop(const std::string& vehicle_id, VehicleState& vehicle) {
  if (vehicle.cycle.size() < 2) return;
  for (int extension = 0; extension < MAX_LOOP_EXTENSIONS && routeLengthAhead(vehicle_id, min_length_ahead_) < min_length_ahead_;
       ++extension) {
    const auto route = libsumo::Vehicle::getRoute(vehicle_id);
    const int index = libsumo::Vehicle::getRouteIndex(vehicle_id);
    if (index < 0 || route.empty() || route.back() != vehicle.cycle.front()) {
      RCLCPP_WARN(logger_,
                  "Cannot extend the loop of connected vehicle '%s': its route does not end at the last "
                  "waypoint",
                  vehicle_id.c_str());
      return;
    }
    // Append the loop, which starts with the last edge of the route; SUMO keeps the passed edges in front of the given
    // route, so the absolute index of the current edge is kept by adapting the offset to its new route index
    std::vector<std::string> extended(route.begin() + index, route.end());
    extended.insert(extended.end(), vehicle.cycle.begin() + 1, vehicle.cycle.end());
    const int64_t cycle_start = vehicle.route_offset + static_cast<int64_t>(route.size()) - 1;
    libsumo::Vehicle::setRoute(vehicle_id, extended);
    vehicle.route_offset += index - libsumo::Vehicle::getRouteIndex(vehicle_id);
    for (std::size_t k = 0; k < vehicle.cycle_indices.size(); ++k) {
      vehicle.visits.push_back(visit(vehicle, k, cycle_start + static_cast<int64_t>(vehicle.cycle_indices[k])));
    }
  }
}

void ConnectedVehicleRouteRequests::updateProgress(const std::string& vehicle_id, VehicleState& vehicle) {
  const int index = libsumo::Vehicle::getRouteIndex(vehicle_id);
  if (index < 0) return;
  const int64_t absolute = vehicle.route_offset + index;
  const std::string road = libsumo::Vehicle::getRoadID(vehicle_id);
  const double pos = libsumo::Vehicle::getLanePosition(vehicle_id);
  const bool stopped = (libsumo::Vehicle::getStopState(vehicle_id) & STOP_STATE_STOPPED) != 0;
  std::optional<libsumo::TraCINextStopData> stop;
  if (stopped) {
    const auto stops = libsumo::Vehicle::getStops(vehicle_id, 1);
    if (!stops.empty()) stop = stops.front();
  }

  while (!vehicle.visits.empty()) {
    const Visit& visit = vehicle.visits.front();
    const auto& waypoint = vehicle.waypoints[visit.waypoint];
    bool reached = absolute > visit.route_index;
    if (!reached && absolute == visit.route_index) {
      if (utils::isInternalEdge(road)) {
        reached = true;  // on the junction after the edge
      } else if (road == waypoint.edge && pos != libsumo::INVALID_DOUBLE_VALUE) {
        reached = pos >= waypoint.pos - POSITION_TOLERANCE;
      } else if (stop) {
        // parked, i.e. not on a lane, at the stop of this waypoint
        reached = libsumo::Lane::getEdgeID(stop->lane) == waypoint.edge &&
                  std::abs(stop->endPos - std::max(waypoint.pos, MIN_STOP_POSITION)) <= POSITION_TOLERANCE;
      }
    }
    if (!reached) break;
    RCLCPP_INFO(logger_, "Connected vehicle '%s' reached waypoint %zu", vehicle_id.c_str(), visit.waypoint);
    vehicle.last_reached = visit.waypoint;
    vehicle.visits.erase(vehicle.visits.begin());
  }
  vehicle.next_waypoint = vehicle.visits.empty() ? vehicle.waypoints.size() : vehicle.visits.front().waypoint;

  // Status: waiting at the stop of the waypoint reached last, or parked at the destination once its wait time is over
  const double now = libsumo::Simulation::getTime();
  if (!stopped) {
    vehicle.stopped_since.reset();
    vehicle.status = Status::RUNNING;
    return;
  }
  if (!vehicle.stopped_since) vehicle.stopped_since = now;
  const double wait = vehicle.last_reached ? std::max(0.0, vehicle.wait_times[*vehicle.last_reached]) : 0.0;
  vehicle.wait_end_time = *vehicle.stopped_since + wait;
  const bool at_destination = holdsAtDestination(vehicle.mode.value()) && vehicle.visits.empty();
  vehicle.status = at_destination && now >= vehicle.wait_end_time ? Status::SUCCEEDED : Status::WAITING;
}

bool ConnectedVehicleRouteRequests::request(const std::string& vehicle_id,
                                            const RouteRequest& route_request,
                                            const std::vector<std::string>& destinations,
                                            std::mt19937& rng,
                                            std::string& message) {
  VehicleState* vehicle = state(vehicle_id);
  if (vehicle == nullptr) {
    message = "Route requests are not enabled for this vehicle.";
    return false;
  }
  if (const auto error = validateRouteRequest(route_request)) {
    message = *error;
    return false;
  }

  // The new request replaces the current one only if it is accepted
  VehicleState next;
  next.vehicle_type = vehicle->vehicle_type;
  next.vehicle_class = vehicle->vehicle_class;
  next.mode = route_request.mode;
  try {
    const bool in_network = isInNetwork(vehicle_id);
    if (isWaypointMode(route_request.mode)) {
      const Network& net = network(vehicle->vehicle_class);
      std::vector<std::vector<MatchedWaypoint>> all_candidates;
      for (std::size_t i = 0; i < route_request.waypoints.size(); ++i) {
        const auto& point = route_request.waypoints[i];
        all_candidates.push_back(candidates(net, vehicle->vehicle_class, point.latitude, point.longitude, i));
      }
      std::optional<Start> start;
      if (in_network) start = currentStart(vehicle_id);
      next.waypoints = chooseCandidates(net, vehicle->vehicle_type, all_candidates, start);
      next.wait_times.assign(route_request.wait_times.begin(), route_request.wait_times.end());
      if (route_request.mode == RouteRequest::MODE_LOOP) {
        const Plan cycle = planCycle(net, vehicle->vehicle_type, next.waypoints);
        next.cycle = cycle.edges;
        next.cycle_indices = cycle.indices;
      }
    }
    if (in_network) {
      std::string warnings;
      apply(vehicle_id, next, destinations, rng, warnings);
      if (next.status == Status::FAILED) {
        // The vehicle was changed partially; it drives to random destinations
        message = next.message;
        *vehicle = std::move(next);
        return false;
      }
      message = "Route request accepted." + warnings;
    } else {
      next.needs_apply = true;
      next.status = Status::PLANNING;
      message = "Route request accepted; it is applied once the vehicle is in the network.";
    }
  } catch (const std::exception& ex) {
    message = ex.what();
    return false;
  }

  std::ostringstream description;
  description << routeRequestModeName(route_request.mode);
  for (std::size_t i = 0; i < next.waypoints.size(); ++i) {
    const auto& waypoint = next.waypoints[i];
    description << (i == 0 ? ": " : ", ") << waypoint.edge << "_" << waypoint.lane_index << "@" << std::fixed
                << std::setprecision(1) << waypoint.pos;
  }
  RCLCPP_INFO(logger_, "Connected vehicle '%s' accepted route request %s", vehicle_id.c_str(), description.str().c_str());
  *vehicle = std::move(next);
  return true;
}

bool ConnectedVehicleRouteRequests::cancel(const std::string& vehicle_id, std::string& message) {
  VehicleState* vehicle = state(vehicle_id);
  if (vehicle == nullptr) {
    message = "Route requests are not enabled for this vehicle.";
    return false;
  }
  if (!vehicle->mode) {
    message = "No route request is active; the vehicle drives to random destinations.";
    return false;
  }

  const bool changed_route = *vehicle->mode != RouteRequest::MODE_RANDOM_CONTINUOUS && !vehicle->needs_apply;
  VehicleState idle;
  idle.vehicle_type = vehicle->vehicle_type;
  idle.vehicle_class = vehicle->vehicle_class;
  *vehicle = std::move(idle);
  if (changed_route && isInNetwork(vehicle_id)) {
    try {
      const Start start = currentStart(vehicle_id);
      clearStops(vehicle_id);
      truncateRoute(vehicle_id, start);  // extended to random destinations in the next update
    } catch (const std::exception& ex) {
      RCLCPP_WARN(logger_, "Cannot reset the route of connected vehicle '%s': %s", vehicle_id.c_str(), ex.what());
    }
  }
  RCLCPP_INFO(logger_, "Connected vehicle '%s' canceled its route request", vehicle_id.c_str());
  message = "Route request canceled; the vehicle drives to random destinations.";
  return true;
}

std::string ConnectedVehicleRouteRequests::status(const std::string& vehicle_id) const {
  const VehicleState* vehicle = state(vehicle_id);
  if (vehicle == nullptr) return "status=UNAVAILABLE; message=Route requests are not enabled for this vehicle.";

  std::ostringstream status;
  status << std::fixed << std::setprecision(2) << "status=" << STATUS_NAMES.at(static_cast<std::size_t>(vehicle->status))
         << "; active=" << (vehicle->mode && vehicle->status != Status::FAILED ? "true" : "false");
  if (vehicle->mode) status << "; mode=" << routeRequestModeName(*vehicle->mode);
  if (vehicle->mode && isWaypointMode(*vehicle->mode)) {
    status << "; waypoint_count=" << vehicle->waypoints.size();
    if ((vehicle->status == Status::WAITING || vehicle->status == Status::SUCCEEDED) && vehicle->last_reached) {
      status << "; destination_waypoint=" << *vehicle->last_reached + 1;
    } else if (vehicle->next_waypoint < vehicle->waypoints.size()) {
      status << "; next_waypoint=" << vehicle->next_waypoint + 1;
    }
  }
  if (vehicle->mode && *vehicle->mode == RouteRequest::MODE_RANDOM && !vehicle->waypoints.empty()) {
    status << "; destination_edge=" << vehicle->waypoints.front().edge;
  }
  if (vehicle->status == Status::WAITING) {
    status << "; wait_remaining_s=" << std::max(0.0, vehicle->wait_end_time - libsumo::Simulation::getTime());
  }
  status << "; in_network=" << (isInNetwork(vehicle_id) ? "true" : "false");
  if (!vehicle->message.empty()) status << "; message=" << vehicle->message;
  return status.str();
}

bool ConnectedVehicleRouteRequests::update(const std::string& vehicle_id,
                                           const std::vector<std::string>& destinations,
                                           std::mt19937& rng) {
  VehicleState* vehicle = state(vehicle_id);
  if (vehicle == nullptr || !vehicle->mode || vehicle->status == Status::FAILED) return true;
  if (libsumo::Vehicle::getRouteIndex(vehicle_id) < 0) return false;  // not inserted yet

  if (vehicle->needs_apply) {
    std::string warnings;
    try {
      apply(vehicle_id, *vehicle, destinations, rng, warnings);
    } catch (const std::exception& ex) {
      vehicle->needs_apply = false;
      vehicle->status = Status::FAILED;
      vehicle->message = ex.what();
    }
    if (vehicle->status == Status::FAILED) {
      RCLCPP_WARN(logger_,
                  "Cannot apply the route request of connected vehicle '%s', it drives to random destinations: "
                  "%s",
                  vehicle_id.c_str(), vehicle->message.c_str());
      return true;
    }
    RCLCPP_INFO(logger_, "Applied the route request of connected vehicle '%s'%s", vehicle_id.c_str(), warnings.c_str());
  }

  if (*vehicle->mode == RouteRequest::MODE_RANDOM_CONTINUOUS) return true;
  if (*vehicle->mode == RouteRequest::MODE_LOOP) extendLoop(vehicle_id, *vehicle);
  updateProgress(vehicle_id, *vehicle);
  std::string warnings;
  addStops(vehicle_id, *vehicle, warnings);
  if (!warnings.empty()) {
    RCLCPP_WARN(logger_, "Connected vehicle '%s':%s", vehicle_id.c_str(), warnings.c_str());
  }
  return false;
}

void ConnectedVehicleRouteRequests::vehicleLeft(const std::string& vehicle_id) {
  VehicleState* vehicle = state(vehicle_id);
  if (vehicle == nullptr || !vehicle->mode || vehicle->status == Status::FAILED ||
      *vehicle->mode == RouteRequest::MODE_RANDOM_CONTINUOUS || vehicle->needs_apply) {
    return;
  }
  // Planned again from the next waypoint once the vehicle is respawned
  vehicle->needs_apply = true;
  vehicle->status = Status::PLANNING;
  vehicle->visits.clear();
  vehicle->route_offset = 0;
  vehicle->stopped_since.reset();
}

}  // namespace sumo_interface
