// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <sumo_interface/object_list_source.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <regex>
#include <stdexcept>

namespace sumo_interface {

namespace {

constexpr int CIRCLE_OUTLINE_NODES = 72;     // nodes of the polygon approximating a circular perception region
constexpr int PERCEPTION_REGION_ALPHA = 50;  // opacity of the filled perception regions in the SUMO GUI
constexpr double OUTLINE_WIDTH = 0.4;        // m
// The SUMO GUI draws roads between layers 2 and 5 and vehicles above all shapes. It draws shapes before roads with
// depth test, so translucent shapes above roads hide them: the translucent fill lies below the roads, the opaque
// outline and marker above them.
constexpr int PERCEPTION_REGION_FILL_LAYER = 1;
constexpr int PERCEPTION_REGION_OUTLINE_LAYER = 10;
constexpr int MARKER_LAYER = 11;
const std::string SHAPE_TYPE = "object_list_source";

/// Sets a CPM CartesianCoordinate (cm) from m, clamped to the out-of-range markers of the standard
void setCartesianCoordinate(etsi_its_cpm_ts_msgs::msg::CartesianCoordinate& coordinate, double meters) {
  using C = etsi_its_cpm_ts_msgs::msg::CartesianCoordinate;
  const double centimeters = std::round(meters * 100.0);
  coordinate.value = static_cast<int16_t>(
      std::clamp(centimeters, static_cast<double>(C::NEGATIVE_OUT_OF_RANGE), static_cast<double>(C::POSITIVE_OUT_OF_RANGE)));
}

/// Sets a CPM StandardLength12b (dm) from m, clamped to its range
void setStandardLength(etsi_its_cpm_ts_msgs::msg::StandardLength12b& length, double meters) {
  using L = etsi_its_cpm_ts_msgs::msg::StandardLength12b;
  const double decimeters = std::round(meters * 10.0);
  length.value = static_cast<uint16_t>(std::clamp(decimeters, static_cast<double>(L::MIN), static_cast<double>(L::MAX)));
}

std::string fillPolygonId(const std::string& source_name) { return source_name + "_perception_region"; }

std::string outlinePolygonId(const std::string& source_name) { return source_name + "_perception_region_outline"; }

libsumo::TraCIColor toSumoColor(const std::vector<int64_t>& rgba, int alpha) {
  return libsumo::TraCIColor(static_cast<int>(rgba.at(0)), static_cast<int>(rgba.at(1)), static_cast<int>(rgba.at(2)), alpha);
}

/// Shape in sumo_map of points given in a frame with the given pose in sumo_map
libsumo::TraCIPositionVector toSumoShape(const Pose2D& frame, const std::vector<Point2D>& points) {
  libsumo::TraCIPositionVector shape;
  for (const auto& point : points) {
    const Point2D in_map = fromFrame(frame, point);
    libsumo::TraCIPosition position;
    position.x = in_map.x;
    position.y = in_map.y;
    shape.value.push_back(position);
  }
  return shape;
}

/// Adds the translucent fill and the opaque outline of the perception region of a source with the given pose
void addPerceptionRegion(const ObjectListSource& source, const Pose2D& pose, const std::vector<int64_t>& color) {
  auto shape = toSumoShape(pose, source.perception_region.outline());
  libsumo::Polygon::add(fillPolygonId(source.name), shape, toSumoColor(color, PERCEPTION_REGION_ALPHA), true, SHAPE_TYPE,
                        PERCEPTION_REGION_FILL_LAYER);
  shape.value.push_back(shape.value.front());  // the outline is not closed automatically
  libsumo::Polygon::add(outlinePolygonId(source.name), shape, toSumoColor(color, static_cast<int>(color.at(3))), false,
                        SHAPE_TYPE, PERCEPTION_REGION_OUTLINE_LAYER, OUTLINE_WIDTH);
}

}  // namespace

Pose2D toFrame(const Pose2D& frame, const Pose2D& pose) {
  const double dx = pose.x - frame.x;
  const double dy = pose.y - frame.y;
  const double cos_yaw = std::cos(frame.yaw);
  const double sin_yaw = std::sin(frame.yaw);
  return Pose2D{cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy, utils::wrapToPi(pose.yaw - frame.yaw)};
}

Point2D fromFrame(const Pose2D& frame, const Point2D& point) {
  const double cos_yaw = std::cos(frame.yaw);
  const double sin_yaw = std::sin(frame.yaw);
  return Point2D{frame.x + cos_yaw * point.x - sin_yaw * point.y, frame.y + sin_yaw * point.x + cos_yaw * point.y};
}

bool PerceptionRegion::contains(double x, double y) const {
  if (shape == Shape::CIRCULAR) {
    return std::hypot(x, y) <= radius;
  }

  // Even-odd rule, also valid for non-convex polygons
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Point2D &a = polygon[i], &b = polygon[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

std::vector<Point2D> PerceptionRegion::outline() const {
  if (shape == Shape::POLYGONAL) return polygon;
  std::vector<Point2D> points;
  for (int i = 0; i < CIRCLE_OUTLINE_NODES; ++i) {
    const double angle = 2.0 * M_PI * i / CIRCLE_OUTLINE_NODES;
    points.push_back(Point2D{radius * std::cos(angle), radius * std::sin(angle)});
  }
  return points;
}

geometry_msgs::msg::Polygon PerceptionRegion::toPolygonMsg() const {
  geometry_msgs::msg::Polygon polygon;
  for (const auto& point : outline()) {
    geometry_msgs::msg::Point32 node;
    node.x = static_cast<float>(point.x);
    node.y = static_cast<float>(point.y);
    polygon.points.push_back(node);
  }
  return polygon;
}

std::optional<etsi_its_cpm_ts_msgs::msg::Shape> PerceptionRegion::toCpmShape(double yaw) const {
  using CpmShape = etsi_its_cpm_ts_msgs::msg::Shape;
  using CpmPolygon = etsi_its_cpm_ts_msgs::msg::PolygonalShape;
  // The shape reference point is left out: the reference position of the CPM, i.e. the source's position, is then the
  // shape's reference point.
  CpmShape cpm_shape;
  if (shape == Shape::CIRCULAR) {
    cpm_shape.choice = CpmShape::CHOICE_CIRCULAR;
    setStandardLength(cpm_shape.circular.radius, radius);
    return cpm_shape;
  }

  if (polygon.size() < CpmPolygon::POLYGON_MIN_SIZE || polygon.size() > CpmPolygon::POLYGON_MAX_SIZE) return std::nullopt;
  cpm_shape.choice = CpmShape::CHOICE_POLYGONAL;
  const double cos_yaw = std::cos(yaw), sin_yaw = std::sin(yaw);
  for (const auto& point : polygon) {
    etsi_its_cpm_ts_msgs::msg::CartesianPosition3d node;
    setCartesianCoordinate(node.x_coordinate, cos_yaw * point.x - sin_yaw * point.y);
    setCartesianCoordinate(node.y_coordinate, sin_yaw * point.x + cos_yaw * point.y);
    cpm_shape.polygonal.polygon.array.push_back(node);
  }
  return cpm_shape;
}

bool isValidSourceName(const std::string& name) {
  static const std::regex valid_name("[A-Za-z][A-Za-z0-9_]*");
  return std::regex_match(name, valid_name);
}

uint32_t defaultEtsiStationId(const std::string& name) { return static_cast<uint32_t>(std::hash<std::string>{}(name)); }

uint32_t toEtsiStationId(int64_t value) {
  if (value < 0 || value > static_cast<int64_t>(std::numeric_limits<uint32_t>::max())) {
    throw std::invalid_argument("the ETSI ITS station ID must lie within [0, 4294967295], got " + std::to_string(value));
  }
  return static_cast<uint32_t>(value);
}

bool spawnConnectedVehicle(const ObjectListSource& source, const rclcpp::Logger& logger) {
  // The dummy route only allows adding the vehicle; mapping it to the closest lane matching the spawn heading
  // (keepRoute=0) replaces the route by that lane's edge, which extendConnectedVehicleRoute then extends.
  if (!utils::addVehicleWithDummyRoute(source.name, source.vehicle_type, 0.0, logger)) {
    RCLCPP_ERROR(logger, "Could not add connected vehicle '%s': no edge accepts vehicle type '%s'", source.name.c_str(),
                 source.vehicle_type.c_str());
    return false;
  }
  try {
    libsumo::Vehicle::moveToXY(source.name, "", -1, source.pose.x, source.pose.y, source.pose.angle_deg, 0);
  } catch (const libsumo::TraCIException& ex) {
    RCLCPP_ERROR(logger, "Could not place connected vehicle '%s' at SUMO XY (%.2f, %.2f): %s", source.name.c_str(), source.pose.x,
                 source.pose.y, ex.what());
    libsumo::Vehicle::remove(source.name);
    return false;
  }
  RCLCPP_INFO(logger, "Spawned connected vehicle '%s' at SUMO XY (%.2f, %.2f), heading %.1f deg", source.name.c_str(),
              source.pose.x, source.pose.y, source.pose.angle_deg);
  return true;
}

std::vector<std::string> largestStronglyConnectedComponent(const std::map<std::string, std::vector<std::string>>& successors) {
  std::vector<std::string> names;
  std::map<std::string, int> index;
  for (const auto& entry : successors) {
    index.emplace(entry.first, static_cast<int>(names.size()));
    names.push_back(entry.first);
  }
  const int n = static_cast<int>(names.size());
  std::vector<std::vector<int>> forward(n), backward(n);
  for (const auto& [name, next_names] : successors) {
    const int node = index.at(name);
    for (const auto& next_name : next_names) {
      const auto next = index.find(next_name);
      if (next == index.end()) continue;
      forward[node].push_back(next->second);
      backward[next->second].push_back(node);
    }
  }

  // Kosaraju: order the nodes by the time a depth-first search finishes them, then collect the components by searching
  // the reversed graph from the nodes in reverse finishing order (iteratively, as the network may be large)
  std::vector<int> finished;
  finished.reserve(n);
  std::vector<bool> visited(n, false);
  for (int root = 0; root < n; ++root) {
    if (visited[root]) continue;
    visited[root] = true;
    std::vector<std::pair<int, std::size_t>> stack{{root, 0}};  // node and index of its next successor to search
    while (!stack.empty()) {
      const int node = stack.back().first;
      std::size_t& next = stack.back().second;
      if (next < forward[node].size()) {
        const int child = forward[node][next++];
        if (!visited[child]) {
          visited[child] = true;
          stack.emplace_back(child, 0);
        }
      } else {
        finished.push_back(node);
        stack.pop_back();
      }
    }
  }
  std::vector<int> component(n, -1);
  std::vector<int> sizes;
  for (auto root = finished.rbegin(); root != finished.rend(); ++root) {
    if (component[*root] >= 0) continue;
    const int id = static_cast<int>(sizes.size());
    sizes.push_back(0);
    component[*root] = id;
    std::vector<int> stack{*root};
    while (!stack.empty()) {
      const int node = stack.back();
      stack.pop_back();
      ++sizes[id];
      for (const int previous : backward[node]) {
        if (component[previous] < 0) {
          component[previous] = id;
          stack.push_back(previous);
        }
      }
    }
  }
  if (sizes.empty()) return {};

  const int largest = static_cast<int>(std::max_element(sizes.begin(), sizes.end()) - sizes.begin());
  std::vector<std::string> result;
  for (int node = 0; node < n; ++node) {
    if (component[node] == largest) result.push_back(names[node]);
  }
  return result;
}

std::map<std::string, std::vector<std::string>> edgeSuccessors(const std::string& vehicle_class) {
  const auto allows_class = [&vehicle_class](const std::string& lane_id) {
    return utils::laneAllowsVehicleClass(lane_id, vehicle_class);
  };
  std::map<std::string, std::vector<std::string>> successors;
  for (const auto& edge : libsumo::Edge::getIDList()) {
    if (utils::isInternalEdge(edge)) continue;
    bool usable = false;
    std::vector<std::string> next_edges;
    for (int lane = 0; lane < libsumo::Edge::getLaneNumber(edge); ++lane) {
      const std::string lane_id = edge + "_" + std::to_string(lane);
      if (!allows_class(lane_id)) continue;
      usable = true;
      for (const auto& link : libsumo::Lane::getLinks(lane_id)) {
        if (allows_class(link.approachedLane) && (link.approachedInternal.empty() || allows_class(link.approachedInternal))) {
          next_edges.push_back(libsumo::Lane::getEdgeID(link.approachedLane));
        }
      }
    }
    if (usable) successors.emplace(edge, std::move(next_edges));
  }
  return successors;
}

std::optional<std::vector<std::string>> routeToRandomEdge(const std::string& from,
                                                          const std::vector<std::string>& edges,
                                                          const std::string& vehicle_type,
                                                          std::mt19937& rng,
                                                          const std::function<bool(const std::string&)>& skip) {
  constexpr int MAX_ATTEMPTS = 20;
  if (edges.empty()) return std::nullopt;
  std::uniform_int_distribution<std::size_t> pick(0, edges.size() - 1);
  for (int attempt = 0; attempt < MAX_ATTEMPTS; ++attempt) {
    const std::string& to = edges[pick(rng)];
    if (to == from || skip(to)) continue;
    try {
      auto route = libsumo::Simulation::findRoute(from, to, vehicle_type).edges;
      if (!route.empty()) return route;
    } catch (const libsumo::TraCIException&) {
      // not reachable
    }
  }
  return std::nullopt;
}

bool extendConnectedVehicleRoute(const std::string& vehicle_id,
                                 const std::vector<std::string>& edges,
                                 std::mt19937& rng,
                                 double min_length_ahead) {
  if (edges.empty() || libsumo::Vehicle::getRouteIndex(vehicle_id) < 0) return true;  // not inserted yet

  constexpr int MAX_EXTENSIONS = 20;
  std::string vehicle_type;  // looked up only once the route needs an extension
  for (int extension = 0; extension < MAX_EXTENSIONS; ++extension) {
    const auto route = libsumo::Vehicle::getRoute(vehicle_id);
    const int route_index = libsumo::Vehicle::getRouteIndex(vehicle_id);
    const std::string& last_edge = route.back();
    const double length_ahead =
        libsumo::Vehicle::getDrivingDistance(vehicle_id, last_edge, libsumo::Lane::getLength(last_edge + "_0"));
    if (length_ahead != libsumo::INVALID_DOUBLE_VALUE && length_ahead >= min_length_ahead) return true;
    if (vehicle_type.empty()) vehicle_type = libsumo::Vehicle::getTypeID(vehicle_id);

    // Append the route from the end of the current route to a random destination that is not on it yet
    const auto path = routeToRandomEdge(last_edge, edges, vehicle_type, rng, [&](const std::string& edge) {
      return std::find(route.begin() + route_index, route.end(), edge) != route.end();
    });
    if (!path) return false;
    std::vector<std::string> extended(route.begin() + route_index, route.end());
    extended.insert(extended.end(), path->begin() + 1, path->end());
    try {
      libsumo::Vehicle::setRoute(vehicle_id, extended);
    } catch (const libsumo::TraCIException&) {
      // try another destination
    }
  }
  return false;
}

void drawRoadsideUnit(const ObjectListSource& source, const std::vector<int64_t>& color) {
  const Pose2D& pose = source.pose_in_map;
  addPerceptionRegion(source, pose, color);
  // Arrow from the position of the roadside unit along the x axis of its frame, to show its yaw
  libsumo::Polygon::add(source.name + "_x_axis", toSumoShape(pose, {{0.0, -1.0}, {6.0, 0.0}, {0.0, 1.0}}),
                        toSumoColor(color, static_cast<int>(color.at(3))), true, SHAPE_TYPE, MARKER_LAYER);
  if (!libsumo::POI::add(source.name, pose.x, pose.y, toSumoColor(color, static_cast<int>(color.at(3))), SHAPE_TYPE, MARKER_LAYER,
                         "", 3.0, 3.0)) {
    throw libsumo::TraCIException("a POI with ID '" + source.name + "' already exists");
  }
}

void drawConnectedVehicleRegion(const ObjectListSource& source, const Pose2D& vehicle_pose, const std::vector<int64_t>& color) {
  addPerceptionRegion(source, vehicle_pose, color);
  // SUMO moves and rotates the polygons with the vehicle and removes them when the vehicle leaves the network
  for (const auto& polygon_id : {fillPolygonId(source.name), outlinePolygonId(source.name)}) {
    libsumo::Polygon::addDynamics(polygon_id, source.name, {}, {}, false, true);
  }
}

void removeConnectedVehicleRegion(const ObjectListSource& source) {
  const auto polygon_ids = libsumo::Polygon::getIDList();
  for (const auto& polygon_id : {fillPolygonId(source.name), outlinePolygonId(source.name)}) {
    if (std::find(polygon_ids.begin(), polygon_ids.end(), polygon_id) != polygon_ids.end()) {
      libsumo::Polygon::remove(polygon_id);
    }
  }
}

}  // namespace sumo_interface
