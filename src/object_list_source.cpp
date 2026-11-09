#include <sumo_interface/object_list_source.hpp>

#include <algorithm>
#include <cmath>
#include <regex>

namespace sumo_interface {

namespace {

constexpr int CIRCLE_OUTLINE_NODES = 72;      // nodes of the polygon approximating a circular perception region
constexpr int PERCEPTION_REGION_ALPHA = 50;   // opacity of the filled perception regions in the SUMO GUI
constexpr double OUTLINE_WIDTH = 0.4;         // m
// The SUMO GUI draws roads between layers 2 and 5 and vehicles above all shapes. It draws shapes before roads with
// depth test, so translucent shapes above roads hide them: the translucent fill lies below the roads, the opaque
// outline and marker above them.
constexpr int PERCEPTION_REGION_FILL_LAYER = 1;
constexpr int PERCEPTION_REGION_OUTLINE_LAYER = 10;
constexpr int MARKER_LAYER = 11;
const std::string SHAPE_TYPE = "object_list_source";

std::string fillPolygonId(const std::string &source_name) {
  return source_name + "_perception_region";
}

std::string outlinePolygonId(const std::string &source_name) {
  return source_name + "_perception_region_outline";
}

libsumo::TraCIColor toSumoColor(const std::vector<int64_t> &rgba, int alpha) {
  return libsumo::TraCIColor(static_cast<int>(rgba.at(0)), static_cast<int>(rgba.at(1)), static_cast<int>(rgba.at(2)), alpha);
}

/// Shape in sumo_map of points given in a frame with the given pose in sumo_map
libsumo::TraCIPositionVector toSumoShape(const Pose2D &frame, const std::vector<Point2D> &points) {
  libsumo::TraCIPositionVector shape;
  for (const auto &point : points) {
    const Point2D in_map = fromFrame(frame, point);
    libsumo::TraCIPosition position;
    position.x = in_map.x;
    position.y = in_map.y;
    shape.value.push_back(position);
  }
  return shape;
}

/// Adds the translucent fill and the opaque outline of the perception region of a source with the given pose
void addPerceptionRegion(const ObjectListSource &source, const Pose2D &pose, const std::vector<int64_t> &color) {
  auto shape = toSumoShape(pose, source.perception_region.outline());
  libsumo::Polygon::add(fillPolygonId(source.name), shape, toSumoColor(color, PERCEPTION_REGION_ALPHA), true, SHAPE_TYPE,
                        PERCEPTION_REGION_FILL_LAYER);
  shape.value.push_back(shape.value.front());  // the outline is not closed automatically
  libsumo::Polygon::add(outlinePolygonId(source.name), shape, toSumoColor(color, static_cast<int>(color.at(3))), false,
                        SHAPE_TYPE, PERCEPTION_REGION_OUTLINE_LAYER, OUTLINE_WIDTH);
}

}  // namespace

Pose2D toFrame(const Pose2D &frame, const Pose2D &pose) {
  const double dx = pose.x - frame.x;
  const double dy = pose.y - frame.y;
  const double cos_yaw = std::cos(frame.yaw);
  const double sin_yaw = std::sin(frame.yaw);
  return Pose2D{cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy, utils::wrapToPi(pose.yaw - frame.yaw)};
}

Point2D fromFrame(const Pose2D &frame, const Point2D &point) {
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
  const std::size_t n = std::min(polygon_x.size(), polygon_y.size());
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon_x[i], yi = polygon_y[i];
    const double xj = polygon_x[j], yj = polygon_y[j];
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

std::vector<Point2D> PerceptionRegion::outline() const {
  std::vector<Point2D> points;
  if (shape == Shape::CIRCULAR) {
    for (int i = 0; i < CIRCLE_OUTLINE_NODES; ++i) {
      const double angle = 2.0 * M_PI * i / CIRCLE_OUTLINE_NODES;
      points.push_back(Point2D{radius * std::cos(angle), radius * std::sin(angle)});
    }
  } else {
    for (std::size_t i = 0; i < std::min(polygon_x.size(), polygon_y.size()); ++i) {
      points.push_back(Point2D{polygon_x[i], polygon_y[i]});
    }
  }
  return points;
}

bool isValidSourceName(const std::string &name) {
  static const std::regex valid_name("[A-Za-z][A-Za-z0-9_]*");
  return std::regex_match(name, valid_name);
}

bool spawnConnectedVehicle(const ObjectListSource &source, const rclcpp::Logger &logger) {
  // The dummy route only allows adding the vehicle; mapping it to the closest lane matching the spawn heading
  // (keepRoute=0) replaces the route by that lane's edge, which extendConnectedVehicleRoute then extends.
  if (!utils::addVehicleWithDummyRoute(source.name, source.vehicle_type, 0.0, logger)) {
    RCLCPP_ERROR(logger, "Could not add connected vehicle '%s': no edge accepts vehicle type '%s'",
                 source.name.c_str(), source.vehicle_type.c_str());
    return false;
  }
  try {
    libsumo::Vehicle::moveToXY(source.name, "", -1, source.pose.x, source.pose.y, source.pose.angle_deg, 0);
  } catch (const libsumo::TraCIException &ex) {
    RCLCPP_ERROR(logger, "Could not place connected vehicle '%s' at SUMO XY (%.2f, %.2f): %s", source.name.c_str(),
                 source.pose.x, source.pose.y, ex.what());
    libsumo::Vehicle::remove(source.name);
    return false;
  }
  RCLCPP_INFO(logger, "Spawned connected vehicle '%s' at SUMO XY (%.2f, %.2f), heading %.1f deg", source.name.c_str(),
              source.pose.x, source.pose.y, source.pose.angle_deg);
  return true;
}

bool extendConnectedVehicleRoute(const std::string &vehicle_id, const std::vector<std::string> &edges, std::mt19937 &rng) {
  const auto route = libsumo::Vehicle::getRoute(vehicle_id);
  const int route_index = libsumo::Vehicle::getRouteIndex(vehicle_id);
  if (route_index < 0 || route_index + 2 < static_cast<int>(route.size()) || edges.empty()) {
    return true;  // not inserted yet, or enough route ahead
  }

  constexpr int MAX_ATTEMPTS = 20;
  std::uniform_int_distribution<std::size_t> pick(0, edges.size() - 1);
  for (int attempt = 0; attempt < MAX_ATTEMPTS; ++attempt) {
    const std::string &target = edges[pick(rng)];
    if (std::find(route.begin() + route_index, route.end(), target) != route.end()) continue;
    try {
      libsumo::Vehicle::changeTarget(vehicle_id, target);
      return true;
    } catch (const std::exception &) {
      // target not reachable from the current edge, try another one
    }
  }
  return false;
}

void drawRoadsideUnit(const ObjectListSource &source, const std::vector<int64_t> &color) {
  const Pose2D &pose = source.pose_in_map;
  addPerceptionRegion(source, pose, color);
  // Arrow from the position of the roadside unit along the x axis of its frame, to show its yaw
  libsumo::Polygon::add(source.name + "_x_axis", toSumoShape(pose, {{0.0, -1.0}, {6.0, 0.0}, {0.0, 1.0}}),
                        toSumoColor(color, static_cast<int>(color.at(3))), true, SHAPE_TYPE, MARKER_LAYER);
  if (!libsumo::POI::add(source.name, pose.x, pose.y, toSumoColor(color, static_cast<int>(color.at(3))), SHAPE_TYPE,
                         MARKER_LAYER, "", 3.0, 3.0)) {
    throw libsumo::TraCIException("a POI with ID '" + source.name + "' already exists");
  }
}

void drawConnectedVehicleRegion(const ObjectListSource &source, const Pose2D &vehicle_pose,
                                const std::vector<int64_t> &color) {
  addPerceptionRegion(source, vehicle_pose, color);
  // SUMO moves and rotates the polygons with the vehicle and removes them when the vehicle leaves the network
  for (const auto &polygon_id : {fillPolygonId(source.name), outlinePolygonId(source.name)}) {
    libsumo::Polygon::addDynamics(polygon_id, source.name, {}, {}, false, true);
  }
}

void removeConnectedVehicleRegion(const ObjectListSource &source) {
  const auto polygon_ids = libsumo::Polygon::getIDList();
  for (const auto &polygon_id : {fillPolygonId(source.name), outlinePolygonId(source.name)}) {
    if (std::find(polygon_ids.begin(), polygon_ids.end(), polygon_id) != polygon_ids.end()) {
      libsumo::Polygon::remove(polygon_id);
    }
  }
}

}  // namespace sumo_interface
