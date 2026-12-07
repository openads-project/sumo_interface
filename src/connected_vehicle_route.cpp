#include <sumo_interface/connected_vehicle_route.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>

#include <libsumo/libsumo.h>
#include <tf2/LinearMath/Quaternion.h>

namespace sumo_interface {

namespace {

using route_planning_msgs::msg::LaneBoundary;
using route_planning_msgs::msg::LaneElement;
using route_planning_msgs::msg::RegulatoryElement;
using route_planning_msgs::msg::Route;
using route_planning_msgs::msg::RouteElement;

constexpr char ROUTE_FRAME_ID[] = "sumo_map";
constexpr double LANE_PLANNING_LOOKAHEAD = 200.0;  // m of SUMO route beyond the published route used to plan the lanes
constexpr double MAX_LANE_CHANGE_SPACING = 30.0;   // m between consecutive lane changes of the suggested lane
constexpr double TURN_SIGNAL_DISTANCE = 30.0;      // m before a junction from which a turn is signaled
constexpr int MAX_EDGES_BEHIND = 5;
constexpr std::size_t MAX_VIA_LANES = 10;
constexpr int UNREACHABLE = std::numeric_limits<int>::max() / 4;

bool isInternal(const std::string &id) {
  return !id.empty() && id.front() == ':';
}

bool contains(const std::vector<std::string> &values, const std::string &value) {
  return std::find(values.begin(), values.end(), value) != values.end();
}

/// Predicate for finding a lane by its ID
auto hasId(const std::string &id) {
  return [&id](const auto *lane) { return lane->id == id; };
}

geometry_msgs::msg::Point toPoint(const Point2D &point) {
  geometry_msgs::msg::Point result;
  result.x = point.x;
  result.y = point.y;
  return result;
}

/// Point at a lateral offset from a pose, positive to the left
Point2D lateralPoint(const Pose2D &pose, double offset) {
  return Point2D{pose.x - std::sin(pose.yaw) * offset, pose.y + std::cos(pose.yaw) * offset};
}

uint8_t speedLimitKmh(double max_speed) {
  const double kmh = std::round(max_speed * 3.6);
  if (!std::isfinite(kmh) || kmh <= 0.0) return LaneElement::SPEED_LIMIT_UNKNOWN;
  return static_cast<uint8_t>(std::min(kmh, 254.0));  // 255 means unlimited
}

}  // namespace

double requiredRouteLengthAhead(const RouteConfig &config) {
  return config.length_ahead + LANE_PLANNING_LOOKAHEAD;
}

double polylineLength(const std::vector<Point2D> &polyline) {
  double length = 0.0;
  for (std::size_t i = 1; i < polyline.size(); ++i) {
    length += std::hypot(polyline[i].x - polyline[i - 1].x, polyline[i].y - polyline[i - 1].y);
  }
  return length;
}

std::vector<double> cumulativeLengths(const std::vector<Point2D> &polyline) {
  std::vector<double> lengths;
  lengths.reserve(polyline.size());
  double length = 0.0;
  for (std::size_t i = 0; i < polyline.size(); ++i) {
    if (i > 0) length += std::hypot(polyline[i].x - polyline[i - 1].x, polyline[i].y - polyline[i - 1].y);
    lengths.push_back(length);
  }
  return lengths;
}

Pose2D poseOnPolyline(const std::vector<Point2D> &polyline, double offset) {
  return poseOnPolyline(polyline, cumulativeLengths(polyline), offset);
}

Pose2D poseOnPolyline(const std::vector<Point2D> &polyline, const std::vector<double> &cumulative_lengths,
                      double offset) {
  if (polyline.empty() || cumulative_lengths.size() != polyline.size()) return Pose2D{};
  const double distance = std::max(0.0, offset);
  // Whether segment (i - 1, i) has a direction; shorter segments than 1e-9 m are skipped
  const auto direction = [&polyline](std::size_t i, double &dx, double &dy) {
    dx = polyline[i].x - polyline[i - 1].x;
    dy = polyline[i].y - polyline[i - 1].y;
    return std::hypot(dx, dy) >= 1e-9;
  };
  double dx = 0.0, dy = 0.0;
  // The first segment (i - 1, i) that reaches the distance, or the first one with a direction after it
  for (auto i = static_cast<std::size_t>(
         std::lower_bound(cumulative_lengths.begin() + 1, cumulative_lengths.end(), distance) - cumulative_lengths.begin());
       i < polyline.size(); ++i) {
    if (!direction(i, dx, dy)) continue;
    const double length = cumulative_lengths[i] - cumulative_lengths[i - 1];
    const double fraction = std::clamp((distance - cumulative_lengths[i - 1]) / length, 0.0, 1.0);
    return Pose2D{polyline[i - 1].x + fraction * dx, polyline[i - 1].y + fraction * dy, std::atan2(dy, dx)};
  }
  // Beyond the end: the end of the last segment with a direction
  for (std::size_t i = polyline.size(); i-- > 1;) {
    if (direction(i, dx, dy)) return Pose2D{polyline[i].x, polyline[i].y, std::atan2(dy, dx)};
  }
  return Pose2D{polyline.front().x, polyline.front().y, 0.0};
}

std::vector<LanePlanStep> planLanes(const std::vector<EdgeLanes> &edges, int entry_lane) {
  const std::size_t n = edges.size();
  if (n == 0 || entry_lane < 0 || entry_lane >= edges.front().lane_count) return {};

  // keep[i][l]: lane changes needed to the end when leaving edge i in lane l; cost[i][l]: when entering it in lane l
  std::vector<std::vector<int>> keep(n), cost(n);
  for (std::size_t i = n; i-- > 0;) {
    const int lanes = edges[i].lane_count;
    keep[i].assign(lanes, i + 1 == n ? 0 : UNREACHABLE);
    if (i + 1 < n) {
      for (int l = 0; l < lanes && l < static_cast<int>(edges[i].targets.size()); ++l) {
        for (const int target : edges[i].targets[l]) {
          if (target >= 0 && target < edges[i + 1].lane_count) keep[i][l] = std::min(keep[i][l], cost[i + 1][target]);
        }
      }
    }
    cost[i].assign(lanes, UNREACHABLE);
    for (int l = 0; l < lanes; ++l) {
      for (int k = 0; k < lanes; ++k) {
        if (keep[i][k] < UNREACHABLE) cost[i][l] = std::min(cost[i][l], std::abs(l - k) + keep[i][k]);
      }
    }
  }

  std::vector<LanePlanStep> plan;
  int lane = entry_lane;
  for (std::size_t i = 0; i < n && cost[i][lane] < UNREACHABLE; ++i) {
    LanePlanStep step;
    step.entry = lane;
    step.exit = lane;
    if (keep[i][lane] > cost[i][lane]) {
      // change to the lane that needs the fewest lane changes in total, preferring the closest one
      int best = -1;
      for (int k = 0; k < edges[i].lane_count; ++k) {
        if (keep[i][k] >= UNREACHABLE) continue;
        const int changes = std::abs(lane - k) + keep[i][k];
        const int best_changes = best < 0 ? UNREACHABLE : std::abs(lane - best) + keep[i][best];
        if (changes < best_changes || (changes == best_changes && std::abs(lane - k) < std::abs(lane - best))) best = k;
      }
      step.exit = best;
    }
    if (i + 1 < n && step.exit < static_cast<int>(edges[i].targets.size())) {
      const auto &targets = edges[i].targets[step.exit];
      for (std::size_t t = 0; t < targets.size(); ++t) {
        const int target = targets[t];
        if (target < 0 || target >= edges[i + 1].lane_count) continue;
        if (step.target < 0 || cost[i + 1][target] < cost[i + 1][step.target]) {
          step.target = target;
          step.target_link = static_cast<int>(t);
        }
      }
    }
    plan.push_back(step);
    if (step.target < 0) break;
    lane = step.target;
  }
  return plan;
}

std::optional<LinkRegulation> regulationOfLinkState(char state) {
  switch (state) {
    case 'G':  // green, major or minor
    case 'g':
      return LinkRegulation{RegulatoryElement::TYPE_TRAFFIC_LIGHT, RegulatoryElement::META_VALUE_MOVEMENT_ALLOWED, true};
    case 'Y':  // yellow, red, red-yellow
    case 'y':
    case 'r':
    case 'u':
      return LinkRegulation{RegulatoryElement::TYPE_TRAFFIC_LIGHT, RegulatoryElement::META_VALUE_MOVEMENT_RESTRICTED, true};
    case 'M':  // major link
      return LinkRegulation{RegulatoryElement::TYPE_RIGHT_OF_WAY, RegulatoryElement::META_VALUE_UNKNOWN, false};
    case 'm':  // minor link, equal priority (right before left), zipper, traffic light off and blinking
    case '=':
    case 'Z':
    case 'o':
      return LinkRegulation{RegulatoryElement::TYPE_YIELD, RegulatoryElement::META_VALUE_MOVEMENT_RESTRICTED, false};
    case 's':  // stop, all-way stop
    case 'w':
      return LinkRegulation{RegulatoryElement::TYPE_STOP, RegulatoryElement::META_VALUE_MOVEMENT_RESTRICTED, false};
    default:  // traffic light off without signal, dead end
      return std::nullopt;
  }
}

uint8_t turnSignalOfLinkDirection(const std::string &direction) {
  if (direction == "l" || direction == "L" || direction == "t") return LaneElement::SUGGESTED_TURN_SIGNAL_LEFT;
  if (direction == "r" || direction == "R") return LaneElement::SUGGESTED_TURN_SIGNAL_RIGHT;
  return LaneElement::SUGGESTED_TURN_SIGNAL_NONE;
}

uint8_t laneBoundaryType(bool crossing_from_left_allowed, bool crossing_from_right_allowed) {
  if (crossing_from_left_allowed && crossing_from_right_allowed) return LaneBoundary::TYPE_CROSSING_ALLOWED;
  if (crossing_from_left_allowed) return LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_LEFT;
  if (crossing_from_right_allowed) return LaneBoundary::TYPE_CROSSING_ALLOWED_FROM_RIGHT;
  return LaneBoundary::TYPE_CROSSING_RESTRICTED;
}

/// Part of the lane path of a route: the drivable lanes of an edge or one internal lane through a junction
struct ConnectedVehicleRouteBuilder::Segment {
  bool junction = false;
  std::vector<const Lane *> lanes;    ///< drivable lanes from right to left, or the internal lane
  int entry = 0;                      ///< lane in which the path enters the segment
  int exit = 0;                       ///< lane in which the path leaves the segment
  double length = 0.0;                ///< length of the entry lane, along which the segment is sampled
  double lane_change_start = 0.0;     ///< offset from which the suggested lane may change
  std::vector<double> lane_changes;   ///< offsets at which the suggested lane changes by one lane towards exit
  std::optional<Link> link;           ///< edges: link of the exit lane towards the next edge
  std::string direction;              ///< junctions: direction of their link
  std::vector<int> following;         ///< per lane: continuing lane in the next segment, -1 if none

  int suggestedLane(double offset) const {
    const int passed = static_cast<int>(std::count_if(lane_changes.begin(), lane_changes.end(),
                                                      [offset](double change) { return change <= offset; }));
    return entry + (exit > entry ? passed : -passed);
  }
};

ConnectedVehicleRouteBuilder::ConnectedVehicleRouteBuilder(const RouteConfig &config) : config_(config) {}

const ConnectedVehicleRouteBuilder::Lane &ConnectedVehicleRouteBuilder::lane(const std::string &lane_id) {
  const auto cached = lanes_.find(lane_id);
  if (cached != lanes_.end()) return cached->second;

  Lane lane;
  lane.id = lane_id;
  lane.edge = libsumo::Lane::getEdgeID(lane_id);
  if (!isInternal(lane_id)) {
    try {
      lane.index = std::stoi(lane_id.substr(lane_id.rfind('_') + 1));
    } catch (const std::exception &) {
      lane.index = 0;
    }
  }
  for (const auto &position : libsumo::Lane::getShape(lane_id).value) lane.shape.push_back(Point2D{position.x, position.y});
  lane.cumulative_lengths = cumulativeLengths(lane.shape);
  lane.length = libsumo::Lane::getLength(lane_id);
  lane.width = libsumo::Lane::getWidth(lane_id);
  lane.max_speed = libsumo::Lane::getMaxSpeed(lane_id);
  lane.allowed = libsumo::Lane::getAllowed(lane_id);
  lane.disallowed = libsumo::Lane::getDisallowed(lane_id);
  lane.change_left = libsumo::Lane::getChangePermissions(lane_id, libsumo::LANECHANGE_LEFT);
  lane.change_right = libsumo::Lane::getChangePermissions(lane_id, libsumo::LANECHANGE_RIGHT);
  for (const auto &connection : libsumo::Lane::getLinks(lane_id)) {
    Link link;
    link.to_lane = connection.approachedLane;
    link.direction = connection.direction;
    // Internal lanes from the via lane of the connection to the lane it leads to
    std::string via = connection.approachedInternal;
    while (isInternal(via) && link.via_lanes.size() < MAX_VIA_LANES && !contains(link.via_lanes, via)) {
      link.via_lanes.push_back(via);
      const auto next = libsumo::Lane::getLinks(via);
      if (next.empty()) break;
      via = isInternal(next.front().approachedInternal) ? next.front().approachedInternal : next.front().approachedLane;
    }
    lane.links.push_back(std::move(link));
  }
  return lanes_.emplace(lane_id, std::move(lane)).first->second;
}

bool ConnectedVehicleRouteBuilder::allows(const Lane &lane, const std::string &vehicle_class) const {
  return lane.allowed.empty() ? !contains(lane.disallowed, vehicle_class) : contains(lane.allowed, vehicle_class);
}

const std::vector<const ConnectedVehicleRouteBuilder::Lane *> &ConnectedVehicleRouteBuilder::drivableLanes(
  const std::string &edge, const std::string &vehicle_class) {
  const std::string key = edge + '\n' + vehicle_class;
  const auto cached = drivable_lanes_.find(key);
  if (cached != drivable_lanes_.end()) return cached->second;

  std::vector<const Lane *> drivable;
  for (int index = 0; index < libsumo::Edge::getLaneNumber(edge); ++index) {
    const Lane &candidate = lane(edge + "_" + std::to_string(index));
    if (allows(candidate, vehicle_class)) drivable.push_back(&candidate);
  }
  return drivable_lanes_.emplace(key, std::move(drivable)).first->second;
}

std::string ConnectedVehicleRouteBuilder::trafficLightOfLink(const std::string &from_lane, const Link &link) {
  const auto key = [](const std::string &from, const std::string &via, const std::string &to) {
    return from + '\n' + via + '\n' + to;
  };
  if (!traffic_lights_) {
    traffic_lights_.emplace();
    for (const auto &tls : libsumo::TrafficLight::getIDList()) {
      for (const auto &signal_links : libsumo::TrafficLight::getControlledLinks(tls)) {
        for (const auto &controlled : signal_links) {
          (*traffic_lights_)[key(controlled.fromLane, controlled.viaLane, controlled.toLane)] = tls;
        }
      }
    }
  }
  const auto found = traffic_lights_->find(key(from_lane, link.via_lanes.empty() ? "" : link.via_lanes.front(), link.to_lane));
  return found != traffic_lights_->end() ? found->second : "";
}

Route ConnectedVehicleRouteBuilder::build(const std::string &vehicle_id, const builtin_interfaces::msg::Time &stamp,
                                          const rclcpp::Duration &clock_offset) {
  const std::string vehicle_class = libsumo::VehicleType::getVehicleClass(libsumo::Vehicle::getTypeID(vehicle_id));
  const auto route_edges = libsumo::Vehicle::getRoute(vehicle_id);
  const int route_index = libsumo::Vehicle::getRouteIndex(vehicle_id);
  const std::string vehicle_lane_id = libsumo::Vehicle::getLaneID(vehicle_id);
  if (vehicle_lane_id.empty() || route_index < 0 || route_index >= static_cast<int>(route_edges.size())) {
    throw std::runtime_error("the vehicle is not on a lane of its route");
  }
  const bool on_junction = isInternal(vehicle_lane_id);
  const Lane &vehicle_lane = lane(vehicle_lane_id);
  // Positions on lanes refer to their SUMO length, which may differ from the length of their shape
  const double vehicle_offset = vehicle_lane.length > 0.0
                                  ? libsumo::Vehicle::getLanePosition(vehicle_id) * vehicle_lane.shapeLength() / vehicle_lane.length
                                  : 0.0;
  const double odometer = libsumo::Vehicle::getDistance(vehicle_id);

  const auto junctionSegment = [this](const std::string &lane_id, const std::string &direction) {
    Segment segment;
    segment.junction = true;
    segment.lanes = {&lane(lane_id)};
    segment.length = segment.lanes.front()->shapeLength();
    segment.direction = direction;
    return segment;
  };

  // --- Path ahead: on a junction, its remaining internal lanes, then the edges of the route with planned lanes ---
  std::vector<Segment> ahead;
  std::string entry_lane_id = vehicle_lane_id;
  std::size_t first_edge = static_cast<std::size_t>(route_index);
  if (on_junction) {
    std::string lane_id = vehicle_lane_id;
    while (isInternal(lane_id) && ahead.size() < MAX_VIA_LANES) {
      ahead.push_back(junctionSegment(lane_id, ""));
      const auto &links = lane(lane_id).links;
      if (links.empty()) throw std::runtime_error("the junction lane " + lane_id + " has no successor");
      lane_id = links.front().via_lanes.empty() ? links.front().to_lane : links.front().via_lanes.front();
    }
    entry_lane_id = lane_id;
    const auto edge = std::find(route_edges.begin() + route_index, route_edges.end(), lane(lane_id).edge);
    if (edge == route_edges.end()) throw std::runtime_error("the junction does not lead along the route");
    first_edge = static_cast<std::size_t>(edge - route_edges.begin());
  }

  std::vector<std::vector<const Lane *>> edge_lanes;          // drivable lanes per edge, right to left
  std::vector<std::vector<std::vector<const Link *>>> edge_links;  // per edge and lane: links to the next edge
  std::vector<EdgeLanes> plan_input;
  double length_ahead = on_junction ? 0.0 : -vehicle_offset;
  for (std::size_t i = first_edge; i < route_edges.size() && length_ahead < requiredRouteLengthAhead(config_); ++i) {
    const auto &drivable = drivableLanes(route_edges[i], vehicle_class);
    if (drivable.empty()) break;
    length_ahead += drivable.front()->shapeLength();
    edge_lanes.push_back(drivable);
  }
  for (std::size_t i = 0; i < edge_lanes.size(); ++i) {
    EdgeLanes edge;
    edge.lane_count = static_cast<int>(edge_lanes[i].size());
    edge.targets.resize(edge_lanes[i].size());
    edge_links.emplace_back(edge_lanes[i].size());
    if (i + 1 < edge_lanes.size()) {
      const auto &next = edge_lanes[i + 1];
      for (std::size_t l = 0; l < edge_lanes[i].size(); ++l) {
        // straight links first, as they are preferred among equally good links
        for (const bool straight : {true, false}) {
          for (const auto &link : edge_lanes[i][l]->links) {
            const auto target = std::find_if(next.begin(), next.end(), hasId(link.to_lane));
            if (target == next.end() || (link.direction == "s") != straight) continue;
            edge.targets[l].push_back(static_cast<int>(target - next.begin()));
            edge_links[i][l].push_back(&link);
          }
        }
      }
    }
    plan_input.push_back(std::move(edge));
  }
  if (edge_lanes.empty()) throw std::runtime_error("the route has no drivable lane ahead");
  const auto entry = std::find(edge_lanes.front().begin(), edge_lanes.front().end(), &lane(entry_lane_id));
  if (entry == edge_lanes.front().end()) throw std::runtime_error("the vehicle is not on a drivable lane of its route");
  const auto plan = planLanes(plan_input, static_cast<int>(entry - edge_lanes.front().begin()));
  if (plan.empty()) throw std::runtime_error("no lanes lead along the route");

  for (std::size_t i = 0; i < plan.size(); ++i) {
    Segment segment;
    segment.lanes = edge_lanes[i];
    segment.entry = plan[i].entry;
    segment.exit = plan[i].exit;
    segment.length = segment.lanes[segment.entry]->shapeLength();
    segment.lane_change_start = i == 0 && !on_junction ? vehicle_offset : 0.0;
    if (plan[i].target >= 0) segment.link = *edge_links[i][segment.exit][plan[i].target_link];
    ahead.push_back(segment);
    if (segment.link) {
      for (const auto &via : segment.link->via_lanes) ahead.push_back(junctionSegment(via, segment.link->direction));
    }
  }

  // --- Path behind: the lanes of the previous edges of the route that lead to the vehicle's lane ---
  std::vector<Segment> behind;  // reversed
  std::string first_lane_id = vehicle_lane_id;
  double missing_behind = config_.length_behind - vehicle_offset;
  for (int i = on_junction ? route_index : route_index - 1, count = 0;
       missing_behind > 0.0 && i >= 0 && count < MAX_EDGES_BEHIND; --i, ++count) {
    const auto &drivable = drivableLanes(route_edges[i], vehicle_class);
    bool found = false;
    for (std::size_t l = 0; l < drivable.size() && !found; ++l) {
      for (const auto &link : drivable[l]->links) {
        auto vias_end = link.via_lanes.end();
        if (isInternal(first_lane_id)) {
          vias_end = std::find(link.via_lanes.begin(), link.via_lanes.end(), first_lane_id);
          if (vias_end == link.via_lanes.end()) continue;
          for (auto &segment : ahead) {  // the junction the vehicle is on belongs to this link
            if (!segment.junction) break;
            segment.direction = link.direction;
          }
        } else if (link.to_lane != first_lane_id) {
          continue;
        }
        for (auto via = std::make_reverse_iterator(vias_end); via != link.via_lanes.rend(); ++via) {
          behind.push_back(junctionSegment(*via, link.direction));
          missing_behind -= behind.back().length;
        }
        Segment segment;
        segment.lanes = drivable;
        segment.entry = segment.exit = static_cast<int>(l);
        segment.length = drivable[l]->shapeLength();
        segment.link = link;
        behind.push_back(segment);
        missing_behind -= segment.length;
        first_lane_id = drivable[l]->id;
        found = true;
        break;
      }
    }
    if (!found) break;
  }

  std::vector<Segment> segments(behind.rbegin(), behind.rend());
  const std::size_t vehicle_segment = segments.size();
  segments.insert(segments.end(), ahead.begin(), ahead.end());

  // Continuation of each lane into the next segment
  for (std::size_t j = 0; j < segments.size(); ++j) {
    auto &segment = segments[j];
    segment.following.assign(segment.lanes.size(), -1);
    if (j + 1 == segments.size()) break;
    const auto &next = segments[j + 1];
    if (next.junction) {
      segment.following[segment.exit] = 0;  // only the lane of the path continues through the junction
    } else if (segment.junction) {
      segment.following[0] = next.entry;
    } else {
      // edges connected without internal lanes: every lane that has a link to the next edge
      for (std::size_t l = 0; l < segment.lanes.size(); ++l) {
        if (static_cast<int>(l) == segment.exit) {
          segment.following[l] = next.entry;
          continue;
        }
        for (const auto &link : segment.lanes[l]->links) {
          const auto target = std::find_if(next.lanes.begin(), next.lanes.end(), hasId(link.to_lane));
          if (target != next.lanes.end() && link.via_lanes.empty()) {
            segment.following[l] = static_cast<int>(target - next.lanes.begin());
            break;
          }
        }
      }
    }
  }

  // Lane changes of the suggested lane, spread over the edge on which they are needed
  for (auto &segment : segments) {
    if (segment.junction || segment.entry == segment.exit) continue;
    const int changes = std::abs(segment.exit - segment.entry);
    const double spacing = std::min(std::max(0.0, segment.length - segment.lane_change_start) / (changes + 1),
                                    MAX_LANE_CHANGE_SPACING);
    for (int k = 1; k <= changes; ++k) segment.lane_changes.push_back(segment.lane_change_start + k * spacing);
  }

  // --- Route elements at multiples of the sampling distance of the distance driven by the vehicle (s) ---
  std::vector<double> segment_start{0.0};
  for (const auto &segment : segments) segment_start.push_back(segment_start.back() + segment.length);
  const double vehicle_position = segment_start[vehicle_segment] + vehicle_offset;  // along the path
  const double window_start = std::max(0.0, vehicle_position - config_.length_behind);
  const double window_end = std::min(segment_start.back(), vehicle_position + config_.length_ahead);
  const auto pathPosition = [&](double s) { return vehicle_position + (s - odometer); };
  const double ds = config_.sampling_distance;
  const auto first_k = static_cast<long long>(std::ceil((odometer + window_start - vehicle_position) / ds - 1e-9));
  const auto last_k = static_cast<long long>(std::floor((odometer + window_end - vehicle_position) / ds + 1e-9));

  Route route;
  route.header.stamp = stamp;
  route.header.frame_id = ROUTE_FRAME_ID;
  std::vector<std::size_t> element_segments;
  std::vector<double> element_positions;
  for (long long k = first_k; k <= last_k; ++k) {
    const double s = static_cast<double>(k) * ds;
    const double position = pathPosition(s);
    const auto upper = std::upper_bound(segment_start.begin(), segment_start.end(), position);
    const std::size_t j = std::min(static_cast<std::size_t>(std::max<std::ptrdiff_t>(upper - segment_start.begin() - 1, 0)),
                                   segments.size() - 1);
    const Segment &segment = segments[j];
    const double offset = position - segment_start[j];
    const int lane_count = static_cast<int>(segment.lanes.size());
    const int suggested = segment.junction ? 0 : segment.suggestedLane(offset);

    uint8_t turn_signal = LaneElement::SUGGESTED_TURN_SIGNAL_NONE;
    if (segment.junction) {
      turn_signal = turnSignalOfLinkDirection(segment.direction);
    } else if (segment.link && offset >= segment.length - TURN_SIGNAL_DISTANCE) {
      turn_signal = turnSignalOfLinkDirection(segment.link->direction);
    }

    RouteElement element;
    element.s = s;
    element.is_enriched = true;
    element.domain = RouteElement::DOMAIN_UNKNOWN;
    element.suggested_lane_idx = static_cast<uint8_t>(lane_count - 1 - suggested);  // messages list lanes left to right
    const double fraction = segment.length > 0.0 ? offset / segment.length : 0.0;
    for (int l = lane_count - 1; l >= 0; --l) {
      const Lane &current = *segment.lanes[l];
      const Pose2D pose = current.poseAt(segment.junction ? offset : fraction * current.shapeLength());
      LaneElement lane_element;
      lane_element.reference_pose.position = toPoint(Point2D{pose.x, pose.y});
      tf2::Quaternion orientation;
      orientation.setRPY(0.0, 0.0, pose.yaw);
      lane_element.reference_pose.orientation.x = orientation.x();
      lane_element.reference_pose.orientation.y = orientation.y();
      lane_element.reference_pose.orientation.z = orientation.z();
      lane_element.reference_pose.orientation.w = orientation.w();
      lane_element.left_boundary.point = toPoint(lateralPoint(pose, current.width / 2.0));
      lane_element.right_boundary.point = toPoint(lateralPoint(pose, -current.width / 2.0));
      lane_element.left_boundary.type = LaneBoundary::TYPE_CROSSING_RESTRICTED;
      lane_element.right_boundary.type = LaneBoundary::TYPE_CROSSING_RESTRICTED;
      if (!segment.junction) {
        // neighbors are drivable lanes directly next to this one; lanes for other vehicle classes cannot be crossed
        if (l + 1 < lane_count && segment.lanes[l + 1]->index == current.index + 1) {
          const Lane &left = *segment.lanes[l + 1];
          lane_element.left_boundary.type = laneBoundaryType(contains(left.change_right, vehicle_class),
                                                             contains(current.change_left, vehicle_class));
        }
        if (l > 0 && segment.lanes[l - 1]->index == current.index - 1) {
          const Lane &right = *segment.lanes[l - 1];
          lane_element.right_boundary.type = laneBoundaryType(contains(current.change_right, vehicle_class),
                                                              contains(right.change_left, vehicle_class));
        }
      }
      lane_element.speed_limit = speedLimitKmh(current.max_speed);
      lane_element.suggested_turn_signal = l == suggested ? turn_signal : LaneElement::SUGGESTED_TURN_SIGNAL_NONE;
      element.lane_elements.push_back(lane_element);
    }
    element.left_boundary = element.lane_elements.front().left_boundary.point;
    element.right_boundary = element.lane_elements.back().right_boundary.point;
    route.route_elements.push_back(std::move(element));
    element_segments.push_back(j);
    element_positions.push_back(position);
  }
  if (route.route_elements.empty()) throw std::runtime_error("the route is shorter than the sampling distance");

  // Following lanes and changes of the suggested lane between consecutive route elements
  for (std::size_t k = 0; k < route.route_elements.size(); ++k) {
    auto &element = route.route_elements[k];
    const bool last = k + 1 == route.route_elements.size();
    for (std::size_t m = 0; m < element.lane_elements.size(); ++m) {
      auto &lane_element = element.lane_elements[m];
      lane_element.has_following_lane_idx = false;
      if (last) continue;
      int lane_index = static_cast<int>(element.lane_elements.size() - 1 - m);
      const std::size_t next_segment = element_segments[k + 1];
      for (std::size_t j = element_segments[k]; j < next_segment && lane_index >= 0; ++j) {
        lane_index = segments[j].following[lane_index];
      }
      if (lane_index < 0) continue;
      lane_element.has_following_lane_idx = true;
      lane_element.following_lane_idx = static_cast<uint8_t>(segments[next_segment].lanes.size() - 1 - lane_index);
    }
    const auto &suggested = element.lane_elements[element.suggested_lane_idx];
    element.will_change_suggested_lane =
      !last && !(suggested.has_following_lane_idx &&
                 suggested.following_lane_idx == route.route_elements[k + 1].suggested_lane_idx);
  }

  // Regulatory elements of the junctions, in the last route element before their stop line
  for (std::size_t j = 0; j < segments.size(); ++j) {
    const Segment &segment = segments[j];
    if (segment.junction || !segment.link) continue;
    const double stop_line = segment_start[j + 1];
    if (stop_line < element_positions.front() || stop_line > window_end) continue;
    const Lane &approach = *segment.lanes[segment.exit];
    const std::string &from_lane = approach.id;
    char state = '\0';
    for (const auto &connection : libsumo::Lane::getLinks(from_lane)) {
      const std::string via = segment.link->via_lanes.empty() ? "" : segment.link->via_lanes.front();
      if (connection.approachedLane == segment.link->to_lane && connection.approachedInternal == via &&
          !connection.state.empty()) {
        state = connection.state.front();
        break;
      }
    }
    const auto regulation = regulationOfLinkState(state);
    if (!regulation) continue;

    RegulatoryElement regulatory_element;
    regulatory_element.type = regulation->type;
    regulatory_element.meta_value = regulation->meta_value;
    const Pose2D end = approach.poseAt(approach.shapeLength());
    regulatory_element.reference_line[0] = toPoint(lateralPoint(end, approach.width / 2.0));
    regulatory_element.reference_line[1] = toPoint(lateralPoint(end, -approach.width / 2.0));
    if (regulation->is_traffic_light) {
      const std::string tls = trafficLightOfLink(from_lane, *segment.link);
      if (!tls.empty()) {
        const double next_switch = libsumo::TrafficLight::getNextSwitch(tls);  // SUMO time in s
        regulatory_element.has_validity_stamp = true;
        regulatory_element.validity_stamp = rclcpp::Time(static_cast<int64_t>(std::llround(next_switch * 1e9))) + clock_offset;
      }
    }

    const auto before = std::upper_bound(element_positions.begin(), element_positions.end(), stop_line + 1e-9);
    auto &element = route.route_elements[static_cast<std::size_t>(before - element_positions.begin()) - 1];
    element.lane_elements[element.suggested_lane_idx].regulatory_element_idcs.push_back(
      static_cast<uint8_t>(element.regulatory_elements.size()));
    element.regulatory_elements.push_back(regulatory_element);
  }

  // Indices of the vehicle, the start and the destination of its SUMO route within the route elements
  const auto elementBefore = [&route](double s) -> uint64_t {
    uint64_t index = Route::INVALID_ROUTE_ELEMENT_IDX;
    for (std::size_t k = 0; k < route.route_elements.size() && route.route_elements[k].s <= s + 1e-9; ++k) index = k;
    return index;
  };
  const uint64_t current = elementBefore(odometer);
  route.current_route_element_idx = current != Route::INVALID_ROUTE_ELEMENT_IDX ? current : 0;
  route.starting_route_element_idx = elementBefore(0.0);
  const bool destination_on_path = plan.size() == edge_lanes.size() && first_edge + plan.size() == route_edges.size();
  if (destination_on_path && segment_start.back() <= window_end + 1e-6) {
    route.destination_route_element_idx = route.route_elements.size() - 1;
  } else {
    route.destination_route_element_idx = Route::INVALID_ROUTE_ELEMENT_IDX;
  }
  const auto &destination_lanes = drivableLanes(route_edges.back(), vehicle_class);
  if (destination_on_path) {
    const Lane &destination_lane = *segments.back().lanes[segments.back().exit];
    const Pose2D end = destination_lane.poseAt(destination_lane.shapeLength());
    route.destination = toPoint(Point2D{end.x, end.y});
  } else if (!destination_lanes.empty()) {
    const Lane &destination_lane = *destination_lanes.front();
    const Pose2D end = destination_lane.poseAt(destination_lane.shapeLength());
    route.destination = toPoint(Point2D{end.x, end.y});
  }
  return route;
}

}  // namespace sumo_interface
