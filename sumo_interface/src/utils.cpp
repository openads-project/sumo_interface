// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <sumo_interface/utils.hpp>

namespace sumo_interface::utils {

namespace {

/// Parses count comma-separated numbers at the start of text, e.g. "1.5,-2"; nullopt if there are fewer
std::optional<std::vector<double>> parseCommaSeparatedNumbers(const std::string& text, size_t count) {
  std::istringstream stream(text);
  std::vector<double> numbers(count);
  for (size_t i = 0; i < count; ++i) {
    if ((i > 0 && stream.get() != ',') || !(stream >> numbers[i])) return std::nullopt;
  }
  return numbers;
}

}  // namespace

double sumoAngleToYaw(double sumo_angle_deg) { return (90.0 - sumo_angle_deg) * M_PI / 180.0; }

double yawToSumoAngle(double yaw_rad) {
  double sumo_angle = 90.0 - yaw_rad * 180.0 / M_PI;
  sumo_angle = std::fmod(sumo_angle, 360.0);
  if (sumo_angle < 0.0) {
    sumo_angle += 360.0;
  }
  return sumo_angle;
}

double wrapToPi(double angle) {
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

rclcpp::Time sumoToRosTime(double sumo_time, const rclcpp::Duration& clock_offset) {
  return rclcpp::Time(std::llround(sumo_time * 1e9), RCL_ROS_TIME) + clock_offset;
}

/// UTM coordinates of a position in the SUMO network
UtmCoordinates toUTM(double sumo_x, double sumo_y, const MapOrigin& origin) {
  UtmCoordinates utm;
  if (origin.synthetic) {
    utm.x = origin.utm_x + sumo_x;
    utm.y = origin.utm_y + sumo_y;
    utm.zone = origin.utm_zone;
    utm.northp = origin.utm_northp;
    return utm;
  }

  const auto geo_pos = libsumo::Simulation::convertGeo(sumo_x, sumo_y);
  double conv_angle = 0.0;
  double k = 1.0;
  GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, utm.zone, utm.northp, utm.x, utm.y, conv_angle, k);
  return utm;
}

/// Transform of a 2D pose
tf2::Transform make2DTransform(double x, double y, double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(x, y, 0.0));
}

TargetFrameConfig createTargetFrameConfig(bool enabled,
                                          const std::string& frame_id,
                                          double origin_utm_x,
                                          double origin_utm_y,
                                          double yaw_deg,
                                          int utm_zone,
                                          bool utm_northp) {
  TargetFrameConfig config;
  config.enabled = enabled;
  config.frame_id = frame_id;
  config.origin_utm_x = origin_utm_x;
  config.origin_utm_y = origin_utm_y;
  config.yaw_offset_rad = yaw_deg * M_PI / 180.0;
  config.utm_zone = utm_zone;
  config.utm_northp = utm_northp;
  return config;
}

std::string utmFrameId(int zone, bool northp) { return "utm_" + std::to_string(zone) + (northp ? "N" : "S"); }

UtmCoordinates sumoMapOriginToUTM(const MapOrigin& origin) {
  UtmCoordinates utm{origin.utm_x, origin.utm_y, origin.utm_zone, origin.utm_northp};

  if (!origin.valid) {
    auto geo_pos = libsumo::Simulation::convertGeo(0.0, 0.0);
    double gamma = 0.0;
    double k = 1.0;
    GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, utm.zone, utm.northp, utm.x, utm.y, gamma, k);
  }

  return utm;
}

geometry_msgs::msg::TransformStamped computeSumoMapTransform(const rclcpp::Time& now, const MapOrigin& origin) {
  const auto utm = sumoMapOriginToUTM(origin);

  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = utmFrameId(utm.zone, utm.northp);
  t.child_frame_id = "sumo_map";

  t.transform.translation.x = utm.x;
  t.transform.translation.y = utm.y;
  t.transform.translation.z = 0.0;

  return t;
}

geometry_msgs::msg::TransformStamped computeTargetFrameTransform(const rclcpp::Time& now,
                                                                 const TargetFrameConfig& target_config) {
  // Pose of the target frame in UTM, as used by transformToFrame
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = utmFrameId(target_config.utm_zone, target_config.utm_northp);
  t.child_frame_id = target_config.frame_id;

  t.transform.translation.x = target_config.origin_utm_x;
  t.transform.translation.y = target_config.origin_utm_y;
  t.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0, 0, target_config.yaw_offset_rad);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  return t;
}

geometry_msgs::msg::TransformStamped computeEgoVehicleTransform(const rclcpp::Time& now,
                                                                double ego_x,
                                                                double ego_y,
                                                                double ego_yaw) {
  return computeSumoMapChildTransform(now, "ego_vehicle", ego_x, ego_y, ego_yaw);
}

geometry_msgs::msg::TransformStamped computeSumoMapChildTransform(
    const rclcpp::Time& now, const std::string& child_frame_id, double x, double y, double yaw) {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = "sumo_map";
  t.child_frame_id = child_frame_id;

  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  return t;
}

TransformResult transformToFrame(double sumo_x,
                                 double sumo_y,
                                 double angle_rad,
                                 const EgoFrameConfig& ego_config,
                                 const TargetFrameConfig& target_config,
                                 const MapOrigin& map_origin,
                                 std::string& frame_id,
                                 const rclcpp::Logger& logger,
                                 const std::string& object_id) {
  TransformResult result{};

  // Prefer ego_vehicle coordinates when requested and no explicit target frame is active.
  if (ego_config.enabled && !target_config.enabled) {
    const tf2::Transform ego_in_world = make2DTransform(ego_config.x, ego_config.y, ego_config.yaw);
    const tf2::Transform object_in_world = make2DTransform(sumo_x, sumo_y, angle_rad);
    const tf2::Transform object_in_ego = ego_in_world.inverseTimes(object_in_world);

    const tf2::Vector3& origin = object_in_ego.getOrigin();
    result.x = origin.x();
    result.y = origin.y();
    result.yaw = wrapToPi(tf2::getYaw(object_in_ego.getRotation()));
    frame_id = "ego_vehicle";
    result.frame_id = frame_id;
    result.success = true;
    return result;
  }

  // Return raw SUMO-map coordinates when no target frame is configured and base_link is not applicable.
  if (!target_config.enabled) {
    if (frame_id == "unset") frame_id = "sumo_map";
    result.x = sumo_x;
    result.y = sumo_y;
    result.yaw = angle_rad;
    result.frame_id = frame_id;
    result.success = true;
    return result;
  }

  // A target frame is configured: UTM conversion required.
  const auto utm = toUTM(sumo_x, sumo_y, map_origin);

  if (utm.zone != target_config.utm_zone || utm.northp != target_config.utm_northp) {
    RCLCPP_ERROR_STREAM(logger, "Vehicle '" << object_id << "' UTM zone mismatch: " << utm.zone << (utm.northp ? "N" : "S")
                                            << " vs " << target_config.utm_zone << (target_config.utm_northp ? "N" : "S"));
    return result;
  }

  const tf2::Transform target_in_world =
      make2DTransform(target_config.origin_utm_x, target_config.origin_utm_y, target_config.yaw_offset_rad);
  const tf2::Transform object_in_world = make2DTransform(utm.x, utm.y, angle_rad);
  const tf2::Transform object_in_target = target_in_world.inverseTimes(object_in_world);

  const tf2::Vector3& origin = object_in_target.getOrigin();
  result.x = origin.x();
  result.y = origin.y();
  result.yaw = wrapToPi(tf2::getYaw(object_in_target.getRotation()));
  frame_id = target_config.frame_id;
  result.frame_id = frame_id;
  result.success = true;
  return result;
}

bool withinRadius(const EgoFrameConfig& ego_config, double sumo_x, double sumo_y, double radius) {
  if (radius <= 0.0 || !ego_config.enabled) {
    return true;
  }
  const double dx = sumo_x - ego_config.x;
  const double dy = sumo_y - ego_config.y;
  return std::hypot(dx, dy) <= radius;
}

bool isInternalEdge(const std::string& edge_id) { return !edge_id.empty() && edge_id.front() == ':'; }

bool allowsVehicleClass(const std::vector<std::string>& allowed,
                        const std::vector<std::string>& disallowed,
                        const std::string& vehicle_class) {
  // An empty list of allowed classes allows all classes except the disallowed ones
  return allowed.empty() ? std::find(disallowed.begin(), disallowed.end(), vehicle_class) == disallowed.end()
                         : std::find(allowed.begin(), allowed.end(), vehicle_class) != allowed.end();
}

bool laneAllowsVehicleClass(const std::string& lane_id, const std::string& vehicle_class) {
  return allowsVehicleClass(libsumo::Lane::getAllowed(lane_id), libsumo::Lane::getDisallowed(lane_id), vehicle_class);
}

std::optional<std::string> resolveToNonInternalLane(const std::string& lane_id) {
  try {
    const std::string edge_id = libsumo::Lane::getEdgeID(lane_id);
    if (!isInternalEdge(edge_id)) {
      return lane_id;
    }

    const auto links = libsumo::Lane::getLinks(lane_id);
    for (const auto& link : links) {
      const std::string& candidate_lane = link.approachedLane;
      const std::string candidate_edge = libsumo::Lane::getEdgeID(candidate_lane);
      if (!isInternalEdge(candidate_edge)) {
        return candidate_lane;
      }
    }
  } catch (const libsumo::TraCIException&) {
    // ignore and fall through
  }
  return std::nullopt;
}

perception_msgs::msg::ObjectClassification classifySumoVehicleType(const std::string& sumo_type) {
  using OC = perception_msgs::msg::ObjectClassification;
  perception_msgs::msg::ObjectClassification cls;
  cls.probability = 1.0;

  if (sumo_type == "car" || sumo_type.empty() || sumo_type == "DEFAULT_VEHTYPE" || sumo_type == "default" ||
      sumo_type == "emergency") {
    cls.type = OC::CAR;
  } else if (sumo_type == "bus" || sumo_type == "coach") {
    cls.type = OC::BUS;
  } else if (sumo_type == "truck") {
    cls.type = OC::TRUCK;
  } else if (sumo_type == "trailer") {
    cls.type = OC::TRAILER;
  } else if (sumo_type == "taxi" || sumo_type == "passenger") {
    cls.type = OC::CAR;
  } else if (sumo_type == "motorcycle" || sumo_type == "moped") {
    cls.type = OC::MOTORBIKE;
  } else if (sumo_type == "bicycle") {
    cls.type = OC::BICYCLE;
  } else if (sumo_type == "tram" || sumo_type == "rail") {
    cls.type = OC::TRAIN;
  } else {
    cls.type = OC::UNKNOWN;
  }

  return cls;
}

bool loadSumoMapOrigin(const std::string& sumo_config_file, MapOrigin& origin, const rclcpp::Logger& logger) {
  tinyxml2::XMLDocument cfg;
  if (cfg.LoadFile(sumo_config_file.c_str()) != tinyxml2::XML_SUCCESS) {
    RCLCPP_WARN(logger, "Unable to load SUMO config '%s'", sumo_config_file.c_str());
    origin = {};
    return false;
  }

  const auto* configuration = cfg.FirstChildElement("configuration");
  const auto* input = configuration != nullptr ? configuration->FirstChildElement("input") : nullptr;
  const auto* net_elem = input != nullptr ? input->FirstChildElement("net-file") : nullptr;
  if (net_elem == nullptr) {
    RCLCPP_WARN(logger, "Missing <net-file> entry in '%s'", sumo_config_file.c_str());
    origin = {};
    return false;
  }

  const char* net_value = net_elem->Attribute("value");
  if (net_value == nullptr) {
    RCLCPP_WARN(logger, "Missing net-file value in '%s'", sumo_config_file.c_str());
    origin = {};
    return false;
  }

  const auto config_dir = std::filesystem::path(sumo_config_file).parent_path();
  const auto net_path = (config_dir / net_value).lexically_normal();

  tinyxml2::XMLDocument net_doc;
  if (net_doc.LoadFile(net_path.c_str()) != tinyxml2::XML_SUCCESS) {
    RCLCPP_WARN(logger, "Unable to load net file '%s'", net_path.c_str());
    origin = {};
    return false;
  }

  const auto* net_root = net_doc.FirstChildElement("net");
  const auto* location_root = net_root != nullptr ? net_root->FirstChildElement("location") : nullptr;
  const char* proj_parameter = location_root != nullptr ? location_root->Attribute("projParameter") : nullptr;
  const char* net_offset_attr = location_root != nullptr ? location_root->Attribute("netOffset") : nullptr;

  if (net_offset_attr != nullptr) {
    if (const auto net_offset = parseCommaSeparatedNumbers(net_offset_attr, 2)) {
      origin.net_offset_x = (*net_offset)[0];
      origin.net_offset_y = (*net_offset)[1];
      origin.has_net_offset = true;
    } else {
      RCLCPP_WARN(logger, "Failed to parse netOffset '%s' in '%s'", net_offset_attr, net_path.c_str());
      origin.net_offset_x = 0.0;
      origin.net_offset_y = 0.0;
      origin.has_net_offset = false;
    }
  }

  // Synthetic maps (no projParameter or projParameter contains '!') are not geo-referenced; avoid convertGeo.
  const bool synthetic_projection = proj_parameter == nullptr || std::string(proj_parameter).find('!') != std::string::npos;
  if (synthetic_projection) {
    double gamma = 0.0;
    double k = 1.0;
    GeographicLib::UTMUPS::Forward(0.0, 0.0, origin.utm_zone, origin.utm_northp, origin.utm_x, origin.utm_y, gamma, k);
    // Apply netOffset so that SUMO coordinates are re-centered around the declared offset.
    if (origin.has_net_offset) {
      origin.utm_x -= origin.net_offset_x;
      origin.utm_y -= origin.net_offset_y;
    }
    origin.valid = true;
    origin.synthetic = true;
    RCLCPP_INFO(
        logger,
        "Detected synthetic SUMO map (projParameter contains '!'); using lat=0.0, lon=0.0 -> UTM %d%s with netOffset %.2f, %.2f",
        origin.utm_zone, origin.utm_northp ? "N" : "S", origin.net_offset_x, origin.net_offset_y);
    return true;
  }

  const char* conv_boundary = location_root != nullptr ? location_root->Attribute("convBoundary") : nullptr;
  if (conv_boundary == nullptr) {
    RCLCPP_WARN(logger, "Missing convBoundary in net file '%s'", net_path.c_str());
    origin = {};
    return false;
  }

  const auto conv_boundary_values = parseCommaSeparatedNumbers(conv_boundary, 4);  // min x, min y, max x, max y
  if (!conv_boundary_values) {
    RCLCPP_WARN(logger, "Failed to parse convBoundary '%s'", conv_boundary);
    origin = {};
    return false;
  }
  const double conv_min_x = (*conv_boundary_values)[0];
  const double conv_min_y = (*conv_boundary_values)[1];

  auto geo_origin = libsumo::Simulation::convertGeo(conv_min_x, conv_min_y);

  double gamma = 0.0;
  double k = 1.0;
  GeographicLib::UTMUPS::Forward(geo_origin.y, geo_origin.x, origin.utm_zone, origin.utm_northp, origin.utm_x, origin.utm_y,
                                 gamma, k);
  origin.valid = true;

  RCLCPP_INFO(logger,
              "Using SUMO map origin derived from '%s' convBoundary min (%.2f, %.2f) "
              "-> lat %.6f, lon %.6f (zone %d%s)",
              net_path.c_str(), conv_min_x, conv_min_y, geo_origin.y, geo_origin.x, origin.utm_zone,
              origin.utm_northp ? "N" : "S");
  return true;
}

std::optional<EgoSpawnPose> parseEgoSpawnPose(const std::string& pose_str, const rclcpp::Logger& logger) {
  if (pose_str.empty()) {
    RCLCPP_ERROR(logger, "Pose is empty");
    return std::nullopt;
  }

  auto normalize_heading_deg = [](double heading_deg) {
    double normalized = std::fmod(heading_deg, 360.0);
    if (normalized < 0.0) {
      normalized += 360.0;
    }
    return normalized;
  };

  // Identify format and isolate the numeric portion
  const std::string suffix = ",wgs84";
  const bool is_wgs84 =
      pose_str.size() >= suffix.size() && pose_str.compare(pose_str.size() - suffix.size(), suffix.size(), suffix) == 0;

  std::string numeric_part = is_wgs84 ? pose_str.substr(0, pose_str.size() - suffix.size()) : pose_str;
  std::vector<double> vals;
  std::stringstream ss(numeric_part);
  std::string token;

  try {
    while (std::getline(ss, token, ',')) {
      if (!token.empty()) vals.push_back(std::stod(token));
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "Parsing failed for '%s': %s", pose_str.c_str(), e.what());
    return std::nullopt;
  }

  if (vals.size() < 3) {
    RCLCPP_ERROR(logger,
                 "Invalid pose '%s': expected at least 3 values, e.g. "
                 "\"x,y,yaw\" or \"lat,lon,yaw,wgs84\"",
                 pose_str.c_str());
    return std::nullopt;
  }

  if (vals.size() > 3) {
    RCLCPP_INFO(logger, "Pose '%s': ignoring %zu optional value(s) between position and yaw", pose_str.c_str(), vals.size() - 3);
  }

  const double yaw_deg = vals.back();

  EgoSpawnPose res;
  if (is_wgs84) {
    const auto sumo_pos = libsumo::Simulation::convertGeo(vals[1], vals[0], true);
    res.x = sumo_pos.x;
    res.y = sumo_pos.y;
    // WGS84 input also uses yaw from +X axis (CCW positive), convert to SUMO heading.
    res.angle_deg = normalize_heading_deg(90.0 - yaw_deg);
    RCLCPP_INFO(logger, "WGS84 (%.6f, %.6f) yaw %.2f deg (from +X) -> SUMO XY (%.2f, %.2f), SUMO heading %.2f deg", vals[0],
                vals[1], yaw_deg, res.x, res.y, res.angle_deg);
  } else {
    res.x = vals[0];
    res.y = vals[1];
    // XY input provides yaw from +X axis (CCW positive), convert to SUMO heading.
    res.angle_deg = normalize_heading_deg(90.0 - yaw_deg);
    RCLCPP_INFO(logger, "SUMO XY (%.2f, %.2f) yaw %.2f deg (from +X) -> SUMO heading %.2f deg", res.x, res.y, yaw_deg,
                res.angle_deg);
  }
  return res;
}

bool addVehicleWithDummyRoute(const std::string& vehicle_id,
                              const std::string& vehicle_type,
                              double spawn_speed,
                              const rclcpp::Logger& logger) {
  const std::string route_base = vehicle_id + "_route";
  const auto existing_route_ids = libsumo::Route::getIDList();
  const std::unordered_set<std::string> existing_set(existing_route_ids.begin(), existing_route_ids.end());

  int attempt = 0;
  for (const auto& edge : libsumo::Edge::getIDList()) {
    if (isInternalEdge(edge)) continue;

    const std::string route_id = route_base + "_" + std::to_string(attempt);
    try {
      if (existing_set.find(route_id) == existing_set.end()) {
        libsumo::Route::add(route_id, {edge});
      }
      libsumo::Vehicle::add(vehicle_id, route_id, vehicle_type, "now", "best", "0", std::to_string(std::max(0.0, spawn_speed)));
      RCLCPP_INFO(logger, "Created dummy route '%s' on edge '%s' for vehicle '%s'", route_id.c_str(), edge.c_str(),
                  vehicle_id.c_str());
      return true;
    } catch (const libsumo::TraCIException& ex) {
      RCLCPP_DEBUG(logger, "Edge '%s' rejected for departure of vehicle '%s': %s", edge.c_str(), vehicle_id.c_str(), ex.what());
      ++attempt;
    }
  }
  return false;
}

void setVehicleColor(const std::string& vehicle_id, const std::vector<int64_t>& color, const rclcpp::Logger& logger) {
  if (color.size() < 3) {
    RCLCPP_WARN(logger, "ego_vehicle_color expects 3 or 4 values (RGBA), got %zu; skipping color override", color.size());
    return;
  }
  auto clamp_ch = [](int64_t v) { return static_cast<int>(std::clamp<int64_t>(v, 0, 255)); };
  const int r = clamp_ch(color[0]);
  const int g = clamp_ch(color[1]);
  const int b = clamp_ch(color[2]);
  const int a = color.size() > 3 ? clamp_ch(color[3]) : 255;
  libsumo::Vehicle::setColor(vehicle_id, libsumo::TraCIColor{r, g, b, a});
  RCLCPP_INFO(logger, "Set color of vehicle '%s' to RGBA(%d, %d, %d, %d)", vehicle_id.c_str(), r, g, b, a);
}

}  // namespace sumo_interface::utils
