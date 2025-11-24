#include <sumo_its_interface/utils.hpp>

namespace sumo_its_interface::utils {

double sumoAngleToYaw(double sumo_angle_deg) {
  return (90.0 - sumo_angle_deg) * M_PI / 180.0;
}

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

struct UtmCoordinates {
  double x = 0.0;
  double y = 0.0;
  int zone = 0;
  bool northp = true;
};

UtmCoordinates toUTM(double sumo_x, double sumo_y) {
  const auto geo_pos = libsumo::Simulation::convertGeo(sumo_x, sumo_y);
  UtmCoordinates utm;
  double conv_angle = 0.0;
  double k = 1.0;
  GeographicLib::UTMUPS::Forward(
    geo_pos.y, geo_pos.x, utm.zone, utm.northp, utm.x, utm.y, conv_angle, k);
  return utm;
}

tf2::Transform make2DTransform(double x, double y, double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(x, y, 0.0));
}

TargetFrameConfig createTargetFrameConfig(bool enabled,
                                          const std::string &frame_id,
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

geometry_msgs::msg::TransformStamped computeSumoMapTransform(const rclcpp::Time& now) {
  // Convert (0,0) of SUMO map to Geo coordinates
  auto geo_pos = libsumo::Simulation::convertGeo(0.0, 0.0);
  
  // Convert Geo to UTM
  int zone;
  bool northp;
  double x, y;
  double gamma, k;
  GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, zone, northp, x, y, gamma, k);
  
  std::string utm_frame = "utm_" + std::to_string(zone) + (northp ? "N" : "S");
  
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = utm_frame;
  t.child_frame_id = "sumo_map";
  
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = 0.0;
  
  tf2::Quaternion q;
  q.setRPY(0, 0, gamma * M_PI / 180.0);
  
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  return t;
}

geometry_msgs::msg::TransformStamped computeEgoVehicleTransform(
    const rclcpp::Time& now,
    double ego_x, double ego_y, double ego_yaw) {
  
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = "sumo_map";
  t.child_frame_id = "ego_vehicle";

  t.transform.translation.x = ego_x;
  t.transform.translation.y = ego_y;
  t.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0, 0, ego_yaw);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  return t;
}

geometry_msgs::msg::TransformStamped computeBaseLinkTransform(
    const rclcpp::Time& now,
    const BaseLinkOffset& offset) {
  
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now;
  t.header.frame_id = "ego_vehicle";
  t.child_frame_id = "base_link";

  t.transform.translation.x = offset.x;
  t.transform.translation.y = offset.y;
  t.transform.translation.z = 0.0;

  return t;
}

EgoFrameConfig applyBaseLinkOffset(const EgoFrameConfig& ego_center, const BaseLinkOffset& offset) {
  if (!ego_center.enabled) return ego_center;

  // Calculate base_link pose in world
  // base_link_in_world = ego_center_in_world * offset_in_ego

  tf2::Transform ego_in_world = make2DTransform(ego_center.x, ego_center.y, ego_center.yaw);
  tf2::Transform offset_in_ego = make2DTransform(offset.x, offset.y, offset.yaw);
  tf2::Transform base_link_in_world = ego_in_world * offset_in_ego;

  EgoFrameConfig base_link_config;
  base_link_config.enabled = true;
  const tf2::Vector3& origin = base_link_in_world.getOrigin();
  base_link_config.x = origin.x();
  base_link_config.y = origin.y();
  base_link_config.yaw = wrapToPi(tf2::getYaw(base_link_in_world.getRotation()));
  
  return base_link_config;
}


TransformResult transformToFrame(double sumo_x,
                                 double sumo_y,
                                 double angle_rad,
                                 const EgoFrameConfig &ego_config,
                                 const TargetFrameConfig &target_config,
                                 std::string &frame_id,
                                 UtmTrackingState &utm_state,
                                 const rclcpp::Logger &logger,
                                 const std::string &object_id) {
  TransformResult result{};

  // Prefer base_link coordinates when requested and no explicit target frame is active.
  // tf2 handles both the relative translation and orientation normalization here.
  if (ego_config.enabled && !target_config.enabled) {
    const tf2::Transform ego_in_world = make2DTransform(ego_config.x, ego_config.y, ego_config.yaw);
    const tf2::Transform object_in_world = make2DTransform(sumo_x, sumo_y, angle_rad);
    const tf2::Transform object_in_ego = ego_in_world.inverseTimes(object_in_world);

    const tf2::Vector3 &origin = object_in_ego.getOrigin();
    result.x = origin.x();
    result.y = origin.y();
    result.yaw = wrapToPi(tf2::getYaw(object_in_ego.getRotation()));
    frame_id = "base_link";
    result.frame_id = frame_id;
    result.success = true;
    return result;
  }

  const auto utm = toUTM(sumo_x, sumo_y);

  if (target_config.enabled) {
    if (utm.zone != target_config.utm_zone || utm.northp != target_config.utm_northp) {
      RCLCPP_ERROR_STREAM(logger,
        "Vehicle '" << object_id << "' UTM zone mismatch: "
                     << utm.zone << (utm.northp ? "N" : "S") << " vs "
                     << target_config.utm_zone << (target_config.utm_northp ? "N" : "S"));
      return result;
    }

    const tf2::Transform target_in_world = make2DTransform(
      target_config.origin_utm_x, target_config.origin_utm_y, target_config.yaw_offset_rad);
    const tf2::Transform object_in_world = make2DTransform(utm.x, utm.y, angle_rad);
    const tf2::Transform object_in_target = target_in_world.inverseTimes(object_in_world);

    const tf2::Vector3 &origin = object_in_target.getOrigin();
    result.x = origin.x();
    result.y = origin.y();
    result.yaw = wrapToPi(tf2::getYaw(object_in_target.getRotation()));
    frame_id = target_config.frame_id;
    result.frame_id = frame_id;
    result.success = true;
    return result;
  }

  if (frame_id == "unset") {
    frame_id = "sumo_map";
    result.x = sumo_x;
    result.y = sumo_y;
    result.yaw = angle_rad;
    result.frame_id = frame_id;
    result.success = true;
    return result;
  } else if (utm_state.initial_zone != -1) {
    if (utm.zone != utm_state.initial_zone || utm.northp != utm_state.initial_northp) {
      RCLCPP_ERROR_STREAM(logger,
        "Vehicle '" << object_id << "' crossed UTM zone boundary");
    }
  } else {
    // guard in case initial state was not set previously
    utm_state.initial_zone = utm.zone;
    utm_state.initial_northp = utm.northp;
  }

  result.x = utm.x;
  result.y = utm.y;
  result.yaw = angle_rad;
  result.frame_id = frame_id;
  result.success = true;
  return result;
}

bool withinRadius(const EgoFrameConfig &ego_config, double sumo_x, double sumo_y, double radius) {
  if (radius <= 0.0 || !ego_config.enabled) {
    return true;
  }
  const double dx = sumo_x - ego_config.x;
  const double dy = sumo_y - ego_config.y;
  return std::hypot(dx, dy) <= radius;
}

bool isInternalEdge(const std::string &edge_id) {
  return !edge_id.empty() && edge_id.front() == ':';
}

std::optional<std::string> resolveToNonInternalLane(const std::string &lane_id) {
  try {
    const std::string edge_id = libsumo::Lane::getEdgeID(lane_id);
    if (!isInternalEdge(edge_id)) {
      return lane_id;
    }

    const auto links = libsumo::Lane::getLinks(lane_id);
    for (const auto &link : links) {
      const std::string &candidate_lane = link.approachedLane;
      const std::string candidate_edge = libsumo::Lane::getEdgeID(candidate_lane);
      if (!isInternalEdge(candidate_edge)) {
        return candidate_lane;
      }
    }
  } catch (const libsumo::TraCIException &) {
    // ignore and fall through
  }
  return std::nullopt;
}

perception_msgs::msg::ObjectClassification classifySumoVehicleType(const std::string &sumo_type) {
  using OC = perception_msgs::msg::ObjectClassification;
  perception_msgs::msg::ObjectClassification cls;
  cls.probability = 1.0;

  if (sumo_type == "car" || sumo_type.empty() || sumo_type == "DEFAULT_VEHTYPE" ||
      sumo_type == "default" || sumo_type == "emergency") {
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

}  // namespace sumo_its_interface::utils
