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

namespace {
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
    geo_pos.x, geo_pos.y, utm.zone, utm.northp, utm.x, utm.y, conv_angle, k);
  return utm;
}

tf2::Transform make2DTransform(double x, double y, double yaw) {
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(x, y, 0.0));
}
}  // namespace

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
    frame_id = "utm_" + std::to_string(utm.zone) + (utm.northp ? "N" : "S");
    utm_state.initial_zone = utm.zone;
    utm_state.initial_northp = utm.northp;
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
