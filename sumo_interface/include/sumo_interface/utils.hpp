// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <GeographicLib/UTMUPS.hpp>

#include <libsumo/libsumo.h>

#include <perception_msgs/msg/object_classification.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <tinyxml2.h>

namespace sumo_interface::utils {

/// Helper conversion between SUMO and standard conventions.
double sumoAngleToYaw(double sumo_angle_deg);

/// SUMO angle in degrees (0 = north, clockwise, within [0, 360)) of a yaw in rad (0 = east, counter-clockwise)
double yawToSumoAngle(double yaw_rad);

/// Angle in rad wrapped to [-pi, pi)
double wrapToPi(double angle);

/// ROS time of a SUMO time in s: rounded to whole nanoseconds and shifted by the offset between both clocks.
rclcpp::Time sumoToRosTime(double sumo_time, const rclcpp::Duration& clock_offset);

struct TargetFrameConfig {
  bool enabled = false;
  std::string frame_id;
  double origin_utm_x = 0.0;
  double origin_utm_y = 0.0;
  double yaw_offset_rad = 0.0;  // rotation from global UTM frame to target frame
  int utm_zone = 0;
  bool utm_northp = true;
};

struct EgoFrameConfig {
  bool enabled = false;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct TransformResult {
  bool success = false;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  std::string frame_id;
};

struct UtmCoordinates {
  double x = 0.0;
  double y = 0.0;
  int zone = 0;
  bool northp = true;
};

struct MapOrigin {
  double utm_x = 0.0;
  double utm_y = 0.0;
  double net_offset_x = 0.0;
  double net_offset_y = 0.0;
  bool has_net_offset = false;
  int utm_zone = 0;
  bool utm_northp = true;
  bool synthetic = false;  // true when the SUMO net has no real-world projection
  bool valid = false;
};

/// Loads the origin of the SUMO network of a SUMO config from its net file; resets origin and returns false on failure
bool loadSumoMapOrigin(const std::string& sumo_config_file, MapOrigin& origin, const rclcpp::Logger& logger);

/// Target frame configuration from the parameters, with the yaw converted from degrees to rad
TargetFrameConfig createTargetFrameConfig(bool enabled,
                                          const std::string& frame_id,
                                          double origin_utm_x,
                                          double origin_utm_y,
                                          double yaw_deg,
                                          int utm_zone,
                                          bool utm_northp);

/// Name of the TF frame of a UTM zone, e.g. "utm_32N".
std::string utmFrameId(int zone, bool northp);

/// UTM coordinates of the origin of the sumo_map frame.
UtmCoordinates sumoMapOriginToUTM(const MapOrigin& origin);

/// Transform from the UTM frame of the map origin to sumo_map.
geometry_msgs::msg::TransformStamped computeSumoMapTransform(const rclcpp::Time& now, const MapOrigin& origin);

/// Transform from the UTM frame of the target frame's zone to the target frame.
geometry_msgs::msg::TransformStamped computeTargetFrameTransform(const rclcpp::Time& now, const TargetFrameConfig& target_config);

/// Transform from sumo_map to ego_vehicle with the ego pose in sumo_map coordinates.
geometry_msgs::msg::TransformStamped computeEgoVehicleTransform(const rclcpp::Time& now,
                                                                double ego_x,
                                                                double ego_y,
                                                                double ego_yaw);

/// Transform from sumo_map to a frame with the given 2D pose in sumo_map coordinates.
geometry_msgs::msg::TransformStamped computeSumoMapChildTransform(
    const rclcpp::Time& now, const std::string& child_frame_id, double x, double y, double yaw);

/// Projects SUMO cartesian coordinates to the appropriate output frame.
TransformResult transformToFrame(double sumo_x,
                                 double sumo_y,
                                 double angle_rad,
                                 const EgoFrameConfig& ego_config,
                                 const TargetFrameConfig& target_config,
                                 const MapOrigin& map_origin,
                                 std::string& frame_id,
                                 const rclcpp::Logger& logger,
                                 const std::string& object_id);

/// Whether a position lies within the radius around the ego vehicle; true if the radius is not positive or there is no ego frame
bool withinRadius(const EgoFrameConfig& ego_config, double sumo_x, double sumo_y, double radius);

/// Whether an edge or lane lies within a junction, i.e. its ID starts with ':'.
bool isInternalEdge(const std::string& edge_id);

/// Whether a lane with the given permissions (libsumo::Lane::getAllowed and getDisallowed) allows a vehicle class.
bool allowsVehicleClass(const std::vector<std::string>& allowed,
                        const std::vector<std::string>& disallowed,
                        const std::string& vehicle_class);

/// Whether a lane of the SUMO network allows a vehicle class.
bool laneAllowsVehicleClass(const std::string& lane_id, const std::string& vehicle_class);

/// The lane itself if it is no junction lane, else the first normal lane it leads to; nullopt if there is none
std::optional<std::string> resolveToNonInternalLane(const std::string& lane_id);

/// Object classification of a SUMO vehicle type ID, e.g. BUS for "bus"; UNKNOWN for unknown types
perception_msgs::msg::ObjectClassification classifySumoVehicleType(const std::string& sumo_type);

/// Parsed ego spawn pose in SUMO map coordinates.
struct EgoSpawnPose {
  double x = 0.0;
  double y = 0.0;
  double angle_deg = 0.0;  // SUMO heading (0=North, clockwise, degrees)
};

/// Parses the ego_spawn_pose parameter string into SUMO XY coordinates.
/// Supports:
/// - SUMO XY: "x,y,yaw", "x,y,z,yaw", "x,y,z,roll,pitch,yaw" (z/roll/pitch ignored)
///   yaw is interpreted from +X axis (CCW positive) and converted to SUMO heading.
/// - WGS84: "lat,lon,yaw,wgs84", "lat,lon,alt,yaw,wgs84",
///   "lat,lon,alt,roll,pitch,yaw,wgs84" (alt/roll/pitch ignored)
///   yaw is interpreted from +X axis (CCW positive) and converted to SUMO heading.
std::optional<EgoSpawnPose> parseEgoSpawnPose(const std::string& pose_str, const rclcpp::Logger& logger);

/// Adds a vehicle to the SUMO simulation by iterating non-internal edges
/// until one accepts the vehicle type for departure, then calls Vehicle::add.
/// Returns true on success, false if no valid edge was found.
bool addVehicleWithDummyRoute(const std::string& vehicle_id,
                              const std::string& vehicle_type,
                              double spawn_speed,
                              const rclcpp::Logger& logger);

/// Applies an RGBA color (3 or 4 int64 values clamped to [0,255]) to a SUMO vehicle.
void setVehicleColor(const std::string& vehicle_id, const std::vector<int64_t>& color, const rclcpp::Logger& logger);

}  // namespace sumo_interface::utils
