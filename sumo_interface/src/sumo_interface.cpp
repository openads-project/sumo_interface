// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <sumo_interface/sumo_interface.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <etsi_its_msgs_utils/cpm_ts_access.hpp>
#include <thread>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace utils = sumo_interface::utils;

namespace sumo_interface {

namespace {

struct OrientedBox2D {
  tf2::Vector3 center;
  tf2::Vector3 forward_axis;
  tf2::Vector3 lateral_axis;
  double half_length = 0.0;
  double half_width = 0.0;
};

OrientedBox2D makeOrientedBox2D(double x, double y, double yaw, double length, double width, double margin) {
  return OrientedBox2D{tf2::Vector3(x, y, 0.0), tf2::Vector3(std::cos(yaw), std::sin(yaw), 0.0),
                       tf2::Vector3(-std::sin(yaw), std::cos(yaw), 0.0), std::max(0.0, length * 0.5) + margin,
                       std::max(0.0, width * 0.5) + margin};
}

double projectedHalfExtent(const OrientedBox2D& box, const tf2::Vector3& axis) {
  return box.half_length * std::abs(axis.dot(box.forward_axis)) + box.half_width * std::abs(axis.dot(box.lateral_axis));
}

bool boxesOverlap(const OrientedBox2D& lhs, const OrientedBox2D& rhs) {
  const tf2::Vector3 delta = rhs.center - lhs.center;

  auto separatedOnAxis = [&](const tf2::Vector3& axis) {
    const double center_distance = std::abs(delta.dot(axis));
    const double overlap_limit = projectedHalfExtent(lhs, axis) + projectedHalfExtent(rhs, axis);
    return center_distance > overlap_limit;
  };

  return !(separatedOnAxis(lhs.forward_axis) || separatedOnAxis(lhs.lateral_axis) || separatedOnAxis(rhs.forward_axis) ||
           separatedOnAxis(rhs.lateral_axis));
}

int64_t makeInt64VehicleId(const std::string& vehicle_id) {
  constexpr auto max_int64 = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
  const auto hash = static_cast<uint64_t>(std::hash<std::string>{}(vehicle_id));
  return static_cast<int64_t>(hash & max_int64);
}

/// Places an object created by SumoInterface::createObjectFromVehicle at a pose in the given frame
perception_msgs::msg::Object placeObject(
    perception_msgs::msg::Object object, double x, double y, double yaw, const std::string& frame_id) {
  object.state.header.frame_id = frame_id;
  perception_msgs::object_access::setX(object, x);
  perception_msgs::object_access::setY(object, y);
  perception_msgs::object_access::setYaw(object, yaw);
  return object;
}

/// Ego data of a SUMO vehicle at the origin of its own frame, without its motion
perception_msgs::msg::EgoData createEgoData(const std::string& vehicle_id,
                                            const std::string& frame_id,
                                            uint32_t station_id,
                                            const builtin_interfaces::msg::Time& stamp) {
  perception_msgs::msg::EgoData data;
  data.header.stamp = stamp;
  data.header.frame_id = frame_id;
  perception_msgs::object_access::initializeState(data.state, perception_msgs::msg::EGO::MODEL_ID);
  data.state.header = data.header;
  perception_msgs::object_access::setX(data.state, 0.0);
  perception_msgs::object_access::setY(data.state, 0.0);
  perception_msgs::object_access::setZ(data.state, 0.0);
  perception_msgs::object_access::setRoll(data.state, 0.0);
  perception_msgs::object_access::setYaw(data.state, 0.0);
  // SUMO slope is in degrees, positive is uphill. ROS pitch is positive nose-down.
  perception_msgs::object_access::setPitch(data.state, -libsumo::Vehicle::getSlope(vehicle_id) * M_PI / 180.0);
  data.state.classifications.push_back(utils::classifySumoVehicleType(libsumo::Vehicle::getTypeID(vehicle_id)));
  data.vehicle_id = station_id;  // becomes the station ID of the CAM
  data.length = libsumo::Vehicle::getLength(vehicle_id);
  data.width = libsumo::Vehicle::getWidth(vehicle_id);
  data.height = libsumo::Vehicle::getHeight(vehicle_id);
  return data;
}

/// Ego data of a connected vehicle in its own frame, published on ~/<source-name>/ego_data and sent as its CAM
perception_msgs::msg::EgoData createConnectedVehicleData(const ObjectListSource& source,
                                                         const builtin_interfaces::msg::Time& stamp) {
  auto data = createEgoData(source.name, source.name, source.etsi_station_id, stamp);
  const double speed = libsumo::Vehicle::getSpeed(source.name);
  perception_msgs::object_access::setVelLon(data.state, speed);
  perception_msgs::object_access::setVelLat(data.state, libsumo::Vehicle::getLateralSpeed(source.name));
  perception_msgs::object_access::setAccLon(data.state, libsumo::Vehicle::getAcceleration(source.name));
  perception_msgs::object_access::setYawRate(data.state, source.yaw_rate);
  perception_msgs::object_access::setStandstill(data, speed <= EGO_STANDSTILL_THRESHOLD);
  return data;
}

constexpr double CONNECTED_VEHICLE_RESPAWN_DELAY = 5.0;  // s between failed spawn attempts of a connected vehicle

// s of simulation time between checks of the route length ahead of a connected vehicle. Each check extends the route to
// requiredRouteLengthAhead, of which the vehicle uses up only a few meters until the next check.
constexpr double CONNECTED_VEHICLE_ROUTE_CHECK_INTERVAL = 0.1;

/// Declares a parameter of any type if it is set, e.g. in the parameter file, and returns its value (NOT_SET otherwise)
rclcpp::ParameterValue declareIfSet(rclcpp::Node& node, const std::string& name, const std::string& description) {
  if (node.get_node_parameters_interface()->get_parameter_overrides().count(name) == 0) return rclcpp::ParameterValue{};
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.dynamic_typing = true;
  const auto value = node.declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
  RCLCPP_INFO(node.get_logger(), "Loaded parameter '%s': %s", name.c_str(), rclcpp::to_string(value).c_str());
  return value;
}

/// Value of a numeric parameter, which may also be given as integer, e.g. 50 instead of 50.0
std::optional<double> toNumber(const rclcpp::ParameterValue& value, const std::string& name) {
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return std::nullopt;
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return static_cast<double>(value.get<int64_t>());
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return value.get<double>();
    default:
      throw std::invalid_argument(name + " must be a number");
  }
}

/// Value of a numeric array parameter, which may also be given as integers
std::vector<double> toNumbers(const rclcpp::ParameterValue& value, const std::string& name) {
  switch (value.get_type()) {
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return {};
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: {
      const auto integers = value.get<std::vector<int64_t>>();
      return std::vector<double>(integers.begin(), integers.end());
    }
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      return value.get<std::vector<double>>();
    default:
      throw std::invalid_argument(name + " must be a list of numbers");
  }
}

bool isSet(const rclcpp::ParameterValue& value) { return value.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET; }

/// Value of an optional boolean parameter; the default if the parameter is not set
bool loadOptionalBool(rclcpp::Node& node, const std::string& name, bool default_value, const std::string& description) {
  const auto value = declareIfSet(node, name, description);
  if (!isSet(value)) return default_value;
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
    throw std::invalid_argument(name + " must be true or false");
  }
  return value.get<bool>();
}

/// ETSI ITS station ID from an optional parameter; the default if the parameter is not set
uint32_t loadEtsiStationId(rclcpp::Node& node, const std::string& name, uint32_t default_id) {
  const auto value = declareIfSet(node, name, "ETSI ITS station ID (0 to 4294967295)");
  if (!isSet(value)) return default_id;
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
    throw std::invalid_argument(name + " must be an integer");
  }
  return toEtsiStationId(value.get<int64_t>());
}

// Requests of the node's own TraCI client, as TraCI messages (big-endian: length, command length, command id, content):
// setOrder(0), as simulation_time_controller uses 1, then a step to 1e9 s, a time SUMO never reaches. So the client
// never holds a step, but keeps SUMO running after the other clients (SUMO stops for good once its last client closed).
constexpr std::array<unsigned char, 24> OWN_TRACI_CLIENT_REQUESTS{
    0, 0, 0, 10, 6, libsumo::CMD_SETORDER, 0, 0, 0, 0, 0, 0, 0, 14, 10, libsumo::CMD_SIMSTEP, 0x41, 0xCD, 0xCD, 0x65, 0, 0, 0, 0};

// Connects the node's own TraCI client, retrying until SUMO's TraCI server listens, and sends its requests. The
// connection stays open as long as the node runs; SUMO's replies are never read.
void connectOwnTraciClient(const int port) {
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  while (true) {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the socket API takes the address as generic sockaddr
    if (connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0) {
      send(fd, OWN_TRACI_CLIENT_REQUESTS.data(), OWN_TRACI_CLIENT_REQUESTS.size(), MSG_NOSIGNAL);
      return;
    }
    ::close(fd);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

// Whether fd is a socket of SUMO's TraCI server, i.e. has the local port traci_port. If SUMO has closed it and the
// descriptor is reused, the new socket has another local port.
bool isTraciServerSocket(const int fd, const int traci_port) {
  sockaddr_in addr{};
  socklen_t len = sizeof(addr);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the socket API takes the address as generic sockaddr
  return getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0 && addr.sin_family == AF_INET &&
         ntohs(addr.sin_port) == traci_port;
}

// Hands every message already queued for the subscription to the callback, ahead of the executor
template <typename SubscriptionT, typename CallbackT>
void takeQueued(const SubscriptionT& subscription, const CallbackT& callback) {
  using MessageT = typename SubscriptionT::element_type::ROSMessageType;
  MessageT msg;
  rclcpp::MessageInfo info;
  while (subscription && subscription->take(msg, info)) callback(std::make_shared<MessageT>(msg));
}

}  // namespace

SumoInterface::SumoInterface() : Node("sumo_interface") {
  // Simulation parameters
  this->declareAndLoadParameter("headless_mode", headless_mode_, "Run SUMO in headless mode (without GUI)", false);
  this->declareAndLoadParameter("start_on_launch", sumo_start_on_launch_,
                                "Start SUMO immediately when GUI is used (adds `--start`)", false);
  this->declareAndLoadParameter(
      "realtime_factor", rt_factor_,
      "Factor to speed up or slow down simulation time; not applied while external TraCI clients are connected", false);
  this->declareAndLoadParameter("sim_step", sim_step_, "Step size for the SUMO simulation", false);
  this->declareAndLoadParameter("map", map_, "SUMO map name, loads `<map_directory>/<map>.sumocfg`", false);
  this->declareAndLoadParameter(
      "map_directory", map_directory_,
      "Directory of the SUMO configs `<map>.sumocfg`; if empty, the demo maps installed with the package in "
      "`share/sumo_interface/maps`",
      false);
  this->declareAndLoadParameter("objects_frequency", obj_freq_, "Publish frequency for the object list", false);
  this->declareAndLoadParameter("sumo_time_to_teleport", sumo_time_to_teleport_,
                                "SUMO time-to-teleport in seconds (-1 disables jam teleportation)", false);
  this->declareAndLoadParameter(
      "sumo_max_num_vehicles", sumo_max_num_vehicles_,
      "Maximum number of vehicles in the network at the same time (SUMO `--max-num-vehicles`): while it is reached, SUMO delays "
      "inserting vehicles from the route files. The ego vehicle and the connected vehicles count towards it, but are inserted "
      "anyway, so the background traffic is limited to `sumo_max_num_vehicles` minus their number",
      false);
  this->declareAndLoadParameter("sumo_rerouting_period", sumo_rerouting_period_,
                                "SUMO `device.rerouting.period` in seconds (0 = reroute at departure only)", false);
  this->declareAndLoadParameter(
      "start_unix_time_stamp", start_unix_time_stamp_,
      "Offset in seconds added to the SUMO time to obtain the ROS time, e.g. the Unix time required by "
      "ETSI ITS messages (< 0 uses the wall-clock time at simulation start, 0 starts the ROS time at 0)",
      false);

  // TraCI server parameters
  this->declareAndLoadParameter("enable_traci_server", enable_traci_server_,
                                "Enable the TraCI server for external clients that connect to SUMO, e.g. "
                                "[simulation_time_controller](https://github.com/openads-project/simulation_time_controller), "
                                "see also [TraCI Clients](../docs/IMPLEMENTATION.md#traci-clients)",
                                false);
  this->declareAndLoadParameter("traci_server_port", traci_server_port_, "Listening port for external TraCI clients", false);
  this->declareAndLoadParameter("traci_server_num_clients", traci_server_num_clients_,
                                "Number of external TraCI clients. SUMO waits for all of them at its start", false);

  // Ego vehicle parameters
  this->declareAndLoadParameter("enable_ego_vehicle", enable_ego_vehicle_, "Enable a controllable ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_id", ego_vehicle_id_, "Unique SUMO ID used for the ego vehicle", false);
  try {
    ego_etsi_station_id_ = loadEtsiStationId(*this, "ego_etsi_station_id", defaultEtsiStationId(ego_vehicle_id_));
  } catch (const std::invalid_argument& ex) {
    RCLCPP_FATAL(this->get_logger(), "Invalid parameter 'ego_etsi_station_id': %s, exiting", ex.what());
    exit(EXIT_FAILURE);
  }
  this->declareAndLoadParameter("ego_vehicle_type", ego_vehicle_type_, "SUMO vehicle type for the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_speed", ego_spawn_speed_, "Initial ego vehicle speed in m/s", false);
  this->declareAndLoadParameter("ego_spawn_pose", ego_spawn_pose_, "Ego vehicle spawn pose", false);
  this->declareAndLoadParameter("ego_vehicle_length", ego_vehicle_length_,
                                "Configured ego vehicle length in meters (-1.0 for SUMO default)", false);
  this->declareAndLoadParameter("ego_vehicle_width", ego_vehicle_width_,
                                "Configured ego vehicle width in meters (-1.0 for SUMO default)", false);
  this->declareAndLoadParameter("ego_vehicle_height", ego_vehicle_height_,
                                "Configured ego vehicle height in meters (-1.0 for SUMO default)", false);
  this->declareAndLoadParameter("ego_radius", ego_radius_,
                                "Radius in meters for including objects relative to ego (-1 for unlimited)", false);

  // Target frame parameters
  this->declareAndLoadParameter("target_frame_id", target_frame_id_, "Target frame ID", false);
  this->declareAndLoadParameter("target_frame_origin_utm_x", target_frame_origin_utm_x_, "Target frame origin UTM x coordinate",
                                false);
  this->declareAndLoadParameter("target_frame_origin_utm_y", target_frame_origin_utm_y_, "Target frame origin UTM y coordinate",
                                false);
  this->declareAndLoadParameter("target_frame_origin_yaw", target_frame_origin_yaw_, "Target frame origin yaw in degrees", false);
  this->declareAndLoadParameter("target_frame_utm_zone", target_frame_utm_zone_, "Target frame UTM zone", false);
  this->declareAndLoadParameter("target_frame_utm_northp", target_frame_utm_northp_, "Target frame UTM north/south hemisphere",
                                false);
  this->declareAndLoadParameter("target_frame_fov_radius", target_frame_fov_radius_,
                                "Radius in meters for target-frame FoV object list publishing (<= 0 disables)", false);

  // ETSI ITS message parameters
  this->declareAndLoadParameter(
      "enable_etsi_its_messages", enable_etsi_its_messages_,
      "Publish object lists as ETSI ITS CPMs and ego data as ETSI ITS CAM (requires Unix time, see `start_unix_time_stamp`); for "
      "the object list sources the default, see [per-source outputs](../docs/IMPLEMENTATION.md#object-list-sources)",
      false);

  // Roadside units and connected vehicles publishing object lists
  this->declareAndLoadParameter("visualize_object_list_sources", visualize_object_list_sources_,
                                "Draw the roadside units and the perception regions of the [object list "
                                "sources](../docs/IMPLEMENTATION.md#object-list-sources) in the SUMO GUI; default of each source",
                                false);
  this->declareAndLoadParameter(
      "publish_perception_regions", publish_perception_regions_,
      "Publish the perception region of the [object list sources](../docs/IMPLEMENTATION.md#object-list-sources) on "
      "`~/<source-name>/perception_region`; default of each source",
      false);

  // Routes of the connected vehicles
  this->declareAndLoadParameter(
      "connected_vehicle_routes.enabled", enable_connected_vehicle_routes_,
      "Publish the [routes of the connected vehicles](../docs/IMPLEMENTATION.md#connected-vehicle-routes); default of each "
      "connected vehicle",
      false);
  const RouteConfig default_route_config;
  this->declareAndLoadParameter(
      "connected_vehicle_routes.frequency", connected_vehicle_route_frequency_,
      "Maximum frequency of the routes in Hz (at most `objects_frequency`); a route of 320 m is about 70 KiB", false);
  this->declareAndLoadParameter("connected_vehicle_routes.sampling_distance", route_config_.sampling_distance,
                                "Distance between route elements in m", false);
  this->declareAndLoadParameter("connected_vehicle_routes.length_ahead", route_config_.length_ahead,
                                "Length of the routes ahead of the vehicles in m", false);
  this->declareAndLoadParameter("connected_vehicle_routes.length_behind", route_config_.length_behind,
                                "Length of the routes behind the vehicles in m", false);
  if (connected_vehicle_route_frequency_ <= 0.0) {
    RCLCPP_ERROR(this->get_logger(), "connected_vehicle_routes.frequency must be positive, using 10 Hz");
    connected_vehicle_route_frequency_ = 10.0;
  }
  if (route_config_.sampling_distance <= 0.0) {
    RCLCPP_ERROR(this->get_logger(), "connected_vehicle_routes.sampling_distance must be positive, using %.1f m",
                 default_route_config.sampling_distance);
    route_config_.sampling_distance = default_route_config.sampling_distance;
  }
  if (route_config_.length_ahead < 0.0 || route_config_.length_behind < 0.0) {
    RCLCPP_ERROR(this->get_logger(),
                 "connected_vehicle_routes.length_ahead and length_behind must not be negative, "
                 "using %.1f m and %.1f m",
                 default_route_config.length_ahead, default_route_config.length_behind);
    route_config_.length_ahead = default_route_config.length_ahead;
    route_config_.length_behind = default_route_config.length_behind;
  }

  // Route requests of the connected vehicles
  this->declareAndLoadParameter(
      "connected_vehicle_route_requests.enabled", enable_connected_vehicle_route_requests_,
      "Offer the [route request services](../docs/IMPLEMENTATION.md#connected-vehicle-route-requests) of the connected "
      "vehicles; default of each connected vehicle",
      false);
  const double default_max_waypoint_distance = route_request_max_waypoint_distance_;
  this->declareAndLoadParameter("connected_vehicle_route_requests.max_waypoint_distance", route_request_max_waypoint_distance_,
                                "Maximum distance between a requested waypoint and the lane it is matched to in m", false);
  if (route_request_max_waypoint_distance_ <= 0.0) {
    RCLCPP_ERROR(this->get_logger(),
                 "connected_vehicle_route_requests.max_waypoint_distance must be positive, using "
                 "%.1f m",
                 default_max_waypoint_distance);
    route_request_max_waypoint_distance_ = default_max_waypoint_distance;
  }

  // After the parameters above, which are the defaults of the output parameters of each source
  loadObjectListSources();

  // Initialize ego control state
  automated_control_command_.speed = std::max(0.0, ego_spawn_speed_);
  automated_control_command_.steering = 0.0;
  automated_control_command_.accel = std::nullopt;

  tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  this->setup();
}

SumoInterface::~SumoInterface() {
  libsumo::Simulation::close();
  RCLCPP_INFO(this->get_logger(), "SUMO simulation closed");
}

template <typename T>
void SumoInterface::declareAndLoadParameter(const std::string& name,
                                            T& param,
                                            const std::string& description,
                                            const bool add_to_auto_reconfigurable_params,
                                            const bool is_required,
                                            const bool read_only,
                                            const std::optional<double>& from_value,
                                            const std::optional<double>& to_value,
                                            const std::optional<double>& step_value,
                                            const std::string& additional_constraints) {
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.description = description;
  param_desc.additional_constraints = additional_constraints;
  param_desc.read_only = read_only;

  if (from_value.has_value() && to_value.has_value()) {
    if constexpr (std::is_integral_v<T>) {
      rcl_interfaces::msg::IntegerRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 1);
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value())).set__step(step);
      param_desc.integer_range = {range};
    } else if constexpr (std::is_floating_point_v<T>) {
      rcl_interfaces::msg::FloatingPointRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 1.0);
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value())).set__step(step);
      param_desc.floating_point_range = {range};
    } else {
      RCLCPP_WARN(this->get_logger(), "Parameter type of parameter '%s' does not support specifying a range", name.c_str());
    }
  }

  if constexpr (std::is_floating_point_v<T>) {
    param_desc.dynamic_typing = true;  // numbers may also be given as integers, e.g. 0 instead of 0.0
    this->declare_parameter(name, rclcpp::ParameterValue{}, param_desc);
  } else {
    this->declare_parameter(name, rclcpp::ParameterValue(param).get_type(), param_desc);
  }

  try {
    if constexpr (std::is_floating_point_v<T>) {
      const auto number = toNumber(this->get_parameter(name).get_parameter_value(), name);
      if (!number) throw rclcpp::exceptions::ParameterUninitializedException(name);
      param = static_cast<T>(*number);
    } else {
      param = this->get_parameter(name).get_value<T>();
    }
    std::stringstream ss;
    ss << "Loaded parameter '" << name << "': ";
    if constexpr (is_vector_v<T>) {
      ss << "[";
      for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
      ss << "]";
    } else {
      ss << param;
    }
    RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
  } catch (rclcpp::exceptions::ParameterUninitializedException&) {
    if (is_required) {
      RCLCPP_FATAL_STREAM(this->get_logger(), "Missing required parameter '" << name << "', exiting");
      exit(EXIT_FAILURE);
    } else {
      std::stringstream ss;
      ss << "Missing parameter '" << name << "', using default value: ";
      if constexpr (is_vector_v<T>) {
        ss << "[";
        for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "");
        ss << "]";
      } else {
        ss << param;
      }
      RCLCPP_WARN_STREAM(this->get_logger(), ss.str());
      this->set_parameters({rclcpp::Parameter(name, rclcpp::ParameterValue(param))});
    }
  }

  if (add_to_auto_reconfigurable_params) {
    std::function<void(const rclcpp::Parameter&)> setter = [&param, name](const rclcpp::Parameter& p) {
      if constexpr (std::is_floating_point_v<T>) {
        param = static_cast<T>(toNumber(p.get_parameter_value(), name).value_or(param));
      } else {
        param = p.get_value<T>();
      }
    };
    auto_reconfigurable_params_.push_back(std::make_tuple(name, setter));
  }
}

rcl_interfaces::msg::SetParametersResult SumoInterface::parametersCallback(const std::vector<rclcpp::Parameter>& parameters) {
  for (const auto& param : parameters) {
    for (auto& auto_reconfigurable_param : auto_reconfigurable_params_) {
      if (param.get_name() == std::get<0>(auto_reconfigurable_param)) {
        std::get<1>(auto_reconfigurable_param)(param);
        RCLCPP_INFO(this->get_logger(), "Reconfigured parameter '%s'", param.get_name().c_str());
        break;
      }
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  return result;
}

void SumoInterface::setup() {
  // Validate parameters
  if (sim_step_ <= 0.0 || rt_factor_ <= 0.0) {
    RCLCPP_FATAL(get_logger(), "Invalid simulation parameters: step=%f, rt_factor=%f, both need to be >= 0.0", sim_step_,
                 rt_factor_);
    exit(EXIT_FAILURE);
  }

  const std::string map_directory =
      map_directory_.empty() ? ament_index_cpp::get_package_share_directory("sumo_interface") + "/maps" : map_directory_;
  const std::string sumo_config_file = map_directory + "/" + map_ + ".sumocfg";
  if (!std::filesystem::is_regular_file(sumo_config_file)) {
    RCLCPP_FATAL(get_logger(), "SUMO config '%s' not found, check the parameters map and map_directory",
                 sumo_config_file.c_str());
    exit(EXIT_FAILURE);
  }

  // Initialize SUMO
  RCLCPP_INFO(this->get_logger(), "SUMO interface node started with SUMO config '%s'", sumo_config_file.c_str());
  const std::string sumo_command = headless_mode_ ? "sumo" : "sumo-gui";

  std::vector<std::string> cmd = {
      sumo_command, "-c", sumo_config_file, "--no-step-log", "--step-length", std::to_string(sim_step_)};
  cmd.emplace_back("--time-to-teleport");
  cmd.emplace_back(std::to_string(sumo_time_to_teleport_));
  cmd.emplace_back("--max-num-vehicles");
  cmd.emplace_back(std::to_string(sumo_max_num_vehicles_));
  cmd.emplace_back("--device.rerouting.period");
  cmd.emplace_back(std::to_string(sumo_rerouting_period_));

  if (!headless_mode_ && sumo_start_on_launch_) {
    cmd.emplace_back("--start");
  }

  if (enable_traci_server_) {
    cmd.emplace_back("--remote-port");
    cmd.emplace_back(std::to_string(traci_server_port_));
    cmd.emplace_back("--num-clients");
    cmd.emplace_back(std::to_string(traci_server_num_clients_ + 1));  // and the node's own client

    if (traci_server_num_clients_ > 0) {
      RCLCPP_INFO(this->get_logger(), "TraCI server listening on port %d, waiting for %d client(s)", traci_server_port_,
                  traci_server_num_clients_);
    } else {
      RCLCPP_INFO(this->get_logger(), "TraCI server listening on port %d for internal client. No external clients required.",
                  traci_server_port_);
    }
  }

  // Start SUMO with a timeout to prevent blocking indefinitely
  std::future<std::pair<int, std::string>> start_future =
      std::async(std::launch::async, [&cmd]() { return libsumo::Simulation::start(cmd); });
  // SUMO waits for its TraCI clients while it starts, the node's own one included
  if (enable_traci_server_) std::thread(connectOwnTraciClient, traci_server_port_).detach();

  RCLCPP_INFO(this->get_logger(), "Starting SUMO simulation...");

  auto wait_duration = std::chrono::duration<double>(traci_connection_timeout_);
  if (start_future.wait_for(wait_duration) == std::future_status::timeout) {
    RCLCPP_FATAL(this->get_logger(),
                 "SUMO failed to start within the %.1f second timeout. Likely waiting for TraCI clients that did not connect. "
                 "Shutting down.",
                 traci_connection_timeout_);
    // Ensure clean exit
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    exit(EXIT_FAILURE);
  }

  auto result = start_future.get();
  RCLCPP_INFO(this->get_logger(), "Started: %s", result.second.c_str());

  // The ROS time is the SUMO time shifted by an offset, e.g. to provide the Unix time required by ETSI ITS messages
  if (start_unix_time_stamp_ < 0.0) {
    const auto wall_time = rclcpp::Duration::from_nanoseconds(rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds());
    clock_offset_ = wall_time - rclcpp::Duration::from_seconds(libsumo::Simulation::getTime());
  } else {
    clock_offset_ = rclcpp::Duration::from_seconds(start_unix_time_stamp_);
  }
  RCLCPP_INFO(this->get_logger(), "ROS time is SUMO time + %.3f s", clock_offset_.seconds());

  if (enable_traci_server_) {
    // SUMO's TraCI server runs in this process, so its sockets for the clients are among the node's file descriptors
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/fd")) {
      const int fd = std::stoi(entry.path().filename().string());
      if (isTraciServerSocket(fd, traci_server_port_)) traci_sockets_.push_back(fd);
    }
    traci_clients_connected_ = traciClientsConnected();
    if (traci_clients_connected_) {
      RCLCPP_INFO(this->get_logger(), "TraCI clients connected: SUMO advances only when they step it");
    }
  }

  // Callback for dynamic parameter configuration
  parameters_callback_ =
      this->add_on_set_parameters_callback(std::bind(&SumoInterface::parametersCallback, this, std::placeholders::_1));

  // Publisher for publishing outgoing messages
  clock_publisher_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing clock to '%s'", clock_publisher_->get_topic_name());
  global_obj_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>("~/global_object_list", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing global object-list to '%s'", global_obj_publisher_->get_topic_name());
  target_frame_fov_obj_publisher_ =
      this->create_publisher<perception_msgs::msg::ObjectList>("~/target_frame_fov_object_list", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing target-frame FoV object-list to '%s'",
              target_frame_fov_obj_publisher_->get_topic_name());
  rclcpp::QoS qos_latching = rclcpp::QoS(rclcpp::KeepLast(1));
  qos_latching.transient_local();
  qos_latching.reliable();
  map_info_pub_ = this->create_publisher<std_msgs::msg::String>("~/map_info", qos_latching);
  RCLCPP_INFO(this->get_logger(), "Publishing map info to '%s'", map_info_pub_->get_topic_name());
  publishMapInfo();

  // Timer for repeatedly invoking a callback
  startSimTimer();

  if (!utils::loadSumoMapOrigin(sumo_config_file, sumo_map_origin_, this->get_logger())) {
    RCLCPP_WARN(this->get_logger(), "Falling back to SUMO (0,0) for sumo_map origin");
  }

  publishMapTransform();

  target_frame_config_ = utils::createTargetFrameConfig(!target_frame_id_.empty(), target_frame_id_, target_frame_origin_utm_x_,
                                                        target_frame_origin_utm_y_, target_frame_origin_yaw_,
                                                        target_frame_utm_zone_, target_frame_utm_northp_);

  if (target_frame_config_.enabled) {
    RCLCPP_INFO(this->get_logger(), "Using target frame '%s' (UTM origin: %.2f, %.2f, yaw: %.2f°)",
                target_frame_config_.frame_id.c_str(), target_frame_config_.origin_utm_x, target_frame_config_.origin_utm_y,
                target_frame_origin_yaw_);
  }

  // Setup ego vehicle if enabled
  if (enable_ego_vehicle_) {
    obj_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>("~/ego_vehicle/object_list", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing object-list to '%s'", obj_publisher_->get_topic_name());
    ego_data_pub_ = this->create_publisher<perception_msgs::msg::EgoData>("~/ego_vehicle/ego_data", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing ego data to '%s'", ego_data_pub_->get_topic_name());
    gnss_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("~/ego_vehicle/gnss", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing GNSS fix to '%s'", gnss_pub_->get_topic_name());
    publishGnssTransform();
    automated_control_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        "~/ego_vehicle/controls_automated", 10, std::bind(&SumoInterface::handleAutomatedControl, this, std::placeholders::_1));
    manual_control_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
        "~/ego_vehicle/controls_manual", 10, std::bind(&SumoInterface::handleManualControl, this, std::placeholders::_1));
    manual_control_override_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "~/ego_vehicle/manual_control_override", 10,
        std::bind(&SumoInterface::handleManualControlOverride, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Subscribed to automated control topic: '%s'", automated_control_sub_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Subscribed to manual control topic: '%s'", manual_control_sub_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Subscribed to manual control override topic: '%s'",
                manual_control_override_sub_->get_topic_name());
    initEgoVehicle();
  }

  setupObjectListSources();

  // The ego vehicle follows enable_etsi_its_messages, each source its own setting
  if (enable_etsi_its_messages_ || std::any_of(object_list_sources_.begin(), object_list_sources_.end(),
                                               [](const ObjectListSource& source) { return source.enable_etsi_its_messages; })) {
    setupEtsiItsMessages();
  }
}

void SumoInterface::setupEtsiItsMessages() {
  constexpr double ETSI_ITS_EPOCH_UNIX_TIME = 1072915200.0;  // 2004-01-01, start of the ETSI ITS timestamps
  if (clock_offset_.seconds() < ETSI_ITS_EPOCH_UNIX_TIME) {
    RCLCPP_WARN(this->get_logger(),
                "ETSI ITS messages require the ROS time to be a Unix time after 2004; set 'start_unix_time_stamp' "
                "to a negative value (wall-clock time) or to a Unix time");
  }

  // The conversions look up the transforms from the message frames to UTM. This node knows all of them, so it fills
  // a local buffer directly instead of listening to /tf, where its own ego transform would only arrive after the
  // conversion. Lookups are checked before each conversion (see requireEtsiTransform), so the conversions never wait;
  // the dedicated-thread flag only keeps tf2_ros from rejecting their lookups with timeout, and the steady clock keeps
  // any wait finite, as the simulation clock stands still while the simulation callback blocks.
  etsi_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME));
  etsi_tf_buffer_->setUsingDedicatedThread(true);
  etsi_utm_origin_ = utils::sumoMapOriginToUTM(sumo_map_origin_);
  etsi_utm_frame_ = utils::utmFrameId(etsi_utm_origin_.zone, etsi_utm_origin_.northp);
  etsi_tf_buffer_->setTransform(utils::computeSumoMapTransform(this->now(), sumo_map_origin_), this->get_name(), true);
  if (target_frame_config_.enabled) {
    etsi_tf_buffer_->setTransform(utils::computeTargetFrameTransform(this->now(), target_frame_config_), this->get_name(), true);
  }

  if (enable_ego_vehicle_ && enable_etsi_its_messages_) {
    cpm_pub_ = this->create_publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>("~/ego_vehicle/cpm", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing CPM to '%s'", cpm_pub_->get_topic_name());
    cam_pub_ = this->create_publisher<etsi_its_cam_msgs::msg::CAM>("~/ego_vehicle/cam", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing CAM to '%s'", cam_pub_->get_topic_name());
  }

  for (auto& source : object_list_sources_) {
    if (!source.enable_etsi_its_messages) continue;
    // The frames of connected vehicles are added in every object list cycle
    if (source.type == ObjectListSource::Type::RSU) {
      etsi_tf_buffer_->setTransform(utils::computeSumoMapChildTransform(this->now(), source.name, source.pose_in_map.x,
                                                                        source.pose_in_map.y, source.pose_in_map.yaw),
                                    this->get_name(), true);
    }
    source.cpm_pub =
        this->create_publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>("~/" + source.name + "/cpm", 10);
    RCLCPP_INFO(this->get_logger(), "Publishing CPM of '%s' to '%s'", source.name.c_str(), source.cpm_pub->get_topic_name());
    if (source.type == ObjectListSource::Type::VEHICLE) {
      source.cam_pub = this->create_publisher<etsi_its_cam_msgs::msg::CAM>("~/" + source.name + "/cam", 10);
      RCLCPP_INFO(this->get_logger(), "Publishing CAM of '%s' to '%s'", source.name.c_str(), source.cam_pub->get_topic_name());
    }
  }
}

void SumoInterface::publishMapInfo() {
  std_msgs::msg::String msg;
  msg.data = map_;
  map_info_pub_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "Published map info: '%s'", map_.c_str());
}

void SumoInterface::publishMapTransform() {
  auto t = utils::computeSumoMapTransform(this->now(), sumo_map_origin_);
  tf_static_broadcaster_->sendTransform(t);
  RCLCPP_INFO(this->get_logger(), "Published static transform from %s to sumo_map", t.header.frame_id.c_str());
}

void SumoInterface::publishGnssTransform() {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->now();
  t.header.frame_id = "ego_vehicle";
  t.child_frame_id = "gnss";
  t.transform.translation.x = 0.0;
  t.transform.translation.y = 0.0;
  t.transform.translation.z = 1.0;
  t.transform.rotation.w = 1.0;
  tf_static_broadcaster_->sendTransform(t);
  RCLCPP_INFO(this->get_logger(), "Published static transform from ego_vehicle to gnss");
}

void SumoInterface::simCallback() {
  // Generate and publish clock message
  double sim_time = libsumo::Simulation::getTime();
  RCLCPP_DEBUG(this->get_logger(), "SUMO simulation time: %f", sim_time);
  rosgraph_msgs::msg::Clock clock_msg;
  clock_msg.clock = utils::sumoToRosTime(sim_time, clock_offset_);
  clock_publisher_->publish(clock_msg);

  // Publish object list at specified frequency
  if ((obj_freq_ > 0 && (std::fabs(std::remainder(sim_time, (1.0 / obj_freq_))) <= PUBLISH_FREQ_EPSILON)) || sim_time == 0.0) {
    publishObjectLists(clock_msg.clock);
  }

  // Keep connected vehicles driving
  updateConnectedVehicles();

  // Handle the control commands received by now, so they apply from this step on. The executor would run their callbacks
  // only after this one, and while TraCI clients step SUMO, commands arrive during the previous step.
  takeQueued(manual_control_override_sub_, [this](auto msg) { handleManualControlOverride(msg); });
  takeQueued(manual_control_sub_, [this](auto msg) { handleManualControl(msg); });
  takeQueued(automated_control_sub_, [this](auto msg) { handleAutomatedControl(msg); });

  // Apply ego control and step simulation. With TraCI clients, SUMO holds the step until each of them has requested it.
  applyEgoControl();
  try {
    libsumo::Simulation::step();
  } catch (const std::exception&) {
    // A stop signal fails a step that a TraCI client holds; the shutdown it triggers follows a moment later
    if (rclcpp::ok() && rclcpp::sleep_for(std::chrono::milliseconds(100))) throw;
  }

  // Once the external TraCI clients have closed, SUMO runs on thanks to the node's own client: pace it again
  if (traci_clients_connected_ && !traciClientsConnected()) {
    traci_clients_connected_ = false;
    RCLCPP_INFO(this->get_logger(), "TraCI clients have closed at sim time %.2f s: running alone at realtime_factor %.2f",
                libsumo::Simulation::getTime(), rt_factor_);
    startSimTimer();
  }
}

void SumoInterface::startSimTimer() {
  if (sim_timer_) sim_timer_->cancel();
  // A period of 0 runs the next step at once: while TraCI clients step SUMO, they set the pace
  const double period = traci_clients_connected_ ? 0.0 : sim_step_ / rt_factor_;
  sim_timer_ = this->create_wall_timer(std::chrono::duration<double>(period), std::bind(&SumoInterface::simCallback, this));
}

bool SumoInterface::traciClientsConnected() const {
  // SUMO closes its socket for a client once the client has closed; the one for the node's own client stays open
  return std::count_if(traci_sockets_.begin(), traci_sockets_.end(),
                       [this](const int fd) { return isTraciServerSocket(fd, traci_server_port_); }) > 1;
}

void SumoInterface::initEgoVehicle() {
  if (!enable_ego_vehicle_ || ego_spawned_) return;

  const auto pose = utils::parseEgoSpawnPose(ego_spawn_pose_, this->get_logger());
  if (!pose) return;

  if (ego_vehicle_type_.empty()) ego_vehicle_type_ = "DEFAULT_VEHTYPE";

  // Check if vehicle already exists
  const auto vehicle_ids = libsumo::Vehicle::getIDList();
  if (std::find(vehicle_ids.begin(), vehicle_ids.end(), ego_vehicle_id_) != vehicle_ids.end()) {
    RCLCPP_WARN(this->get_logger(), "Ego vehicle '%s' already exists, reusing", ego_vehicle_id_.c_str());
    ego_spawned_ = true;
    return;
  }

  if (!utils::addVehicleWithDummyRoute(ego_vehicle_id_, ego_vehicle_type_, ego_spawn_speed_, this->get_logger())) {
    RCLCPP_ERROR(this->get_logger(), "Could not spawn ego vehicle '%s': no edge in the map accepts this vehicle type",
                 ego_vehicle_id_.c_str());
    return;
  }

  libsumo::Vehicle::moveToXY(ego_vehicle_id_, "", -1, pose->x, pose->y, pose->angle_deg,
                             2);  // keepRoute=2: place vehicle at arbitrary XY regardless of route
  RCLCPP_INFO(this->get_logger(), "Spawned ego vehicle '%s' (station ID %u) at SUMO XY (%.2f, %.2f) heading=%.1f deg",
              ego_vehicle_id_.c_str(), ego_etsi_station_id_, pose->x, pose->y, pose->angle_deg);

  // Post-spawn configuration
  libsumo::Vehicle::setSpeedMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setLaneChangeMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setSpeed(ego_vehicle_id_, std::max(0.0, ego_spawn_speed_));
  if (ego_vehicle_length_ > 0.0) libsumo::Vehicle::setLength(ego_vehicle_id_, ego_vehicle_length_);
  if (ego_vehicle_width_ > 0.0) libsumo::Vehicle::setWidth(ego_vehicle_id_, ego_vehicle_width_);
  if (ego_vehicle_height_ > 0.0) libsumo::Vehicle::setHeight(ego_vehicle_id_, ego_vehicle_height_);

  if (!ego_vehicle_color_.empty()) {
    utils::setVehicleColor(ego_vehicle_id_, ego_vehicle_color_, this->get_logger());
  }

  // Initialize ego state from the spawn pose.
  ego_pose_x_ = pose->x;
  ego_pose_y_ = pose->y;
  ego_pose_yaw_ = utils::sumoAngleToYaw(pose->angle_deg);
  ego_current_speed_ = std::max(0.0, ego_spawn_speed_);
  ego_pose_initialized_ = true;
  ego_current_accel_ = 0.0;
  ego_current_yaw_rate_ = 0.0;
  ego_current_steering_angle_ = 0.0;
  ego_current_steering_rate_ = 0.0;
  ego_is_standstill_ = ego_current_speed_ <= EGO_STANDSTILL_THRESHOLD;

  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    automated_control_command_.speed = ego_current_speed_;
    automated_control_command_.steering = 0.0;
    automated_control_command_.accel = std::nullopt;
    manual_control_command_.speed = 0.0;
    manual_control_command_.steering = 0.0;
    manual_control_command_.accel = std::nullopt;
  }

  ego_spawned_ = true;
}

void SumoInterface::updateControlCommand(EgoControlCommand& command,
                                         const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg,
                                         const char* source_name,
                                         bool is_active) {
  command.speed = msg->drive.speed;
  // Treat near-zero acceleration as "not provided" so speed setpoints work as expected
  if (std::isfinite(msg->drive.acceleration) && std::abs(msg->drive.acceleration) > 1e-3) {
    command.accel = msg->drive.acceleration;
  } else {
    command.accel = std::nullopt;
  }
  command.steering = msg->drive.steering_angle;

  if (is_active) {
    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                          "%s control received: speed=%.2f m/s accel=%.2f m/s^2 steer=%.3f rad", source_name, command.speed,
                          command.accel.has_value() ? command.accel.value() : 0.0, command.steering);
  } else {
    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                          "%s control received (inactive): speed=%.2f m/s accel=%.2f m/s^2 steer=%.3f rad", source_name,
                          command.speed, command.accel.has_value() ? command.accel.value() : 0.0, command.steering);
  }
}

void SumoInterface::handleAutomatedControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg) {
  if (!enable_ego_vehicle_) return;

  if (!ego_spawned_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Received automated control before vehicle spawned");
    return;
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);
  updateControlCommand(automated_control_command_, msg, "Automated", !manual_control_override_);
}

void SumoInterface::handleManualControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg) {
  if (!enable_ego_vehicle_) return;

  if (!ego_spawned_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Received manual control before vehicle spawned");
    return;
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);
  updateControlCommand(manual_control_command_, msg, "Manual", manual_control_override_);
}

void SumoInterface::handleManualControlOverride(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!enable_ego_vehicle_) return;

  bool changed = false;
  bool override_enabled = false;
  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    changed = (manual_control_override_ != msg->data);
    manual_control_override_ = msg->data;
    override_enabled = manual_control_override_;
  }

  if (changed) {
    RCLCPP_INFO(this->get_logger(), "Manual control override %s", override_enabled ? "enabled" : "disabled");
  }
}

void SumoInterface::applyEgoControl() {
  if (!enable_ego_vehicle_ || !ego_spawned_) return;

  // Ensure context subscription
  if (!context_subscribed_) {
    try {
      std::vector<int> vars = {libsumo::VAR_POSITION};
      libsumo::Vehicle::subscribeContext(ego_vehicle_id_, libsumo::CMD_GET_VEHICLE_VARIABLE, COLLISION_CHECK_RADIUS, vars);
      context_subscribed_ = true;
    } catch (const libsumo::TraCIException& ex) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Failed to subscribe to ego context: %s", ex.what());
    }
  }

  // Initialize pose if needed
  if (!ego_pose_initialized_) {
    try {
      auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
      ego_pose_x_ = pos.x;
      ego_pose_y_ = pos.y;
      ego_pose_yaw_ = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(ego_vehicle_id_));
      ego_pose_initialized_ = true;
    } catch (const libsumo::TraCIException& ex) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Failed to initialize ego pose: %s",
                            ex.what());
      return;
    }
  }

  EgoControlCommand active_command;
  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    active_command = manual_control_override_ ? manual_control_command_ : automated_control_command_;
  }

  const double target_speed = active_command.speed;
  const std::optional<double> target_accel = active_command.accel;
  const double target_steering = active_command.steering;

  // Allow negative speeds for reverse motion
  // Update speed
  const double dt = sim_step_;
  const double prev_speed = ego_current_speed_;
  if (!target_accel.has_value()) {
    ego_current_speed_ = target_speed;
  } else {
    double ta = target_accel.value();
    ego_current_speed_ = ego_current_speed_ + ta * dt;
    if ((ta >= 0.0 && ego_current_speed_ > target_speed) || (ta < 0.0 && ego_current_speed_ < target_speed)) {
      ego_current_speed_ = target_speed;
    }
  }
  ego_current_accel_ = dt > 0.0 ? (ego_current_speed_ - prev_speed) / dt : 0.0;

  // Integrate kinematic bicycle model
  const double wheelbase = std::max(0.1, ego_wheelbase_);
  double yaw_rate = 0.0;
  const double prev_steering_angle = ego_current_steering_angle_;
  ego_current_steering_angle_ = target_steering;
  if (std::abs(ego_current_steering_angle_) > 1e-6 && std::abs(ego_current_speed_) > 1e-6) {
    yaw_rate = ego_current_speed_ * std::tan(ego_current_steering_angle_) / wheelbase;
  }
  ego_current_yaw_rate_ = yaw_rate;
  ego_current_steering_rate_ = dt > 0.0 ? (ego_current_steering_angle_ - prev_steering_angle) / dt : 0.0;

  const double theta_mid = ego_pose_yaw_ + 0.5 * yaw_rate * dt;
  const double proposed_yaw = utils::wrapToPi(ego_pose_yaw_ + yaw_rate * dt);
  const double proposed_x = ego_pose_x_ + ego_current_speed_ * std::cos(theta_mid) * dt;
  const double proposed_y = ego_pose_y_ + ego_current_speed_ * std::sin(theta_mid) * dt;

  // Collision check
  if (wouldCollide(proposed_x, proposed_y, proposed_yaw)) {
    ego_current_speed_ = 0.0;
    ego_current_accel_ = 0.0;
    ego_current_yaw_rate_ = 0.0;
    ego_current_steering_rate_ = 0.0;
    ego_is_standstill_ = true;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Collision predicted at (%.2f, %.2f); stopping ego vehicle", proposed_x, proposed_y);
    return;
  }

  ego_pose_yaw_ = proposed_yaw;
  ego_pose_x_ = proposed_x;
  ego_pose_y_ = proposed_y;
  ego_is_standstill_ = std::abs(ego_current_speed_) <= EGO_STANDSTILL_THRESHOLD;

  // Update SUMO vehicle position
  try {
    libsumo::Vehicle::moveToXY(ego_vehicle_id_, "", 0, ego_pose_x_, ego_pose_y_, utils::yawToSumoAngle(ego_pose_yaw_), 2);
    // SUMO expects non-negative speeds; provide magnitude while internal state keeps the sign for kinematics
    libsumo::Vehicle::setSpeed(ego_vehicle_id_, std::abs(ego_current_speed_));
  } catch (const libsumo::TraCIException& ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Failed to move ego vehicle: %s",
                          ex.what());
  }
}

void SumoInterface::publishObjectLists(builtin_interfaces::msg::Time rostime) {
  // The ego-relative object list is only published once the ego vehicle is in the simulation, like its ego data
  const bool ego_available = enable_ego_vehicle_ && ego_spawned_ && ego_pose_initialized_;

  // Local object list setup
  perception_msgs::msg::ObjectList obj_list;
  obj_list.header.stamp = rostime;
  const utils::EgoFrameConfig ego_center_config{ego_available, ego_pose_x_, ego_pose_y_, ego_pose_yaw_};
  std::string obj_frame_id = target_frame_config_.enabled ? target_frame_config_.frame_id : "ego_vehicle";

  // --- Global object list setup ---
  perception_msgs::msg::ObjectList global_list;
  global_list.header.stamp = rostime;
  const utils::EgoFrameConfig no_ego_frame{};
  std::string global_frame_id = target_frame_config_.enabled ? target_frame_config_.frame_id : "sumo_map";

  const bool publish_target_frame_fov =
      target_frame_fov_obj_publisher_ && target_frame_config_.enabled && target_frame_fov_radius_ > 0.0;
  perception_msgs::msg::ObjectList target_frame_fov_list;
  if (publish_target_frame_fov) {
    target_frame_fov_list.header.stamp = rostime;
    target_frame_fov_list.header.frame_id = target_frame_config_.frame_id;
  }

  const auto vehicle_ids = libsumo::Vehicle::getIDList();

  // State of each vehicle, read from SUMO once and shared by all object lists
  std::vector<VehicleSnapshot> vehicles;
  vehicles.reserve(vehicle_ids.size());

  for (const auto& id : vehicle_ids) {
    const auto pos = libsumo::Vehicle::getPosition(id);
    const double angle_rad = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(id));
    const auto& vehicle =
        vehicles.emplace_back(VehicleSnapshot{id, Pose2D{pos.x, pos.y, angle_rad}, createObjectFromVehicle(id, rostime)});

    // Global list: all vehicles, no ego-relative transform
    {
      const auto transform = utils::transformToFrame(pos.x, pos.y, angle_rad, no_ego_frame, target_frame_config_,
                                                     sumo_map_origin_, global_frame_id, this->get_logger(), id);
      if (!transform.success) {
        RCLCPP_WARN(this->get_logger(), "Failed to transform object '%s' to target frame for global list", id.c_str());
      } else {
        global_list.header.frame_id = transform.frame_id;
        auto obj = placeObject(vehicle.object, transform.x, transform.y, transform.yaw, transform.frame_id);
        global_list.objects.push_back(obj);
        if (publish_target_frame_fov && std::hypot(transform.x, transform.y) <= target_frame_fov_radius_) {
          target_frame_fov_list.objects.push_back(obj);
        }
      }
    }

    // Local list: non-ego vehicles within radius, in ego/target frame
    if (!ego_available || id == ego_vehicle_id_) continue;
    if (!utils::withinRadius(ego_center_config, pos.x, pos.y, ego_radius_)) continue;

    {
      const auto transform = utils::transformToFrame(pos.x, pos.y, angle_rad, ego_center_config, target_frame_config_,
                                                     sumo_map_origin_, obj_frame_id, this->get_logger(), id);
      if (!transform.success) {
        RCLCPP_WARN(this->get_logger(), "Failed to transform object '%s' to target frame", id.c_str());
      } else {
        obj_list.header.frame_id = obj_frame_id;
        auto object = placeObject(vehicle.object, transform.x, transform.y, transform.yaw, transform.frame_id);
        object.state.sensor_id = {ego_etsi_station_id_};  // perceived by the ego vehicle, like by a source
        obj_list.objects.push_back(std::move(object));
      }
    }
  }

  if (obj_list.header.frame_id.empty()) obj_list.header.frame_id = obj_frame_id;
  if (global_list.header.frame_id.empty()) {
    global_list.header.frame_id = target_frame_config_.enabled ? target_frame_config_.frame_id : "sumo_map";
  }

  if (ego_available) obj_publisher_->publish(obj_list);
  global_obj_publisher_->publish(global_list);
  if (publish_target_frame_fov) {
    target_frame_fov_obj_publisher_->publish(target_frame_fov_list);
  }
  const auto ego_data = publishEgoData(rostime);

  if (enable_etsi_its_messages_ && ego_data) {
    publishEgoEtsiItsMessages(obj_list, *ego_data);
  }

  publishObjectListSources(vehicles, rostime);
}

perception_msgs::msg::Object SumoInterface::createObjectFromVehicle(const std::string& id,
                                                                    const builtin_interfaces::msg::Time& rostime) const {
  perception_msgs::msg::Object obj;

  // initialize everything in obj.state, set model_id, clear history & preds
  perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

  // set header on state; the frame is set together with the pose by placeObject
  obj.state.header.stamp = rostime;
  // lifetime ID & existence
  obj.id = vehicleIdOf(id);
  obj.existence_probability = 1.0;

  perception_msgs::object_access::setLength(obj, libsumo::Vehicle::getLength(id));
  perception_msgs::object_access::setWidth(obj, libsumo::Vehicle::getWidth(id));
  perception_msgs::object_access::setHeight(obj, libsumo::Vehicle::getHeight(id));
  perception_msgs::object_access::setVelLon(obj, libsumo::Vehicle::getSpeed(id));
  perception_msgs::object_access::setVelLat(obj, libsumo::Vehicle::getLateralSpeed(id));
  // SUMO's getAcceleration returns the longitudinal acceleration. Lateral acceleration is not directly available.
  perception_msgs::object_access::setAccLon(obj, libsumo::Vehicle::getAcceleration(id));
  // Pitch only available in HEXAMOTION Format
  // SUMO slope is in degrees, positive is uphill. ROS pitch is positive nose-down.
  // perception_msgs::object_access::setPitch(obj, -libsumo::Vehicle::getSlope(id) * M_PI / 180.0);

  auto cls = utils::classifySumoVehicleType(libsumo::Vehicle::getTypeID(id));
  obj.state.classifications.push_back(cls);

  return obj;
}

uint64_t SumoInterface::vehicleIdOf(const std::string& id) const {
  if (enable_ego_vehicle_ && id == ego_vehicle_id_) return ego_etsi_station_id_;
  for (const auto& source : object_list_sources_) {
    if (source.type == ObjectListSource::Type::VEHICLE && source.name == id) return source.etsi_station_id;
  }
  return makeInt64VehicleId(id);
}

std::optional<perception_msgs::msg::EgoData> SumoInterface::publishEgoData(const builtin_interfaces::msg::Time& rostime) {
  if (!enable_ego_vehicle_ || !ego_spawned_ || !ego_data_pub_) {
    return std::nullopt;
  }

  if (!ego_pose_initialized_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Cannot publish ego data: pose not initialized yet");
    return std::nullopt;
  }

  auto ego_msg = createEgoData(ego_vehicle_id_, "ego_vehicle", ego_etsi_station_id_, rostime);
  perception_msgs::object_access::setVelLon(ego_msg.state, ego_current_speed_);
  perception_msgs::object_access::setVelLat(ego_msg.state, 0.0);
  perception_msgs::object_access::setAccLon(ego_msg.state, ego_current_accel_);
  perception_msgs::object_access::setAccLat(ego_msg.state, 0.0);
  perception_msgs::object_access::setYawRate(ego_msg.state, ego_current_yaw_rate_);
  perception_msgs::object_access::setSteeringAngleAck(ego_msg.state, ego_current_steering_angle_);
  perception_msgs::object_access::setSteeringAngleRateAck(ego_msg.state, ego_current_steering_rate_);
  perception_msgs::object_access::setStandstill(ego_msg, ego_is_standstill_);
  ego_data_pub_->publish(ego_msg);

  // Publish sensor_msgs/NavSatFix
  if (gnss_pub_) {
    const auto geo_pos = libsumo::Simulation::convertGeo(ego_pose_x_, ego_pose_y_);
    sensor_msgs::msg::NavSatFix gnss_msg;
    gnss_msg.header.stamp = rostime;
    gnss_msg.header.frame_id = "gnss";
    gnss_msg.latitude = geo_pos.y;
    gnss_msg.longitude = geo_pos.x;
    gnss_msg.altitude = 0.0;
    gnss_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    gnss_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    gnss_pub_->publish(gnss_msg);
  }

  // Publish dynamic transform sumo_map -> ego_vehicle
  auto t = utils::computeEgoVehicleTransform(rostime, ego_pose_x_, ego_pose_y_, ego_pose_yaw_);
  tf_broadcaster_->sendTransform(t);

  return ego_msg;
}

void SumoInterface::publishEgoEtsiItsMessages(const perception_msgs::msg::ObjectList& obj_list,
                                              const perception_msgs::msg::EgoData& ego_data) {
  // The ego-relative object list is perceived by the ego vehicle, which also sends the CAM
  etsi_tf_buffer_->setTransform(utils::computeEgoVehicleTransform(ego_data.header.stamp, ego_pose_x_, ego_pose_y_, ego_pose_yaw_),
                                this->get_name());

  // The ego vehicle perceives the vehicles within ego_radius around its origin; without a radius, its region is unbounded
  std::optional<etsi_its_cpm_ts_msgs::msg::Shape> perception_region;
  if (ego_radius_ > 0.0) {
    PerceptionRegion region;
    region.shape = PerceptionRegion::Shape::CIRCULAR;
    region.radius = ego_radius_;
    perception_region = region.toCpmShape(0.0);
  }
  publishCpm(obj_list, etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER,
             ego_etsi_station_id_, ego_data.header.frame_id, cpm_pub_, "object list to CPM", perception_region);
  publishCam(ego_data, cam_pub_, "ego data to CAM");
}

void SumoInterface::requireEtsiTransform(const std::string& frame_id, const builtin_interfaces::msg::Time& stamp) const {
  std::string error;
  if (!etsi_tf_buffer_->canTransform(etsi_utm_frame_, frame_id, tf2_ros::fromMsg(stamp), &error)) {
    throw tf2::LookupException(error);
  }
}

void SumoInterface::publishCpm(
    const perception_msgs::msg::ObjectList& object_list,
    uint8_t originating_container,
    uint32_t station_id,
    const std::string& reference_frame,
    const rclcpp::Publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr& publisher,
    const std::string& description,
    const std::optional<etsi_its_cpm_ts_msgs::msg::Shape>& perception_region) {
  try {
    requireEtsiTransform(object_list.header.frame_id, object_list.header.stamp);
    requireEtsiTransform(reference_frame, object_list.header.stamp);
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage cpm;
    openads_etsi_its_conversion::objectlist2cpm(object_list, cpm, *etsi_tf_buffer_, originating_container, station_id,
                                                reference_frame, etsi_utm_origin_.zone, etsi_utm_origin_.northp);
    if (perception_region) {
      // A simulated station has a single, ideal sensor that covers its perception region
      etsi_its_cpm_ts_msgs::msg::SensorInformation sensor;
      etsi_its_cpm_ts_msgs::access::setSensorID(sensor, CPM_SENSOR_ID);
      etsi_its_cpm_ts_msgs::access::setSensorType(sensor, etsi_its_cpm_ts_msgs::msg::SensorType::UNDEFINED);
      sensor.perception_region_shape = *perception_region;
      sensor.perception_region_shape_is_present = true;
      sensor.shadowing_applies = false;  // the ideal sensor also perceives objects hidden behind others
      etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer container;
      etsi_its_cpm_ts_msgs::access::initSensorInformationContainer(container);
      etsi_its_cpm_ts_msgs::access::addSensorInformationToContainer(container, sensor);
      etsi_its_cpm_ts_msgs::access::addSensorInformationContainerToCPM(cpm, container);
    }
    publisher->publish(cpm);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Cannot convert %s: %s",
                         description.c_str(), e.what());
  }
}

void SumoInterface::publishCam(const perception_msgs::msg::EgoData& ego_data,
                               const rclcpp::Publisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr& publisher,
                               const std::string& description) {
  try {
    requireEtsiTransform(ego_data.header.frame_id, ego_data.header.stamp);
    etsi_its_cam_msgs::msg::CAM cam;
    openads_etsi_its_conversion::egodata2cam(ego_data, cam, *etsi_tf_buffer_, etsi_utm_origin_.zone, etsi_utm_origin_.northp);
    publisher->publish(cam);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Cannot convert %s: %s",
                         description.c_str(), e.what());
  }
}

void SumoInterface::loadObjectListSources() {
  this->declareAndLoadParameter(
      "object_list_sources", object_list_source_names_,
      "Names of the [object list sources](../docs/IMPLEMENTATION.md#object-list-sources); each is configured under "
      "`object_list_source_params.<source-name>`",
      false);
  for (const auto& name : object_list_source_names_) {
    try {
      object_list_sources_.push_back(loadObjectListSource(name));
    } catch (const std::exception& ex) {
      RCLCPP_ERROR(this->get_logger(), "Ignoring object list source '%s': %s", name.c_str(), ex.what());
    }
  }
}

ObjectListSource SumoInterface::loadObjectListSource(const std::string& name) {
  if (!isValidSourceName(name)) {
    throw std::invalid_argument("names must start with a letter and contain only letters, digits and underscores");
  }
  if (name == "sumo_map" || name == "ego_vehicle" || name == "gnss" || name == ego_vehicle_id_ || name == target_frame_id_ ||
      name.rfind("utm_", 0) == 0) {
    throw std::invalid_argument("the name is reserved for another frame or vehicle");
  }
  if (std::any_of(object_list_sources_.begin(), object_list_sources_.end(),
                  [&name](const ObjectListSource& source) { return source.name == name; })) {
    throw std::invalid_argument("the name is used by another source");
  }

  ObjectListSource source;
  source.name = name;
  const std::string prefix = "object_list_source_params." + name + ".";

  // Names of per-source parameters are no literals, so the README generator leaves them to the object list sources section
  const std::string type_param = prefix + "type", vehicle_type_param = prefix + "vehicle_type";
  std::string type;
  this->declareAndLoadParameter(type_param, type, "'rsu' (roadside unit) or 'vehicle' (connected vehicle)", false);
  if (type == "rsu") {
    source.type = ObjectListSource::Type::RSU;
  } else if (type == "vehicle") {
    source.type = ObjectListSource::Type::VEHICLE;
    source.vehicle_type = "DEFAULT_VEHTYPE";
    this->declareAndLoadParameter(vehicle_type_param, source.vehicle_type, "SUMO vehicle type of the connected vehicle", false);
  } else {
    throw std::invalid_argument("type must be 'rsu' or 'vehicle', got '" + type + "'");
  }

  source.configured_pose = loadSourcePose(prefix + "pose");

  source.etsi_station_id = loadEtsiStationId(*this, prefix + "etsi_station_id", defaultEtsiStationId(name));
  // Receivers tell the stations apart by their station IDs
  if (enable_ego_vehicle_ && source.etsi_station_id == ego_etsi_station_id_) {
    throw std::invalid_argument("etsi_station_id " + std::to_string(source.etsi_station_id) + " is the one of the ego vehicle");
  }
  const auto same_station_id =
      std::find_if(object_list_sources_.begin(), object_list_sources_.end(),
                   [&source](const ObjectListSource& other) { return other.etsi_station_id == source.etsi_station_id; });
  if (same_station_id != object_list_sources_.end()) {
    throw std::invalid_argument("etsi_station_id " + std::to_string(source.etsi_station_id) + " is the one of source '" +
                                same_station_id->name + "'");
  }

  // Perception region in the source frame, configured like in the CPM generation of the real roadside units
  const std::string circular = "perception_region_shape.circular.radius";
  const std::string polygonal = "perception_region_shape.polygonal.polygon.";
  const auto radius = declareIfSet(*this, prefix + circular, "radius of the perception region in m");
  const auto polygon_x =
      declareIfSet(*this, prefix + polygonal + "x", "x coordinates of the polygon nodes in the source frame in m");
  const auto polygon_y =
      declareIfSet(*this, prefix + polygonal + "y", "y coordinates of the polygon nodes in the source frame in m");
  const bool has_circular = isSet(radius);
  if (has_circular == (isSet(polygon_x) || isSet(polygon_y))) {
    throw std::invalid_argument("configure exactly one of " + circular + " or " + polygonal + "x/y");
  }

  auto& region = source.perception_region;
  if (has_circular) {
    region.shape = PerceptionRegion::Shape::CIRCULAR;
    region.radius = *toNumber(radius, circular);
    if (region.radius <= 0.0) throw std::invalid_argument("radius must be positive");
  } else {
    region.shape = PerceptionRegion::Shape::POLYGONAL;
    const auto xs = toNumbers(polygon_x, polygonal + "x");
    const auto ys = toNumbers(polygon_y, polygonal + "y");
    if (xs.size() != ys.size() || xs.size() < 3) {
      throw std::invalid_argument("the polygon needs at least 3 nodes with as many x as y coordinates, got " +
                                  std::to_string(xs.size()) + " x and " + std::to_string(ys.size()) + " y");
    }
    for (std::size_t i = 0; i < xs.size(); ++i) region.polygon.push_back(Point2D{xs[i], ys[i]});
  }

  // Outputs: the parameters of the same name for all sources, unless set for this source
  source.enable_etsi_its_messages = loadOptionalBool(*this, prefix + "enable_etsi_its_messages", enable_etsi_its_messages_,
                                                     "publish the object list as CPM (and the ego data of a connected "
                                                     "vehicle as CAM)");
  source.publish_perception_regions = loadOptionalBool(*this, prefix + "publish_perception_regions", publish_perception_regions_,
                                                       "publish the perception region as polygon");
  source.visualize = loadOptionalBool(*this, prefix + "visualize_object_list_sources", visualize_object_list_sources_,
                                      "draw the source and its perception region in the SUMO GUI");
  if (source.type == ObjectListSource::Type::VEHICLE) {
    source.publish_route = loadOptionalBool(*this, prefix + "connected_vehicle_routes.enabled", enable_connected_vehicle_routes_,
                                            "publish the route");
    source.route_requests = loadOptionalBool(*this, prefix + "connected_vehicle_route_requests.enabled",
                                             enable_connected_vehicle_route_requests_, "offer route request services");
  }
  if (source.enable_etsi_its_messages && region.shape == PerceptionRegion::Shape::POLYGONAL && !region.toCpmShape(0.0)) {
    RCLCPP_WARN(this->get_logger(),
                "The perception region of object list source '%s' has %zu nodes, but a CPM can "
                "only carry %u: its CPMs do not include the perception region",
                name.c_str(), region.polygon.size(),
                static_cast<unsigned>(etsi_its_cpm_ts_msgs::msg::PolygonalShape::POLYGON_MAX_SIZE));
  }

  // Parameters of the source that are not read, e.g. misspelled ones, would silently have no effect
  for (const auto& [parameter, value] : this->get_node_parameters_interface()->get_parameter_overrides()) {
    if (parameter.rfind(prefix, 0) == 0 && !this->has_parameter(parameter)) {
      RCLCPP_WARN(this->get_logger(), "Ignoring parameter '%s': unknown for %s", parameter.c_str(),
                  source.type == ObjectListSource::Type::VEHICLE ? "connected vehicles" : "roadside units");
    }
  }
  return source;
}

SourcePose SumoInterface::loadSourcePose(const std::string& prefix) {
  if (this->get_node_parameters_interface()->get_parameter_overrides().count(prefix) != 0) {
    throw std::invalid_argument(
        "pose must be a map with either latitude and longitude or x and y, and optionally yaw, "
        "e.g. pose: {latitude: 50.779551, longitude: 6.050371, yaw: 90.0}");
  }
  const auto latitude = toNumber(declareIfSet(*this, prefix + ".latitude", "WGS84 latitude in deg"), "pose.latitude");
  const auto longitude = toNumber(declareIfSet(*this, prefix + ".longitude", "WGS84 longitude in deg"), "pose.longitude");
  const auto x = toNumber(declareIfSet(*this, prefix + ".x", "x in the SUMO map frame in m"), "pose.x");
  const auto y = toNumber(declareIfSet(*this, prefix + ".y", "y in the SUMO map frame in m"), "pose.y");
  const auto yaw = toNumber(declareIfSet(*this, prefix + ".yaw",
                                         "direction of the x axis of the source frame in deg, "
                                         "counter-clockwise from east (x axis of the SUMO map)"),
                            "pose.yaw");

  SourcePose pose;
  pose.is_wgs84 = latitude || longitude;
  if (pose.is_wgs84 == (x || y)) {
    throw std::invalid_argument("set the position either by pose.latitude and pose.longitude or by pose.x and pose.y");
  }
  if (pose.is_wgs84) {
    if (!latitude || !longitude) throw std::invalid_argument("set both pose.latitude and pose.longitude");
    if (std::abs(*latitude) > 90.0 || std::abs(*longitude) > 180.0) {
      throw std::invalid_argument("pose.latitude must lie within [-90, 90] deg and pose.longitude within [-180, 180] deg");
    }
    pose.latitude = *latitude;
    pose.longitude = *longitude;
  } else {
    if (!x || !y) throw std::invalid_argument("set both pose.x and pose.y");
    pose.x = *x;
    pose.y = *y;
  }
  pose.yaw = yaw.value_or(0.0);
  return pose;
}

void SumoInterface::setupObjectListSources() {
  const auto vehicle_types = libsumo::VehicleType::getIDList();
  const auto boundary = libsumo::Simulation::getNetBoundary().value;  // lower left and upper right corner

  for (auto it = object_list_sources_.begin(); it != object_list_sources_.end();) {
    ObjectListSource& source = *it;
    const bool is_vehicle = source.type == ObjectListSource::Type::VEHICLE;
    if (is_vehicle && std::find(vehicle_types.begin(), vehicle_types.end(), source.vehicle_type) == vehicle_types.end()) {
      RCLCPP_ERROR(this->get_logger(), "Ignoring connected vehicle '%s': unknown SUMO vehicle type '%s'", source.name.c_str(),
                   source.vehicle_type.c_str());
      it = object_list_sources_.erase(it);
      continue;
    }

    // Pose in SUMO coordinates
    const SourcePose& configured = source.configured_pose;
    Pose2D pose{configured.x, configured.y, utils::wrapToPi(configured.yaw * M_PI / 180.0)};
    if (configured.is_wgs84) {
      try {
        const auto position = libsumo::Simulation::convertGeo(configured.longitude, configured.latitude, true);
        pose.x = position.x;
        pose.y = position.y;
      } catch (const libsumo::TraCIException& ex) {
        RCLCPP_ERROR(this->get_logger(),
                     "Ignoring object list source '%s': cannot convert its WGS84 position to SUMO "
                     "coordinates: %s",
                     source.name.c_str(), ex.what());
        it = object_list_sources_.erase(it);
        continue;
      }
    }
    source.pose = utils::EgoSpawnPose{pose.x, pose.y, utils::yawToSumoAngle(pose.yaw)};
    if (boundary.size() == 2 &&
        (pose.x < boundary[0].x || pose.y < boundary[0].y || pose.x > boundary[1].x || pose.y > boundary[1].y)) {
      RCLCPP_WARN(this->get_logger(),
                  "Object list source '%s' at SUMO XY (%.2f, %.2f) lies outside the network "
                  "boundary (%.2f, %.2f) to (%.2f, %.2f)%s",
                  source.name.c_str(), pose.x, pose.y, boundary[0].x, boundary[0].y, boundary[1].x, boundary[1].y,
                  configured.is_wgs84 ? ", check pose.latitude and pose.longitude" : "");
    }

    source.object_list_pub = this->create_publisher<perception_msgs::msg::ObjectList>("~/" + source.name + "/object_list", 10);
    if (source.publish_perception_regions) {
      source.perception_region_pub =
          this->create_publisher<geometry_msgs::msg::PolygonStamped>("~/" + source.name + "/perception_region", 10);
      RCLCPP_INFO(this->get_logger(), "Object list source '%s' publishes its perception region to '%s'", source.name.c_str(),
                  source.perception_region_pub->get_topic_name());
    }
    if (is_vehicle) {
      // Spawned by updateConnectedVehicles, which also respawns the vehicle if it leaves the network
      RCLCPP_INFO(this->get_logger(),
                  "Connected vehicle '%s' (station ID %u, spawn at SUMO XY (%.2f, %.2f), yaw "
                  "%.1f deg) publishes its object list to '%s'",
                  source.name.c_str(), source.etsi_station_id, pose.x, pose.y, configured.yaw,
                  source.object_list_pub->get_topic_name());
      source.ego_data_pub = this->create_publisher<perception_msgs::msg::EgoData>("~/" + source.name + "/ego_data", 10);
      RCLCPP_INFO(this->get_logger(), "Connected vehicle '%s' publishes its ego data to '%s'", source.name.c_str(),
                  source.ego_data_pub->get_topic_name());
      if (source.publish_route) {
        source.route_pub = this->create_publisher<route_planning_msgs::msg::Route>("~/" + source.name + "/route", 10);
        if (!route_builder_) route_builder_ = std::make_unique<ConnectedVehicleRouteBuilder>(route_config_);
        RCLCPP_INFO(this->get_logger(), "Connected vehicle '%s' publishes its route to '%s'", source.name.c_str(),
                    source.route_pub->get_topic_name());
      }
      if (source.route_requests) {
        if (!route_requests_) {
          route_requests_ = std::make_unique<ConnectedVehicleRouteRequests>(
              route_request_max_waypoint_distance_, requiredRouteLengthAhead(route_config_), this->get_logger());
        }
        route_requests_->addVehicle(source.name, source.vehicle_type);
        createRouteRequestServices(source);
      }
    } else {
      source.available = true;
      source.pose_in_map = pose;
      tf_static_broadcaster_->sendTransform(utils::computeSumoMapChildTransform(this->now(), source.name, source.pose_in_map.x,
                                                                                source.pose_in_map.y, source.pose_in_map.yaw));
      RCLCPP_INFO(this->get_logger(),
                  "Roadside unit '%s' (station ID %u, at SUMO XY (%.2f, %.2f), yaw %.1f deg) "
                  "publishes its object list to '%s'",
                  source.name.c_str(), source.etsi_station_id, pose.x, pose.y, configured.yaw,
                  source.object_list_pub->get_topic_name());
      if (source.visualize) {
        try {
          drawRoadsideUnit(source, roadside_unit_color_);
        } catch (const libsumo::TraCIException& ex) {
          RCLCPP_WARN(this->get_logger(), "Cannot draw roadside unit '%s' in the SUMO GUI: %s", source.name.c_str(), ex.what());
        }
      }
    }
    ++it;
  }

  // Destinations of the connected vehicles: the largest set of edges usable by the vehicle class of their type that all
  // reach each other. Routes between them never leave this set, so a connected vehicle never drives into a part of the
  // network it cannot leave (roads leaving the map, areas connected only one-way), where its route could not be extended.
  for (const auto& source : object_list_sources_) {
    if (source.type != ObjectListSource::Type::VEHICLE || connected_vehicle_destinations_.count(source.vehicle_type) != 0) {
      continue;
    }
    const std::string vehicle_class = libsumo::VehicleType::getVehicleClass(source.vehicle_type);
    const auto successors = edgeSuccessors(vehicle_class);
    auto& destinations = connected_vehicle_destinations_[source.vehicle_type];
    destinations = largestStronglyConnectedComponent(successors);
    if (route_requests_) route_requests_->addVehicleClass(vehicle_class, successors);
    RCLCPP_INFO(this->get_logger(),
                "%zu destination edges for connected vehicles of type '%s' (class '%s'): the largest part of the network "
                "in which all edges reach each other, excluding %zu edges usable by the class",
                destinations.size(), source.vehicle_type.c_str(), vehicle_class.c_str(), successors.size() - destinations.size());
  }
}

void SumoInterface::createRouteRequestServices(ObjectListSource& source) {
  using RequestRoute = plan_route_action_client::srv::RequestRoute;
  using Trigger = std_srvs::srv::Trigger;
  const std::string name = source.name;
  const std::string vehicle_type = source.vehicle_type;
  const std::string prefix = "~/" + name + "/";

  // Called between simulation steps by the single-threaded executor, so they may use libsumo
  auto request_service = this->create_service<RequestRoute>(
      prefix + "request_route", [this, name, vehicle_type](const std::shared_ptr<RequestRoute::Request> request,
                                                           std::shared_ptr<RequestRoute::Response> response) {
        response->accepted = route_requests_->request(name, *request, connected_vehicle_destinations_[vehicle_type],
                                                      connected_vehicle_rng_, response->message);
        if (!response->accepted) {
          RCLCPP_WARN(this->get_logger(), "Connected vehicle '%s' rejected a route request: %s", name.c_str(),
                      response->message.c_str());
        }
      });
  auto cancel_service = this->create_service<Trigger>(
      prefix + "cancel_route",
      [this, name](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        response->success = route_requests_->cancel(name, response->message);
      });
  auto status_service = this->create_service<Trigger>(
      prefix + "get_route_status",
      [this, name](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        try {
          response->message = route_requests_->status(name);
          response->success = true;
        } catch (const std::exception& ex) {
          response->message = ex.what();
          response->success = false;
        }
      });
  RCLCPP_INFO(this->get_logger(), "Connected vehicle '%s' accepts route requests on '%s'", name.c_str(),
              request_service->get_service_name());
  source.route_request_services = {request_service, cancel_service, status_service};
}

void SumoInterface::updateConnectedVehicles() {
  if (connected_vehicle_destinations_.empty()) return;

  const auto vehicle_ids = libsumo::Vehicle::getIDList();
  const auto loaded_ids = libsumo::Vehicle::getLoadedIDList();  // also vehicles that are not on a lane
  const double sim_time = libsumo::Simulation::getTime();

  for (auto& source : object_list_sources_) {
    if (source.type != ObjectListSource::Type::VEHICLE) continue;

    if (std::find(vehicle_ids.begin(), vehicle_ids.end(), source.name) != vehicle_ids.end()) {
      if (source.visualize && !source.region_drawn) {
        source.region_drawn = true;  // also on failure, to not retry every step
        try {
          const auto position = libsumo::Vehicle::getPosition(source.name);
          const Pose2D pose{position.x, position.y, utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(source.name))};
          drawConnectedVehicleRegion(source, pose, connected_vehicle_color_);
        } catch (const libsumo::TraCIException& ex) {
          RCLCPP_WARN(this->get_logger(), "Cannot draw the perception region of connected vehicle '%s' in the SUMO GUI: %s",
                      source.name.c_str(), ex.what());
        }
      }
      if (sim_time + 0.5 * sim_step_ < source.next_route_check_time) continue;
      source.next_route_check_time = sim_time + CONNECTED_VEHICLE_ROUTE_CHECK_INTERVAL;
      try {
        // Random destinations, unless a route request determines the route
        const auto& destinations = connected_vehicle_destinations_[source.vehicle_type];
        const bool random = !route_requests_ || route_requests_->update(source.name, destinations, connected_vehicle_rng_);
        if (random && !extendConnectedVehicleRoute(source.name, destinations, connected_vehicle_rng_,
                                                   requiredRouteLengthAhead(route_config_))) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                               "No reachable destination found to extend the route of connected vehicle '%s'; is its "
                               "spawn pose in a part of the network from which the destinations cannot be reached?",
                               source.name.c_str());
        }
      } catch (const std::exception& ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                             "Cannot extend the route of connected vehicle '%s': %s", source.name.c_str(), ex.what());
      }
      continue;
    }

    // Not in the network, but still known to SUMO: waiting for insertion, teleporting or leaving a parking stop, after
    // which it is not on a lane until the next simulation step
    if (std::find(loaded_ids.begin(), loaded_ids.end(), source.name) != loaded_ids.end()) continue;

    // Not in the simulation (yet or anymore): (re)spawn it
    if (route_requests_) route_requests_->vehicleLeft(source.name);
    source.next_route_check_time = 0.0;  // its route, a single edge after spawning, is extended once it is inserted
    if (source.region_drawn) {
      source.region_drawn = false;
      removeConnectedVehicleRegion(source);  // in case drawing failed after adding a polygon
    }
    if (sim_time < source.next_spawn_time) continue;
    if (spawnConnectedVehicle(source, this->get_logger())) {
      utils::setVehicleColor(source.name, connected_vehicle_color_, this->get_logger());
    } else {
      source.next_spawn_time = sim_time + CONNECTED_VEHICLE_RESPAWN_DELAY;
    }
  }
}

void SumoInterface::publishObjectListSources(const std::vector<VehicleSnapshot>& vehicles,
                                             const builtin_interfaces::msg::Time& rostime) {
  const double time = rclcpp::Time(rostime).seconds();

  for (auto& source : object_list_sources_) {
    const bool is_vehicle = source.type == ObjectListSource::Type::VEHICLE;
    if (is_vehicle) {
      const auto vehicle =
          std::find_if(vehicles.begin(), vehicles.end(), [&source](const VehicleSnapshot& v) { return v.id == source.name; });
      source.available = vehicle != vehicles.end();
      if (!source.available) {
        source.last_pose_time.reset();
        continue;
      }
      source.yaw_rate = source.last_pose_time && time > *source.last_pose_time
                            ? utils::wrapToPi(vehicle->pose.yaw - source.pose_in_map.yaw) / (time - *source.last_pose_time)
                            : 0.0;
      source.pose_in_map = vehicle->pose;
      source.last_pose_time = time;

      const auto transform = utils::computeSumoMapChildTransform(rostime, source.name, source.pose_in_map.x, source.pose_in_map.y,
                                                                 source.pose_in_map.yaw);
      tf_broadcaster_->sendTransform(transform);
      if (etsi_tf_buffer_) etsi_tf_buffer_->setTransform(transform, this->get_name());
      publishConnectedVehicleRoute(source, rostime);
    }

    perception_msgs::msg::ObjectList object_list;
    object_list.header.stamp = rostime;
    object_list.header.frame_id = source.name;
    for (const auto& vehicle : vehicles) {
      if (vehicle.id == source.name) continue;  // a connected vehicle does not perceive itself
      const Pose2D pose = toFrame(source.pose_in_map, vehicle.pose);
      if (!source.perception_region.contains(pose.x, pose.y)) continue;
      auto object = placeObject(vehicle.object, pose.x, pose.y, pose.yaw, source.name);
      object.state.sensor_id = {source.etsi_station_id};
      object_list.objects.push_back(std::move(object));
    }
    source.object_list_pub->publish(object_list);
    if (source.perception_region_pub) {
      // In the source frame with the stamp of the object list, so that it moves along with a connected vehicle via TF
      geometry_msgs::msg::PolygonStamped region;
      region.header = object_list.header;
      region.polygon = source.perception_region.toPolygonMsg();
      source.perception_region_pub->publish(region);
    }

    // Like the ego vehicle, a connected vehicle publishes its ego data and sends it as CAM
    std::optional<perception_msgs::msg::EgoData> ego_data;
    if (is_vehicle) {
      ego_data = createConnectedVehicleData(source, rostime);
      source.ego_data_pub->publish(*ego_data);
    }
    if (!source.enable_etsi_its_messages) continue;
    using Container = etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer;
    publishCpm(object_list,
               is_vehicle ? Container::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER
                          : Container::CHOICE_CONTAINER_DATA_ORIGINATING_RSU_CONTAINER,
               source.etsi_station_id, source.name, source.cpm_pub, "object list of '" + source.name + "' to CPM",
               source.perception_region.toCpmShape(source.pose_in_map.yaw));
    if (ego_data) publishCam(*ego_data, source.cam_pub, "ego data of '" + source.name + "' to CAM");
  }
}

void SumoInterface::publishConnectedVehicleRoute(ObjectListSource& source, const builtin_interfaces::msg::Time& rostime) {
  if (!source.route_pub || !route_builder_) return;
  const double time = rclcpp::Time(rostime).seconds();
  constexpr double TOLERANCE = 1e-3;  // s, for object list cycles that match the route period
  if (source.last_route_time && time - *source.last_route_time < 1.0 / connected_vehicle_route_frequency_ - TOLERANCE) {
    return;
  }
  try {
    // A vehicle parked at its destination is not on a lane and has no route to drive
    if (isParking(source.name)) return;
    source.route_pub->publish(route_builder_->build(source.name, rostime, clock_offset_));
    source.last_route_time = time;
  } catch (const std::exception& ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Cannot build the route of connected vehicle '%s': %s", source.name.c_str(), ex.what());
  }
}

bool SumoInterface::wouldCollide(double x, double y, double yaw) const {
  try {
    // Use oriented bounding boxes so nearby traffic in adjacent/opposing lanes does not trigger false stops.
    const double ego_length = libsumo::Vehicle::getLength(ego_vehicle_id_);
    const double ego_width = libsumo::Vehicle::getWidth(ego_vehicle_id_);
    const auto ego_box = makeOrientedBox2D(x, y, yaw, ego_length, ego_width, ego_collision_margin_);

    // Get neighbors from Context Subscription
    // This map contains ONLY vehicles within the radius defined in subscribeContext
    auto neighbors = libsumo::Vehicle::getContextSubscriptionResults(ego_vehicle_id_);

    for (const auto& entry : neighbors) {
      const std::string& id = entry.first;

      if (id == ego_vehicle_id_) continue;

      auto pos = libsumo::Vehicle::getPosition(id);
      double other_len = libsumo::Vehicle::getLength(id);
      double other_wid = libsumo::Vehicle::getWidth(id);
      double other_yaw = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(id));
      const auto other_box = makeOrientedBox2D(pos.x, pos.y, other_yaw, other_len, other_wid, 0.0);

      // Quick outer-radius cull before the separating-axis test.
      const double ego_outer_radius = std::hypot(ego_box.half_length, ego_box.half_width);
      const double other_outer_radius = std::hypot(other_box.half_length, other_box.half_width);
      const double dx = x - pos.x;
      const double dy = y - pos.y;
      const double max_interaction_dist = ego_outer_radius + other_outer_radius;
      if ((dx * dx + dy * dy) > (max_interaction_dist * max_interaction_dist)) {
        continue;
      }

      if (boxesOverlap(ego_box, other_box)) {
        return true;
      }
    }
  } catch (const libsumo::TraCIException& ex) {
    RCLCPP_DEBUG(this->get_logger(), "Collision check exception: %s", ex.what());
  }

  return false;
}

}  // namespace sumo_interface

/**
 * @brief Starts the sumo_interface node
 *
 * @param argc command-line argument count
 * @param argv command-line argument values
 * @return process exit code
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_interface::SumoInterface>());
  rclcpp::shutdown();

  return 0;
}
