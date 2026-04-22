#include <sumo_its_interface/sumo_its_interface.hpp>

namespace utils = sumo_its_interface::utils;


namespace sumo_its_interface {


SumoItsInterface::SumoItsInterface() : Node("sumo_its_interface") {
  // Simulation parameters
  this->declareAndLoadParameter("headless_mode", headless_mode_, "run SUMO in headless mode (without GUI)", false);
  this->declareAndLoadParameter("start_on_launch", sumo_start_on_launch_, "start SUMO immediately when GUI is used (adds --start)", false);
  this->declareAndLoadParameter("realtime_factor", rt_factor_, "factor to speed up or slow down simulation time", false);
  this->declareAndLoadParameter("sim_step", sim_step_, "step size for SUMO simulation", false);
  this->declareAndLoadParameter("sumo_config_file", sumo_config_file_, "path to SUMO configuration file", false);
  this->declareAndLoadParameter("objects_frequency", obj_freq_, "publish frequency for object list", false);
  this->declareAndLoadParameter("object_list_topic", object_list_topic_, "topic name for published object list", false);
  this->declareAndLoadParameter("global_object_list_topic", global_object_list_topic_, "topic name for published global object list", false);
  this->declareAndLoadParameter("map_info_topic", map_info_topic_, "topic name for published map info string", false);

  // TraCI server parameters
  this->declareAndLoadParameter("enable_traci_server", enable_traci_server_, "enable the embedded TraCI server for remote clients", false);
  this->declareAndLoadParameter("traci_server_port", traci_server_port_, "listening port for external TraCI clients", false);
  this->declareAndLoadParameter("traci_server_num_clients", traci_server_num_clients_, "expected number of external TraCI clients", false);

  // Ego vehicle parameters
  this->declareAndLoadParameter("enable_ego_vehicle", enable_ego_vehicle_, "enable a controllable ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_id", ego_vehicle_id_, "unique SUMO ID used for the ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_type", ego_vehicle_type_, "SUMO vehicle type for the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_speed", ego_spawn_speed_, "initial ego vehicle speed in m/s", false);
  this->declareAndLoadParameter("ego_spawn_pose", ego_spawn_pose_,
    "spawn ego vehicle pose: \"x,y,yaw\" or \"x,y,z,yaw\" (SUMO map coords, z ignored), "
    "\"lat,lon,yaw,wgs84\" or \"lat,lon,alt,yaw,wgs84\" (WGS84 geographic coords, alt ignored)", false);
  this->declareAndLoadParameter("ego_vehicle_length", ego_vehicle_length_, "configured ego vehicle length in meters (-1.0 for sumo default)", false);
  this->declareAndLoadParameter("ego_vehicle_width", ego_vehicle_width_, "configured ego vehicle width in meters (-1.0 for sumo default)", false);
  this->declareAndLoadParameter("ego_vehicle_height", ego_vehicle_height_, "configured ego vehicle height in meters (-1.0 for sumo default)", false);
  this->declareAndLoadParameter("ego_radius", ego_radius_, "radius in meters for including objects relative to ego (-1 for unlimited)", false);
  this->declareAndLoadParameter("ego_control_topic", ego_control_topic_, "topic name for ego control commands", false);
  this->declareAndLoadParameter("ego_data_topic", ego_data_topic_, "topic name for published ego data", false);
  this->declareAndLoadParameter("ego_wheelbase", ego_wheelbase_, "wheelbase (m) for ego kinematic model", false);
  this->declareAndLoadParameter("ego_base_link_offset_x", ego_base_link_offset_x_, "x offset of base_link relative to ego vehicle center", false);
  this->declareAndLoadParameter("ego_base_link_offset_y", ego_base_link_offset_y_, "y offset of base_link relative to ego vehicle center", false);

  // Target frame parameters
  this->declareAndLoadParameter("target_frame_id", target_frame_id_, "target frame ID", false);
  this->declareAndLoadParameter("target_frame_origin_utm_x", target_frame_origin_utm_x_, "target frame origin UTM x coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_utm_y", target_frame_origin_utm_y_, "target frame origin UTM y coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_yaw", target_frame_origin_yaw_, "target frame origin yaw in degrees", false);
  this->declareAndLoadParameter("target_frame_utm_zone", target_frame_utm_zone_, "target frame UTM zone", false);
  this->declareAndLoadParameter("target_frame_utm_northp", target_frame_utm_northp_, "target frame UTM north/south hemisphere", false);

  // Initialize ego control state
  ego_target_speed_ = std::max(0.0, ego_spawn_speed_);
  ego_target_steering_ = 0.0;
  ego_target_accel_ = std::nullopt;

  tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  this->setup();
}

SumoItsInterface::~SumoItsInterface() {
  libsumo::Simulation::close();
  RCLCPP_INFO(this->get_logger(), "SUMO simulation closed");
}

template <typename T>
void SumoItsInterface::declareAndLoadParameter(const std::string& name,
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

  auto type = rclcpp::ParameterValue(param).get_type();

  if (from_value.has_value() && to_value.has_value()) {
    if constexpr(std::is_integral_v<T>) {
      rcl_interfaces::msg::IntegerRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 1);
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value())).set__step(step);
      param_desc.integer_range = {range};
    } else if constexpr(std::is_floating_point_v<T>) {
      rcl_interfaces::msg::FloatingPointRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 1.0);
      range.set__from_value(static_cast<T>(from_value.value())).set__to_value(static_cast<T>(to_value.value())).set__step(step);
      param_desc.floating_point_range = {range};
    } else {
      RCLCPP_WARN(this->get_logger(), "Parameter type of parameter '%s' does not support specifying a range", name.c_str());
    }
  }

  this->declare_parameter(name, type, param_desc);

  try {
    param = this->get_parameter(name).get_value<T>();
    std::stringstream ss;
    ss << "Loaded parameter '" << name << "': ";
    if constexpr(is_vector_v<T>) {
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
      if constexpr(is_vector_v<T>) {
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
    std::function<void(const rclcpp::Parameter&)> setter = [&param](const rclcpp::Parameter& p) {
      param = p.get_value<T>();
    };
    auto_reconfigurable_params_.push_back(std::make_tuple(name, setter));
  }
}

rcl_interfaces::msg::SetParametersResult SumoItsInterface::parametersCallback(const std::vector<rclcpp::Parameter>& parameters) {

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


void SumoItsInterface::setup() {
  // Validate parameters
  if (sim_step_ <= 0.0 || rt_factor_ <= 0.0) {
    RCLCPP_FATAL(get_logger(), "Invalid simulation parameters: step=%f, rt_factor=%f, both need to be >= 0.0", sim_step_, rt_factor_);
    exit(EXIT_FAILURE);
  }

  // Initialize SUMO
  RCLCPP_INFO(this->get_logger(), "SUMO ITS interface node started");
  const std::string sumo_command = headless_mode_ ? "sumo" : "sumo-gui";

  std::vector<std::string> cmd = {sumo_command, "-c", sumo_config_file_, "--no-step-log", "--step-length", std::to_string(sim_step_)};

  if (!headless_mode_ && sumo_start_on_launch_) {
    cmd.emplace_back("--start");
  }

  if (enable_traci_server_) {
    cmd.emplace_back("--remote-port");
    cmd.emplace_back(std::to_string(traci_server_port_));
    cmd.emplace_back("--num-clients");
    cmd.emplace_back(std::to_string(traci_server_num_clients_));

    if (traci_server_num_clients_ > 0) {
        RCLCPP_INFO(this->get_logger(),
          "TraCI server listening on port %d, waiting for %d client(s)",
          traci_server_port_, traci_server_num_clients_);
    } else {
        RCLCPP_INFO(this->get_logger(),
          "TraCI server listening on port %d for internal client. No external clients required.", traci_server_port_);
    }
  }

  // Start SUMO with a timeout to prevent blocking indefinitely
  std::future<std::pair<int, std::string>> start_future = std::async(std::launch::async, [&cmd]() {
      return libsumo::Simulation::start(cmd);
  });

  RCLCPP_INFO(this->get_logger(), "Starting SUMO simulation...");

  auto wait_duration = std::chrono::duration<double>(traci_connection_timeout_);
  if (start_future.wait_for(wait_duration) == std::future_status::timeout) {
      RCLCPP_FATAL(this->get_logger(), "SUMO failed to start within the %.1f second timeout. Likely waiting for TraCI clients that did not connect. Shutting down.", traci_connection_timeout_);
      // Ensure clean exit
      if (rclcpp::ok()) {
          rclcpp::shutdown();
      }
      exit(EXIT_FAILURE);
  }

  auto result = start_future.get();
  RCLCPP_INFO(this->get_logger(), "Started: %s", result.second.c_str());

  // Callback for dynamic parameter configuration
  parameters_callback_ = this->add_on_set_parameters_callback(std::bind(&SumoItsInterface::parametersCallback, this, std::placeholders::_1));

  // Publisher for publishing outgoing messages
  clock_publisher_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing clock to '%s'", clock_publisher_->get_topic_name());
  obj_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>(object_list_topic_, 10);
  RCLCPP_INFO(this->get_logger(), "Publishing object-list to '%s'", obj_publisher_->get_topic_name());
  global_obj_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>(global_object_list_topic_, 10);
  RCLCPP_INFO(this->get_logger(), "Publishing global object-list to '%s'", global_obj_publisher_->get_topic_name());
  map_info_pub_ = this->create_publisher<std_msgs::msg::String>(map_info_topic_, 1);
  RCLCPP_INFO(this->get_logger(), "Publishing map info to '%s'", map_info_pub_->get_topic_name());
  publishMapInfo();

  // Timer for repeatedly invoking a callback
  sim_timer_ = this->create_wall_timer(std::chrono::duration<double>(sim_step_ / rt_factor_), std::bind(&SumoItsInterface::simCallback, this));

  if (!utils::loadSumoMapOrigin(sumo_config_file_, sumo_map_origin_, this->get_logger())) {
    RCLCPP_WARN(this->get_logger(), "Falling back to SUMO (0,0) for sumo_map origin");
  }

  publishMapTransform();

  target_frame_config_ = utils::createTargetFrameConfig(!target_frame_id_.empty(), target_frame_id_, target_frame_origin_utm_x_, target_frame_origin_utm_y_,
                                                        target_frame_origin_yaw_, target_frame_utm_zone_, target_frame_utm_northp_);

  initial_zone_ = -1;
  initial_northp_ = true;

  if (target_frame_config_.enabled) {
    RCLCPP_INFO(this->get_logger(), "Using target frame '%s' (UTM origin: %.2f, %.2f, yaw: %.2f°)",
                target_frame_config_.frame_id.c_str(), target_frame_config_.origin_utm_x, target_frame_config_.origin_utm_y, target_frame_origin_yaw_);
  }

  // Setup ego vehicle if enabled
  if (enable_ego_vehicle_) {
    ego_data_pub_ = this->create_publisher<perception_msgs::msg::EgoData>(ego_data_topic_, 10);
    RCLCPP_INFO(this->get_logger(), "Publishing ego data to '%s'", ego_data_pub_->get_topic_name());
    ego_control_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      ego_control_topic_, 10,
      std::bind(&SumoItsInterface::handleEgoControl, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Subscribed to ego control topic: '%s'", ego_control_topic_.c_str());
    initEgoVehicle();
  }
}

void SumoItsInterface::publishMapInfo() {
  const std::string map_name = std::filesystem::path(sumo_config_file_).stem().string();
  std_msgs::msg::String msg;
  msg.data = map_name;
  map_info_pub_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "Published map info: '%s'", map_name.c_str());
}

void SumoItsInterface::publishMapTransform() {
  auto t = utils::computeSumoMapTransform(this->now(), sumo_map_origin_);
  tf_static_broadcaster_->sendTransform(t);
  RCLCPP_INFO(this->get_logger(), "Published static transform from %s to sumo_map", t.header.frame_id.c_str());

  if (enable_ego_vehicle_) {
    utils::BaseLinkOffset offset{ego_base_link_offset_x_, ego_base_link_offset_y_};
    auto t_base = utils::computeBaseLinkTransform(this->now(), offset);
    tf_static_broadcaster_->sendTransform(t_base);
    RCLCPP_INFO(this->get_logger(), "Published static transform from ego_vehicle to base_link");
  }
}

void SumoItsInterface::simCallback() {
  // Generate and publish clock message
  double sim_time = libsumo::Simulation::getTime();
  RCLCPP_DEBUG(this->get_logger(), "SUMO simulation time: %f", sim_time);
  rosgraph_msgs::msg::Clock clock_msg;
  clock_msg.clock.sec = static_cast<int32_t>(sim_time);
  clock_msg.clock.nanosec = static_cast<uint32_t>((sim_time - clock_msg.clock.sec) * 1e9);
  clock_publisher_->publish(clock_msg);
  
  // Publish object list at specified frequency
  if((obj_freq_ > 0 && (std::fabs(std::remainder(sim_time, (1.0 / obj_freq_))) <= PUBLISH_FREQ_EPSILON)) || sim_time == 0.0) {
    publishObjectList(clock_msg.clock);
    publishGlobalObjectList(clock_msg.clock);
  }

  // Apply ego control and step simulation
  applyEgoControl();
  libsumo::Simulation::step();
}


void SumoItsInterface::initEgoVehicle() {
  if (!enable_ego_vehicle_ || ego_spawned_) return;

  if (ego_spawn_pose_.empty()) {
    RCLCPP_ERROR(this->get_logger(),
                 "Cannot spawn ego vehicle '%s': ego_spawn_pose is not set",
                 ego_vehicle_id_.c_str());
    return;
  }

  // Parse ego_spawn_pose string:
  //   "x,y,yaw"          — SUMO map coords (yaw = heading deg, 0=North, clockwise)
  //   "x,y,z,yaw"        — SUMO map coords, z ignored
  //   "lat,lon,yaw,wgs84"       — WGS84 geographic coords
  //   "lat,lon,alt,yaw,wgs84"   — WGS84 geographic coords, alt ignored
  const std::string& pose_str = ego_spawn_pose_;
  const bool is_wgs84 = pose_str.size() >= 5 &&
                        pose_str.substr(pose_str.size() - 5) == "wgs84";

  std::vector<double> vals;
  try {
    const std::string numeric_part = is_wgs84 ? pose_str.substr(0, pose_str.rfind(',')) : pose_str;
    std::istringstream ss(numeric_part);
    std::string token;
    while (std::getline(ss, token, ',')) {
      vals.push_back(std::stod(token));
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to parse ego_spawn_pose '%s': %s",
                 pose_str.c_str(), e.what());
    return;
  }

  if (vals.size() < 3) {
    RCLCPP_ERROR(this->get_logger(),
                 "ego_spawn_pose '%s' must provide at least 3 numeric values (coord1,coord2,yaw)",
                 pose_str.c_str());
    return;
  }

  double spawn_x = 0.0;
  double spawn_y = 0.0;
  double spawn_angle_deg = 0.0;

  if (is_wgs84) {
    // lat, lon, [alt,] yaw  — alt is the 3rd value when 4 values present, otherwise yaw is 3rd
    const double lat     = vals[0];
    const double lon     = vals[1];
    const double yaw_deg = vals.back();  // last value is always yaw
    // libsumo::Simulation::convertGeo(x=lon, y=lat, fromGeo=true) → SUMO network coords
    const auto sumo_pos = libsumo::Simulation::convertGeo(lon, lat, true);
    spawn_x = sumo_pos.x;
    spawn_y = sumo_pos.y;
    spawn_angle_deg = yaw_deg;
    RCLCPP_INFO(this->get_logger(),
                "Converted WGS84 (lat=%.6f, lon=%.6f) to SUMO XY (%.2f, %.2f)",
                lat, lon, spawn_x, spawn_y);
  } else {
    // x, y, [z,] yaw  — z is the 3rd value when 4 values present, otherwise yaw is 3rd; z ignored
    spawn_x = vals[0];
    spawn_y = vals[1];
    spawn_angle_deg = vals.back();  // last value is always yaw
  }

  if (ego_vehicle_type_.empty()) ego_vehicle_type_ = "DEFAULT_VEHTYPE";

  // Check if vehicle already exists
  const auto vehicle_ids = libsumo::Vehicle::getIDList();
  if (std::find(vehicle_ids.begin(), vehicle_ids.end(), ego_vehicle_id_) != vehicle_ids.end()) {
    RCLCPP_WARN(this->get_logger(), "Ego vehicle '%s' already exists, reusing", ego_vehicle_id_.c_str());
    ego_spawned_ = true;
    return;
  }

  // A valid route is required by SUMO; moveToXY will override the actual position.
  const std::string route_id = ego_vehicle_id_ + "_route";
  const auto route_ids = libsumo::Route::getIDList();
  if (std::find(route_ids.begin(), route_ids.end(), route_id) == route_ids.end()) {
    std::string any_edge;
    for (const auto& edge : libsumo::Edge::getIDList()) {
      if (!utils::isInternalEdge(edge)) { any_edge = edge; break; }
    }
    if (any_edge.empty()) {
      RCLCPP_ERROR(this->get_logger(), "No non-internal edges found for ego dummy route");
      return;
    }
    libsumo::Route::add(route_id, {any_edge});
    RCLCPP_INFO(this->get_logger(), "Created ego dummy route '%s' on edge '%s'",
                route_id.c_str(), any_edge.c_str());
  }

  libsumo::Vehicle::add(ego_vehicle_id_, route_id, ego_vehicle_type_, "now", "best", "0",
                        std::to_string(std::max(0.0, ego_spawn_speed_)));
  // keepRoute=2: place vehicle at arbitrary XY regardless of route
  libsumo::Vehicle::moveToXY(ego_vehicle_id_, "", -1, spawn_x, spawn_y, spawn_angle_deg, 2);

  RCLCPP_INFO(this->get_logger(),
              "Spawned ego vehicle '%s' at SUMO XY (%.2f, %.2f) heading=%.1f deg",
              ego_vehicle_id_.c_str(), spawn_x, spawn_y, spawn_angle_deg);

  // --- Common post-spawn configuration ---
  libsumo::Vehicle::setSpeedMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setLaneChangeMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setSpeed(ego_vehicle_id_, std::max(0.0, ego_spawn_speed_));
  if (ego_vehicle_length_ > 0.0) libsumo::Vehicle::setLength(ego_vehicle_id_, ego_vehicle_length_);
  if (ego_vehicle_width_ > 0.0)  libsumo::Vehicle::setWidth(ego_vehicle_id_, ego_vehicle_width_);
  if (ego_vehicle_height_ > 0.0) libsumo::Vehicle::setHeight(ego_vehicle_id_, ego_vehicle_height_);

  // Set ego color in SUMO GUI if a valid color is provided
  if (!ego_vehicle_color_.empty()) {
    if (ego_vehicle_color_.size() < 3) {
      RCLCPP_WARN(this->get_logger(), "ego_vehicle_color expects 3 or 4 values (RGBA), got %zu; skipping color override",
                  ego_vehicle_color_.size());
    } else {
      auto clamp_channel = [](int64_t value) {
        return static_cast<int>(std::clamp<int64_t>(value, 0, 255));
      };

      const int r = clamp_channel(ego_vehicle_color_[0]);
      const int g = clamp_channel(ego_vehicle_color_[1]);
      const int b = clamp_channel(ego_vehicle_color_[2]);
      const int a = ego_vehicle_color_.size() > 3 ? clamp_channel(ego_vehicle_color_[3]) : 255;

      libsumo::Vehicle::setColor(ego_vehicle_id_, libsumo::TraCIColor{r, g, b, a});
      RCLCPP_INFO(this->get_logger(), "Set ego vehicle color to RGBA(%d, %d, %d, %d)", r, g, b, a);
    }
  }

  // Initialize ego data
  auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
  ego_pose_x_ = pos.x;
  ego_pose_y_ = pos.y;
  ego_pose_yaw_ = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(ego_vehicle_id_));
  ego_current_speed_ = std::max(0.0, ego_spawn_speed_);
  ego_pose_initialized_ = true;
  ego_current_accel_ = 0.0;
  ego_current_yaw_rate_ = 0.0;
  ego_current_steering_angle_ = 0.0;
  ego_current_steering_rate_ = 0.0;
  ego_is_standstill_ = ego_current_speed_ <= EGO_STANDSTILL_THRESHOLD;

  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    ego_target_speed_ = ego_current_speed_;
    ego_target_steering_ = 0.0;
    ego_target_accel_ = std::nullopt;
  }

  ego_spawned_ = true;
}


void SumoItsInterface::handleEgoControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg) {
  if (!enable_ego_vehicle_) return;

  if (!ego_spawned_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Received ego control before vehicle spawned");
    return;
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);
  ego_target_speed_ = msg->drive.speed;
  // Treat near-zero acceleration as "not provided" so speed setpoints work as expected
  if (std::isfinite(msg->drive.acceleration) && std::abs(msg->drive.acceleration) > 1e-3) {
    ego_target_accel_ = msg->drive.acceleration;
  } else {
    ego_target_accel_ = std::nullopt;
  }
  ego_target_steering_ = msg->drive.steering_angle;

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                       "Ego control received: speed=%.2f m/s accel=%.2f m/s^2 steer=%.3f rad",
                       ego_target_speed_,
                       ego_target_accel_.has_value() ? ego_target_accel_.value() : 0.0,
                       ego_target_steering_);
}


void SumoItsInterface::applyEgoControl() {
  if (!enable_ego_vehicle_ || !ego_spawned_) return;

  // Ensure context subscription
if (!context_subscribed_) {
  try {
    std::vector<int> vars = {libsumo::VAR_POSITION};
    libsumo::Vehicle::subscribeContext(ego_vehicle_id_, libsumo::CMD_GET_VEHICLE_VARIABLE, COLLISION_CHECK_RADIUS, vars);
    context_subscribed_ = true;
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
      "Failed to subscribe to ego context: %s", ex.what());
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
    } catch (const libsumo::TraCIException & ex) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Failed to initialize ego pose: %s", ex.what());
      return;
    }
  }

  double target_speed;
  std::optional<double> target_accel;
  double target_steering;
  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    target_speed = ego_target_speed_;
    target_accel = ego_target_accel_;
    target_steering = ego_target_steering_;
  }
  // Allow negative speeds for reverse motion
  // Update speed
  const double dt = sim_step_;
  const double prev_speed = ego_current_speed_;
  if (!target_accel.has_value()) {
    ego_current_speed_ = target_speed;
  } else {
    double ta = target_accel.value();
    ego_current_speed_ = ego_current_speed_ + ta * dt;
    if ((ta >= 0.0 && ego_current_speed_ > target_speed) ||
        (ta < 0.0 && ego_current_speed_ < target_speed)) {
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
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS, "Failed to move ego vehicle: %s", ex.what());
  }
}


void SumoItsInterface::publishObjectList(builtin_interfaces::msg::Time rostime) {
  perception_msgs::msg::ObjectList list;
  list.header.stamp = rostime;

  bool ego_available = enable_ego_vehicle_ && ego_spawned_ && ego_pose_initialized_;
  bool use_base_link_frame = ego_available && !target_frame_config_.enabled;

  utils::EgoFrameConfig ego_center_config{use_base_link_frame, ego_pose_x_, ego_pose_y_, ego_pose_yaw_};
  utils::BaseLinkOffset offset{ego_base_link_offset_x_, ego_base_link_offset_y_};
  utils::EgoFrameConfig ego_config = utils::applyBaseLinkOffset(ego_center_config, offset);

  utils::UtmTrackingState utm_state{initial_zone_, initial_northp_};

  std::string frame_id = use_base_link_frame ? "base_link" : (target_frame_config_.enabled ? target_frame_config_.frame_id : "unset");

  auto vehicles = libsumo::Vehicle::getIDList();

  for (const auto &id : vehicles) {
    if (ego_available && id == ego_vehicle_id_) {
      continue;
    }

    const auto pos = libsumo::Vehicle::getPosition(id);
    const double angle_rad = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(id));

    if (!utils::withinRadius(ego_config, pos.x, pos.y, ego_radius_)) {
      continue;
    }

    const auto transform = utils::transformToFrame(pos.x, pos.y, angle_rad, ego_config, target_frame_config_, sumo_map_origin_, frame_id,
                            utm_state, this->get_logger(), id);

    if (!transform.success) {
      RCLCPP_WARN(this->get_logger(), "Failed to transform object '%s' to target frame", id.c_str());
      continue;
    }

    list.header.frame_id = frame_id;

    perception_msgs::msg::Object obj;

    // initialize everything in obj.state, set model_id, clear history & preds
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

    // set header on state
    obj.state.header.stamp = rostime;
    obj.state.header.frame_id = transform.frame_id;
    // lifetime ID & existence
    obj.id = std::hash<std::string>{}(id);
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
    perception_msgs::object_access::setX(obj, transform.x);
    perception_msgs::object_access::setY(obj, transform.y);
    perception_msgs::object_access::setYaw(obj, transform.yaw);

    auto cls = utils::classifySumoVehicleType(libsumo::Vehicle::getTypeID(id));
    obj.state.classifications.push_back(cls);

    if (frame_id != "unset") list.objects.push_back(obj);
  }

  initial_zone_ = utm_state.initial_zone;
  initial_northp_ = utm_state.initial_northp;

  if (list.header.frame_id.empty()) {
    list.header.frame_id = frame_id;
  }

  obj_publisher_->publish(list);
  publishEgoData(rostime);
}

void SumoItsInterface::publishGlobalObjectList(builtin_interfaces::msg::Time rostime) {
  if (!global_obj_publisher_) {
    return;
  }

  perception_msgs::msg::ObjectList list;
  list.header.stamp = rostime;

  utils::EgoFrameConfig ego_frame{};
  utils::UtmTrackingState utm_state{initial_zone_, initial_northp_};
  std::string frame_id = target_frame_config_.enabled ? target_frame_config_.frame_id : "unset";

  auto vehicles = libsumo::Vehicle::getIDList();

  for (const auto &id : vehicles) {
    const auto pos = libsumo::Vehicle::getPosition(id);
    const double angle_rad = utils::sumoAngleToYaw(libsumo::Vehicle::getAngle(id));

    const auto transform = utils::transformToFrame(pos.x, pos.y, angle_rad, ego_frame, target_frame_config_, sumo_map_origin_, frame_id,
                             utm_state, this->get_logger(), id);

    if (!transform.success) {
      RCLCPP_WARN(this->get_logger(), "Failed to transform object '%s' to target frame for global list", id.c_str());
      continue;
    }

    list.header.frame_id = transform.frame_id;

    perception_msgs::msg::Object obj;
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

    obj.state.header.stamp = rostime;
    obj.state.header.frame_id = transform.frame_id;
    obj.id = std::hash<std::string>{}(id);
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
    perception_msgs::object_access::setX(obj, transform.x);
    perception_msgs::object_access::setY(obj, transform.y);
    perception_msgs::object_access::setYaw(obj, transform.yaw);

    auto cls = utils::classifySumoVehicleType(libsumo::Vehicle::getTypeID(id));
    obj.state.classifications.push_back(cls);

    if (!list.header.frame_id.empty()) {
      list.objects.push_back(obj);
    }
  }

  initial_zone_ = utm_state.initial_zone;
  initial_northp_ = utm_state.initial_northp;

  if (list.header.frame_id.empty()) {
    list.header.frame_id = target_frame_config_.enabled ? target_frame_config_.frame_id : "sumo_map";
  }

  global_obj_publisher_->publish(list);
}


void SumoItsInterface::publishEgoData(const builtin_interfaces::msg::Time & rostime) {
  if (!enable_ego_vehicle_ || !ego_spawned_ || !ego_data_pub_) {
    return;
  }

  if (!ego_pose_initialized_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), THROTTLE_INTERVAL_MS,
                         "Cannot publish ego data: pose not initialized yet");
    return;
  }

  perception_msgs::msg::EgoData ego_msg;
  ego_msg.header.stamp = rostime;
  ego_msg.header.frame_id = "ego_vehicle";

  perception_msgs::object_access::initializeState(ego_msg.state, perception_msgs::msg::EGO::MODEL_ID);
  ego_msg.state.header = ego_msg.header;

  perception_msgs::object_access::setX(ego_msg.state, 0.0);
  perception_msgs::object_access::setY(ego_msg.state, 0.0);
  perception_msgs::object_access::setZ(ego_msg.state, 0.0);
  perception_msgs::object_access::setRoll(ego_msg.state, 0.0);
  perception_msgs::object_access::setYaw(ego_msg.state, 0.0);
  perception_msgs::object_access::setVelLon(ego_msg.state, ego_current_speed_);
  perception_msgs::object_access::setVelLat(ego_msg.state, 0.0);
  perception_msgs::object_access::setAccLon(ego_msg.state, ego_current_accel_);
  perception_msgs::object_access::setAccLat(ego_msg.state, 0.0);
  perception_msgs::object_access::setYawRate(ego_msg.state, ego_current_yaw_rate_);
  perception_msgs::object_access::setSteeringAngleAck(ego_msg.state, ego_current_steering_angle_);
  perception_msgs::object_access::setSteeringAngleRateAck(ego_msg.state, ego_current_steering_rate_);
  perception_msgs::object_access::setStandstill(ego_msg, ego_is_standstill_);
  // SUMO slope is in degrees, positive is uphill. ROS pitch is positive nose-down.
  perception_msgs::object_access::setPitch(ego_msg.state, -libsumo::Vehicle::getSlope(ego_vehicle_id_) * M_PI / 180.0);

  auto type = libsumo::Vehicle::getTypeID(ego_vehicle_id_);
  ego_msg.state.classifications.push_back(utils::classifySumoVehicleType(type));
  ego_msg.vehicle_id = std::hash<std::string>{}(ego_vehicle_id_);
  ego_msg.length = libsumo::Vehicle::getLength(ego_vehicle_id_);
  ego_msg.width = libsumo::Vehicle::getWidth(ego_vehicle_id_);
  ego_msg.height = libsumo::Vehicle::getHeight(ego_vehicle_id_);


  ego_data_pub_->publish(ego_msg);

  // Publish dynamic transform sumo_map -> ego_vehicle
  auto t = utils::computeEgoVehicleTransform(rostime, ego_pose_x_, ego_pose_y_, ego_pose_yaw_);
  tf_broadcaster_->sendTransform(t);
}

bool SumoItsInterface::wouldCollide(double x, double y, double /*yaw*/) const {
  // Calculate half-diagonal for a conservative circle check
  double ego_half_diag = std::sqrt(std::pow(ego_vehicle_length_ * 0.5, 2) + std::pow(ego_vehicle_width_ * 0.5, 2));
  double ego_collision_radius = ego_half_diag + ego_collision_margin_;

  try {
    // Get neighbors from Context Subscription
    // This map contains ONLY vehicles within the radius defined in subscribeContext
    auto neighbors = libsumo::Vehicle::getContextSubscriptionResults(ego_vehicle_id_);

    for (const auto &entry : neighbors) {
      const std::string &id = entry.first;

      if (id == ego_vehicle_id_) continue;

      auto pos = libsumo::Vehicle::getPosition(id);
      double other_len = libsumo::Vehicle::getLength(id);
      double other_wid = libsumo::Vehicle::getWidth(id);

      // --- Collision Logic ---
      // Quick Manhattan distance check
      double max_interaction_dist = ego_collision_radius + std::max(other_len, other_wid); 
      if (std::abs(x - pos.x) > max_interaction_dist || std::abs(y - pos.y) > max_interaction_dist) {
        continue;
      }
      // Circle check
      double other_radius = std::sqrt(std::pow(other_len * 0.5, 2) + std::pow(other_wid * 0.5, 2));
      double dist_sq = std::pow(x - pos.x, 2) + std::pow(y - pos.y, 2);
      double min_dist = ego_collision_radius + other_radius;

      if (dist_sq <= (min_dist * min_dist)) {
        return true;
      }
    }
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_DEBUG(this->get_logger(), "Collision check exception: %s", ex.what());
  }

  return false;
}

}  // namespace sumo_its_interface

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_its_interface::SumoItsInterface>());
  rclcpp::shutdown();

  return 0;
}