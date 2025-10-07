#include <sumo_its_interface/sumo_its_interface.hpp>

namespace {

// Convert SUMO angle (degrees, 0=North, clockwise) to standard yaw (radians, 0=East, counter-clockwise)
double sumoAngleToYaw(double sumo_angle_deg) {
  return (90.0 - sumo_angle_deg) * M_PI / 180.0;
}

// Convert standard yaw (radians, 0=East, counter-clockwise) to SUMO angle (degrees, 0=North, clockwise)
double yawToSumoAngle(double yaw_rad) {
  double sumo_angle = (90.0 - yaw_rad * 180.0 / M_PI);
  sumo_angle = std::fmod(sumo_angle, 360.0);
  if (sumo_angle < 0.0) sumo_angle += 360.0;
  return sumo_angle;
}

// Wrap angle to [-pi, pi]
double wrapToPi(double angle) {
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) angle += 2.0 * M_PI;
  return angle - M_PI;
}

bool isInternalEdge(const std::string & edge_id) {
  return !edge_id.empty() && edge_id.front() == ':';
}

std::optional<std::string> resolveToNonInternalLane(const std::string & lane_id) {
  try {
    const std::string edge_id = libsumo::Lane::getEdgeID(lane_id);
    if (!isInternalEdge(edge_id)) {
      return lane_id;
    }

    const auto links = libsumo::Lane::getLinks(lane_id);
    for (const auto & link : links) {
      const std::string & candidate_lane = link.approachedLane;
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

// Classify SUMO vehicle type to perception_msgs ObjectClassification
perception_msgs::msg::ObjectClassification classifySumoVehicleType(const std::string & sumo_type) {
  using OC = perception_msgs::msg::ObjectClassification;
  perception_msgs::msg::ObjectClassification cls;
  cls.probability = 1.0;

  // Default SUMO types: https://sumo.dlr.de/docs/Vehicle_Type_Parameter_Defaults.html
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

}  // namespace


namespace sumo_its_interface {


SumoItsInterface::SumoItsInterface() : Node("sumo_its_interface") {
  // Simulation parameters
  this->declareAndLoadParameter("headless_mode", headless_mode_, "run SUMO in headless mode (without GUI)", false);
  this->declareAndLoadParameter("realtime_factor", rt_factor_, "factor to speed up or slow down simulation time", false);
  this->declareAndLoadParameter("sim_step", sim_step_, "step size for SUMO simulation", false);
  this->declareAndLoadParameter("sumo_config_file", sumo_config_file_, "path to SUMO configuration file", false);
  this->declareAndLoadParameter("objects_frequency", obj_freq_, "publish frequency for object list", false);

  // Target frame parameters
  this->declareAndLoadParameter("target_frame_id", target_frame_id_, "target frame ID", false);
  this->declareAndLoadParameter("target_frame_origin_utm_x", target_frame_origin_utm_x_, "target frame origin UTM x coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_utm_y", target_frame_origin_utm_y_, "target frame origin UTM y coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_yaw", target_frame_origin_yaw_, "target frame origin yaw in degrees", false);
  this->declareAndLoadParameter("target_frame_utm_zone", target_frame_utm_zone_, "target frame UTM zone", false);
  this->declareAndLoadParameter("target_frame_utm_northp", target_frame_utm_northp_, "target frame UTM north/south hemisphere", false);

  // Ego vehicle parameters
  this->declareAndLoadParameter("enable_ego_vehicle", enable_ego_vehicle_, "enable a controllable ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_id", ego_vehicle_id_, "unique SUMO ID used for the ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_type", ego_vehicle_type_, "SUMO vehicle type for the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_lane_id", ego_spawn_lane_id_, "lane identifier used to spawn the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_position", ego_spawn_position_, "longitudinal position (m) for ego spawn on lane", false);
  this->declareAndLoadParameter("ego_spawn_speed", ego_spawn_speed_, "initial ego vehicle speed in m/s", false);
  this->declareAndLoadParameter("ego_wheelbase", ego_wheelbase_, "wheelbase (m) for ego kinematic model", false);
  this->declareAndLoadParameter("ego_control_topic", ego_control_topic_, "topic name for ego control commands", false);
  this->declareAndLoadParameter("ego_data_topic", ego_data_topic_, "topic name for published ego data", false);
  this->declareAndLoadParameter("ego_vehicle_length", ego_vehicle_length_, "configured ego vehicle length in meters", false);
  this->declareAndLoadParameter("ego_vehicle_width", ego_vehicle_width_, "configured ego vehicle width in meters", false);
  this->declareAndLoadParameter("ego_vehicle_height", ego_vehicle_height_, "configured ego vehicle height in meters", false);
  
  // Initialize ego control state
  ego_target_speed_ = std::max(0.0, ego_spawn_speed_);
  ego_target_steering_ = 0.0;
  ego_target_accel_ = std::numeric_limits<double>::quiet_NaN();
  last_ego_command_time_ = this->get_clock()->now();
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
  // validate parameters
  if (sim_step_ <= 0.0 || rt_factor_ <= 0.0) {
    RCLCPP_FATAL(get_logger(), "Invalid simulation parameters: step=%f, rt_factor=%f, both need to be >= 0.0", sim_step_, rt_factor_);
    exit(EXIT_FAILURE);
  }

  // init sumo
  RCLCPP_INFO(this->get_logger(), "SUMO ITS interface node started");
  const std::string sumo_command = headless_mode_ ? "sumo" : "sumo-gui";
  const std::vector<std::string> cmd = {sumo_command, "-c", sumo_config_file_, "--no-step-log", "--step-length", std::to_string(sim_step_)};

  auto result = libsumo::Simulation::start(cmd);
  RCLCPP_INFO(this->get_logger(), "Started: %s", result.second.c_str());

  // callback for dynamic parameter configuration
  parameters_callback_ = this->add_on_set_parameters_callback(std::bind(&SumoItsInterface::parametersCallback, this, std::placeholders::_1));

  // publisher for publishing outgoing messages
  clock_publisher_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing clock to '%s'", clock_publisher_->get_topic_name());
  obj_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>("~/object_list", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing object-list to '%s'", obj_publisher_->get_topic_name());

  // timer for repeatedly invoking a callback
  sim_timer_ = this->create_wall_timer(std::chrono::duration<double>(sim_step_ / rt_factor_), std::bind(&SumoItsInterface::simCallback, this));

  // configure target frame if specified
  if (!target_frame_id_.empty()) {
    yaw_offset_rad_ = target_frame_origin_yaw_ * M_PI / 180.0;
    cos_yaw_ = std::cos(yaw_offset_rad_);
    sin_yaw_ = std::sin(yaw_offset_rad_);
    use_target_frame_ = true;
    RCLCPP_INFO(this->get_logger(), "Using target frame '%s' (UTM origin: %.2f, %.2f, yaw: %.2f°)", 
                target_frame_id_.c_str(), target_frame_origin_utm_x_, 
                target_frame_origin_utm_y_, target_frame_origin_yaw_);
  }

  // setup ego vehicle if enabled
  if (enable_ego_vehicle_) {
    ego_data_pub_ = this->create_publisher<perception_msgs::msg::EgoData>(ego_data_topic_, 10);
    RCLCPP_INFO(get_logger(), "Publishing ego data to '%s'", ego_data_pub_->get_topic_name());
    ego_control_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      ego_control_topic_, 10,
      std::bind(&SumoItsInterface::handleEgoControl, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Subscribed to ego control topic: '%s'", ego_control_topic_.c_str());
    initEgoVehicle();
  }
}

void SumoItsInterface::simCallback() {
  // generate and publish clock message
  double sim_time = libsumo::Simulation::getTime();
  RCLCPP_DEBUG(this->get_logger(), "SUMO simulation time: %f", sim_time);
  rosgraph_msgs::msg::Clock clock_msg;
  clock_msg.clock.sec = static_cast<int32_t>(sim_time);
  clock_msg.clock.nanosec = static_cast<uint32_t>((sim_time - clock_msg.clock.sec) * 1e9);
  clock_publisher_->publish(clock_msg);
  
  // publish object list at specified frequency
  if((obj_freq_ > 0 && (std::fabs(std::remainder(sim_time, (1.0 / obj_freq_))) <= PUBLISH_FREQ_EPSILON)) || sim_time == 0.0) {
    publishObjectList(clock_msg.clock);
  }

  // apply ego control and step simulation
  applyEgoControl();
  libsumo::Simulation::step();
}


void SumoItsInterface::initEgoVehicle() {
  if (!enable_ego_vehicle_ || ego_spawned_) return;

  if (ego_spawn_lane_id_.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Cannot spawn ego vehicle '%s': ego_spawn_lane_id is empty", ego_vehicle_id_.c_str());
    return;
  }

  // resolve spawn lane to non-internal lane
  auto resolved_lane = resolveToNonInternalLane(ego_spawn_lane_id_);
  if (!resolved_lane.has_value()) {
    RCLCPP_ERROR(this->get_logger(), "Unable to resolve spawn lane '%s' to non-internal lane", ego_spawn_lane_id_.c_str());
    return;
  }
  
  const std::string spawn_lane = resolved_lane.value();
  if (ego_spawn_lane_id_ != spawn_lane) {
    RCLCPP_WARN(this->get_logger(), "Spawn lane '%s' is internal; using '%s' instead",
                ego_spawn_lane_id_.c_str(), spawn_lane.c_str());
  }

  const std::string spawn_edge = libsumo::Lane::getEdgeID(spawn_lane);
  
  if (isInternalEdge(spawn_edge)) {
    RCLCPP_ERROR(get_logger(), "Resolved lane '%s' still on internal edge; cannot spawn", spawn_lane.c_str());
    return;
  }

  // create a route starting from this edge
  const std::string route_id = ego_vehicle_id_ + "_route";
  const auto route_ids = libsumo::Route::getIDList();
  if (std::find(route_ids.begin(), route_ids.end(), route_id) == route_ids.end()) {
    libsumo::Route::add(route_id, {spawn_edge});
    RCLCPP_INFO(this->get_logger(), "Created ego route '%s' on edge '%s'", route_id.c_str(), spawn_edge.c_str());
  }

  // check if vehicle already exists
  const auto vehicle_ids = libsumo::Vehicle::getIDList();
  if (std::find(vehicle_ids.begin(), vehicle_ids.end(), ego_vehicle_id_) != vehicle_ids.end()) {
    RCLCPP_WARN(this->get_logger(), "Ego vehicle '%s' already exists, reusing", ego_vehicle_id_.c_str());
    ego_spawned_ = true;
    return;
  }

  // spawn and configure vehicle
  libsumo::Vehicle::add(ego_vehicle_id_, route_id, ego_vehicle_type_, "now", "best",
                        std::to_string(std::max(0.0, ego_spawn_position_)),
                        std::to_string(std::max(0.0, ego_spawn_speed_)));
  libsumo::Vehicle::moveTo(ego_vehicle_id_, spawn_lane, std::max(0.0, ego_spawn_position_));
  libsumo::Vehicle::setSpeedMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setLaneChangeMode(ego_vehicle_id_, 0);
  libsumo::Vehicle::setSpeed(ego_vehicle_id_, std::max(0.0, ego_spawn_speed_));
  if (ego_vehicle_length_ > 0.0) {
    libsumo::Vehicle::setLength(ego_vehicle_id_, ego_vehicle_length_);
  }
  if (ego_vehicle_width_ > 0.0) {
    libsumo::Vehicle::setWidth(ego_vehicle_id_, ego_vehicle_width_);
  }
  if (ego_vehicle_height_ > 0.0) {
    libsumo::Vehicle::setHeight(ego_vehicle_id_, ego_vehicle_height_);
  }

  // initialize ego data
  auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
  ego_pose_x_ = pos.x;
  ego_pose_y_ = pos.y;
  ego_pose_yaw_ = sumoAngleToYaw(libsumo::Vehicle::getAngle(ego_vehicle_id_));
  ego_current_speed_ = std::max(0.0, ego_spawn_speed_);
  ego_pose_initialized_ = true;

  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    ego_target_speed_ = ego_current_speed_;
    ego_target_steering_ = 0.0;
    ego_target_accel_ = std::numeric_limits<double>::quiet_NaN();
  }

  last_ego_command_time_ = this->get_clock()->now();
  ego_spawned_ = true;
  ego_spawn_lane_id_ = spawn_lane;

  RCLCPP_INFO(this->get_logger(), "Spawned ego vehicle '%s' on lane '%s' at position %.2f m",
              ego_vehicle_id_.c_str(), spawn_lane.c_str(), ego_spawn_position_);
}


void SumoItsInterface::handleEgoControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg) {
  if (!enable_ego_vehicle_) return;

  if (!ego_spawned_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "Received ego control before vehicle spawned");
    return;
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);
  ego_target_speed_ = msg->drive.speed;
  ego_target_accel_ = msg->drive.acceleration;
  ego_target_steering_ = msg->drive.steering_angle;
  last_ego_command_time_ = this->get_clock()->now();
}


void SumoItsInterface::applyEgoControl() {
  if (!enable_ego_vehicle_ || !ego_spawned_) return;

  // Initialize pose if needed
  if (!ego_pose_initialized_) {
    try {
      auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
      ego_pose_x_ = pos.x;
      ego_pose_y_ = pos.y;
      ego_pose_yaw_ = sumoAngleToYaw(libsumo::Vehicle::getAngle(ego_vehicle_id_));
      ego_pose_initialized_ = true;
    } catch (const libsumo::TraCIException & ex) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000, "Failed to initialize ego pose: %s", ex.what());
      return;
    }
  }

  double target_speed;
  double target_accel;
  double target_steering;
  {
    std::lock_guard<std::mutex> lock(ego_command_mutex_);
    target_speed = ego_target_speed_;
    target_accel = ego_target_accel_;
    target_steering = ego_target_steering_;
  }

  // Update speed
  const double dt = sim_step_;
  if (std::isnan(target_accel)) {
    ego_current_speed_ = std::max(0.0, target_speed);
  } else {
    ego_current_speed_ = std::max(0.0, ego_current_speed_ + target_accel * dt);
    if ((target_accel >= 0.0 && ego_current_speed_ > target_speed) ||
        (target_accel < 0.0 && ego_current_speed_ < target_speed)) {
      ego_current_speed_ = target_speed;
    }
  }

  // Integrate kinematic bicycle model
  const double wheelbase = std::max(0.1, ego_wheelbase_);
  double yaw_rate = 0.0;
  if (std::abs(target_steering) > 1e-6 && ego_current_speed_ > 1e-6) {
    yaw_rate = ego_current_speed_ * std::tan(target_steering) / wheelbase;
  }

  const double theta_mid = ego_pose_yaw_ + 0.5 * yaw_rate * dt;
  ego_pose_yaw_ = wrapToPi(ego_pose_yaw_ + yaw_rate * dt);
  ego_pose_x_ += ego_current_speed_ * std::cos(theta_mid) * dt;
  ego_pose_y_ += ego_current_speed_ * std::sin(theta_mid) * dt;

  // Update SUMO vehicle position
  try {
    libsumo::Vehicle::moveToXY(ego_vehicle_id_, "", 0, ego_pose_x_, ego_pose_y_, yawToSumoAngle(ego_pose_yaw_), 2);
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000, "Failed to move ego vehicle: %s", ex.what());
  }
}


void SumoItsInterface::publishObjectList(builtin_interfaces::msg::Time rostime) {
  perception_msgs::msg::ObjectList list;
  list.header.stamp = rostime;
  list.header.frame_id = use_target_frame_ ? target_frame_id_ : "unset";

  auto vehicles = libsumo::Vehicle::getIDList();

  for (const auto &id : vehicles) {
    if (enable_ego_vehicle_ && ego_spawned_ && id == ego_vehicle_id_) {
      continue;
    }

    perception_msgs::msg::Object obj;

    // initialize everything in obj.state, set model_id, clear history & preds
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

    // set header on state
    obj.state.header.stamp = rostime;
    obj.state.header.frame_id = "unset";

    // lifetime ID & existence
    obj.id = std::hash<std::string>{}(id);
    obj.existence_probability = 1.0;

    // Get vehicle data from SUMO
    auto pos = libsumo::Vehicle::getPosition(id);
    auto geo_pos = libsumo::Simulation::convertGeo(pos.x, pos.y);
    double angle_rad = sumoAngleToYaw(libsumo::Vehicle::getAngle(id));
    
    perception_msgs::object_access::setLength(obj, libsumo::Vehicle::getLength(id));
    perception_msgs::object_access::setWidth(obj, libsumo::Vehicle::getWidth(id));
    perception_msgs::object_access::setHeight(obj, libsumo::Vehicle::getHeight(id));
    perception_msgs::object_access::setVelLon(obj, libsumo::Vehicle::getSpeed(id));

    double raw_utm_x, raw_utm_y;
    int current_zone;
    bool current_northp;
    double conv_angle;
    double k;
    GeographicLib::UTMUPS::Forward(geo_pos.x, geo_pos.y, current_zone, current_northp, raw_utm_x, raw_utm_y, conv_angle, k); // change back to y,x

    // Apply coordinate transformation
    if (use_target_frame_) {
      if (current_zone != target_frame_utm_zone_ || current_northp != target_frame_utm_northp_) {
        RCLCPP_ERROR_STREAM(this-> get_logger(), "Vehicle " << id << " UTM zone mismatch: " 
                           << current_zone << (current_northp ? "N" : "S") << " vs " 
                           << target_frame_utm_zone_ << (target_frame_utm_northp_ ? "N" : "S"));
        continue;
      }
      // apply translation
      double relative_x = raw_utm_x - target_frame_origin_utm_x_;
      double relative_y = raw_utm_y - target_frame_origin_utm_y_;
      // apply rotation
      double target_frame_x = cos_yaw_ * relative_x + sin_yaw_ * relative_y;
      double target_frame_y = -sin_yaw_ * relative_x + cos_yaw_ * relative_y;

      perception_msgs::object_access::setX(obj, target_frame_x);
      perception_msgs::object_access::setY(obj, target_frame_y);
      perception_msgs::object_access::setYaw(obj, angle_rad - yaw_offset_rad_);
    } else {
      // set frame_id only if unset, otherwise check for zone/hemisphere change
      if (list.header.frame_id == "unset") {
        list.header.frame_id = "utm_" + std::to_string(current_zone) + (current_northp ? "N" : "S");
        initial_zone_ = current_zone;
        initial_northp_ = current_northp;
      } else if (current_zone != initial_zone_ || current_northp != initial_northp_) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Vehicle " << id << " crossed UTM zone boundary");
      }
      
      perception_msgs::object_access::setX(obj, raw_utm_x);
      perception_msgs::object_access::setY(obj, raw_utm_y);
      perception_msgs::object_access::setYaw(obj, angle_rad);
    }

    // classify vehicle type
    auto type = libsumo::Vehicle::getTypeID(id);
    // RCLCPP_INFO_STREAM(this->get_logger(), "Vehicle " << id << " is of type " << type);
    auto cls = ::classifySumoVehicleType(type);
    // RCLCPP_INFO_STREAM(this->get_logger(), "Classified vehicle " << id << " as type " << static_cast<int>(cls.type));
    obj.state.classifications.push_back(cls);

    if (list.header.frame_id != "unset") list.objects.push_back(obj);
  }
  obj_publisher_->publish(list);
  publishEgoData(rostime);
}


void SumoItsInterface::publishEgoData(const builtin_interfaces::msg::Time & rostime) {
  if (!enable_ego_vehicle_ || !ego_spawned_ || !ego_data_pub_) {
    return;
  }

  perception_msgs::msg::EgoData ego_msg;
  ego_msg.header.stamp = rostime;
  ego_msg.header.frame_id = use_target_frame_ ? target_frame_id_ : "unset";

  perception_msgs::object_access::initializeState(ego_msg.state, perception_msgs::msg::EGO::MODEL_ID);
  ego_msg.state.header.stamp = rostime;
  ego_msg.state.header.frame_id = ego_msg.header.frame_id;

  try {
    if (ego_vehicle_length_ > 0.0) {
      libsumo::Vehicle::setLength(ego_vehicle_id_, ego_vehicle_length_);
    }
    if (ego_vehicle_width_ > 0.0) {
      libsumo::Vehicle::setWidth(ego_vehicle_id_, ego_vehicle_width_);
    }
    if (ego_vehicle_height_ > 0.0) {
      libsumo::Vehicle::setHeight(ego_vehicle_id_, ego_vehicle_height_);
    }

    auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
    auto geo_pos = libsumo::Simulation::convertGeo(pos.x, pos.y);
    double angle_rad = sumoAngleToYaw(libsumo::Vehicle::getAngle(ego_vehicle_id_));
    double speed = libsumo::Vehicle::getSpeed(ego_vehicle_id_);
    double length = libsumo::Vehicle::getLength(ego_vehicle_id_);
    double width = libsumo::Vehicle::getWidth(ego_vehicle_id_);
    double height = libsumo::Vehicle::getHeight(ego_vehicle_id_);

    double raw_utm_x, raw_utm_y;
    int current_zone;
    bool current_northp;
    double conv_angle;
    double k;
    GeographicLib::UTMUPS::Forward(geo_pos.x, geo_pos.y, current_zone, current_northp, raw_utm_x, raw_utm_y, conv_angle, k);

    double x = raw_utm_x;
    double y = raw_utm_y;
    double yaw = angle_rad;

    if (use_target_frame_) {
      if (current_zone != target_frame_utm_zone_ || current_northp != target_frame_utm_northp_) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000, "Ego vehicle UTM zone mismatch: %d%s vs %d%s",
                              current_zone, current_northp ? "N" : "S",
                              target_frame_utm_zone_, target_frame_utm_northp_ ? "N" : "S");
        return;
      }

      double relative_x = raw_utm_x - target_frame_origin_utm_x_;
      double relative_y = raw_utm_y - target_frame_origin_utm_y_;
      x = cos_yaw_ * relative_x + sin_yaw_ * relative_y;
      y = -sin_yaw_ * relative_x + cos_yaw_ * relative_y;
      yaw = angle_rad - yaw_offset_rad_;

      ego_msg.header.frame_id = target_frame_id_;
      ego_msg.state.header.frame_id = target_frame_id_;
    } else {
      std::string frame_id = "utm_" + std::to_string(current_zone) + (current_northp ? "N" : "S");
      ego_msg.header.frame_id = frame_id;
      ego_msg.state.header.frame_id = frame_id;

      if (initial_zone_ == -1) {
        initial_zone_ = current_zone;
        initial_northp_ = current_northp;
      } else if (current_zone != initial_zone_ || current_northp != initial_northp_) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Ego vehicle crossed UTM zone boundary");
      }
    }

    perception_msgs::object_access::setX(ego_msg.state, x);
    perception_msgs::object_access::setY(ego_msg.state, y);
    perception_msgs::object_access::setYaw(ego_msg.state, yaw);
    perception_msgs::object_access::setVelLon(ego_msg.state, speed);

    auto type = libsumo::Vehicle::getTypeID(ego_vehicle_id_);
    ego_msg.state.classifications.push_back(::classifySumoVehicleType(type));

    ego_msg.vehicle_id = std::hash<std::string>{}(ego_vehicle_id_);
    ego_msg.length = length;
    ego_msg.width = width;
    ego_msg.height = height;

    ego_data_pub_->publish(ego_msg);
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000, "Failed to publish ego data: %s", ex.what());
  }
}

}  // namespace sumo_its_interface

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_its_interface::SumoItsInterface>());
  rclcpp::shutdown();

  return 0;
}
