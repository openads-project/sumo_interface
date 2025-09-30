#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>

#include <sumo_its_interface/sumo_its_interface.hpp>
#include <GeographicLib/UTMUPS.hpp>
#include <geometry_msgs/msg/quaternion.hpp>


namespace {

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

}  // namespace


namespace sumo_its_interface {


SumoItsInterface::SumoItsInterface() : Node("sumo_its_interface") {

  this->declareAndLoadParameter("headless_mode", headless_mode_, "run SUMO in headless mode (without GUI)", false);
  this->declareAndLoadParameter("realtime_factor", rt_factor_, "factor to speed up or slow down simulation time", false);
  this->declareAndLoadParameter("sim_step", sim_step_, "step size for SUMO simulation", false);
  this->declareAndLoadParameter("sumo_config_file", sumo_config_file_, "path to SUMO configuration file", false);
  this->declareAndLoadParameter("objects_frequency", obj_freq_, "publish frequency for object list");
  this->declareAndLoadParameter("target_frame_id", target_frame_id_, "target frame ID");
  this->declareAndLoadParameter("target_frame_origin_utm_x", target_frame_origin_utm_x_, "target frame origin UTM x coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_utm_y", target_frame_origin_utm_y_, "target frame origin UTM y coordinate", false);
  this->declareAndLoadParameter("target_frame_origin_yaw", target_frame_origin_yaw_, "target frame origin yaw in degrees", false);
  this->declareAndLoadParameter("target_frame_utm_zone", target_frame_utm_zone_, "target frame UTM zone", false);
  this->declareAndLoadParameter("target_frame_utm_northp", target_frame_utm_northp_, "target frame UTM north/south hemisphere", false);
  this->declareAndLoadParameter("enable_ego_vehicle", enable_ego_vehicle_, "enable a controllable ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_id", ego_vehicle_id_, "unique SUMO ID used for the ego vehicle", false);
  this->declareAndLoadParameter("ego_vehicle_type", ego_vehicle_type_, "SUMO vehicle type for the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_lane_id", ego_spawn_lane_id_, "Lane identifier used to spawn the ego vehicle", false);
  this->declareAndLoadParameter("ego_spawn_position", ego_spawn_position_, "Longitudinal position (m) for the ego spawn location on the lane", false);
  this->declareAndLoadParameter("ego_spawn_speed", ego_spawn_speed_, "Initial ego vehicle speed in m/s", false);
  this->declareAndLoadParameter("ego_route_edges", ego_route_edges_, "List of edges used to build the ego vehicle route", false);
  this->declareAndLoadParameter("ego_lane_change_steering_threshold_deg", ego_lane_change_threshold_deg_, "Steering angle threshold in degrees that triggers a SUMO lane change", false);
  this->declareAndLoadParameter("ego_lane_change_duration", ego_lane_change_duration_, "Duration of SUMO lane change manoeuvres in seconds", false);

  ego_lane_change_threshold_rad_ = ego_lane_change_threshold_deg_ * DEG_TO_RAD;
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

  // validate simulation step and realtime factor
  if (sim_step_ <= 0.0) {
    RCLCPP_FATAL(this->get_logger(), "Invalid simulation step: %f, must be greater than 0", sim_step_);
    exit(EXIT_FAILURE);
  }
  if (rt_factor_ <= 0.0) {
    RCLCPP_FATAL(this->get_logger(), "Invalid realtime factor: %f, must be greater than 0", rt_factor_);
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

  // target frame configuration
  if (!target_frame_id_.empty()) {
    yaw_offset_rad_ = target_frame_origin_yaw_ * M_PI / 180.0;
    cos_yaw_ = std::cos(yaw_offset_rad_);
    sin_yaw_ = std::sin(yaw_offset_rad_);
    use_target_frame_ = true;
    RCLCPP_INFO(this->get_logger(),"Publishing object-list in '%s' frame (origin %.8f, %.8f, yaw %.2f [°])", 
                target_frame_id_.c_str(), target_frame_origin_utm_x_, target_frame_origin_utm_y_, target_frame_origin_yaw_);
    }
  
  if (enable_ego_vehicle_) {
    ego_state_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("~/ego/odometry", 10);
    ego_control_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      "~/ego/control", 10,
      std::bind(&SumoItsInterface::handleEgoControl, this, std::placeholders::_1));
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

  // step SUMO simulation
  applyEgoControl();
  libsumo::Simulation::step();
}


void SumoItsInterface::initEgoVehicle() {
  if (!enable_ego_vehicle_) {
    return;
  }

  if (ego_spawned_) {
    return;
  }

  std::vector<std::string> route_edges = ego_route_edges_;
  if (route_edges.empty()) {
    if (!ego_spawn_lane_id_.empty()) {
      try {
        route_edges.push_back(libsumo::Lane::getEdgeID(ego_spawn_lane_id_));
      } catch (const libsumo::TraCIException & ex) {
        RCLCPP_ERROR(this->get_logger(), "Unable to derive ego route from lane '%s': %s",
                     ego_spawn_lane_id_.c_str(), ex.what());
        return;
      }
    }
  }

  if (route_edges.empty()) {
    RCLCPP_ERROR(this->get_logger(),
                 "Cannot spawn ego vehicle '%s': please set 'ego_route_edges' or 'ego_spawn_lane_id'",
                 ego_vehicle_id_.c_str());
    return;
  }

  const std::string route_id = ego_vehicle_id_ + "_route";
  try {
    const auto route_ids = libsumo::Route::getIDList();
    if (std::find(route_ids.begin(), route_ids.end(), route_id) == route_ids.end()) {
      libsumo::Route::add(route_id, route_edges);
      RCLCPP_INFO(this->get_logger(), "Created ego route '%s' with %zu edges", route_id.c_str(), route_edges.size());
    }
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR(this->get_logger(), "Failed to create ego route '%s': %s", route_id.c_str(), ex.what());
    return;
  }

  try {
    const auto vehicle_ids = libsumo::Vehicle::getIDList();
    if (std::find(vehicle_ids.begin(), vehicle_ids.end(), ego_vehicle_id_) != vehicle_ids.end()) {
      RCLCPP_WARN(this->get_logger(), "Ego vehicle '%s' already present in SUMO network, reusing existing instance",
                  ego_vehicle_id_.c_str());
      ego_spawned_ = true;
      return;
    }

    const std::string depart_pos = std::to_string(std::max(0.0, ego_spawn_position_));
    const std::string depart_speed = std::to_string(std::max(0.0, ego_spawn_speed_));
    libsumo::Vehicle::add(ego_vehicle_id_, route_id, ego_vehicle_type_, "now", "best", depart_pos, depart_speed);

    if (!ego_spawn_lane_id_.empty()) {
      try {
        libsumo::Vehicle::moveTo(ego_vehicle_id_, ego_spawn_lane_id_, std::max(0.0, ego_spawn_position_));
      } catch (const libsumo::TraCIException & ex) {
        RCLCPP_WARN(this->get_logger(), "Failed to move ego vehicle '%s' to lane '%s': %s",
                    ego_vehicle_id_.c_str(), ego_spawn_lane_id_.c_str(), ex.what());
      }
    }

    libsumo::Vehicle::setSpeedMode(ego_vehicle_id_, 0);
    libsumo::Vehicle::setLaneChangeMode(ego_vehicle_id_, 0);
    libsumo::Vehicle::setSpeed(ego_vehicle_id_, std::max(0.0, ego_spawn_speed_));

    ego_target_speed_ = std::max(0.0, ego_spawn_speed_);
    ego_target_steering_ = 0.0;
    ego_target_accel_ = std::numeric_limits<double>::quiet_NaN();
    last_ego_command_time_ = this->get_clock()->now();
    ego_spawned_ = true;

    RCLCPP_INFO(this->get_logger(), "Spawned ego vehicle '%s' (route '%s', lane '%s', position %.2f m)",
                ego_vehicle_id_.c_str(), route_id.c_str(),
                ego_spawn_lane_id_.empty() ? "<automatic>" : ego_spawn_lane_id_.c_str(),
                ego_spawn_position_);
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR(this->get_logger(), "Failed to spawn ego vehicle '%s': %s", ego_vehicle_id_.c_str(), ex.what());
  }
}


void SumoItsInterface::handleEgoControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg) {
  if (!enable_ego_vehicle_) {
    return;
  }

  if (!ego_spawned_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Received ego control command before vehicle spawn");
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);
  ego_target_speed_ = msg->drive.speed;
  ego_target_accel_ = msg->drive.acceleration;
  ego_target_steering_ = msg->drive.steering_angle;
  last_ego_command_time_ = this->get_clock()->now();
}


void SumoItsInterface::applyEgoControl() {
  if (!enable_ego_vehicle_ || !ego_spawned_) {
    return;
  }

  std::lock_guard<std::mutex> lock(ego_command_mutex_);

  const double speed_command = std::max(0.0, ego_target_speed_);
  try {
    libsumo::Vehicle::setSpeed(ego_vehicle_id_, speed_command);

    if (!std::isnan(ego_target_accel_)) {
      libsumo::Vehicle::setAcceleration(ego_vehicle_id_, ego_target_accel_, sim_step_);
    }

    if (std::abs(ego_target_steering_) > ego_lane_change_threshold_rad_) {
      const std::string edge_id = libsumo::Vehicle::getRoadID(ego_vehicle_id_);
      if (!edge_id.empty() && edge_id[0] != ':') {
        const int lane_count = libsumo::Edge::getLaneNumber(edge_id);
        int current_index = libsumo::Vehicle::getLaneIndex(ego_vehicle_id_);
        int desired_index = current_index;
        if (ego_target_steering_ > 0.0) {
          desired_index = std::max(0, current_index - 1);
        } else {
          desired_index = std::min(lane_count - 1, current_index + 1);
        }
        if (desired_index != current_index) {
          libsumo::Vehicle::changeLane(ego_vehicle_id_, desired_index, ego_lane_change_duration_);
        }
      }
    }
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                          "Failed to apply ego control: %s", ex.what());
  }
}


void SumoItsInterface::publishEgoState(const builtin_interfaces::msg::Time & rostime) {
  if (!enable_ego_vehicle_ || !ego_spawned_ || ego_state_pub_ == nullptr) {
    return;
  }

  try {
    auto vehicle_ids = libsumo::Vehicle::getIDList();
    if (std::find(vehicle_ids.begin(), vehicle_ids.end(), ego_vehicle_id_) == vehicle_ids.end()) {
      return;
    }

    auto pos = libsumo::Vehicle::getPosition(ego_vehicle_id_);
    auto speed = libsumo::Vehicle::getSpeed(ego_vehicle_id_);
    double angle_rad = -(libsumo::Vehicle::getAngle(ego_vehicle_id_) - 90.0) * M_PI / 180.0;
    auto geo_pos = libsumo::Simulation::convertGeo(pos.x, pos.y);

    double raw_utm_x, raw_utm_y;
    int current_zone;
    bool current_northp;
    double conv_angle;
    double k;
    GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, current_zone, current_northp, raw_utm_x, raw_utm_y, conv_angle, k);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = rostime;
    odom.child_frame_id = ego_vehicle_id_;

    if (use_target_frame_) {
      double relative_x = raw_utm_x - target_frame_origin_utm_x_;
      double relative_y = raw_utm_y - target_frame_origin_utm_y_;
      double target_frame_x = cos_yaw_ * relative_x + sin_yaw_ * relative_y;
      double target_frame_y = -sin_yaw_ * relative_x + cos_yaw_ * relative_y;
      odom.header.frame_id = target_frame_id_;
      odom.pose.pose.position.x = target_frame_x;
      odom.pose.pose.position.y = target_frame_y;
      odom.pose.pose.orientation = yawToQuaternion(angle_rad - yaw_offset_rad_);
    } else {
      if (initial_zone_ == -1) {
        initial_zone_ = current_zone;
        initial_northp_ = current_northp;
      }
      odom.header.frame_id = "utm_" + std::to_string(initial_zone_) + (initial_northp_ ? "N" : "S");
      odom.pose.pose.position.x = raw_utm_x;
      odom.pose.pose.position.y = raw_utm_y;
      odom.pose.pose.orientation = yawToQuaternion(angle_rad);
    }

    odom.pose.pose.position.z = 0.0;
    odom.twist.twist.linear.x = speed;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.angular.z = 0.0;

    ego_state_pub_->publish(odom);
  } catch (const libsumo::TraCIException & ex) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                          "Failed to publish ego state: %s", ex.what());
  }
}


perception_msgs::msg::ObjectClassification classifySumoVehicleType(
  const std::string & sumo_type)
{
  using OC = perception_msgs::msg::ObjectClassification;
  perception_msgs::msg::ObjectClassification cls;
  cls.probability = 1.0;

  // the default SUMO types are defined in https://sumo.dlr.de/docs/Vehicle_Type_Parameter_Defaults.html
  if (sumo_type == "car" || sumo_type.empty() || sumo_type == "DEFAULT_VEHTYPE" || sumo_type == "default"   || sumo_type == "emergency") {
    cls.type = OC::CAR; // assumption that empty, default and emergency types are most likely cars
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


void SumoItsInterface::publishObjectList(builtin_interfaces::msg::Time rostime) {
  perception_msgs::msg::ObjectList list;
  list.header.stamp = rostime;
  list.header.frame_id = use_target_frame_ ? target_frame_id_ : "unset";

  auto vehicles = libsumo::Vehicle::getIDList();

  for (const auto &id : vehicles) {
    perception_msgs::msg::Object obj;

    // initialize everything in obj.state, set model_id, clear history & preds
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

    // set header on state
    obj.state.header.stamp = rostime;
    obj.state.header.frame_id = "unset";

    // lifetime ID & existence
    obj.id = std::hash<std::string>{}(id);
    obj.existence_probability = 1.0;

    // get raw values from sumo and set them
    auto pos = libsumo::Vehicle::getPosition(id);
    auto speed = libsumo::Vehicle::getSpeed(id);
    double angle_rad = -(libsumo::Vehicle::getAngle(id) - 90.0) * M_PI / 180.0;

    auto geo_pos = libsumo::Simulation::convertGeo(pos.x, pos.y);

    auto length = libsumo::Vehicle::getLength(id);
    auto width = libsumo::Vehicle::getWidth(id);
    auto height = libsumo::Vehicle::getHeight(id);

    perception_msgs::object_access::setLength(obj, length);
    perception_msgs::object_access::setWidth(obj, width);
    perception_msgs::object_access::setHeight(obj, height);

    double raw_utm_x, raw_utm_y;
    int current_zone;
    bool current_northp;
    double conv_angle;
    double k;
    GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, current_zone, current_northp, raw_utm_x, raw_utm_y, conv_angle, k);

    if (use_target_frame_) {
      if (current_zone != target_frame_utm_zone_ || current_northp != target_frame_utm_northp_) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Vehicle " << id << " is in UTM zone " << current_zone << (current_northp ? "N" : "S") << ", which does not match target frame zone " << target_frame_utm_zone_ << (target_frame_utm_northp_ ? "N" : "S"));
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
    }
    else {
      // set frame_id only if unset, otherwise check for zone/hemisphere change
      if (list.header.frame_id == "unset") {
        std::ostringstream frame_id_stream;
        frame_id_stream << "utm_" << current_zone << (current_northp ? "N" : "S");
        list.header.frame_id = frame_id_stream.str();
        initial_zone_ = current_zone;
        initial_northp_ = current_northp;
      } else {
        if (current_zone != initial_zone_ || current_northp != initial_northp_) {
          RCLCPP_ERROR_STREAM(this->get_logger(), "UTM zone or hemisphere changed for vehicle " << id << ": was UTM_" << initial_zone_ << (initial_northp_ ? "N" : "S") << ", now UTM_" << current_zone << (current_northp ? "N" : "S"));
        }
      }
      perception_msgs::object_access::setX(obj, raw_utm_x);
      perception_msgs::object_access::setY(obj, raw_utm_y);
      perception_msgs::object_access::setYaw(obj, angle_rad);
    }

    perception_msgs::object_access::setVelLon(obj, speed);

    // classify vehicle type
    auto type = libsumo::Vehicle::getTypeID(id);
    // RCLCPP_INFO_STREAM(this->get_logger(), "Vehicle " << id << " is of type " << type);
    auto cls = sumo_its_interface::classifySumoVehicleType(type);
    // RCLCPP_INFO_STREAM(this->get_logger(), "Classified vehicle " << id << " as type " << static_cast<int>(cls.type));
    obj.state.classifications.push_back(cls);

    if (list.header.frame_id != "unset") list.objects.push_back(obj);
  }
  publishEgoState(rostime);
  obj_publisher_->publish(list);
}

}  // namespace sumo_its_interface

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_its_interface::SumoItsInterface>());
  rclcpp::shutdown();

  return 0;
}
