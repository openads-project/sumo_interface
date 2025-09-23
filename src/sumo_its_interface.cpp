#include <chrono>
#include <functional>

#include <sumo_its_interface/sumo_its_interface.hpp>
#include <GeographicLib/UTMUPS.hpp>


namespace sumo_its_interface {


SumoItsInterface::SumoItsInterface() : Node("sumo_its_interface") {

  this->declareAndLoadParameter("headless_mode", headless_mode_, "run SUMO in headless mode (without GUI)", false);
  this->declareAndLoadParameter("realtime_factor", rt_factor_, "factor to speed up or slow down simulation time", false);
  this->declareAndLoadParameter("sim_step", sim_step_, "step size for SUMO simulation", false);
  this->declareAndLoadParameter("sumo_config_file", sumo_config_file_, "path to SUMO configuration file", false);
  this->declareAndLoadParameter("objects_frequency", obj_freq_, "publish frequency for object list");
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
  libsumo::Simulation::step();
}


perception_msgs::msg::ObjectClassification classifySumoVehicleType(
  const std::string & sumo_type)
{
  using OC = perception_msgs::msg::ObjectClassification;
  perception_msgs::msg::ObjectClassification cls;
  cls.probability = 1.0;

  // the default SUMO types are defined in https://sumo.dlr.de/docs/Vehicle_Type_Parameter_Defaults.html
  if (sumo_type == "bus" || sumo_type == "coach") {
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
  } else if (sumo_type == "default"   || sumo_type == "emergency") {
    cls.type = OC::CAR_UNION; // assumption that default and emergency types are most likely cars
  } else {
    cls.type = OC::UNKNOWN;
  }

  return cls;
}


void SumoItsInterface::publishObjectList(builtin_interfaces::msg::Time rostime) {
  perception_msgs::msg::ObjectList list;
  list.header.stamp = rostime;
  list.header.frame_id = "unset";

  auto vehicles = libsumo::Vehicle::getIDList();
  // Static variables to store initial UTM zone and hemisphere
  static int initial_zone = -1;
  static bool initial_northp = true;

  for (const auto &id : vehicles) {
    perception_msgs::msg::Object obj;

    // initialize everything in obj.state, set model_id, clear history & preds
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);

    // set header on state
    obj.state.header.stamp = rostime;
    obj.state.header.frame_id = "map";

    // lifetime ID & existence
    obj.id = std::hash<std::string>{}(id);
    obj.existence_probability = 1.0;

    // get raw values from sumo and set them
    auto pos = libsumo::Vehicle::getPosition(id);
    auto speed = libsumo::Vehicle::getSpeed(id);
    auto type = libsumo::Vehicle::getVehicleClass(id);

    double angle_rad = -(libsumo::Vehicle::getAngle(id) - 90.0) * M_PI / 180.0;

    auto geo_pos = libsumo::Simulation::convertGeo(pos.x, pos.y);

    auto length = libsumo::Vehicle::getLength(id);
    auto width = libsumo::Vehicle::getWidth(id);
    auto height = libsumo::Vehicle::getHeight(id);

    perception_msgs::object_access::setLength(obj, length);
    perception_msgs::object_access::setWidth(obj, width);
    perception_msgs::object_access::setHeight(obj, height);

    double utm_x, utm_y;
    int zone;
    bool northp;
    double conv_angle;
    double k;
    GeographicLib::UTMUPS::Forward(geo_pos.y, geo_pos.x, zone, northp, utm_x, utm_y, conv_angle, k);

    // Set frame_id only if unset, otherwise check for zone/hemisphere change
    if (list.header.frame_id == "unset") {
      std::ostringstream frame_id_stream;
      frame_id_stream << "utm_" << zone << (northp ? "N" : "S");
      list.header.frame_id = frame_id_stream.str();
      initial_zone = zone;
      initial_northp = northp;
    } else {
      if (zone != initial_zone || northp != initial_northp) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "UTM zone or hemisphere changed for vehicle " << id << ": was UTM_" << initial_zone << (initial_northp ? "N" : "S") << ", now UTM_" << zone << (northp ? "N" : "S"));
      }
    }

    perception_msgs::object_access::setX(obj, utm_x);
    perception_msgs::object_access::setY(obj, utm_y);
    perception_msgs::object_access::setYaw(obj, angle_rad);
    perception_msgs::object_access::setVelLon(obj, speed);
    auto cls = sumo_its_interface::classifySumoVehicleType(type);
    obj.state.classifications.push_back(cls);

    if (list.header.frame_id != "unset") list.objects.push_back(obj);
  }
  obj_publisher_->publish(list);
}

}  // namespace sumo_its_interface

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_its_interface::SumoItsInterface>());
  rclcpp::shutdown();

  return 0;
}
