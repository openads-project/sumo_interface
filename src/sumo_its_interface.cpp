#include <chrono>
#include <functional>

#include <sumo_its_interface/sumo_its_interface.hpp>


namespace sumo_its_interface {


SumoItsInterface::SumoItsInterface() : Node("sumo_its_interface") {

  this->declareAndLoadParameter("frequency", freq_, "publish frequency");
  this->declareAndLoadParameter("sumo_config_file", sumo_config_file_, "path to SUMO configuration file");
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

  // init sumo
  RCLCPP_INFO(this->get_logger(), "SUMO ITS interface node started");
  const std::vector<std::string> cmd = {"sumo", "-c", sumo_config_file_, "--no-step-log"};

  auto result = libsumo::Simulation::start(cmd);
  if (result.first != 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to start SUMO: %s", result.second.c_str());
  }

  // callback for dynamic parameter configuration
  parameters_callback_ = this->add_on_set_parameters_callback(std::bind(&SumoItsInterface::parametersCallback, this, std::placeholders::_1));

  // publisher for publishing outgoing messages
  publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>("~/object_list", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing to '%s'", publisher_->get_topic_name());

  // timer for repeatedly invoking a callback
  timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / freq_), std::bind(&SumoItsInterface::timerCallback, this));
}

void SumoItsInterface::timerCallback() {
  libsumo::Simulation::step();

  perception_msgs::msg::ObjectList list;
  list.header.stamp = this->now();
  list.header.frame_id = "map";

  auto vehicles = libsumo::Vehicle::getIDList();
  for (const auto &id : vehicles) {
    perception_msgs::msg::Object obj;
    perception_msgs::object_access::initializeState(obj, perception_msgs::msg::EGO::MODEL_ID);
    obj.id = std::hash<std::string>{}(id);
    obj.existence_probability = 1.0;

    auto pos = libsumo::Vehicle::getPosition(id);
    auto speed = libsumo::Vehicle::getSpeed(id);
    auto angle_deg = libsumo::Vehicle::getAngle(id);
    double angle_rad = angle_deg * M_PI / 180.0;

    perception_msgs::object_access::setX(obj, pos.x);
    perception_msgs::object_access::setY(obj, pos.y);
    perception_msgs::object_access::setYaw(obj, angle_rad);
    perception_msgs::object_access::setVelLon(obj, speed);

    list.objects.push_back(obj);
  }

  publisher_->publish(list);
}


}


int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sumo_its_interface::SumoItsInterface>());
  rclcpp::shutdown();

  return 0;
}
