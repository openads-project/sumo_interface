#pragma once

#include <memory>
#include <string>
#include <vector>

#define HAVE_LIBSUMOGUI
#include <libsumo/libsumo.h>

#include <rclcpp/rclcpp.hpp>

#include <rosgraph_msgs/msg/clock.hpp>
#include <perception_msgs_utils/object_access.hpp>


namespace sumo_its_interface {

template <typename C> struct is_vector : std::false_type {};    
template <typename T,typename A> struct is_vector< std::vector<T,A> > : std::true_type {};    
template <typename C> inline constexpr bool is_vector_v = is_vector<C>::value;

constexpr double PUBLISH_FREQ_EPSILON = 1e-6;

/**
 * @brief SumoItsInterface class
 */
class SumoItsInterface : public rclcpp::Node {

 public:

  SumoItsInterface();
   ~SumoItsInterface();

 private:

  /**
   * @brief Declares and loads a ROS parameter
   *
   * @param name name
   * @param param parameter variable to load into
   * @param description description
   * @param add_to_auto_reconfigurable_params enable reconfiguration of parameter
   * @param is_required whether failure to load parameter will stop node
   * @param read_only set parameter to read-only
   * @param from_value parameter range minimum
   * @param to_value parameter range maximum
   * @param step_value parameter range step
   * @param additional_constraints additional constraints description
   */
  template <typename T>
  void declareAndLoadParameter(const std::string &name,
                               T &param,
                               const std::string &description,
                               const bool add_to_auto_reconfigurable_params = true,
                               const bool is_required = false,
                               const bool read_only = false,
                               const std::optional<double> &from_value = std::nullopt,
                               const std::optional<double> &to_value = std::nullopt,
                               const std::optional<double> &step_value = std::nullopt,
                               const std::string &additional_constraints = "");

  /**
   * @brief Handles reconfiguration when a parameter value is changed
   *
   * @param parameters parameters
   * @return parameter change result
   */
  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

  /**
   * @brief Sets up subscribers, publishers, etc. to configure the node
   */
  void setup();

  /**
   * @brief Processes simulation steps
   */
  void simCallback();

 private:
  /**
   * @brief Publishes the object list
   * @param rostime ROS time
   */
  void publishObjectList(builtin_interfaces::msg::Time rostime);

  /**
   * @brief Auto-reconfigurable parameters for dynamic reconfiguration
   */
  std::vector<std::tuple<std::string, std::function<void(const rclcpp::Parameter &)>>> auto_reconfigurable_params_;

  /**
   * @brief Callback handle for dynamic parameter reconfiguration
   */
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  /**
   * @brief Publisher
   */
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr obj_publisher_;

  /**
   * @brief Timer
   */
  rclcpp::TimerBase::SharedPtr sim_timer_;

  /**
   * @brief SUMO -> perception_msgs/msg/ObjectClassification
   */
  perception_msgs::msg::ObjectClassification classifySumoVehicleType(const std::string & sumo_type);

  // Frame configuration variables
  bool use_target_frame_ = false;
  double yaw_offset_rad_ = 0.0;
  double cos_yaw_ = 1.0;
  double sin_yaw_ = 0.0;
  int initial_zone_ = -1;
  bool initial_northp_ = true;

  // parameters
  bool headless_mode_ = false;
  double sim_step_ = 0.1;
  double rt_factor_ = 1.0;
  double obj_freq_ = 1.0;
  std::string sumo_config_file_ = "/docker-ros/additional-files/example/sumo.sumocfg";
  std::string target_frame_id_ = "";
  double target_frame_origin_utm_x_ = 0.0;
  double target_frame_origin_utm_y_ = 0.0;
  double target_frame_origin_yaw_ = 0.0;
  int target_frame_utm_zone_ = 0;
  bool target_frame_utm_northp_ = true;

};


}
