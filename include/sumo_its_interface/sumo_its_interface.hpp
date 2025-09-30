#pragma once

#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#define HAVE_LIBSUMOGUI
#include <libsumo/libsumo.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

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

  /**
   * @brief Initializes the ego vehicle within the SUMO simulation
   */
  void initEgoVehicle();

  /**
   * @brief Applies the latest ego control command to SUMO
   */
  void applyEgoControl();

  /**
   * @brief Publishes the ego vehicle odometry state
   */
  void publishEgoState(const builtin_interfaces::msg::Time & rostime);

  /**
   * @brief Handles incoming ego control commands
   */
  void handleEgoControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);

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
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ego_state_pub_;

  /**
   * @brief Timer
   */
  rclcpp::TimerBase::SharedPtr sim_timer_;

  /**
   * @brief Subscription for ego control commands
   */
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ego_control_sub_;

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

  // Ego vehicle configuration and state
  static constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

  bool enable_ego_vehicle_ = false;
  bool ego_spawned_ = false;
  std::string ego_vehicle_id_ = "ego";
  std::string ego_vehicle_type_ = "passenger";
  std::string ego_spawn_lane_id_ = "";
  double ego_spawn_position_ = 0.0;
  double ego_spawn_speed_ = 0.0;
  std::vector<std::string> ego_route_edges_;
  double ego_lane_change_threshold_deg_ = 10.0;
  double ego_lane_change_threshold_rad_ = ego_lane_change_threshold_deg_ * DEG_TO_RAD;
  double ego_lane_change_duration_ = 1.0;

  std::mutex ego_command_mutex_;
  double ego_target_speed_ = 0.0;
  double ego_target_accel_ = std::numeric_limits<double>::quiet_NaN();
  double ego_target_steering_ = 0.0;
  rclcpp::Time last_ego_command_time_;

};


}
