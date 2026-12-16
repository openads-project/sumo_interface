// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#define HAVE_LIBSUMOGUI
#include <libsumo/libsumo.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>

#include <rclcpp/rclcpp.hpp>

#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <sumo_interface/connected_vehicle_route.hpp>
#include <sumo_interface/connected_vehicle_route_request.hpp>
#include <sumo_interface/object_list_source.hpp>
#include <sumo_interface/utils.hpp>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <openads_etsi_its_conversion/conversion.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <GeographicLib/UTMUPS.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace sumo_interface {

template <typename C>
struct is_vector : std::false_type {};
template <typename T, typename A>
struct is_vector<std::vector<T, A>> : std::true_type {};
template <typename C>
inline constexpr bool is_vector_v = is_vector<C>::value;

constexpr double PUBLISH_FREQ_EPSILON = 1e-6;
constexpr int THROTTLE_INTERVAL_MS = 2000;
constexpr double EGO_STANDSTILL_THRESHOLD = 0.05;  // m/s threshold for standstill detection
constexpr uint8_t CPM_SENSOR_ID = 1;               // ID of the single sensor of a station in its CPMs

/**
 * @brief SumoInterface class
 */
class SumoInterface : public rclcpp::Node {
 public:
  /// Declares and loads the parameters and starts SUMO with the publishers, subscribers and the simulation timer
  SumoInterface();
  /// Closes the SUMO simulation
  ~SumoInterface() override;
  /// Not copyable, as it owns the SUMO simulation
  SumoInterface(const SumoInterface&) = delete;
  /// Not copyable, as it owns the SUMO simulation
  SumoInterface& operator=(const SumoInterface&) = delete;
  /// Not movable, as it owns the SUMO simulation
  SumoInterface(SumoInterface&&) = delete;
  /// Not movable, as it owns the SUMO simulation
  SumoInterface& operator=(SumoInterface&&) = delete;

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
  void declareAndLoadParameter(const std::string& name,
                               T& param,
                               const std::string& description,
                               const bool add_to_auto_reconfigurable_params = true,
                               const bool is_required = false,
                               const bool read_only = false,
                               const std::optional<double>& from_value = std::nullopt,
                               const std::optional<double>& to_value = std::nullopt,
                               const std::optional<double>& step_value = std::nullopt,
                               const std::string& additional_constraints = "");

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
   * @brief Starts the timer for simCallback: every sim_step / realtime_factor wall seconds when SUMO runs alone,
   * without pause while TraCI clients step SUMO (SUMO then holds each step until they request it)
   */
  void startSimTimer();

  /**
   * @brief Whether an external TraCI client is still connected
   */
  bool traciClientsConnected() const;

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
   * @return published ego data, if the ego vehicle is available
   */
  std::optional<perception_msgs::msg::EgoData> publishEgoData(const builtin_interfaces::msg::Time& rostime);

  /**
   * @brief Sets up the ETSI ITS publishers and the TF buffer used for the conversions
   */
  void setupEtsiItsMessages();

  /**
   * @brief Converts the ego vehicle's object list to a CPM and its ego data to a CAM and publishes them
   * @param obj_list ego-relative object list
   * @param ego_data ego data
   */
  void publishEgoEtsiItsMessages(const perception_msgs::msg::ObjectList& obj_list, const perception_msgs::msg::EgoData& ego_data);

  /**
   * @brief Throws if the transform from a frame to the UTM frame of the ETSI ITS conversions is missing
   *
   * Checked before each conversion, as the conversions would otherwise wait for the missing transform and stall the
   * simulation.
   */
  void requireEtsiTransform(const std::string& frame_id, const builtin_interfaces::msg::Time& stamp) const;

  /**
   * @brief Converts an object list to a CPM and publishes it; conversion errors are logged
   * @param description name of the CPM in log messages
   * @param perception_region perception region of the station (see PerceptionRegion::toCpmShape); if given, the CPM
   *                          contains a sensor information container with it
   */
  void publishCpm(const perception_msgs::msg::ObjectList& object_list,
                  uint8_t originating_container,
                  uint32_t station_id,
                  const std::string& reference_frame,
                  const rclcpp::Publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr& publisher,
                  const std::string& description,
                  const std::optional<etsi_its_cpm_ts_msgs::msg::Shape>& perception_region = std::nullopt);

  /**
   * @brief Converts ego data to a CAM and publishes it; conversion errors are logged
   * @param description name of the CAM in log messages
   */
  void publishCam(const perception_msgs::msg::EgoData& ego_data,
                  const rclcpp::Publisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr& publisher,
                  const std::string& description);

  /**
   * @brief SUMO vehicle state of one simulation step
   */
  struct VehicleSnapshot {
    std::string id;
    Pose2D pose;                          ///< pose in sumo_map
    perception_msgs::msg::Object object;  ///< object without pose and frame
  };

  /**
   * @brief Declares and loads the parameters of the object list sources
   */
  void loadObjectListSources();

  /**
   * @brief Declares and loads the parameters of one object list source
   * @throws std::exception if the configuration is invalid
   */
  ObjectListSource loadObjectListSource(const std::string& name);

  /**
   * @brief Declares and loads the pose parameters under the given prefix
   * @throws std::exception if the configuration is invalid
   */
  SourcePose loadSourcePose(const std::string& prefix);

  /**
   * @brief Resolves the source poses in SUMO, publishes the roadside unit frames, draws the roadside units in the
   *        SUMO GUI and creates the object list publishers
   */
  void setupObjectListSources();

  /**
   * @brief Creates the services ~/<source-name>/request_route, ~/<source-name>/cancel_route and
   *        ~/<source-name>/get_route_status of a connected vehicle
   */
  void createRouteRequestServices(ObjectListSource& source);

  /**
   * @brief Respawns connected vehicles that left the network, extends their routes before they reach the end, follows
   *        their route requests and attaches their perception regions to them in the SUMO GUI
   */
  void updateConnectedVehicles();

  /**
   * @brief Publishes the object lists, frames and ETSI ITS messages of all object list sources
   * @param vehicles state of all SUMO vehicles
   * @param rostime ROS time
   */
  void publishObjectListSources(const std::vector<VehicleSnapshot>& vehicles, const builtin_interfaces::msg::Time& rostime);

  /**
   * @brief Publishes the route of a connected vehicle in sumo_map, at most with the configured frequency
   */
  void publishConnectedVehicleRoute(ObjectListSource& source, const builtin_interfaces::msg::Time& rostime);

  /**
   * @brief Handles incoming automated ego control commands
   */
  void handleAutomatedControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);

  /**
   * @brief Handles incoming manual ego control commands
   */
  void handleManualControl(const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg);

  /**
   * @brief Handles manual control override state changes
   */
  void handleManualControlOverride(const std_msgs::msg::Bool::SharedPtr msg);

  struct EgoControlCommand {
    double speed = 0.0;
    std::optional<double> accel{std::nullopt};
    double steering = 0.0;
  };

  /**
   * @brief Stores the latest command for one control source
   */
  void updateControlCommand(EgoControlCommand& command,
                            const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg,
                            const char* source_name,
                            bool is_active);

  /**
   * @brief Publishes the object list
   * @param rostime ROS time
  */
  void publishObjectLists(builtin_interfaces::msg::Time rostime);

  /**
   * @brief Creates an object from the state of a SUMO vehicle, leaving its pose and frame unset
   */
  perception_msgs::msg::Object createObjectFromVehicle(const std::string& id, const builtin_interfaces::msg::Time& rostime) const;

  /**
   * @brief ID of a SUMO vehicle in perception_msgs: the ETSI ITS station ID of the ego vehicle and of connected
   *        vehicles, so that ego data, object lists, CAM and CPMs agree, else a hash of the SUMO vehicle ID
   */
  uint64_t vehicleIdOf(const std::string& id) const;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  /**
   * @brief Publishes the static transform from the UTM frame of the map origin to sumo_map
   */
  void publishMapTransform();

  /**
   * @brief Publishes the static transform for the GNSS antenna mount (ego_vehicle -> gnss)
   */
  void publishGnssTransform();

  /**
   * @brief Publishes the SUMO map name derived from the config file path
   */
  void publishMapInfo();

  /**
   * @brief Auto-reconfigurable parameters for dynamic reconfiguration
   */
  std::vector<std::tuple<std::string, std::function<void(const rclcpp::Parameter&)>>> auto_reconfigurable_params_;

  /**
   * @brief Callback handle for dynamic parameter reconfiguration
   */
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  /**
   * @brief Publisher
   */
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr obj_publisher_;
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr global_obj_publisher_;
  rclcpp::Publisher<perception_msgs::msg::ObjectList>::SharedPtr target_frame_fov_obj_publisher_;
  rclcpp::Publisher<perception_msgs::msg::EgoData>::SharedPtr ego_data_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_info_pub_;
  rclcpp::Publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr cpm_pub_;
  rclcpp::Publisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_pub_;

  /**
   * @brief Timer
   */
  rclcpp::TimerBase::SharedPtr sim_timer_;

  /**
   * @brief Subscriptions for ego control commands
   */
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr automated_control_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr manual_control_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr manual_control_override_sub_;

  // Frame configuration variables
  utils::TargetFrameConfig target_frame_config_;

  // Parameters
  bool headless_mode_ = false;
  bool sumo_start_on_launch_ = true;
  double sim_step_ = 0.1;
  double rt_factor_ = 1.0;
  double obj_freq_ = 1.0;
  std::string map_ = "campus";
  std::string map_directory_ = "";       // NOLINT(readability-redundant-string-init): README default
  double sumo_time_to_teleport_ = -1.0;  // -1 disables SUMO jam teleportation
  int sumo_max_num_vehicles_ = 100;      // maximum number of vehicles simultaneously loaded by SUMO
  double sumo_rerouting_period_ = 0.0;   // 0 = reroute at departure only; >0 = period in seconds
  double start_unix_time_stamp_ = -1.0;  // < 0.0 uses the wall-clock time at simulation start
  rclcpp::Duration clock_offset_{0, 0};  // added to the SUMO time to obtain the ROS time

  // Target frame configuration
  std::string target_frame_id_ = "";  // NOLINT(readability-redundant-string-init): README default
  double target_frame_origin_utm_x_ = 0.0;
  double target_frame_origin_utm_y_ = 0.0;
  double target_frame_origin_yaw_ = 0.0;
  int target_frame_utm_zone_ = 0;
  bool target_frame_utm_northp_ = true;
  double target_frame_fov_radius_ = -1.0;  // <= 0.0 disables target-frame FoV publishing

  // ETSI ITS message configuration and state
  bool enable_etsi_its_messages_ = true;  // ego vehicle, and default of the object list sources
  std::unique_ptr<tf2_ros::Buffer> etsi_tf_buffer_;
  utils::UtmCoordinates etsi_utm_origin_;  // origin of sumo_map, whose UTM zone is used for the conversions
  std::string etsi_utm_frame_;             // TF frame of that UTM zone

  // Object list sources
  std::vector<std::string> object_list_source_names_;  // names of the object list sources
  std::vector<ObjectListSource> object_list_sources_;
  // Defaults of the corresponding settings of each source (see ObjectListSource)
  bool visualize_object_list_sources_ = true;  // draw the sources and their perception regions in the SUMO GUI
  bool publish_perception_regions_ = false;    // publish the perception regions on ~/<source-name>/perception_region
  std::map<std::string, std::vector<std::string>>
      connected_vehicle_destinations_;                              // candidate destination edges per vehicle type
  std::mt19937 connected_vehicle_rng_{42};                          // fixed seed for reproducible routes
  std::vector<int64_t> connected_vehicle_color_{0, 120, 255, 255};  // RGBA, to tell them apart in the SUMO GUI
  std::vector<int64_t> roadside_unit_color_{255, 128, 0, 255};      // RGBA of the roadside units in the SUMO GUI

  // Routes of the connected vehicles
  bool enable_connected_vehicle_routes_ = true;      // default of each connected vehicle
  double connected_vehicle_route_frequency_ = 10.0;  // Hz
  RouteConfig route_config_;
  std::unique_ptr<ConnectedVehicleRouteBuilder> route_builder_;

  // Route requests of the connected vehicles
  bool enable_connected_vehicle_route_requests_ = true;  // default of each connected vehicle
  double route_request_max_waypoint_distance_ = 5.0;     // m between a requested waypoint and the lane it is matched to
  std::unique_ptr<ConnectedVehicleRouteRequests> route_requests_;

  // TraCI server configuration
  bool enable_traci_server_ = false;
  int traci_server_port_ = 8813;
  int traci_server_num_clients_ = 1;
  double traci_connection_timeout_ = 40.0;

  std::vector<int> traci_sockets_;        // SUMO's sockets for its TraCI clients, the node's own one included
  bool traci_clients_connected_ = false;  // external TraCI clients step SUMO

  // Ego vehicle configuration and state
  bool enable_ego_vehicle_ = false;
  bool ego_spawned_ = false;
  std::string ego_vehicle_id_ = "ego";
  uint32_t ego_etsi_station_id_ = 0;  // ETSI ITS station ID, also the vehicle ID in ego data and object lists
  std::string ego_vehicle_type_ = "car";
  std::string ego_spawn_pose_ = "";  // NOLINT(readability-redundant-string-init): README default
  double ego_spawn_speed_ = 0.0;
  double ego_wheelbase_ = 2.7;
  double ego_vehicle_length_ = -1.0;  // -1.0 means use vehicle type default
  double ego_vehicle_width_ = -1.0;   // -1.0 means use vehicle type default
  double ego_vehicle_height_ = -1.0;  // -1.0 means use vehicle type default
  double ego_radius_ = -1.0;          // -1.0 means no filtering
  std::vector<int64_t> ego_vehicle_color_{255, 0, 0, 255};

  // Ego control state
  std::mutex ego_command_mutex_;
  EgoControlCommand automated_control_command_{};
  EgoControlCommand manual_control_command_{};
  bool manual_control_override_ = false;
  double ego_current_speed_ = 0.0;
  double ego_current_accel_ = 0.0;
  double ego_current_yaw_rate_ = 0.0;
  double ego_current_steering_angle_ = 0.0;
  double ego_current_steering_rate_ = 0.0;
  double ego_pose_x_ = 0.0;
  double ego_pose_y_ = 0.0;
  double ego_pose_yaw_ = 0.0;
  bool ego_pose_initialized_ = false;
  bool ego_is_standstill_ = true;

  // Collision checking
  bool context_subscribed_ = false;
  const double COLLISION_CHECK_RADIUS = 50.0;
  double ego_collision_margin_ = 0.5;  // safety padding (m) used for collision checks
  /// Whether the ego vehicle at the pose x, y, yaw in sumo_map would overlap another vehicle, including the safety margin
  bool wouldCollide(double x, double y, double yaw) const;

  utils::MapOrigin sumo_map_origin_;
};

}  // namespace sumo_interface
