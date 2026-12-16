# `sumo_interface`

ROS 2 Interface for the SUMO Traffic Simulator

## Nodes

### `sumo_interface`

```mermaid
flowchart LR
    NODE("sumo_interface")
    S0:::hidden -->|~/ego_vehicle/controls_automated| NODE
    S1:::hidden -->|~/ego_vehicle/controls_manual| NODE
    S2:::hidden -->|~/ego_vehicle/manual_control_override| NODE
    NODE -->|/clock| P0:::hidden
    NODE -->|~/global_object_list| P1:::hidden
    NODE -->|~/target_frame_fov_object_list| P2:::hidden
    NODE -->|~/map_info| P3:::hidden
    NODE -->|~/ego_vehicle/object_list| P4:::hidden
    NODE -->|~/ego_vehicle/ego_data| P5:::hidden
    NODE -->|~/ego_vehicle/gnss| P6:::hidden
    NODE -->|~/ego_vehicle/cpm| P7:::hidden
    NODE -->|~/ego_vehicle/cam| P8:::hidden
    NODE -->|'~/' + source.name + '/cpm'| P9:::hidden
    NODE -->|'~/' + source.name + '/cam'| P10:::hidden
    NODE -->|'~/' + source.name + '/object_list'| P11:::hidden
    NODE -->|'~/' + source.name + '/perception_region'| P12:::hidden
    NODE -->|'~/' + source.name + '/ego_data'| P13:::hidden
    NODE -->|'~/' + source.name + '/route'| P14:::hidden
    classDef hidden display: none;
```

#### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/ego_vehicle/controls_automated` | `ackermann_msgs/msg/AckermannDriveStamped` | Automated ego control commands (applied unless manual override is active) |
| `~/ego_vehicle/controls_manual` | `ackermann_msgs/msg/AckermannDriveStamped` | Manual ego control commands from the manual control GUI |
| `~/ego_vehicle/manual_control_override` | `std_msgs/msg/Bool` | Switches ego control between automated and manual commands |

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation clock (SUMO time shifted by `start_unix_time_stamp`) |
| `~/global_object_list` | `perception_msgs/msg/ObjectList` | All SUMO vehicles as objects in the global map frame |
| `~/target_frame_fov_object_list` | `perception_msgs/msg/ObjectList` | Objects within a configurable field-of-view radius around a target frame |
| `~/map_info` | `std_msgs/msg/String` | Name of the loaded SUMO map (latched) |
| `~/ego_vehicle/object_list` | `perception_msgs/msg/ObjectList` | SUMO vehicles as objects, ego-relative and radius-filtered (only published if `enable_ego_vehicle` is true, once the ego vehicle is spawned) |
| `~/ego_vehicle/ego_data` | `perception_msgs/msg/EgoData` | Ego vehicle odometry state (only published if `enable_ego_vehicle` is true) |
| `~/ego_vehicle/gnss` | `sensor_msgs/msg/NavSatFix` | Ego vehicle GNSS fix (only published if `enable_ego_vehicle` is true) |
| `~/ego_vehicle/cpm` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | `~/ego_vehicle/object_list` as CPM sent by the ego vehicle, with a circle of `ego_radius` as perception region if `ego_radius` is positive (only published if `enable_etsi_its_messages` and `enable_ego_vehicle` are true) |
| `~/ego_vehicle/cam` | `etsi_its_cam_msgs/msg/CAM` | `~/ego_vehicle/ego_data` as CAM (only published if `enable_etsi_its_messages` and `enable_ego_vehicle` are true) |
| `"~/" + source.name + "/cpm"` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | `~/<source-name>/object_list` as CPM, with the perception region of the source (only published if `enable_etsi_its_messages` is true for the source) |
| `"~/" + source.name + "/cam"` | `etsi_its_cam_msgs/msg/CAM` | `~/<source-name>/ego_data` of a connected vehicle source as CAM (only published if `enable_etsi_its_messages` is true for the source) |
| `"~/" + source.name + "/object_list"` | `perception_msgs/msg/ObjectList` | SUMO vehicles within the perception region of an [object list source](../docs/IMPLEMENTATION.md#object-list-sources), in frame `<source-name>` |
| `"~/" + source.name + "/perception_region"` | `geometry_msgs/msg/PolygonStamped` | Perception region of an object list source in frame `<source-name>`, with each object list; circles as polygon with 72 nodes (only published if `publish_perception_regions` is true for the source) |
| `"~/" + source.name + "/ego_data"` | `perception_msgs/msg/EgoData` | Ego data of a connected vehicle source in frame `<source-name>`, like `~/ego_vehicle/ego_data` of the ego vehicle |
| `"~/" + source.name + "/route"` | `route_planning_msgs/msg/Route` | Planned route of a connected vehicle source in frame `sumo_map` (only published if `connected_vehicle_routes.enabled` is true for the source), see [Connected Vehicle Routes](../docs/IMPLEMENTATION.md#connected-vehicle-routes) |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `headless_mode` | `bool` | `false` | Run SUMO in headless mode (without GUI) |
| `start_on_launch` | `bool` | `true` | Start SUMO immediately when GUI is used (adds `--start`) |
| `realtime_factor` | `float` | `1.0` | Factor to speed up or slow down simulation time; not applied while external TraCI clients are connected |
| `sim_step` | `float` | `0.1` | Step size for the SUMO simulation |
| `map` | `string` | `"campus"` | SUMO map name, loads `<map_directory>/<map>.sumocfg` |
| `map_directory` | `string` | `""` | Directory of the SUMO configs `<map>.sumocfg`; if empty, the demo maps installed with the package in `share/sumo_interface/maps` |
| `objects_frequency` | `float` | `1.0` | Publish frequency for the object list |
| `sumo_time_to_teleport` | `float` | `-1.0` | SUMO time-to-teleport in seconds (-1 disables jam teleportation) |
| `sumo_max_num_vehicles` | `int` | `100` | Maximum number of vehicles in the network at the same time (SUMO `--max-num-vehicles`): while it is reached, SUMO delays inserting vehicles from the route files. The ego vehicle and the connected vehicles count towards it, but are inserted anyway, so the background traffic is limited to `sumo_max_num_vehicles` minus their number |
| `sumo_rerouting_period` | `float` | `0.0` | SUMO `device.rerouting.period` in seconds (0 = reroute at departure only) |
| `start_unix_time_stamp` | `float` | `-1.0` | Offset in seconds added to the SUMO time to obtain the ROS time, e.g. the Unix time required by ETSI ITS messages (< 0 uses the wall-clock time at simulation start, 0 starts the ROS time at 0) |
| `enable_traci_server` | `bool` | `false` | Enable the TraCI server for external clients that connect to SUMO, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), see also [TraCI Clients](../docs/IMPLEMENTATION.md#traci-clients) |
| `traci_server_port` | `int` | `8813` | Listening port for external TraCI clients |
| `traci_server_num_clients` | `int` | `1` | Number of external TraCI clients. SUMO waits for all of them at its start |
| `enable_ego_vehicle` | `bool` | `false` | Enable a controllable ego vehicle |
| `ego_vehicle_id` | `string` | `"ego"` | Unique SUMO ID used for the ego vehicle |
| `ego_vehicle_type` | `string` | `"car"` | SUMO vehicle type for the ego vehicle |
| `ego_spawn_speed` | `float` | `0.0` | Initial ego vehicle speed in m/s |
| `ego_spawn_pose` | `string` | `""` | Ego vehicle spawn pose |
| `ego_vehicle_length` | `float` | `-1.0` | Configured ego vehicle length in meters (-1.0 for SUMO default) |
| `ego_vehicle_width` | `float` | `-1.0` | Configured ego vehicle width in meters (-1.0 for SUMO default) |
| `ego_vehicle_height` | `float` | `-1.0` | Configured ego vehicle height in meters (-1.0 for SUMO default) |
| `ego_radius` | `float` | `-1.0` | Radius in meters for including objects relative to ego (-1 for unlimited) |
| `target_frame_id` | `string` | `""` | Target frame ID |
| `target_frame_origin_utm_x` | `float` | `0.0` | Target frame origin UTM x coordinate |
| `target_frame_origin_utm_y` | `float` | `0.0` | Target frame origin UTM y coordinate |
| `target_frame_origin_yaw` | `float` | `0.0` | Target frame origin yaw in degrees |
| `target_frame_utm_zone` | `int` | `0` | Target frame UTM zone |
| `target_frame_utm_northp` | `bool` | `true` | Target frame UTM north/south hemisphere |
| `target_frame_fov_radius` | `float` | `-1.0` | Radius in meters for target-frame FoV object list publishing (<= 0 disables) |
| `enable_etsi_its_messages` | `bool` | `true` | Publish object lists as ETSI ITS CPMs and ego data as ETSI ITS CAM (requires Unix time, see `start_unix_time_stamp`); for the object list sources the default, see [per-source outputs](../docs/IMPLEMENTATION.md#object-list-sources) |
| `visualize_object_list_sources` | `bool` | `true` | Draw the roadside units and the perception regions of the [object list sources](../docs/IMPLEMENTATION.md#object-list-sources) in the SUMO GUI; default of each source |
| `publish_perception_regions` | `bool` | `false` | Publish the perception region of the [object list sources](../docs/IMPLEMENTATION.md#object-list-sources) on `~/<source-name>/perception_region`; default of each source |
| `connected_vehicle_routes.enabled` | `bool` | `true` | Publish the [routes of the connected vehicles](../docs/IMPLEMENTATION.md#connected-vehicle-routes); default of each connected vehicle |
| `connected_vehicle_routes.frequency` | `float` | `10.0` | Maximum frequency of the routes in Hz (at most `objects_frequency`); a route of 320 m is about 70 KiB |
| `connected_vehicle_routes.sampling_distance` | `float` | `1.0` | Distance between route elements in m |
| `connected_vehicle_routes.length_ahead` | `float` | `300.0` | Length of the routes ahead of the vehicles in m |
| `connected_vehicle_routes.length_behind` | `float` | `20.0` | Length of the routes behind the vehicles in m |
| `connected_vehicle_route_requests.enabled` | `bool` | `true` | Offer the [route request services](../docs/IMPLEMENTATION.md#connected-vehicle-route-requests) of the connected vehicles; default of each connected vehicle |
| `connected_vehicle_route_requests.max_waypoint_distance` | `float` | `5.0` | Maximum distance between a requested waypoint and the lane it is matched to in m |
| `object_list_sources` | `string[]` | `[]` | Names of the [object list sources](../docs/IMPLEMENTATION.md#object-list-sources); each is configured under `object_list_source_params.<source-name>` |

### `manual_control`

SDL-based GUI for manually driving the ego vehicle (keyboard input).

```mermaid
flowchart LR
    NODE("manual_control")
    NODE -->|~/controls_manual| P0:::hidden
    NODE -->|~/manual_control_override| P1:::hidden
    classDef hidden display: none;
```

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/controls_manual` | `ackermann_msgs/msg/AckermannDriveStamped` | Manual ego control commands |
| `~/manual_control_override` | `std_msgs/msg/Bool` | Manual control override state, toggled from the GUI |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `max_speed` | `float` | `20.0` | Maximum ego speed in m/s |
| `max_steering` | `float` | `0.6` | Maximum steering angle in rad |
| `accel_rate` | `float` | `3.0` | Acceleration rate in m/s^2 |
| `brake_rate` | `float` | `6.0` | Braking rate in m/s^2 |
| `speed_decay` | `float` | `2.5` | Speed decay rate in m/s^2 when coasting |
| `steering_rate` | `float` | `1.5` | Steering rate in rad/s |
| `steering_decay` | `float` | `2.5` | Steering decay rate in rad/s toward center |
| `publish_rate_hz` | `float` | `60.0` | Control command publish rate in Hz |

## Launch Files

### [`sumo_interface_launch.py`](launch/sumo_interface_launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `clock_topic` | `"/clock"` | topic name for published simulation clock |
| `global_object_list_topic` | `"~/global_object_list"` | topic name for published global object list |
| `target_frame_fov_object_list_topic` | `"~/target_frame_fov_object_list"` | topic name for published target-frame FoV object list |
| `map_info_topic` | `"~/map_info"` | topic name for map information |
| `object_list_topic` | `"~/ego_vehicle/object_list"` | topic name for published object list |
| `ego_data_topic` | `"~/ego_vehicle/ego_data"` | topic name for published ego data |
| `gnss_topic` | `"~/ego_vehicle/gnss"` | topic name for published GNSS fix |
| `cpm_topic` | `"~/ego_vehicle/cpm"` | topic name for published CPM of the object list |
| `cam_topic` | `"~/ego_vehicle/cam"` | topic name for published CAM of the ego data |
| `controls_automated_topic` | `"~/ego_vehicle/controls_automated"` | topic name for automated ego control commands |
| `controls_manual_topic` | `"~/ego_vehicle/controls_manual"` | topic name for manual ego control commands |
| `manual_control_override_topic` | `"~/ego_vehicle/manual_control_override"` | topic name for manual control override |
| `name` | `"sumo_interface"` | node name |
| `namespace` | `""` | node namespace |
| `params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params.yml")` | path to parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"true"` | use simulation clock |
| `map` | `"campus"` | SUMO map name |
| `map_directory` | `os.path.join(get_package_share_directory("sumo_interface"), "maps")` | directory of the SUMO configs <map>.sumocfg |
| `ego_spawn_pose` | `"50.787510,6.045938,90.0,wgs84"` | ego spawn pose |
| `enable_traci_server` | `"false"` | `true` enables the TraCI server for external clients, see [TraCI Clients](../docs/IMPLEMENTATION.md#traci-clients) |
| `manual_control_enabled` | `"false"` | enable SUMO manual control GUI |
| `manual_control_name` | `"manual_control"` | manual control node name |
| `manual_control_params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml")` | path to manual control parameter file |

### [`sumo_manual_control_launch.py`](launch/sumo_manual_control_launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `controls_manual_topic` | `"~/controls_manual"` | topic name for manual ego control commands |
| `manual_control_override_topic` | `"~/manual_control_override"` | topic name for manual control override |
| `name` | `"manual_control"` | manual control node name |
| `namespace` | `""` | node namespace |
| `params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml")` | path to manual control parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"true"` | use simulation clock |
