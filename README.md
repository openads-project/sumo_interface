# `sumo_interface`

ROS 2 interface between the SUMO traffic simulator and ika perception messages

## Nodes

### `sumo_interface`

```mermaid
flowchart LR
    NODE("sumo_interface")
    S0:::hidden -->|~/ego_vehicle/controls_automated| NODE
    S1:::hidden -->|~/ego_vehicle/controls_manual| NODE
    S2:::hidden -->|~/ego_vehicle/manual_control_override| NODE
    NODE -->|~/ego_vehicle/object_list| P0:::hidden
    NODE -->|~/global_object_list| P1:::hidden
    NODE -->|~/target_frame_fov_object_list| P2:::hidden
    NODE -->|~/ego_vehicle/ego_data| P3:::hidden
    NODE -->|~/ego_vehicle/gnss| P4:::hidden
    NODE -->|~/map_info| P5:::hidden
    NODE -->|/clock| P6:::hidden
    NODE -->|~/ego_vehicle/cpm| P7:::hidden
    NODE -->|~/ego_vehicle/cam| P9:::hidden
    NODE -->|~/#lt;source#gt;/object_list| P10:::hidden
    NODE -->|~/#lt;source#gt;/cpm| P11:::hidden
    NODE -->|~/#lt;source#gt;/cam| P12:::hidden
    NODE -->|~/#lt;source#gt;/ego_data| P14:::hidden
    NODE -->|~/#lt;source#gt;/perception_region| P15:::hidden
    NODE -->|~/#lt;source#gt;/route| P13:::hidden
    SV0:::hidden o-.-o|~/#lt;source#gt;/request_route| NODE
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
| `~/ego_vehicle/object_list` | `perception_msgs/msg/ObjectList` | SUMO vehicles as objects, ego-relative and radius-filtered (only published if `enable_ego_vehicle` is true, once the ego vehicle is spawned) |
| `~/global_object_list` | `perception_msgs/msg/ObjectList` | All SUMO vehicles as objects in the global map frame |
| `~/target_frame_fov_object_list` | `perception_msgs/msg/ObjectList` | Objects within a configurable field-of-view radius around a target frame |
| `~/ego_vehicle/ego_data` | `perception_msgs/msg/EgoData` | Ego vehicle odometry state (only published if `enable_ego_vehicle` is true) |
| `~/ego_vehicle/gnss` | `sensor_msgs/msg/NavSatFix` | Ego vehicle GNSS fix (only published if `enable_ego_vehicle` is true) |
| `~/map_info` | `std_msgs/msg/String` | Name of the loaded SUMO map (latched) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation clock (SUMO time shifted by `start_unix_time_stamp`) |
| `~/ego_vehicle/cpm` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | `~/ego_vehicle/object_list` as CPM sent by the ego vehicle, with a circle of `ego_radius` as perception region if `ego_radius` is positive (only published if `enable_etsi_its_messages` and `enable_ego_vehicle` are true) |
| `~/ego_vehicle/cam` | `etsi_its_cam_msgs/msg/CAM` | `~/ego_vehicle/ego_data` as CAM (only published if `enable_etsi_its_messages` and `enable_ego_vehicle` are true) |
| `~/<source>/object_list` | `perception_msgs/msg/ObjectList` | SUMO vehicles within the perception region of an [object list source](#object-list-sources), in frame `<source>` |
| `~/<source>/cpm` | `etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage` | `~/<source>/object_list` as CPM, with the perception region of the source (only published if `enable_etsi_its_messages` is true for the source) |
| `~/<source>/perception_region` | `geometry_msgs/msg/PolygonStamped` | Perception region of an object list source in frame `<source>`, with each object list; circles as polygon with 72 nodes (only published if `publish_perception_regions` is true for the source) |
| `~/<source>/ego_data` | `perception_msgs/msg/EgoData` | Ego data of a connected vehicle source in frame `<source>`, like `~/ego_vehicle/ego_data` of the ego vehicle |
| `~/<source>/cam` | `etsi_its_cam_msgs/msg/CAM` | `~/<source>/ego_data` of a connected vehicle source as CAM (only published if `enable_etsi_its_messages` is true for the source) |
| `~/<source>/route` | `route_planning_msgs/msg/Route` | Planned route of a connected vehicle source in frame `sumo_map` (only published if `connected_vehicle_routes.enabled` is true for the source), see [Connected Vehicle Routes](#connected-vehicle-routes) |

#### Services

Offered per connected vehicle source if `connected_vehicle_route_requests.enabled` is true for it, see [Connected Vehicle Route Requests](#connected-vehicle-route-requests).

| Service | Type | Description |
| --- | --- | --- |
| `~/<source>/request_route` | `plan_route_action_client/srv/RequestRoute` | Sets the route of the connected vehicle: `MODE_ROUTE` (0), `MODE_LOOP` (1), `MODE_RANDOM` (2) or `MODE_RANDOM_CONTINUOUS` (3); replaces the current request |
| `~/<source>/cancel_route` | `std_srvs/srv/Trigger` | Cancels the current request; the vehicle drives to random destinations again |
| `~/<source>/get_route_status` | `std_srvs/srv/Trigger` | Status of the current request as `key=value; ...` in `message` |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `headless_mode` | `bool` | `false` | Run SUMO in headless mode (without GUI) |
| `start_on_launch` | `bool` | `true` | Start SUMO immediately when GUI is used (adds `--start`) |
| `realtime_factor` | `double` | `1.0` | Factor to speed up or slow down simulation time; not applied while external TraCI clients are connected |
| `sim_step` | `double` | `0.1` | Step size for the SUMO simulation |
| `start_unix_time_stamp` | `double` | `-1.0` | Offset in seconds added to the SUMO time to obtain the ROS time, e.g. the Unix time required by ETSI ITS messages (< 0 uses the wall-clock time at simulation start, 0 starts the ROS time at 0) |
| `map` | `string` | `"campus"` | SUMO map name |
| `objects_frequency` | `double` | `1.0` | Publish frequency for the object list |
| `sumo_time_to_teleport` | `double` | `-1.0` | SUMO time-to-teleport in seconds (-1 disables jam teleportation) |
| `sumo_max_num_vehicles` | `int` | `100` | Maximum number of vehicles in the network at the same time (SUMO `--max-num-vehicles`): while it is reached, SUMO delays inserting vehicles from the route files. The ego vehicle and the connected vehicles count towards it, but are inserted anyway, so the background traffic is limited to `sumo_max_num_vehicles` minus their number |
| `sumo_rerouting_period` | `double` | `0.0` | SUMO `device.rerouting.period` in seconds (0 = reroute at departure only) |
| `enable_traci_server` | `bool` | `false` | Enable the TraCI server for external clients that connect to SUMO, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), see also [TraCI Clients](#traci-clients) |
| `traci_server_port` | `int` | `8813` | Listening port for external TraCI clients |
| `traci_server_num_clients` | `int` | `1` | Number of external TraCI clients. SUMO waits for all of them at its start |
| `enable_ego_vehicle` | `bool` | `false` | Enable a controllable ego vehicle |
| `ego_vehicle_id` | `string` | `"ego"` | Unique SUMO ID used for the ego vehicle |
| `ego_etsi_station_id` | `int` | hash of `ego_vehicle_id` | ETSI ITS station ID of the ego vehicle (0 to 4294967295), see [Vehicle and Station IDs](#vehicle-and-station-ids) |
| `ego_vehicle_type` | `string` | `"car"` | SUMO vehicle type for the ego vehicle |
| `ego_spawn_speed` | `double` | `0.0` | Initial ego vehicle speed in m/s |
| `ego_spawn_pose` | `string` | `""` | Ego vehicle spawn pose |
| `ego_vehicle_length` | `double` | `-1.0` | Configured ego vehicle length in meters (-1.0 for SUMO default) |
| `ego_vehicle_width` | `double` | `-1.0` | Configured ego vehicle width in meters (-1.0 for SUMO default) |
| `ego_vehicle_height` | `double` | `-1.0` | Configured ego vehicle height in meters (-1.0 for SUMO default) |
| `ego_radius` | `double` | `-1.0` | Radius in meters for including objects relative to ego (-1 for unlimited) |
| `target_frame_id` | `string` | `""` | Target frame ID |
| `target_frame_origin_utm_x` | `double` | `0.0` | Target frame origin UTM x coordinate |
| `target_frame_origin_utm_y` | `double` | `0.0` | Target frame origin UTM y coordinate |
| `target_frame_origin_yaw` | `double` | `0.0` | Target frame origin yaw in degrees |
| `target_frame_utm_zone` | `int` | `0` | Target frame UTM zone |
| `target_frame_utm_northp` | `bool` | `true` | Target frame UTM north/south hemisphere |
| `target_frame_fov_radius` | `double` | `-1.0` | Radius in meters for target-frame FoV object list publishing (<= 0 disables) |
| `enable_etsi_its_messages` | `bool` | `true` | Publish object lists as ETSI ITS CPMs and ego data as ETSI ITS CAM (requires Unix time, see `start_unix_time_stamp`); for the object list sources the default, see [per-source outputs](#object-list-sources) |
| `visualize_object_list_sources` | `bool` | `true` | Draw the roadside units and the perception regions of the [object list sources](#object-list-sources) in the SUMO GUI; default of each source |
| `publish_perception_regions` | `bool` | `false` | Publish the perception region of the [object list sources](#object-list-sources) on `~/<source>/perception_region`; default of each source |
| `object_list_sources` | `string[]` | unset | Names of the [object list sources](#object-list-sources); each is configured under `object_list_source_params.<name>` |
| `object_list_source_params.<name>.type` | `string` | | `rsu` (roadside unit) or `vehicle` (connected vehicle) |
| `object_list_source_params.<name>.pose.latitude` / `.longitude` | `double` | | WGS84 position of the roadside unit or spawn position of the connected vehicle in degrees |
| `object_list_source_params.<name>.pose.x` / `.y` | `double` | | Alternatively, the position in the SUMO map frame in m |
| `object_list_source_params.<name>.pose.yaw` | `double` | `0.0` | Direction of the x axis of the source frame in degrees, counter-clockwise from east (x axis of the SUMO map) |
| `object_list_source_params.<name>.vehicle_type` | `string` | `"DEFAULT_VEHTYPE"` | SUMO vehicle type of a connected vehicle |
| `object_list_source_params.<name>.etsi_station_id` | `int` | hash of `<name>` | ETSI ITS station ID of the source (0 to 4294967295), see [Vehicle and Station IDs](#vehicle-and-station-ids) |
| `object_list_source_params.<name>.perception_region_shape.circular.radius` | `double` | | Radius of a circular perception region in m |
| `object_list_source_params.<name>.perception_region_shape.polygonal.polygon.x` / `.y` | `double[]` | | Nodes of a polygonal perception region in the source frame in m (at least 3) |
| `object_list_source_params.<name>.enable_etsi_its_messages` / `.publish_perception_regions` / `.visualize_object_list_sources` / `.connected_vehicle_routes.enabled` / `.connected_vehicle_route_requests.enabled` | `bool` | value of the parameter of the same name | Outputs of this source, overriding the parameter of the same name; `connected_vehicle_routes.enabled` and `connected_vehicle_route_requests.enabled` only for connected vehicles |
| `connected_vehicle_routes.enabled` | `bool` | `true` | Publish the [routes of the connected vehicles](#connected-vehicle-routes); default of each connected vehicle |
| `connected_vehicle_routes.frequency` | `double` | `10.0` | Maximum frequency of the routes in Hz (at most `objects_frequency`); a route of 320 m is about 70 KiB |
| `connected_vehicle_routes.sampling_distance` | `double` | `1.0` | Distance between route elements in m |
| `connected_vehicle_routes.length_ahead` | `double` | `300.0` | Length of the routes ahead of the vehicles in m |
| `connected_vehicle_routes.length_behind` | `double` | `20.0` | Length of the routes behind the vehicles in m |
| `connected_vehicle_route_requests.enabled` | `bool` | `true` | Offer the [route request services](#connected-vehicle-route-requests) of the connected vehicles; default of each connected vehicle |
| `connected_vehicle_route_requests.max_waypoint_distance` | `double` | `5.0` | Maximum distance between a requested waypoint and the lane it is matched to in m |

#### Object List Sources

In addition to the ego vehicle, roadside units and connected vehicles can publish the SUMO vehicles they perceive. Each source behaves like an ideal sensor: it publishes all vehicles whose position lies within its perception region (a subset of `~/global_object_list`), excluding itself.

- **Pose**: the position is given either by `pose.latitude` and `pose.longitude` (WGS84) or by `pose.x` and `pose.y` (SUMO map frame). `pose.yaw` is the direction of the x axis of the source frame in degrees, counter-clockwise from east: 0 is east, 90 is north. As the SUMO map frame is aligned with UTM, east and north refer to the UTM grid. Integer values such as `yaw: 90` are accepted.
- **Roadside units** (`type: rsu`) are placed at `pose`. A static transform `sumo_map` → `<name>` is published on `/tf_static`.
- **Connected vehicles** (`type: vehicle`) are spawned at `pose` and driven by SUMO on random routes, unless a [route request](#connected-vehicle-route-requests) sets their route. Their destinations are the edges of the largest part of the network in which all edges reach each other, so they never drive into roads leaving the map or areas connected only one-way. Their SUMO route is extended to further random destinations while less than `connected_vehicle_routes.length_ahead` + 200 m of it are ahead, so they keep driving and keep their plan. If one leaves the network anyway, e.g. because `pose` lies outside that part, it is respawned at `pose`. The dynamic transform `sumo_map` → `<name>` is published on `/tf` with each object list; its origin is SUMO's vehicle position, the center of the front bumper. Connected vehicles are blue in the SUMO GUI. They count towards `sumo_max_num_vehicles`, but are inserted even if it is reached, which leaves fewer places for the background traffic.
- **Perception region**: configure exactly one shape in the source frame (x forward, y left). Either use `perception_region_shape.circular.radius`, or `perception_region_shape.polygonal.polygon.x/y`, like in the CPM generation of the real RITA roadside units. Polygons may be non-convex.
- **Outputs per source**: `enable_etsi_its_messages`, `publish_perception_regions`, `visualize_object_list_sources` and, for connected vehicles, `connected_vehicle_routes.enabled` and `connected_vehicle_route_requests.enabled` apply to all sources, unless set under `object_list_source_params.<name>` for a single source, e.g. to publish CPMs only for some roadside units. The node warns about unknown parameters of a source, e.g. misspelled ones, which have no effect.
- **ROS**: if `publish_perception_regions` is true for a source, it publishes its perception region as `geometry_msgs/PolygonStamped` on `~/<name>/perception_region`, in frame `<name>` and with the stamp of its object list, e.g. for display in RViz. A circular region is approximated by a regular polygon with 72 nodes.
- **SUMO GUI**: if `visualize_object_list_sources` is true for a source, a roadside unit is shown as an orange marker with an arrow along the x axis of its frame. The perception region of the source is drawn as a translucent area below the roads, with an outline above the roads where it crosses them. Connected vehicles carry their perception region in blue. The shapes have the type `object_list_source`; the region of a source is the polygon `<name>_perception_region`.
- **Output**: `~/<name>/object_list` in frame `<name>`, with the station ID of the source as `sensor_id` of each object. If `enable_etsi_its_messages` is true for the source, the node also publishes `~/<name>/cpm`, from an originating RSU or vehicle container. Each CPM contains a sensor information container with one sensor (ID 1, type `undefined`, `shadowingApplies` false, as the simulated sensor is ideal) whose perception region shape is the source's perception region: a circle centred on the CPM reference position, or the polygon rotated from the source frame into the axes of the UTM grid, in which the CPM also gives the perceived objects. Polygons with more than 16 nodes cannot be carried by a CPM and are left out. Connected vehicles additionally publish their ego data on `~/<name>/ego_data` (in frame `<name>`, also if `enable_etsi_its_messages` is false), as CAM on `~/<name>/cam` and, if `connected_vehicle_routes.enabled` is true, their planned route on `~/<name>/route` (see [Connected Vehicle Routes](#connected-vehicle-routes)). CAM and CPMs of a source share its station ID (see [Vehicle and Station IDs](#vehicle-and-station-ids)).
- **Names** must start with a letter and contain only letters, digits and underscores. They must not collide with other frames (`sumo_map`, `ego_vehicle`, `gnss`, `utm_*`, the target frame) or with SUMO vehicle IDs. The source list cannot be set to an empty list in a parameter file; omit it instead.

```yaml
object_list_sources: ["srisu1", "connected1"]
object_list_source_params:
  srisu1:
    type: rsu
    pose:
      latitude: 50.779692
      longitude: 6.050775
      yaw: 0.0
    enable_etsi_its_messages: false  # overrides the parameter of the same name for this source only
    perception_region_shape:
      circular:
        radius: 50.0
  connected1:
    type: vehicle
    pose: {x: 978.8, y: 458.0, yaw: -8.0}  # in the SUMO map frame of the campus map
    vehicle_type: "vehicle.audi.tt"
    etsi_station_id: 2001
    perception_region_shape:
      polygonal:
        polygon:
          x: [0.0, 60.0, 60.0, 0.0]
          y: [-10.0, -40.0, 40.0, 10.0]
```

#### Vehicle and Station IDs

The ego vehicle and each object list source have an ETSI ITS station ID: `ego_etsi_station_id` and `object_list_source_params.<name>.etsi_station_id`. If not set, it is the lower 32 bit of a hash of the SUMO vehicle ID (`ego_vehicle_id`) or of the source name, which is the same in every run. Station IDs must be unique; a source whose station ID is already used is ignored.

The station ID identifies a station in all of its messages, so that ROS and ETSI ITS messages agree, like after the conversions of `openads_etsi_its_conversion`:

| Message | Field | Value |
| --- | --- | --- |
| CAM and CPM of the station | `header.station_id` | station ID |
| `ego_data` of the ego vehicle and of connected vehicles | `vehicle_id` | station ID |
| `object_list` of the ego vehicle and of the sources | `state.sensor_id` of each object | station ID of the perceiving station |
| All object lists, including `~/global_object_list` | `id` of the object of the ego vehicle or of a connected vehicle | its station ID |
| All object lists | `id` of the object of any other SUMO vehicle | 63 bit hash of its SUMO vehicle ID |

#### Connected Vehicle Routes

Each connected vehicle publishes the route it is going to drive as `route_planning_msgs/msg/Route` ([planning_interfaces](https://github.com/ika-rwth-aachen/planning_interfaces)) on `~/<name>/route`, in frame `sumo_map`, e.g. as input for cooperative planning. The route is derived from the vehicle's SUMO route and the SUMO network:

- **Lanes**: on the edges of its SUMO route, the vehicle keeps its lane as long as that lane leads along the route, and otherwise changes to the closest suitable lane, as few times as possible. This is the suggested lane. Lane changes are spread over the edge on which they are needed, at most 30 m apart.
- **Route elements**: one every `connected_vehicle_routes.sampling_distance` along the suggested lane, from `length_behind` behind to `length_ahead` ahead of the vehicle (a local window, like the routes of `lanelet2_route_planning`). Their `s` is a multiple of the sampling distance of the distance driven by the vehicle, so that elements of consecutive routes coincide. Each element contains the lanes of the edge that the vehicle class may use, left to right, with reference pose on the lane center line, lane boundaries (crossing allowed according to SUMO's lane change permissions), speed limit and the following lane. Within junctions, it contains only the lane the vehicle takes through the junction.
- **Regulatory elements**: at each junction, in the last element before the stop line, from the state of the link the vehicle takes: traffic lights (movement allowed on green, restricted otherwise, valid until the next switch of the traffic light in ROS time), right of way (major links), yield (minor links, equal priority, zipper) and stop. The positions of signals and signs are not known in SUMO and therefore left empty.
- **Turn signals**: left or right on the suggested lane within 30 m before and through junctions where the vehicle turns.
- **Indices**: `current_route_element_idx` is the element right before the vehicle. `starting_route_element_idx` and `destination_route_element_idx` are invalid (`INVALID_ROUTE_ELEMENT_IDX`) unless the vehicle's spawn point or the end of its SUMO route lie within the window. While the vehicle drives to random destinations this is rare, as the route is extended continuously; it happens when the vehicle approaches the destination of a [route request](#connected-vehicle-route-requests) in `MODE_ROUTE` or `MODE_RANDOM`. While a vehicle is parked at such a destination, it publishes no route.

The geometry is the one of the SUMO network, in which the vehicles drive, so routes and object lists match. Networks imported from OpenStreetMap may deviate from HD maps such as the Lanelet2 maps, and may contain geometry artifacts (e.g. junction lanes that briefly lead backwards), which the routes reproduce.

#### Connected Vehicle Route Requests

Each connected vehicle offers the service `~/<name>/request_route` (`plan_route_action_client/srv/RequestRoute` from [lanelet2_route_planning](https://github.com/openads-project/lanelet2_route_planning)), which sets the route that SUMO drives it on. The request takes the same arguments as the service of `plan_route_action_client`: a mode, WGS84 waypoints including the final destination and a wait time per waypoint (`-1` passes the waypoint, `>= 0` stops there for that many seconds). The route is planned in the SUMO network with SUMO's router; no Lanelet2 map or route planner is involved.

| Mode | Behavior |
| --- | --- |
| `MODE_ROUTE` (0) | Drives through the waypoints, stopping at those with a wait time, and parks at the last waypoint until the next request or `cancel_route` |
| `MODE_LOOP` (1) | Drives through the waypoints, stopping at those with a wait time, and then again from the first waypoint, indefinitely |
| `MODE_RANDOM` (2) | Drives to a random destination at the end of an edge of the network and parks there until the next request or `cancel_route` |
| `MODE_RANDOM_CONTINUOUS` (3) | Drives to random destinations, as without request |

- **Validation**: as in `plan_route_action_client`, waypoint requests need `waypoints` and `wait_times` of equal, nonzero length, valid WGS84 latitudes and longitudes (the altitude is ignored), wait times of `-1` or `>= 0` and a wait time `>= 0` at the last waypoint (also in `MODE_LOOP`); the random modes ignore both arrays. A request is accepted only if all waypoints can be matched to lanes and reached one after the other (in `MODE_LOOP` also the first from the last), otherwise `accepted` is false and `message` gives the reason. A rejected request leaves the current one unchanged.
- **Matching**: each waypoint is converted to SUMO coordinates and matched to a lane that the vehicle class may use. If it lies on a lane, that lane is used; otherwise, e.g. between the two directions of a road, every edge with a lane within `connected_vehicle_route_requests.max_waypoint_distance` is a candidate, and the candidates that give the shortest route through all waypoints are chosen. Waypoints should therefore be placed on the lane in the direction to drive. Between two waypoints, the vehicle takes the shortest route; if the next waypoint lies behind it or on the opposite direction of the road, it turns around at the next junction where the network allows a U-turn, which may be well before the end of the road.
- **Stops**: SUMO stops the vehicle on the matched lane at the waypoint for its wait time in simulation time (`0` stops without waiting). At the destination of `MODE_ROUTE` and `MODE_RANDOM`, the vehicle parks off the lane, so that other vehicles can pass; after the wait time of the last waypoint, the status changes from `WAITING` to `SUCCEEDED`.
- **Replacement**: a new request replaces the current one at once, also while the vehicle waits or is parked; the vehicle is rerouted from its current position. `cancel_route` ends the current request; the vehicle then drives to random destinations again. Unlike `plan_route_action_client`, no request is rejected because another one is active.
- **Respawn**: a request for a vehicle that is not in the network is applied once it is. If a vehicle with a request leaves the network, it is respawned at `pose` and its request is planned again from the next waypoint.
- **Status**: `~/<name>/get_route_status` returns e.g. `status=WAITING; active=true; mode=LOOP; waypoint_count=3; destination_waypoint=2; wait_remaining_s=3.60; in_network=true`. States are `IDLE` (no request, random destinations), `PLANNING` (waiting for the vehicle to enter the network), `RUNNING`, `WAITING`, `SUCCEEDED` and `FAILED`; waypoints are counted from 1, like in `plan_route_action_client`.
- **plan_route_panel**: the RViz panel of lanelet2_route_planning can send requests and cancellations with its *Action Client Node* set to `/<namespace>/sumo_interface/<name>`; its parameter lookup and progress display rely on the action client and planner of lanelet2_route_planning and do not work.

```bash
# MODE_ROUTE: pass a waypoint, then park at the destination after waiting 10 s
ros2 service call /sumo/sumo_interface/vehicle1/request_route plan_route_action_client/srv/RequestRoute \
  "{mode: 0, waypoints: [{latitude: 50.7835238, longitude: 6.0507227}, {latitude: 50.7869111, longitude: 6.0505713}], wait_times: [-1.0, 10.0]}"
# MODE_LOOP: shuttle between the intersection and the roundabout of the campus map, stopping for 5 s at the roundabout
ros2 service call /sumo/sumo_interface/vehicle2/request_route plan_route_action_client/srv/RequestRoute \
  "{mode: 1, waypoints: [{latitude: 50.7801016, longitude: 6.0506513}, {latitude: 50.7869111, longitude: 6.0505713}], wait_times: [-1.0, 5.0]}"
# MODE_RANDOM
ros2 service call /sumo/sumo_interface/vehicle3/request_route plan_route_action_client/srv/RequestRoute "{mode: 2}"
ros2 service call /sumo/sumo_interface/vehicle1/get_route_status std_srvs/srv/Trigger
ros2 service call /sumo/sumo_interface/vehicle1/cancel_route std_srvs/srv/Trigger
```

### `manual_control`

```mermaid
flowchart LR
    NODE("manual_control")
    NODE -->|~/controls_manual| P0:::hidden
    NODE -->|~/manual_control_override| P1:::hidden
    classDef hidden display: none;
```

SDL-based GUI for manually driving the ego vehicle (keyboard input).

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/controls_manual` | `ackermann_msgs/msg/AckermannDriveStamped` | Manual ego control commands |
| `~/manual_control_override` | `std_msgs/msg/Bool` | Manual control override state, toggled from the GUI |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `max_speed` | `double` | `20.0` | Maximum ego speed in m/s |
| `max_steering` | `double` | `0.6` | Maximum steering angle in rad |
| `accel_rate` | `double` | `3.0` | Acceleration rate in m/s^2 |
| `brake_rate` | `double` | `6.0` | Braking rate in m/s^2 |
| `speed_decay` | `double` | `2.5` | Speed decay rate in m/s^2 when coasting |
| `steering_rate` | `double` | `1.5` | Steering rate in rad/s |
| `steering_decay` | `double` | `2.5` | Steering decay rate in rad/s toward center |
| `publish_rate_hz` | `double` | `60.0` | Control command publish rate in Hz |

## Launch Files

### [`sumo_interface.launch.py`](launch/sumo_interface.launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `namespace` | `""` | node namespace |
| `name` | `"sumo_interface"` | node name |
| `params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params.yml")` | path to parameter file |
| `manual_control_enabled` | `"false"` | enable SUMO manual control GUI |
| `manual_control_name` | `"manual_control"` | manual control node name |
| `manual_control_params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml")` | path to manual control parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"true"` | use simulation clock |
| `map` | `"campus"` | SUMO map name |
| `ego_spawn_pose` | `"50.787510,6.045938,90.0,wgs84"` | ego spawn pose |
| `ego_data_topic` | `"~/ego_data"` | topic name for published ego data |
| `enable_traci_server` | `"false"` | `true` enables the TraCI server for external clients, see [TraCI Clients](#traci-clients) |
| `gnss_topic` | `"~/gnss"` | topic name for published GNSS fix |
| `object_list_topic` | `"~/object_list"` | topic name for published object list |
| `global_object_list_topic` | `"~/global_object_list"` | topic name for published global object list |
| `target_frame_fov_object_list_topic` | `"~/target_frame_fov_object_list"` | topic name for published target-frame FoV object list |
| `controls_automated_topic` | `"/control/ackermann_trajectory_control/controls"` | topic name for automated ego control commands |
| `controls_manual_topic` | `"/sumo/manual_control/controls_manual"` | topic name for manual ego control commands |
| `manual_control_override_topic` | `"/sumo/manual_control_override"` | topic name for manual control override |
| `map_info_topic` | `"~/map_info"` | topic name for map information |
| `cpm_topic` | `"~/ego_vehicle/cpm"` | topic name for published CPM of the object list |
| `cam_topic` | `"~/ego_vehicle/cam"` | topic name for published CAM of the ego data |

### [`sumo_manual_control.launch.py`](launch/sumo_manual_control.launch.py)

| Argument | Default | Description |
| --- | --- | --- |
| `name` | `"manual_control"` | manual control node name |
| `namespace` | `"sumo"` | manual control node namespace |
| `params` | `os.path.join(get_package_share_directory("sumo_interface"), "config", "params_manual_control.yml")` | path to manual control parameter file |
| `log_level` | `"info"` | ROS logging level (debug, info, warn, error, fatal) |
| `use_sim_time` | `"true"` | use simulation clock |
| `controls_manual_topic` | `"~/controls_manual"` | topic name for manual ego control commands |
| `manual_control_override_topic` | `"~/manual_control_override"` | topic name for manual control override |

## TraCI Clients

By default, SUMO runs standalone: `sumo_interface` advances SUMO by `sim_step` every `sim_step / realtime_factor` wall seconds. With `enable_traci_server:=true`, external TraCI clients, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), can connect on `traci_server_port`. SUMO's multi-client rules then apply to every client:

- **Connect at the start:** SUMO waits up to 40 s for `traci_server_num_clients` clients and accepts no later ones. The node keeps a TraCI client of its own with order 0, so each client has to call `setOrder` with another order first.
- **Keep stepping:** SUMO moves on only once every client has asked for the next step, so every client has to keep calling `simulationStep`, even one that only reads or sets values. A client that stops stepping halts SUMO.
- **Pacing:** while clients are connected, the node does not apply `realtime_factor`, and SUMO runs as fast as the slowest client steps. If no client paces its steps, e.g. because all of them only observe, SUMO runs at full speed.
- **Close:** once all clients have closed their connection, SUMO runs on alone at `realtime_factor`. A client that dies without closing makes SUMO stop with an error.

At each step, the node publishes `/clock` and the object lists that are due before SUMO waits for the clients. A client that waits for the object list at time t before it steps therefore always gets it. An ego control command that arrives during the wait applies from the next step on, as when SUMO runs alone.

## SUMO Scenario Generation

### Generate a SUMO-Net from OSM

1. Download your OSM-File (e.g. from [here](https://www.openstreetmap.org/export#map=16/50.78414/6.05357))
2. Run `netconvert` (already installed in our image):
    ```bash
    netconvert --osm input.osm -o output.net.xml --proj.utm
    ```
1. Start the `sumo-gui`
2. `File` &#8594; `Open Network` and select your network
3. Optional but recommended: Edit the network with `netedit`: `Edit` &#8594; `Open network in netedit`
    - `Set connection mode` to fix junctions
    - `Set prohibition mode` to check for right-of-way relations
4. save the edited network in `netedit`

### Generate routes from plain SUMO-Net using random trip generation

1. run `randomTrips.py` (installed in our image):
    ```bash
    python /usr/share/sumo/tools/randomTrips.py -n input.net.xml -r output.rou.xml
    ```

### Add a SUMO Config

1. Create a new file e.g. `sumo.sumocfg`
2. Copy and adjust the following content:
```xml
<configuration>
    <input>
        <net-file value="network.net.xml"/>
        <route-files value="random-routes.rou.xml"/>
    </input>
    <time>
        <begin value="0"/>
        <end value="3600"/>
    </time>
</configuration>
```
