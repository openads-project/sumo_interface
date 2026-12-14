# Implementation

## Use Other SUMO Scenarios

The package ships the demo map `campus` in [sumo_interface/maps](../sumo_interface/maps). The parameter `map` selects the SUMO config `<map_directory>/<map>.sumocfg`; an empty `map_directory` selects the demo maps. To use your own map, create a network, routes and a SUMO config in a directory such as `my-maps`:

1. Generate a SUMO network from an OpenStreetMap export, e.g. from [openstreetmap.org](https://www.openstreetmap.org/export#map=16/50.78414/6.05357). Optionally check and fix junctions in `netedit`.
    ```bash
    netconvert --osm input.osm -o my_map.net.xml --proj.utm
    ```
1. Generate random routes for the network.
    ```bash
    python3 /usr/share/sumo/tools/randomTrips.py -n my_map.net.xml -r my_map.rou.xml
    ```
1. Create the SUMO config `my_map.sumocfg`.
    ```xml
    <configuration>
        <input>
            <net-file value="my_map.net.xml"/>
            <route-files value="my_map.rou.xml"/>
        </input>
        <time>
            <begin value="0"/>
            <end value="3600"/>
        </time>
    </configuration>
    ```
1. Mount the directory into the container and launch the nodes with an ego spawn pose on your map (`<x>,<y>,<yaw>` in the SUMO network or `<lat>,<lon>,<yaw>,wgs84`).
    ```bash
    docker run --rm -it -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v ./my-maps:/data/sumo-maps ghcr.io/openads-project/sumo_interface:latest bash
    ros2 launch sumo_interface sumo_interface_launch.py map_directory:=/data/sumo-maps map:=my_map ego_spawn_pose:=<x>,<y>,<yaw>
    ```

`netconvert`, `netedit` and `randomTrips.py` are installed in the image.

## Object List Sources

In addition to the ego vehicle, *object list sources* publish the SUMO vehicles they perceive. Each source acts as an ideal sensor: it publishes every vehicle within its perception region, except itself. There are two types:

- **Roadside units** (`type: rsu`) stand at a fixed pose.
- **Connected vehicles** (`type: vehicle`) are spawned at their pose and driven by SUMO on endless random routes, unless a [route request](#connected-vehicle-route-requests) sets their route. They are blue in the SUMO GUI and are respawned if they leave the network.

Each source is listed by name in `object_list_sources` and configured under `object_list_source_params.<source-name>`:

- **Name**: only letters, digits and underscores, starting with a letter; it must not clash with other frames or SUMO vehicle IDs.
- **Pose**: WGS84 (`latitude`, `longitude`) or SUMO map coordinates (`x`, `y`), plus `yaw` in degrees counter-clockwise from east.
- **Perception region**: a circle or a polygon in the source frame (x forward, y left).

Each source publishes its object list on `~/<source-name>/object_list` in its own frame `<source-name>`, whose transform from `sumo_map` is published on `/tf_static` (roadside units) or `/tf` (connected vehicles). Depending on the parameters below, a source also publishes its CPM and its perception region (e.g. for RViz), and is drawn in the SUMO GUI. Connected vehicles additionally publish their ego data, CAM and [planned route](#connected-vehicle-routes), and offer [route request services](#connected-vehicle-route-requests). For all topics, see [Published Topics](../sumo_interface/README.md#published-topics).

The output parameters `enable_etsi_its_messages`, `publish_perception_regions`, `visualize_object_list_sources`, `connected_vehicle_routes.enabled` and `connected_vehicle_route_requests.enabled` apply to all sources, unless overridden for a single source:

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `object_list_source_params.<source-name>.type` | `string` | | `rsu` (roadside unit) or `vehicle` (connected vehicle) |
| `object_list_source_params.<source-name>.pose.latitude` / `.longitude` | `double` | | WGS84 position (or spawn position) in degrees |
| `object_list_source_params.<source-name>.pose.x` / `.y` | `double` | | Alternatively, the position in the SUMO map frame in m |
| `object_list_source_params.<source-name>.pose.yaw` | `double` | `0.0` | Heading of the source frame in degrees, counter-clockwise from east |
| `object_list_source_params.<source-name>.vehicle_type` | `string` | `"DEFAULT_VEHTYPE"` | SUMO vehicle type of a connected vehicle |
| `object_list_source_params.<source-name>.etsi_station_id` | `int` | hash of `<source-name>` | ETSI ITS station ID, see [Vehicle and Station IDs](#vehicle-and-station-ids) |
| `object_list_source_params.<source-name>.perception_region_shape.circular.radius` | `double` | | Radius of a circular perception region in m |
| `object_list_source_params.<source-name>.perception_region_shape.polygonal.polygon.x` / `.y` | `double[]` | | Nodes of a polygonal perception region in m (at least 3) |
| `object_list_source_params.<source-name>.enable_etsi_its_messages` / `.publish_perception_regions` / `.visualize_object_list_sources` / `.connected_vehicle_routes.enabled` / `.connected_vehicle_route_requests.enabled` | `bool` | global value | Per-source override of the output parameters; the last two only for connected vehicles |

```yaml
object_list_sources: ["rsu1", "connected1"]
object_list_source_params:
  rsu1:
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
    vehicle_type: "DEFAULT_VEHTYPE"
    etsi_station_id: 2001
    perception_region_shape:
      polygonal:
        polygon:
          x: [0.0, 60.0, 60.0, 0.0]
          y: [-10.0, -40.0, 40.0, 10.0]
```

## Vehicle and Station IDs

The ego vehicle and each object list source have a unique ETSI ITS station ID, set by `ego_etsi_station_id` and `object_list_source_params.<source-name>.etsi_station_id`. If not set, it is derived from a hash of the SUMO vehicle ID or source name, so it stays the same across runs.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `ego_etsi_station_id` | `int` | hash of `ego_vehicle_id` | ETSI ITS station ID of the ego vehicle (0 to 4294967295) |

The same ID identifies a station in all its ROS and ETSI ITS messages:

| Message | Field | Value |
| --- | --- | --- |
| CAM and CPM | `header.station_id` | station ID |
| `ego_data` | `vehicle_id` | station ID |
| `object_list` of a station | `state.sensor_id` of each object | station ID of the perceiving station |
| All object lists | `id` of the ego vehicle or a connected vehicle | its station ID |
| All object lists | `id` of any other SUMO vehicle | hash of its SUMO vehicle ID |

## Connected Vehicle Routes

Each connected vehicle publishes the route it is about to drive as `route_planning_msgs/msg/Route` ([planning_interfaces](https://github.com/ika-rwth-aachen/planning_interfaces)) on `~/<source-name>/route`, in frame `sumo_map`, e.g. as input for cooperative planning. The route is a window from `length_behind` behind to `length_ahead` ahead of the vehicle, sampled every `sampling_distance`, and contains:

- the lanes the vehicle may use, with the suggested lane, lane boundaries and speed limits,
- the traffic lights, right of way, yield and stop rules at each junction,
- the turn signals before turns.

The route uses the geometry of the SUMO network. Networks imported from OpenStreetMap may differ from HD maps such as Lanelet2 maps.

`starting_route_element_idx` and `destination_route_element_idx` are only valid while the spawn point or the end of the SUMO route lie within the window. While the vehicle drives to random destinations this is rare, as its route is extended continuously; it happens when the vehicle approaches the destination of a [route request](#connected-vehicle-route-requests) in `MODE_ROUTE` or `MODE_RANDOM`. While a vehicle is parked at such a destination, it publishes no route.

## Connected Vehicle Route Requests

Each connected vehicle offers services that set the route SUMO drives it on, e.g. to send it to a destination or let it shuttle between waypoints. The route is planned in the SUMO network with SUMO's router; no Lanelet2 map or route planner is involved.

| Service | Type | Description |
| --- | --- | --- |
| `~/<source-name>/request_route` | `plan_route_action_client/srv/RequestRoute` | Sets the route of the connected vehicle; replaces the current request |
| `~/<source-name>/cancel_route` | `std_srvs/srv/Trigger` | Cancels the current request; the vehicle drives to random destinations again |
| `~/<source-name>/get_route_status` | `std_srvs/srv/Trigger` | Status of the current request as `key=value; ...` in `message` |

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `connected_vehicle_route_requests.enabled` | `bool` | `true` | Offer the services; default of each connected vehicle, see [per-source outputs](#object-list-sources) |
| `connected_vehicle_route_requests.max_waypoint_distance` | `double` | `5.0` | Maximum distance between a requested waypoint and the lane it is matched to in m |

`request_route` takes the same arguments as the service of `plan_route_action_client` from [lanelet2_route_planning](https://github.com/openads-project/lanelet2_route_planning): a mode, WGS84 waypoints including the final destination, and a wait time per waypoint (`-1` passes the waypoint, `>= 0` stops there for that many seconds).

| Mode | Behavior |
| --- | --- |
| `MODE_ROUTE` (0) | Drives through the waypoints, stopping at those with a wait time, and parks at the last waypoint until the next request or `cancel_route` |
| `MODE_LOOP` (1) | Drives through the waypoints, stopping at those with a wait time, and then again from the first waypoint, indefinitely |
| `MODE_RANDOM` (2) | Drives to a random destination at the end of an edge of the network and parks there until the next request or `cancel_route` |
| `MODE_RANDOM_CONTINUOUS` (3) | Drives to random destinations, as without request |

- **Validation**: as in `plan_route_action_client`, waypoint requests need `waypoints` and `wait_times` of equal, nonzero length, valid WGS84 latitudes and longitudes (the altitude is ignored), wait times of `-1` or `>= 0` and a wait time `>= 0` at the last waypoint (also in `MODE_LOOP`); the random modes ignore both arrays. A request is accepted only if all waypoints can be matched to lanes and reached one after the other (in `MODE_LOOP` also the first from the last), otherwise `accepted` is false and `message` gives the reason. A rejected request leaves the current one unchanged.
- **Matching**: each waypoint is converted to SUMO coordinates and matched to a lane that the vehicle class may use. If it lies on a lane, that lane is used; otherwise, e.g. between the two directions of a road, every edge with a lane within `max_waypoint_distance` is a candidate, and the candidates that give the shortest route through all waypoints are chosen. Waypoints should therefore be placed on the lane in the direction to drive. Between two waypoints, the vehicle takes the shortest route; if the next waypoint lies behind it or on the opposite direction of the road, it turns around at the next junction where the network allows a U-turn, which may be well before the end of the road.
- **Stops**: SUMO stops the vehicle on the matched lane at the waypoint for its wait time in simulation time (`0` stops without waiting). At the destination of `MODE_ROUTE` and `MODE_RANDOM`, the vehicle parks off the lane, so that other vehicles can pass; after the wait time of the last waypoint, the status changes from `WAITING` to `SUCCEEDED`.
- **Replacement**: a new request replaces the current one at once, also while the vehicle waits or is parked; the vehicle is rerouted from its current position. `cancel_route` ends the current request; the vehicle then drives to random destinations again. Unlike `plan_route_action_client`, no request is rejected because another one is active.
- **Respawn**: a request for a vehicle that is not in the network is applied once it is. If a vehicle with a request leaves the network, it is respawned at its pose and its request is planned again from the next waypoint.
- **Status**: `get_route_status` returns e.g. `status=WAITING; active=true; mode=LOOP; waypoint_count=3; destination_waypoint=2; wait_remaining_s=3.60; in_network=true`. States are `IDLE` (no request, random destinations), `PLANNING` (waiting for the vehicle to enter the network), `RUNNING`, `WAITING`, `SUCCEEDED` and `FAILED`; waypoints are counted from 1, like in `plan_route_action_client`.
- **plan_route_panel**: the RViz panel of lanelet2_route_planning can send requests and cancellations with its *Action Client Node* set to `/<namespace>/<node-name>/<source-name>`, e.g. `/sumo_interface/connected1`; its parameter lookup and progress display rely on the action client and planner of lanelet2_route_planning and do not work.

```bash
# MODE_ROUTE: pass a waypoint, then park at the destination after waiting 10 s
ros2 service call /sumo_interface/vehicle1/request_route plan_route_action_client/srv/RequestRoute \
  "{mode: 0, waypoints: [{latitude: 50.7835238, longitude: 6.0507227}, {latitude: 50.7869111, longitude: 6.0505713}], wait_times: [-1.0, 10.0]}"
# MODE_LOOP: shuttle between the intersection and the roundabout of the campus map, stopping for 5 s at the roundabout
ros2 service call /sumo_interface/vehicle2/request_route plan_route_action_client/srv/RequestRoute \
  "{mode: 1, waypoints: [{latitude: 50.7801016, longitude: 6.0506513}, {latitude: 50.7869111, longitude: 6.0505713}], wait_times: [-1.0, 5.0]}"
# MODE_RANDOM
ros2 service call /sumo_interface/vehicle3/request_route plan_route_action_client/srv/RequestRoute "{mode: 2}"
ros2 service call /sumo_interface/vehicle1/get_route_status std_srvs/srv/Trigger
ros2 service call /sumo_interface/vehicle1/cancel_route std_srvs/srv/Trigger
```

## TraCI Clients

By default, SUMO runs alone at `realtime_factor`. With `enable_traci_server:=true`, external TraCI clients, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), can connect on `traci_server_port`. SUMO's multi-client rules then apply:

- **Connect at the start:** SUMO waits up to 40 s for `traci_server_num_clients` clients and accepts none later. Each client has to call `setOrder` with an order other than 0, which is taken by the node.
- **Keep stepping:** SUMO only advances once every client has called `simulationStep`, so a client that stops stepping halts the simulation.
- **Pacing:** while clients are connected, SUMO runs as fast as the slowest client; `realtime_factor` is not applied.
- **Close:** once all clients have disconnected, SUMO runs on alone. A client that dies without closing stops SUMO with an error.

The node publishes `/clock` and the due object lists before SUMO waits for the clients, so a client always receives the object list of the current step.
