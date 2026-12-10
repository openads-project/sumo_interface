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
- **Connected vehicles** (`type: vehicle`) are spawned at their pose and driven by SUMO on endless random routes. They are blue in the SUMO GUI and are respawned if they leave the network.

Each source is listed by name in `object_list_sources` and configured under `object_list_source_params.<source-name>`:

- **Name**: only letters, digits and underscores, starting with a letter; it must not clash with other frames or SUMO vehicle IDs.
- **Pose**: WGS84 (`latitude`, `longitude`) or SUMO map coordinates (`x`, `y`), plus `yaw` in degrees counter-clockwise from east.
- **Perception region**: a circle or a polygon in the source frame (x forward, y left).

Each source publishes its object list on `~/<source-name>/object_list` in its own frame `<source-name>`, whose transform from `sumo_map` is published on `/tf_static` (roadside units) or `/tf` (connected vehicles). Depending on the parameters below, a source also publishes its CPM and its perception region (e.g. for RViz), and is drawn in the SUMO GUI. Connected vehicles additionally publish their ego data, CAM and [planned route](#connected-vehicle-routes). For all topics, see [Published Topics](../sumo_interface/README.md#published-topics).

The output parameters `enable_etsi_its_messages`, `publish_perception_regions`, `visualize_object_list_sources` and `connected_vehicle_routes.enabled` apply to all sources, unless overridden for a single source:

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
| `object_list_source_params.<source-name>.enable_etsi_its_messages` / `.publish_perception_regions` / `.visualize_object_list_sources` / `.connected_vehicle_routes.enabled` | `bool` | global value | Per-source override of the output parameters |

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

## TraCI Clients

By default, SUMO runs alone at `realtime_factor`. With `enable_traci_server:=true`, external TraCI clients, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), can connect on `traci_server_port`. SUMO's multi-client rules then apply:

- **Connect at the start:** SUMO waits up to 40 s for `traci_server_num_clients` clients and accepts none later. Each client has to call `setOrder` with an order other than 0, which is taken by the node.
- **Keep stepping:** SUMO only advances once every client has called `simulationStep`, so a client that stops stepping halts the simulation.
- **Pacing:** while clients are connected, SUMO runs as fast as the slowest client; `realtime_factor` is not applied.
- **Close:** once all clients have disconnected, SUMO runs on alone. A client that dies without closing stops SUMO with an error.

The node publishes `/clock` and the due object lists before SUMO waits for the clients, so a client always receives the object list of the current step.
