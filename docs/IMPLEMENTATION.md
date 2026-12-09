# Implementation

## Use Other SUMO Scenarios

The package contains the demo map `campus` in [sumo_interface/maps](../sumo_interface/maps), which is installed with it. The parameter `map` selects the SUMO config `<map_directory>/<map>.sumocfg`; an empty `map_directory` selects the demo maps. To use your own map, create a network, routes and a SUMO config as follows, in a directory such as `my-maps`.

1. Generate a SUMO network from OpenStreetMap.
    1. Download an OSM file, e.g. from [openstreetmap.org](https://www.openstreetmap.org/export#map=16/50.78414/6.05357).
    1. Convert it with `netconvert`, which is installed in the image.
        ```bash
        netconvert --osm input.osm -o my_map.net.xml --proj.utm
        ```
    1. Open the network in `sumo-gui` (*File / Open Network*) and optionally edit it in `netedit` (*Edit / Open network in netedit*): fix junctions in the connection mode and check the right of way in the prohibition mode. Save the edited network in `netedit`.
1. Generate random routes for the network with `randomTrips.py`, which is installed in the image.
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
1. Mount the directory into the container and launch the nodes on your map, with an ego spawn pose on it (`<x>,<y>,<yaw>` in the SUMO network or `<lat>,<lon>,<yaw>,wgs84`).
    ```bash
    docker run --rm -it -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v ./my-maps:/data/sumo-maps ghcr.io/openads-project/sumo_interface:latest bash
    ros2 launch sumo_interface sumo_interface_launch.py map_directory:=/data/sumo-maps map:=my_map ego_spawn_pose:=<x>,<y>,<yaw>
    ```

## Object List Sources

In addition to the ego vehicle, roadside units and connected vehicles can publish the SUMO vehicles they perceive. Each source behaves like an ideal sensor: it publishes all vehicles whose position lies within its perception region (a subset of `~/global_object_list`), excluding itself.

- **Pose**: the position is given either by `pose.latitude` and `pose.longitude` (WGS84) or by `pose.x` and `pose.y` (SUMO map frame). `pose.yaw` is the direction of the x axis of the source frame in degrees, counter-clockwise from east: 0 is east, 90 is north. As the SUMO map frame is aligned with UTM, east and north refer to the UTM grid. Integer values such as `yaw: 90` are accepted.
- **Roadside units** (`type: rsu`) are placed at `pose`. A static transform `sumo_map` → `<name>` is published on `/tf_static`.
- **Connected vehicles** (`type: vehicle`) are spawned at `pose` and driven by SUMO on random routes. Their destinations are the edges of the largest part of the network in which all edges reach each other, so they never drive into roads leaving the map or areas connected only one-way. Their SUMO route is extended to further random destinations while less than `connected_vehicle_routes.length_ahead` + 200 m of it are ahead, so they keep driving and keep their plan. If one leaves the network anyway, e.g. because `pose` lies outside that part, it is respawned at `pose`. The dynamic transform `sumo_map` → `<name>` is published on `/tf` with each object list; its origin is SUMO's vehicle position, the center of the front bumper. Connected vehicles are blue in the SUMO GUI. They count towards `sumo_max_num_vehicles`, but are inserted even if it is reached, which leaves fewer places for the background traffic.
- **Perception region**: configure exactly one shape in the source frame (x forward, y left). Either use `perception_region_shape.circular.radius`, or `perception_region_shape.polygonal.polygon.x/y`, like in the CPM generation of the real RITA roadside units. Polygons may be non-convex.
- **Outputs per source**: `enable_etsi_its_messages`, `publish_perception_regions`, `visualize_object_list_sources` and, for connected vehicles, `connected_vehicle_routes.enabled` apply to all sources, unless set under `object_list_source_params.<name>` for a single source, e.g. to publish CPMs only for some roadside units. The node warns about unknown parameters of a source, e.g. misspelled ones, which have no effect.
- **ROS**: if `publish_perception_regions` is true for a source, it publishes its perception region as `geometry_msgs/PolygonStamped` on `~/<name>/perception_region`, in frame `<name>` and with the stamp of its object list, e.g. for display in RViz. A circular region is approximated by a regular polygon with 72 nodes.
- **SUMO GUI**: if `visualize_object_list_sources` is true for a source, a roadside unit is shown as an orange marker with an arrow along the x axis of its frame. The perception region of the source is drawn as a translucent area below the roads, with an outline above the roads where it crosses them. Connected vehicles carry their perception region in blue. The shapes have the type `object_list_source`; the region of a source is the polygon `<name>_perception_region`.
- **Output**: `~/<name>/object_list` in frame `<name>`, with the station ID of the source as `sensor_id` of each object. If `enable_etsi_its_messages` is true for the source, the node also publishes `~/<name>/cpm`, from an originating RSU or vehicle container. Each CPM contains a sensor information container with one sensor (ID 1, type `undefined`, `shadowingApplies` false, as the simulated sensor is ideal) whose perception region shape is the source's perception region: a circle centred on the CPM reference position, or the polygon rotated from the source frame into the axes of the UTM grid, in which the CPM also gives the perceived objects. Polygons with more than 16 nodes cannot be carried by a CPM and are left out. Connected vehicles additionally publish their ego data on `~/<name>/ego_data` (in frame `<name>`, also if `enable_etsi_its_messages` is false), as CAM on `~/<name>/cam` and, if `connected_vehicle_routes.enabled` is true, their planned route on `~/<name>/route` (see [Connected Vehicle Routes](#connected-vehicle-routes)). CAM and CPMs of a source share its station ID (see [Vehicle and Station IDs](#vehicle-and-station-ids)).
- **Names** must start with a letter and contain only letters, digits and underscores. They must not collide with other frames (`sumo_map`, `ego_vehicle`, `gnss`, `utm_*`, the target frame) or with SUMO vehicle IDs. The source list cannot be set to an empty list in a parameter file; omit it instead.

Each source is configured by these parameters:

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `object_list_source_params.<name>.type` | `string` | | `rsu` (roadside unit) or `vehicle` (connected vehicle) |
| `object_list_source_params.<name>.pose.latitude` / `.longitude` | `double` | | WGS84 position of the roadside unit or spawn position of the connected vehicle in degrees |
| `object_list_source_params.<name>.pose.x` / `.y` | `double` | | Alternatively, the position in the SUMO map frame in m |
| `object_list_source_params.<name>.pose.yaw` | `double` | `0.0` | Direction of the x axis of the source frame in degrees, counter-clockwise from east (x axis of the SUMO map) |
| `object_list_source_params.<name>.vehicle_type` | `string` | `"DEFAULT_VEHTYPE"` | SUMO vehicle type of a connected vehicle |
| `object_list_source_params.<name>.etsi_station_id` | `int` | hash of `<name>` | ETSI ITS station ID of the source (0 to 4294967295), see [Vehicle and Station IDs](#vehicle-and-station-ids) |
| `object_list_source_params.<name>.perception_region_shape.circular.radius` | `double` | | Radius of a circular perception region in m |
| `object_list_source_params.<name>.perception_region_shape.polygonal.polygon.x` / `.y` | `double[]` | | Nodes of a polygonal perception region in the source frame in m (at least 3) |
| `object_list_source_params.<name>.enable_etsi_its_messages` / `.publish_perception_regions` / `.visualize_object_list_sources` / `.connected_vehicle_routes.enabled` | `bool` | value of the parameter of the same name | Outputs of this source, overriding the parameter of the same name; `connected_vehicle_routes.enabled` only for connected vehicles |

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

The ego vehicle and each object list source have an ETSI ITS station ID: `ego_etsi_station_id` and `object_list_source_params.<name>.etsi_station_id`. If not set, it is the lower 32 bit of a hash of the SUMO vehicle ID (`ego_vehicle_id`) or of the source name, which is the same in every run. Station IDs must be unique; a source whose station ID is already used is ignored.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `ego_etsi_station_id` | `int` | hash of `ego_vehicle_id` | ETSI ITS station ID of the ego vehicle (0 to 4294967295) |

The station ID identifies a station in all of its messages, so that ROS and ETSI ITS messages agree, like after the conversions of `openads_etsi_its_conversion`:

| Message | Field | Value |
| --- | --- | --- |
| CAM and CPM of the station | `header.station_id` | station ID |
| `ego_data` of the ego vehicle and of connected vehicles | `vehicle_id` | station ID |
| `object_list` of the ego vehicle and of the sources | `state.sensor_id` of each object | station ID of the perceiving station |
| All object lists, including `~/global_object_list` | `id` of the object of the ego vehicle or of a connected vehicle | its station ID |
| All object lists | `id` of the object of any other SUMO vehicle | 63 bit hash of its SUMO vehicle ID |

## Connected Vehicle Routes

Each connected vehicle publishes the route it is going to drive as `route_planning_msgs/msg/Route` ([planning_interfaces](https://github.com/ika-rwth-aachen/planning_interfaces)) on `~/<name>/route`, in frame `sumo_map`, e.g. as input for cooperative planning. The route is derived from the vehicle's SUMO route and the SUMO network:

- **Lanes**: on the edges of its SUMO route, the vehicle keeps its lane as long as that lane leads along the route, and otherwise changes to the closest suitable lane, as few times as possible. This is the suggested lane. Lane changes are spread over the edge on which they are needed, at most 30 m apart.
- **Route elements**: one every `connected_vehicle_routes.sampling_distance` along the suggested lane, from `length_behind` behind to `length_ahead` ahead of the vehicle (a local window, like the routes of `lanelet2_route_planning`). Their `s` is a multiple of the sampling distance of the distance driven by the vehicle, so that elements of consecutive routes coincide. Each element contains the lanes of the edge that the vehicle class may use, left to right, with reference pose on the lane center line, lane boundaries (crossing allowed according to SUMO's lane change permissions), speed limit and the following lane. Within junctions, it contains only the lane the vehicle takes through the junction.
- **Regulatory elements**: at each junction, in the last element before the stop line, from the state of the link the vehicle takes: traffic lights (movement allowed on green, restricted otherwise, valid until the next switch of the traffic light in ROS time), right of way (major links), yield (minor links, equal priority, zipper) and stop. The positions of signals and signs are not known in SUMO and therefore left empty.
- **Turn signals**: left or right on the suggested lane within 30 m before and through junctions where the vehicle turns.
- **Indices**: `current_route_element_idx` is the element right before the vehicle. `starting_route_element_idx` and `destination_route_element_idx` are invalid (`INVALID_ROUTE_ELEMENT_IDX`) unless the vehicle's spawn point or the end of its SUMO route lie within the window, which is rare as the route is extended continuously.

The geometry is the one of the SUMO network, in which the vehicles drive, so routes and object lists match. Networks imported from OpenStreetMap may deviate from HD maps such as the Lanelet2 maps, and may contain geometry artifacts (e.g. junction lanes that briefly lead backwards), which the routes reproduce.

## TraCI Clients

By default, SUMO runs standalone: `sumo_interface` advances SUMO by `sim_step` every `sim_step / realtime_factor` wall seconds. With `enable_traci_server:=true`, external TraCI clients, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), can connect on `traci_server_port`. SUMO's multi-client rules then apply to every client:

- **Connect at the start:** SUMO waits up to 40 s for `traci_server_num_clients` clients and accepts no later ones. The node keeps a TraCI client of its own with order 0, so each client has to call `setOrder` with another order first.
- **Keep stepping:** SUMO moves on only once every client has asked for the next step, so every client has to keep calling `simulationStep`, even one that only reads or sets values. A client that stops stepping halts SUMO.
- **Pacing:** while clients are connected, the node does not apply `realtime_factor`, and SUMO runs as fast as the slowest client steps. If no client paces its steps, e.g. because all of them only observe, SUMO runs at full speed.
- **Close:** once all clients have closed their connection, SUMO runs on alone at `realtime_factor`. A client that dies without closing makes SUMO stop with an error.

At each step, the node publishes `/clock` and the object lists that are due before SUMO waits for the clients. A client that waits for the object list at time t before it steps therefore always gets it. An ego control command that arrives during the wait applies from the next step on, as when SUMO runs alone.
