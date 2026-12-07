# `sumo_interface`

ROS 2 interface between the SUMO traffic simulator and ika perception messages

## Nodes

### `sumo_interface`

```mermaid
flowchart LR
    NODE("sumo_interface")
    S0:::hidden -->|~/controls_automated| NODE
    S1:::hidden -->|~/controls_manual| NODE
    S2:::hidden -->|~/manual_control_override| NODE
    NODE -->|~/object_list| P0:::hidden
    NODE -->|~/global_object_list| P1:::hidden
    NODE -->|~/target_frame_fov_object_list| P2:::hidden
    NODE -->|~/ego_data| P3:::hidden
    NODE -->|~/gnss| P4:::hidden
    NODE -->|~/map_info| P5:::hidden
    NODE -->|/clock| P6:::hidden
    classDef hidden display: none;
```

#### Subscribed Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/controls_automated` | `ackermann_msgs/msg/AckermannDriveStamped` | Automated ego control commands (applied unless manual override is active) |
| `~/controls_manual` | `ackermann_msgs/msg/AckermannDriveStamped` | Manual ego control commands from the manual control GUI |
| `~/manual_control_override` | `std_msgs/msg/Bool` | Switches ego control between automated and manual commands |

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/object_list` | `perception_msgs/msg/ObjectList` | SUMO vehicles as objects, ego-relative and radius-filtered |
| `~/global_object_list` | `perception_msgs/msg/ObjectList` | All SUMO vehicles as objects in the global map frame |
| `~/target_frame_fov_object_list` | `perception_msgs/msg/ObjectList` | Objects within a configurable field-of-view radius around a target frame |
| `~/ego_data` | `perception_msgs/msg/EgoData` | Ego vehicle odometry state (only published if `enable_ego_vehicle` is true) |
| `~/gnss` | `sensor_msgs/msg/NavSatFix` | Ego vehicle GNSS fix (only published if `enable_ego_vehicle` is true) |
| `~/map_info` | `std_msgs/msg/String` | Name of the loaded SUMO map (latched) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation clock |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `headless_mode` | `bool` | `false` | Run SUMO in headless mode (without GUI) |
| `start_on_launch` | `bool` | `true` | Start SUMO immediately when GUI is used (adds `--start`) |
| `realtime_factor` | `double` | `1.0` | Factor to speed up or slow down simulation time; not applied while external TraCI clients are connected |
| `sim_step` | `double` | `0.1` | Step size for the SUMO simulation |
| `map` | `string` | `"campus"` | SUMO map name |
| `objects_frequency` | `double` | `1.0` | Publish frequency for the object list |
| `sumo_time_to_teleport` | `double` | `-1.0` | SUMO time-to-teleport in seconds (-1 disables jam teleportation) |
| `sumo_max_num_vehicles` | `int` | `100` | Maximum number of vehicles simultaneously loaded by SUMO |
| `sumo_rerouting_period` | `double` | `0.0` | SUMO `device.rerouting.period` in seconds (0 = reroute at departure only) |
| `enable_traci_server` | `bool` | `false` | Enable the TraCI server for external clients that connect to SUMO, e.g. [simulation_time_controller](https://github.com/openads-project/simulation_time_controller), see also [TraCI Clients](#traci-clients) |
| `traci_server_port` | `int` | `8813` | Listening port for external TraCI clients |
| `traci_server_num_clients` | `int` | `1` | Number of external TraCI clients. SUMO waits for all of them at its start |
| `enable_ego_vehicle` | `bool` | `false` | Enable a controllable ego vehicle |
| `ego_vehicle_id` | `string` | `"ego"` | Unique SUMO ID used for the ego vehicle |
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
