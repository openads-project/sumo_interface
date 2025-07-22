# sumo_its_interface

This repository contains a ROS 2 package providing an interface between SUMO and perception interfaces.

TODO

## SUMO Scenario Generation

### Generat a SUMO-Net from OSM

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

