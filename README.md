# sumo_interface

<p align="center">
  <a href="https://openads-project.github.io"><img src="https://img.shields.io/badge/OpenADS-45ccc6"/></a>
  <a href="https://www.ros.org"><img src="https://img.shields.io/badge/ROS 2-jazzy-22314e"/></a>
  <a href="https://github.com/openads-project/sumo_interface/releases/latest"><img src="https://img.shields.io/github/v/release/openads-project/sumo_interface"/></a>
  <a href="https://github.com/openads-project/sumo_interface/blob/main/LICENSE"><img src="https://img.shields.io/github/license/openads-project/sumo_interface"/></a>
  <br>
  <a href="https://github.com/openads-project/sumo_interface/actions/workflows/docker-ros.yml"><img src="https://github.com/openads-project/sumo_interface/actions/workflows/docker-ros.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/sumo_interface/actions/workflows/compose-oci.yml"><img src="https://github.com/openads-project/sumo_interface/actions/workflows/compose-oci.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/sumo_interface/actions/workflows/helm-oci.yml"><img src="https://github.com/openads-project/sumo_interface/actions/workflows/helm-oci.yml/badge.svg"/></a>
  <a href="https://openads-project.github.io/sumo_interface"><img src="https://github.com/openads-project/sumo_interface/actions/workflows/docs.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/sumo_interface/actions/workflows/consistency.yml"><img src="https://github.com/openads-project/sumo_interface/actions/workflows/consistency.yml/badge.svg"/></a>
</p>

**ROS 2 Interface for the SUMO Traffic Simulator**

The [sumo_interface](sumo_interface/README.md) package runs the microscopic traffic simulator [SUMO](https://eclipse.dev/sumo/) and connects it to ROS 2 and the interfaces of OpenADS. Its ROS 2 node publishes the simulated traffic in several forms:

- a global object list ([`perception_msgs/ObjectList`](https://github.com/ika-rwth-aachen/perception_interfaces)) in the map frame,
- local object lists of the same type in the vicinity of a controllable ego vehicle, of roadside units, and of connected vehicles,
- ETSI ITS CPMs of these stations and CAMs of the vehicles ([etsi_its_messages](https://github.com/ika-rwth-aachen/etsi_its_messages)),
- the planned routes of the connected vehicles ([`route_planning_msgs/Route`](https://github.com/ika-rwth-aachen/planning_interfaces)).

The ego vehicle follows Ackermann control commands of an automated driving stack or of the included manual control GUI. The node also publishes the simulation clock and lets further TraCI clients connect to SUMO.

<p align="center">
  <strong>🚀 <a href="#-quick-start">Quick Start</a></strong> • <strong>💻 <a href="#-development">Development</a></strong> • <strong>📝 <a href="#-documentation">Documentation</a></strong>
</p>


> [!IMPORTANT]
> This repository is part of [***OpenADS***](https://openads-project.github.io/), the *Open Automated Driving Systems* project. *OpenADS* and its modules have been initiated and are currently being maintained by the [**Institute for Automotive Engineering (ika) at RWTH Aachen University**](https://www.ika.rwth-aachen.de/de/).


## 🚀 Quick Start

1. Start a container of the pre-built runtime image, with access to your display for the SUMO GUI.
    ```bash
    xhost +local: # allow GUI forwarding from containers
    docker run --rm -it -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix ghcr.io/openads-project/sumo_interface:latest bash
    ```
1. Inside the container, launch the pre-built nodes: SUMO on the `campus` map with the ego vehicle, optionally with the manual control GUI.
    ```bash
    ros2 launch sumo_interface sumo_interface_launch.py # manual_control_enabled:=true
    ```
1. Stop the nodes and revoke the GUI forwarding.
    > *Ctrl+C*
    ```bash
    exit
    xhost -local: # revoke GUI forwarding permissions
    ```

### Features and Configuration

- [Use Other SUMO Scenarios](docs/IMPLEMENTATION.md#use-other-sumo-scenarios): run the simulation on your own SUMO map, e.g. generated from OpenStreetMap, instead of the demo map `campus`
- [Object List Sources](docs/IMPLEMENTATION.md#object-list-sources): add roadside units and connected vehicles that publish the SUMO vehicles they perceive as object lists and CPMs
- [Vehicle and Station IDs](docs/IMPLEMENTATION.md#vehicle-and-station-ids): set the ETSI ITS station IDs and see how they identify vehicles in ROS and ETSI ITS messages
- [Connected Vehicle Routes](docs/IMPLEMENTATION.md#connected-vehicle-routes): receive the planned routes of the connected vehicles, including lanes and traffic rules, e.g. for cooperative planning
- [Connected Vehicle Route Requests](docs/IMPLEMENTATION.md#connected-vehicle-route-requests): send the connected vehicles along waypoints or to destinations via ROS services, compatible with `plan_route_action_client`
- [TraCI Clients](docs/IMPLEMENTATION.md#traci-clients): connect further TraCI clients to SUMO, e.g. to control the simulation time

## 💻 Development

### Set up Development Environment

1. Clone the repository.
    ```bash
    git clone https://github.com/openads-project/sumo_interface.git
    ```
1. Initialize the [`.openads-dev-environment`](https://github.com/openads-project/openads-dev-environment) submodule containing development environment configuration.
    ```bash
    cd sumo_interface
    git submodule update --init --recursive
    ```
1. Open the repository in [Visual Studio Code](https://code.visualstudio.com).
    ```bash
    code .
    ```
1. Install the recommended VS Code extensions.
    > *Ctrl+Shift+P / Extensions: Show Recommended Extensions / Install Workspace Recommended Extensions (Cloud Download Icon)*
1. Reopen the repository in a [Dev Container](https://code.visualstudio.com/docs/devcontainers/containers).
    > *Ctrl+Shift+P / Dev Containers: Rebuild and Reopen in Container*

### Build

> *Ctrl+Shift+B*

```bash
colcon build
```

### Run Tests

> *Ctrl+Shift+P / Tasks: Run Test Task*

```bash
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=1
colcon test
colcon test-result --verbose
```


## 📝 Documentation

Package and node interfaces are documented in the respective package READMEs listed below. Implementation details are found in the [Source Code Documentation](https://openads-project.github.io/sumo_interface).

| Package | Description |
| --- | --- |
| [sumo_interface](sumo_interface/README.md) | ROS 2 Interface for the SUMO Traffic Simulator |

## ⚖️ Licensing

The source code in this repository is licensed under Apache-2.0, see [LICENSE](LICENSE). Container images provided by this repository may contain third-party software shipped with their own license terms.

The SUMO demo map `campus` in [sumo_interface/maps](sumo_interface/maps) is derived from OpenStreetMap data, © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), and licensed under the [Open Database License (ODbL) 1.0](https://opendatacommons.org/licenses/odbl/1-0/).

## 🙏 Acknowledgements

Development and maintenance of this repository are supported by the following projects. We acknowledge the funding of the respective institutions.

| Project | Funding Institution | Grant Number |
| --- | --- | --- |
| [iEXODDUS](https://iexoddus-project.eu/) | 🇪🇺 European Union | 101146091 |
| MILA.mobility | 🇩🇪 Federal Ministry for Research, Technology and Space (BMFTR) | 01ME2625MI |
| [AIGGREGATE](https://aiggregate.eu/) | 🇪🇺 European Union | 101202457 |

<p>
  <img src="https://www.drought.uni-freiburg.de/stressres/images/bmftr-logo/image" height=70>
  <img src="https://ec.europa.eu/regional_policy/images/information-sources/logo-download-center/eu_funded_en.jpg" height=70>
</p>

<sub><sup>Funded by the European Union. Views and opinions expressed are however those of the author(s) only and do not necessarily reflect those of the European Union or the European Climate, Infrastructure and Environment Executive Agency (CINEA). Neither the European Union nor CINEA can be held responsible for them.</sup></sub>
