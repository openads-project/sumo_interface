# sumo_its_interface

This repository contains a ROS 2 package providing an interface between SUMO and perception interfaces.

## Building

Build the package using `colcon`:

```bash
colcon build --packages-select sumo_its_interface
```

## Running

After building and sourcing the workspace, run the node with:

```bash
ros2 run sumo_its_interface interface_node
```

The node starts a small SUMO simulation using `libsumo` and publishes the
positions of all vehicles as a `perception_msgs/ObjectList`. The publish
frequency can be adjusted with the `publish_frequency` parameter (default
`10.0`). Example simulation files are located in the `example/` directory.

## Continuous Integration

This repository uses the [docker-ros](https://github.com/ika-rwth-aachen/docker-ros)
GitHub action to build development and deployment images for ROS 2 Jazzy. The
workflow definition can be found in `.github/workflows/ros_ci.yml`.
Additional ROS dependencies from the
[`perception_interfaces`](https://github.com/ika-rwth-aachen/perception_interfaces)
repository are fetched via the `.repos` file. System dependencies such as SUMO
are installed through `docker/additional-debs.txt` during the image build.
The workflow builds Docker images based on `rwthika/ros2:jazzy` from the
[docker-ros-ml-images](https://github.com/ika-rwth-aachen/docker-ros-ml-images)
repository.
