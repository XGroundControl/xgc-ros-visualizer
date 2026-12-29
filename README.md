# ROS 1 visualizer

Display one or more robot models in ROS Noetic. Each display instance
has its own membership, robot profiles and publication rates.

## Start a local server

Source the ROS environment and configure the signed package archive first.

```sh
sudo apt install ros-noetic-xgc-ros-visualizer
rospack find xgc2_ros_visualizer
export ROS_HOME="$(mktemp -d)" ROS_IP=127.0.0.1
export ROS_LOG_DIR="$ROS_HOME/log"
mkdir -p "$ROS_LOG_DIR"
rosrun xgc2_ros_visualizer xgc2_ros_visualizer_node --socket-path "$ROS_HOME/display.sock"
```

Use the [HTTP interface](docs/visualization-v1.md) to create a display
instance. The ROS master and input topics may appear after startup.

## Robot models

The runtime packages supply the meshes and URDFs. The FS150 renderer
reads each selected model during initialization and reuses the resolved
geometry for all frames. Its fixed visual joints encode no spin. Only
the FS150 animation assigns opposite spin to rotor pairs 0–1 and 2–3.
This convention has no effect on flight dynamics.

The source is distributed under [MIT](LICENSE). Binary packages also
carry the Eclipse Zenoh and zenoh-c notices and license texts.
