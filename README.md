# ninsar-scene-understanding

NINSAR WP4: scene understanding for farm robots. Robots and a simulated farm feed a perception
front end and a semantic 3D map, organized as a farm scene graph that planners can query.

| folder | what | runs with |
|---|---|---|
| [`ros/`](ros/) | the colcon workspace: our ROS 2 packages, pinned upstream sources, patches | ROS 2 Jazzy, `colcon` |
| [`sim/isaac/`](sim/isaac/) | Isaac Sim scenes and tools: a sensor rig flown over a simulated farm | Isaac Sim's own Python (`~/isaacsim/python.sh`) |
| [`data/`](data/README.md) | bags, Isaac assets, farms, scene graphs, maps (local, not in git) | |
| [`docs/`](docs/README.md) | architecture, setup, guides, specs | |

## ROS package installation

```bash
source /opt/ros/jazzy/setup.bash
cd ros
vcs import src/upstream < upstream.repos && ./patches/apply.sh
rosdep install --from-paths src --ignore-src -y -r
colcon build && source install/setup.bash
```

## Quick start

Download the `short_tour` bag and its scene graph into `data/`, as described in
[data/README.md](data/README.md#getting-the-data). Then run these in two terminals, both from
`ros/`, and start the bag last: launched after it, the pipeline misses `/tf_static`.

```bash
# terminal 1: perception, Voxeland mapping and RViz
ros2 launch ninsar_bringup isaac_voxeland.launch.xml

# terminal 2: the bag
ros2 bag play ../data/bags/isaac/short_tour
```

## More information

| topic | doc |
|---|---|
| How the system fits together, with diagrams | [docs/architecture.md](docs/architecture.md) |
| ROS workspace: build, test, upstream patches | [docs/setup/ros.md](docs/setup/ros.md) |
| Isaac Sim setup | [docs/setup/isaac.md](docs/setup/isaac.md) |
| Recording your own Isaac Sim bags | [docs/guides/isaac_sim.md](docs/guides/isaac_sim.md#record-a-bag-for-the-ros-side) |
| The pipeline on the Isaac bag: launch arguments, saving and querying the map, gotchas | [docs/guides/run_isaac_bag.md](docs/guides/run_isaac_bag.md) |
| Robot bags: repair, lidar calibration, TF tuning | [docs/guides/bag_fix.md](docs/guides/bag_fix.md) |
