# ninsar_perception

The NINSAR perception front end, from camera images to per-frame 3D objects.

- `semantic_cloud_adapter` (Python) turns an organized depth cloud, a label image and its labels
  JSON into the semantic cloud `semantic_cloud` (`segmentation_msgs/SemanticPointCloud`), the input
  of the two nodes below.
- `object_detector` (C++, PCL) turns each `semantic_cloud` into per-frame 3D objects. Ground is skipped,
  and every other class goes through VoxelGrid and Euclidean clustering, with a gravity-aligned
  yaw box per cluster. The results are published in the sensor frame as
  `vision_msgs/Detection3DArray` (detection list, people included), a `MarkerArray` (RViz) and a debug
  cluster cloud.
- `dynamic_filter` (C++) drops the points of the classes that move (people) and publishes the rest on
  `cloud_in`, the Voxeland server's input, so that people don't end up in the map.

| path | |
|---|---|
| `ninsar_perception/semantic_cloud_adapter.py` | the adapter node |
| `ninsar_perception/seg_label_colorizer.py` | debug node: colours a label image by class name for Foxglove/RViz |
| `src/object_detector_node.cpp` | the detector node |
| `src/dynamic_filter_node.cpp` | the filter node |
| `include/ninsar_perception/dynamic_filter.hpp`, `src/dynamic_filter.cpp` | pure code: which points are dynamic, and removing them |
| `include/ninsar_perception/clustering.hpp`, `src/clustering.cpp` | pure code: instance table decoding, class split, clustering, boxes, frames |
| `test/` | gtests and pytest (`colcon test --packages-select ninsar_perception`) |

The `cloud_in` contract: [docs/specs/cloud_in.md](../../../docs/specs/cloud_in.md). The
detector's output format: [docs/specs/detections.md](../../../docs/specs/detections.md); its
parameters and limitations:
[docs/guides/object_detector.md](../../../docs/guides/object_detector.md). All three nodes are launched
and configured for a scenario from `ninsar_bringup` (`launch/isaac_voxeland.launch.yaml`,
`config/isaac/`).
