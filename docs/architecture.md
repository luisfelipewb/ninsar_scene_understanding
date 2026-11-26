# Architecture

From a farm description to a scene graph of the farm, shown in RViz and open to queries.

![The big picture](diagrams/png/0_big_picture.png)

1. **Prior knowledge.** A farm manager draws the farm (parcels, rows, plants, buildings) in the farm
   editor over satellite or orthophoto imagery. The editor saves a farm GeoJSON, and
   `geojson_to_dsg` builds the farm scene graph from it. For the Isaac scene,
   `make_isaac_farm_dsg` builds the same kind of graph from the scene's assets.
2. **Simulation and robots.** Isaac Sim flies a sensor rig (2× ZED X + Ouster OS1) over a
   simulated farm and publishes the same ROS 2 interface a real robot has: RGB, depth,
   camera_info, a label image with its labels JSON, and TF. Recordings go to `data/bags/`.
3. **Perception front end.** `semantic_cloud_adapter` turns depth and labels into the semantic
   cloud `semantic_cloud`. `object_detector` turns each frame into 3D objects, people included.
   `dynamic_filter` drops the people from the cloud, and the Voxeland server integrates the rest
   (`cloud_in`) into a semantic voxel map. In simulation the labels are ground truth; on robots
   they'll come from a segmentation model.
4. **Farm scene graph.** A spark_dsg graph: farm → parcels → rows → objects, plus a separate
   dynamic layer for people, empty for now. RViz shows it next to the voxel map, `farm_dsg` checks
   and queries it, and `voxel_query` queries the map. Updating the graph from perception is future
   work.

## Where each part lives

| part | package / folder |
|---|---|
| farm editor, GeoJSON, scene graph builders and queries | `ros/src/ninsar_farm` |
| `semantic_cloud_adapter`, `object_detector`, `dynamic_filter` | `ros/src/ninsar_perception` |
| Voxeland config, `voxel_query`, `tf_to_pose_cov` | `ros/src/ninsar_mapping` |
| system launch files, rviz, per-scenario configs | `ros/src/ninsar_bringup` |
| robot bag repair, lidar calibration, TF tuning | `ros/src/ninsar_bag_fix`, `ninsar_lidar_calib`, `ninsar_tf_tools` |
| Voxeland, Hydra, spark_dsg and their dependencies | `ros/src/upstream` (pinned in `ros/upstream.repos`) |
| Isaac Sim scenes and tools | `sim/isaac` (assets through `sim/isaac/assets` → `data/assets`) |
| bags, assets, farms, scene graphs, maps | `data/` |

![Repositories at a glance](diagrams/png/8_repositories_simple.png)

## Isaac Sim and ROS

Isaac Sim and the ROS workspace run under different Pythons and share no code. They meet in
three places, and a change on one side has to keep these working:

| interface | Isaac side (`sim/isaac`) | ROS side (`ros/`) |
|---|---|---|
| **Bag topics** | `run_scene.py` publishes, `ros2 bag record` writes to `data/bags/isaac/` | `ninsar_bringup` `isaac_voxeland.launch` reads `/clock`, `/tf`, `/tf_static` and `/sensor_rig/front_camera/{rgb, depth, camera_info, semantic_segmentation, semantic_labels}` |
| **Frames** | world prim → `base_link` → `sensor_rig` → `zed_x_front` → `front_left_camera_optical_link` (frame names are prim names) | the adapter's `output_frame` (`zed_x_front`) and the scene graph's `frame_id: world` |
| **Labels** | semantic class names on the prims; `semantic_labels` JSON maps image ids to names per frame | `config/isaac/semantic_cloud_adapter.yaml` `categories` (by name; ids are only a fallback) |
| **Assets list** | `tools/scan_isaac_assets.py` writes `ros/src/ninsar_farm/config/isaac_assets.json` | `ros2 run ninsar_farm make_isaac_farm_dsg` builds the ground-truth scene graph from it |

## Interfaces

The specs are the contracts between these parts:

- [cloud_in.md](specs/cloud_in.md): the semantic cloud from the adapter to the
  detector and, without people, to the Voxeland server.
- [detections.md](specs/detections.md): the detector's output.
- [farm_geojson.md](specs/farm_geojson.md): the farm description the editor writes.
- [farm_dsg.md](specs/farm_dsg.md): the farm scene graph.

## Diagram pages

Every page of [diagrams/ninsar_overview.drawio](diagrams/ninsar_overview.drawio), exported:

| page | |
|---|---|
| [0 Big picture](diagrams/png/0_big_picture.png) | the whole system (above) |
| [1 Farm editor](diagrams/png/1_farm_editor.png) | drawing the farm prior |
| [2 GeoJSON → DSG](diagrams/png/2_geojson_dsg.png) | building the scene graph from the prior |
| [3 Isaac Sim](diagrams/png/3_isaac_sim.png) | the simulated sensor rig and scene |
| [4 Perception front end](diagrams/png/4_perception_front_end.png) | depth + labels → `semantic_cloud` → objects and map |
| [5 DSG update (planned)](diagrams/png/5_dsg_update_planned.png) | keeping the graph up to date from perception |
| [6 Query & metadata](diagrams/png/6_query_metadata.png) | querying the graph and attaching metadata |
| [7 Repositories](diagrams/png/7_repositories.png) | this repo's layout in detail |
| [8 Repositories (simple)](diagrams/png/8_repositories_simple.png) | the same at a glance |
