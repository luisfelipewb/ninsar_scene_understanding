# ninsar_bringup

System launch files and the configs that are specific to one scenario. Node defaults live in the
node's own package; this package only says which nodes run together and how they're set up for a
given robot or simulator.

| path | |
|---|---|
| `launch/isaac_voxeland.launch.yaml` | Voxeland + perception on an Isaac Sim bag |
| `config/isaac/` | Isaac-specific params: `semantic_cloud_adapter.yaml`, `dynamic_filter.yaml`, `object_detector.yaml` |
| `config/farm_viz.yaml` | hydra_visualizer renderer config for farm scene graphs |
| `rviz/` | rviz configs for the launch files |

```bash
ros2 launch ninsar_bringup isaac_voxeland.launch.yaml
```
