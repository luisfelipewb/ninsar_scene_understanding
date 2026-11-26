# Docs

This folder is organized as follows.

## Architecture

[architecture.md](architecture.md): overview of the system, with diagrams

## Setup

| setup | |
|---|---|
| [ros.md](setup/ros.md) | build and test the ROS workspace, upstream pins and patches |
| [data/README.md](../data/README.md) | what goes in `data/` and where to get it |
| [isaac.md](setup/isaac.md) | Isaac Sim, only needed to generate synthetic data |

## Guides

| guide | |
|---|---|
| [run_isaac_bag.md](guides/run_isaac_bag.md) | Voxeland + perception on an Isaac Sim bag: run, save, query, gotchas |
| [object_detector.md](guides/object_detector.md) | per-frame 3D objects: how it works, parameters, limitations |
| [voxeland.md](guides/voxeland.md) | Voxeland in depth: packages, input, server, map queries |
| [hydra.md](guides/hydra.md) | Hydra scene graphs, and rendering a hand-built one in RViz |
| [farm_editor.md](guides/farm_editor.md) | the farm GeoJSON editor |
| [isaac_sim.md](guides/isaac_sim.md) | Isaac Sim: run configs, trajectories and scene tools, recording a bag |
| [bag_fix.md](guides/bag_fix.md) | robot bag tools: repair, lidar calibration, TF tuning |

## Specs

The contracts between components. Changing one side of an interface means updating its spec.

| spec | contract between |
|---|---|
| [cloud_in.md](specs/cloud_in.md) | `semantic_cloud_adapter` → `object_detector`, and through `dynamic_filter` → Voxeland server |
| [detections.md](specs/detections.md) | `object_detector` → its consumers |
| [farm_geojson.md](specs/farm_geojson.md) | farm editor → GeoJSON → `geojson_to_dsg` |
| [farm_dsg.md](specs/farm_dsg.md) | farm scene graph builders → RViz and queries |
