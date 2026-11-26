# Farm scene graph specification

Version 0.2. The structure of the farm scene graph (a `spark_dsg::DynamicSceneGraph`), for the tools
that build it and the ones that read it. It describes a small prototype: one farm, with the classes
of the Isaac Sim `short_tour` bag.

| | |
|---|---|
| Built by | `make_isaac_farm_dsg` (Isaac asset scan), `geojson_to_dsg` ([farm GeoJSON](farm_geojson.md)) |
| Read by | `hydra_visualizer` (RViz), queries |
| In code | `ninsar_farm/farm_dsg.py`: layers, builder, query helpers, and `farm_dsg verify GRAPH.json` |
| Classes | `ninsar_farm`'s `config/farm_schema.yaml` |

## 1. Layers

| Layer | Name | Prefix | Attributes class | Content | Parent |
|---|---|---|---|---|---|
| 4 | FARM | `F` | `SemanticNodeAttributes` | the farm; exactly one node | none |
| 3 | PARCELS | `P` | `SemanticNodeAttributes` | fields; they don't overlap | farm |
| 2 | ROWS | `R` | `SemanticNodeAttributes` | a line of plants of one crop | parcel |
| 1 | OBJECTS | per class (§3) | `ObjectNodeAttributes` | static things: plants, trees, buildings, … | row, parcel or farm |
| 1 / `d` | DYNAMIC | `h` | `ObjectNodeAttributes` | things that move: people | none |

Prefixes are capitals for the structure of the farm and lowercase for things.

## 2. Tree

- Every node except the farm and the DYNAMIC nodes has exactly one parent, through a `contains`
  edge. spark_dsg takes the node in the higher layer as the parent, so `get_parent()` and
  `children()` work as usual.
- A plant's parent is the row it stands in, and the row has the plant's crop.
- Any other object's parent is the parcel it stands in, or the farm when it's outside every parcel.
- A node lies inside its parcel (tolerance 0.10 m). The farm holds everything else, even outside
  its own box.

## 3. Classes

| Class | Prefix | Parent |
|---|---|---|
| `cabbage`, `grapevine`, `lemon` (the crops) | `c` | row |
| `tree` | `t` | parcel or farm |
| `fence` | `f` | parcel or farm |
| `building` | `b` | parcel or farm |
| `obstacle` (anything else to avoid) | `o` | parcel or farm |
| `landmark_d4`, `landmark_d6`, `landmark_d8`, `landmark_d10`, `landmark_d12`, `landmark_d20` | `l` | parcel or farm |
| `person` (DYNAMIC) | `h` | none |

The names are the ones perception uses (`semantic_cloud.categories`, the detections' `class_id`).
**Match classes by name**: `semantic_label` ids come from the graph's own labelspace (OBJECTS, ROWS
and DYNAMIC each have one) and mean nothing outside that graph.

## 4. Static and dynamic

OBJECTS holds what belongs in a map of the farm. Things that move on their own go only in DYNAMIC,
so a consumer of the map can leave them out by layer. DYNAMIC nodes have no parent and no edges,
and hold the latest observed pose. They don't come from a prior: both builders create the layer
empty.

The same classes are kept out of the Voxeland map: `dynamic_filter` drops their points
([cloud_in.md](cloud_in.md#dynamic-classes)). The list is `dynamic` in the catalog. `object_detector`
does detect them ([detections.md](detections.md)), but nothing fills DYNAMIC yet.

## 5. Edges

Every edge has `metadata["relation"]`. Edges are undirected. All relations but `contains` have
`weight` = planar distance between the node positions, in metres.

| Relation | Between | Meaning |
|---|---|---|
| `contains` | parent, child | the tree (§2) |
| `next_in_row` | plant, plant | consecutive plants of a row |
| `adjacent_row` | row, row | consecutive rows of a parcel |
| `near` | plant or building, any other kind of object | footprints closer than `near_m` (2.0 m) |

## 6. Attributes

spark_dsg fields on every static node: `name`, `position`, `bounding_box` (yaw only), `color`
(display), and `semantic_label` on OBJECTS and ROWS.

| Node | Metadata |
|---|---|
| all | `kind`: the class, the row's crop, `parcel` or `farm` |
| farm | `area_m2` |
| parcel | `crops`, `n_rows`, `n_plants`, `row_spacing_m`, `heading_deg`, `area_m2` |
| row | `row_index` (in the parcel, from 0), `n_plants`, `length_m`, `plant_spacing_m`, `heading_deg`, `variety` |
| plant | `row_index` (along the row, from 0), `variety` |
| person | `last_seen` (ISO 8601) |
| any, optional | `geometry` (GeoJSON geometry in the graph's frame), `prim_path` (Isaac), and free keys from the farm GeoJSON |

A value that isn't known is left out. Task state (health, growth stage, …) goes in node metadata,
not in nodes of its own.

## 7. Frame and graph metadata

- z up, metres. Bounding-box yaw is in radians and `*_deg` in degrees, both counter-clockwise
  from +x.
- Graph metadata: `spec_version` (`"0.2"`), `site`, `frame` (`world` for an Isaac scene; `map`, the
  local ENU frame, for a farm GeoJSON), `units` (`"m"`), `source` (input file name) and, from a farm
  GeoJSON, `origin` (`lat`, `lon`, `alt`). The labelspaces are where spark_dsg puts them.

## 8. Future extensions

Version 0.1 designed these, and partly built them. Its specs and code are in git at `6082b3a`.

- More classes: row supports, equipment, service points, movables, weeds, gates and walls.
- More kinds of area than parcels: yards, water, vegetation.
- Overlays, for groups that cut across parcels: irrigation sectors, management zones, no-entry
  areas. They give a node several spark_dsg parents, so `get_parent()` stops working.
- Navigation: waypoints, lanes, headlands, roads, routing around obstacles.
- Other robots and vehicles in DYNAMIC, and tracking the detected people to fill the layer.
- Updating the graph from perception: node status (expected, confirmed, missing), confidence,
  corrected boxes.
