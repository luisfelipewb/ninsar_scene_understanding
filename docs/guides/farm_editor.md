# Farm editor

A local web tool that draws a farm and writes it as [farm GeoJSON](../specs/farm_geojson.md).
`geojson_to_dsg` turns that file into the [farm scene graph](../specs/farm_dsg.md).

A general editor such as geojson.io can draw shapes, but doesn't know the farm's classes. This one
guides the user through the farm in steps, generates rows and plants from a few parameters, checks
the file with the importer's own code, and works offline with local imagery.

## Running

```bash
ros2 run ninsar_farm farm_editor data/farms/montoldre.geojson \
    [--imagery data/farms/imagery] [--port 8765] [--host 127.0.0.1] [--no-browser]
```

- The server creates the file when it is missing and opens the browser at
  `http://127.0.0.1:8765`.
- It binds to localhost by default. `--host 0.0.0.0` lets a tablet in the field connect.
- Saving writes `<file>.bak` before overwriting. Unsaved changes are written to
  `<file>.autosave` every 30 s.

## Components

```
ros/src/ninsar_farm/
  config/farm_schema.yaml       catalog: classes, attributes, colors, workflow steps
  ninsar_farm/farm_geojson.py   shared library (editor + importer) and CLI
  ninsar_farm/editor/
    serve.py                    Flask app + CLI
    static/index.html, style.css
    static/js/                  vanilla ES modules, no build step
    static/vendor/              Leaflet, leaflet-geoman-free, Leaflet.ImageOverlay.Rotated
```

- `farm_schema.yaml` is the single source for the UI, the validator and the graph builders. Adding
  a class or an attribute means editing that file (and the specs); its header explains the fields.
- `farm_geojson.py` also runs on its own: `ros2 run ninsar_farm farm_geojson validate FILE` (exit
  code 1 on errors) and `... farm_geojson tree FILE` (the derived tree with counts).
- Python dependencies are apt packages, declared in `ninsar_farm`'s `package.xml`. The vendor files
  are committed so the editor works offline.

## Workflow steps

The left panel lists the steps, each with a count, an issue badge and its buttons. They can be
revisited in any order.

| Step | Buttons |
|---|---|
| 1 Farm boundary | *Draw farm boundary* (disabled once one exists) |
| 2 Parcels | *Add parcel*, *Cut hole in selected parcel* |
| 3 Rows | *Generate rows…*, *Draw single row*, *Offset row…* |
| 4 Plants | *Fill rows with plants…*, *Add plant* |
| 5 Other objects | *Draw building*, *Draw fence*, *Add tree*, *Add obstacle*, *Draw obstacle area*, *Add landmark* |
| 6 Check & export | *Validate*, *Show tree*, *Export GeoJSON* |

A button starts drawing a feature of its type. When the shape is finished, the feature gets its id
and its style, and the properties panel opens.

## Map

- Base layers: Esri World Imagery, OpenStreetMap, or none (offline). Local imagery
  draws above the base layer and below every feature, with one opacity slider.
- One toggleable layer group per catalog type, styled with the catalog color. Everything is
  drawn on one canvas renderer, so 10k plants stay responsive.
- Editing (Geoman):
  - A selected polygon or line shows its vertices for dragging, snapping to other
    vertices and edges (so adjacent parcels share a boundary without overlapping).
  - A selected point gets a drag handle.
  - *Cut hole in selected parcel* draws an interior ring, for example around a pond.
- Precision:
  - The local frame is fixed when the farm boundary is drawn (`origin` = its centroid).
    `geo.js` uses the same ellipsoid formulas as `farm_geojson.Frame`.
  - The cursor readout shows ENU x/y and lat/lon.
  - *Measure* shows the distance and heading between two clicks.
  - The properties panel lists the vertices of the selected feature (up to 60). They are
    editable as x/y metres or lon/lat; lines also show their length and heading.
  - *Offset row…* copies a row at a typed perpendicular distance (positive is to the left
    of the row direction).
- Selection: click to select, shift-click to add. Clicking a feature in the issue list or
  the tree selects it and zooms to it.

## Properties panel

- The form is generated from the catalog: text or number inputs with a unit label, plus key/value
  rows for custom keys. Types with several classes have a class dropdown.
- Derived values (GeoJSON spec §6) come from the last validate call and are shown read-only.
- Multi-select edits the attributes that the selected features share, for example `variety` on every
  row of a parcel.

## Validation and tree

- *Validate* posts the collection to the server. The side panel's **Issues** tab lists the
  issues, errors first. Clicking one selects the feature and zooms to it, and the
  properties panel repeats that feature's own issues.
- Features with issues get a dotted outline: red for errors, orange for warnings. The
  dotted pattern is used by no feature type.
- Each workflow step shows a badge with its error (✕) and warning (!) counts. G1 counts
  under the farm step; unclassified features and the overall total count under *Check &
  export*.
- Validation also runs on save. The *live* checkbox validates 1 s after each change and is
  remembered per browser. Saving never blocks. A result computed before a newer edit stays
  marked *out of date*.
- The **Tree** tab (or *Show tree*) shows farm → parcels → rows → objects with counts, then the
  features outside the farm, and the ones that are not in the tree (invalid or unclassified).
  It's the quickest way to check that every plant landed in the right row.

## Import, export, history

- *Import* merges a GeoJSON file. Features of an unknown type (from geojson.io or QGIS,
  or from an older file) are *unclassified* until the user assigns a type. They stay in the file
  and are left out of the scene graph. Ids that clash with existing
  ones are reassigned.
- *Export* downloads the current collection. *Save* writes the working file through the
  server.
- Undo/redo (↶ ↷, Ctrl+Z, Ctrl+Shift+Z or Ctrl+Y) keeps the last 200 steps.
  - Each step records the inverse of its changes, not a copy of the farm.
  - A generator's *Apply*, including the features it replaces, is one step.
  - Undo never hands ids back: `next_id` only grows.
- A warning appears when the page is closed with unsaved changes.

## Generators

A generator opens as a dialog over the map and works on the selection. With no fitting
selection it asks for a click on the target. Every parameter change asks the server for a new
preview, drawn as dashed orange shapes. *Apply* commits it; Esc or *Cancel* discards it.

| Generator | Target | Inputs | Output |
|---|---|---|---|
| rows | a parcel (or a selected row's parcel) | crop; variety; direction: along the longest edge, along an edge clicked on the map (shown in cyan), or a typed `heading_deg`; reverse; `row_spacing_m`; `headland_m`; first-row offset from the parcel side (default: half a spacing); max rows | parallel row axes clipped to the parcel and trimmed by `headland_m` at both ends. Rows shorter than 1 m are dropped. `row_spacing_m` and `headland_m` are written to the parcel |
| plants | selected rows and/or parcels (a parcel stands for its rows) | `plant_spacing_m`; start offset; end margin | one plant of the row's crop every `plant_spacing_m` along each axis. `plant_spacing_m` is written to each row |
| offset | a row | distance; copies | parallel copies of the row (positive distance: to the left of its direction) |

- When the target already has rows (or plants), the dialog offers to replace them, which is on by
  default. Replacing rows also removes the plants on them.
- The server rejects spacings that are not positive and parameters that would create
  more than 200,000 features. The error is shown in the dialog.

## Server API

| Method and path | Body → response |
|---|---|
| `GET /`, `GET /static/*` | UI |
| `GET /api/schema` | → catalog as JSON |
| `GET /api/farm` | → working FeatureCollection |
| `PUT /api/farm` | FeatureCollection → `{saved: true, issues}` |
| `GET`, `POST /api/autosave` | the autosaved FeatureCollection |
| `POST /api/validate` | FeatureCollection → `{issues, derived}` |
| `POST /api/generate/rows` | `{fc, parcel_id, params}` → `{features, updates, existing, stats}` |
| `POST /api/generate/plants` | `{fc, target_ids, params}` → `{features, updates, existing, stats}` |
| `POST /api/generate/offset` | `{fc, row_id, params}` → `{features, updates, existing, stats}` |
| `GET /api/imagery` | → list of images found in `--imagery` |
| `GET /imagery/<path>` | image or tile file |

The client assigns ids when it commits generated features, so preview and cancel leave
`next_id` unchanged.

## Local imagery

The server scans `--imagery DIR` for two forms of imagery.

- **Image with sidecar**: `name.png` or `name.jpg` next to `name.json`:

  ```json
  {"label": "Isaac top-down", "frame": "enu",
   "origin": {"lat": 46.33742, "lon": 3.43398, "alt": 250.0},
   "corners": {"topleft": [-150.0, 120.0], "topright": [150.0, 120.0], "bottomleft": [-150.0, -180.0]}}
  ```

  `frame` is `wgs84` (corners as `[lon, lat]`) or `enu` (corners as `[x, y]` in metres
  around `origin`). An Isaac top-down render uses `enu`. The three corners allow rotation
  (`Leaflet.ImageOverlay.Rotated`). The optional `opacity` defaults to 0.8. A sidecar that
  cannot be read is reported in the status bar, not ignored silently.
- **XYZ tile directory**: `name/{z}/{x}/{y}.png` (for example from `gdal2tiles.py`) with
  `name/tiles.json` holding `{"label", "min_zoom", "max_zoom"}`. Use this for large drone
  orthomosaics.

## Planned: precision check against Isaac

Goal: measure how precisely a farm described in the editor matches a known scene.

1. In `sim/isaac`, add a tool that renders an orthographic top-down image of the
   scene. It writes the PNG and its `enu` sidecar (above): the corners are the camera
   footprint in scene metres. The origin is an arbitrary fixed point (for example the
   Montoldre site), so the scene also lines up with satellite imagery.
2. Load the render with `--imagery`, draw the parcels over the cabbage, grapevine and
   lemon blocks, and generate rows and plants.
3. Compare the generated plant positions in ENU with the crop centers in
   `ninsar_farm` `config/isaac_assets.json` (nearest neighbour). Target: mean error below 0.2 m.

Everything the editor needs is in place: `enu` overlays, typed x/y, Measure and the
generators. Only the render tool and the comparison script are missing.
