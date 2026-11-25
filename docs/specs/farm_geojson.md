# Farm GeoJSON specification

Version 0.2. The file that describes a farm. The [farm editor](../guides/farm_editor.md) writes it,
and `geojson_to_dsg` builds the [farm scene graph](farm_dsg.md) from it.

The file stores **geometry and intrinsic attributes only**. Parents, order, counts and measures are
derived on import (§6).

## 1. File

An RFC 7946 `FeatureCollection` in UTF-8, with the extension `.geojson`. One file is one farm.

## 2. Collection members

| Key | Type | Required | Meaning |
|---|---|---|---|
| `farm_geojson` | string | yes | version of this spec, `"0.2"` |
| `site` | string | yes | site name |
| `origin` | object | yes | `{lat, lon, alt}` of the `map` frame. Set once, never moved |
| `next_id` | object | yes | next free number per id prefix, e.g. `{"c": 452, "R": 31}` (§4.1) |
| `imagery` | list | no | background images used while editing; ignored by the importer |

Some tools drop these members (QGIS, for example). Without `origin`, the importer uses the centroid
of the farm polygon and warns. Without `next_id`, the numbers are recomputed from the ids.

## 3. Coordinates and frame

- Positions are WGS84 `[lon, lat]` with 8 decimals (about 1 mm). Heights are not described.
- The `map` frame is local ENU in metres, z up, at `origin` (geodetic → ECEF → ENU on the WGS84
  ellipsoid). The rules in §5 and everything in §6 are computed in this frame.
- Polygons may have holes. Multi-geometries are not allowed: one feature is one node.
- A row's first vertex is the row start.
- Angles (`*_deg`) are in degrees, counter-clockwise from east, in [0, 360).

## 4. Features

### 4.1 Members

| Member | Required | Meaning |
|---|---|---|
| `id` | yes | `<prefix><n>`, e.g. `P3`, `c451`. Becomes the spark_dsg `NodeSymbol(prefix, n)` |
| `properties.layer` | yes | `farm`, `parcel`, `row` or `object` |
| `properties.kind` | yes | `farm`, `parcel`, the row's crop, or the object's class |
| `properties.name` | no | display name |
| `properties.description` | no | free text |

- Ids are unique. Assigning one increments `next_id[prefix]`, and a deleted id is never reused.
- Other keys are allowed and copied into node metadata, except the derived ones: `geometry`,
  `parent`, `row_index`, `n_rows`, `n_plants`, `length_m`, `heading_deg`, `area_m2`, `crops`,
  `position`, `bounding_box`.

### 4.2 Types

Classes and prefixes are those of the scene graph ([farm_dsg.md](farm_dsg.md) §1 and §3). Required
attributes are in **bold**.

| `layer` | `kind` | Geometry | Attributes |
|---|---|---|---|
| `farm` | `farm` | Polygon | **`name`** |
| `parcel` | `parcel` | Polygon | `row_spacing_m`, `headland_m` |
| `row` | a crop | LineString | `variety`, `plant_spacing_m` |
| `object` | a crop | Point | `variety` |
| `object` | `tree`, `landmark_*` | Point | |
| `object` | `fence` | LineString | |
| `object` | `building` | Polygon | |
| `object` | `obstacle` | Point or Polygon | |

A feature of any other type is ignored with a warning and stays in the file. Dynamic classes
(`person`) are not part of a farm file.

## 5. Validation

The importer refuses a file with errors. The editor checks the same rules with the same code
(`ninsar_farm/farm_geojson.py`).

- **G1** exactly one valid `farm` feature.
- **G2** ids are unique, match `<prefix><n>` with the prefix of their type, and `n < next_id[prefix]`.
- **G3** the geometry type is allowed for the feature's type. *Warning:* unknown `layer`/`kind`.
- **G4** the geometry is valid: OGC-valid polygons, lines with two distinct vertices that don't cross
  themselves.
- **G5** required attributes are present, types are right, and lengths are positive.
- **G6** no derived keys (§4.1).
- **G7** every feature lies inside the farm polygon.
- **G8** parcels don't overlap.
- **G9** every row lies inside one parcel.
- **G10** every plant is on a row (§6) of its own crop.
- **G11** rows of a parcel don't cross each other.

Tolerances (`config/farm_schema.yaml`): `contain_tol_m` 0.10 for containment, `overlap_tol_m` 0.05
for G8.

## 6. Derived on import

| Value | Rule |
|---|---|
| parent of a row or object | the parcel that contains its whole geometry, else the farm |
| parent of a plant | the nearest row of its parcel, at most half the row spacing away |
| row spacing | the parcel's `row_spacing_m`, else the median gap between its rows. A single row reaches `row_half_width_m` (0.5 m) |
| row `row_index` | rows of a parcel sorted along the parcel normal (heading + 90°), from 0 |
| plant `row_index` | plants of a row sorted from the row start, from 0 |
| plant `variety` | the row's, when the plant has none |
| row `plant_spacing_m` | the median gap between its plants, when not given |
| `heading_deg` | row: first to last vertex. Parcel: mean of its rows, mod 180° |
| `length_m`, `n_plants`, `n_rows`, `crops`, `area_m2` | measured or counted |
| `position` | Point: itself. LineString: its midpoint. Polygon: its centroid. z = half the box height |
| `bounding_box` | Point: the class's default box. LineString, Polygon: minimum rotated rectangle. Height: the class's default |
| `geometry` metadata | the geometry in `map`, for lines and polygons |

## 7. Example

```json
{
  "type": "FeatureCollection",
  "farm_geojson": "0.2",
  "site": "montoldre",
  "origin": {"lat": 46.33742, "lon": 3.43398, "alt": 250.0},
  "next_id": {"F": 1, "P": 1, "R": 1, "c": 2, "t": 1},
  "features": [
    {"type": "Feature", "id": "F0",
     "properties": {"layer": "farm", "kind": "farm", "name": "Montoldre"},
     "geometry": {"type": "Polygon", "coordinates": [[[3.4330, 46.3370], [3.4350, 46.3370],
                  [3.4350, 46.3380], [3.4330, 46.3380], [3.4330, 46.3370]]]}},
    {"type": "Feature", "id": "P0",
     "properties": {"layer": "parcel", "kind": "parcel", "name": "North vines",
                    "row_spacing_m": 2.5, "headland_m": 6.0},
     "geometry": {"type": "Polygon", "coordinates": [[[3.4332, 46.3372], [3.4340, 46.3372],
                  [3.4340, 46.3378], [3.4332, 46.3378], [3.4332, 46.3372]]]}},
    {"type": "Feature", "id": "R0",
     "properties": {"layer": "row", "kind": "grapevine", "variety": "gamay", "plant_spacing_m": 1.0},
     "geometry": {"type": "LineString", "coordinates": [[3.43328, 46.33728], [3.43392, 46.33728]]}},
    {"type": "Feature", "id": "c0",
     "properties": {"layer": "object", "kind": "grapevine"},
     "geometry": {"type": "Point", "coordinates": [3.43328, 46.33728]}},
    {"type": "Feature", "id": "c1",
     "properties": {"layer": "object", "kind": "grapevine"},
     "geometry": {"type": "Point", "coordinates": [3.43329301, 46.33728]}},
    {"type": "Feature", "id": "t0",
     "properties": {"layer": "object", "kind": "tree"},
     "geometry": {"type": "Point", "coordinates": [3.4348, 46.3378]}}
  ]
}
```
