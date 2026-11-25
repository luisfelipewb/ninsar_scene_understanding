#!/usr/bin/env python3
"""Build the farm scene graph (docs/specs/farm_dsg.md) from a farm GeoJSON
(docs/specs/farm_geojson.md), as written by the farm editor.

The file is validated first (farm_geojson.check); a file with errors is refused. The tree,
ordering and measures come from farm_geojson.FarmIndex; this script turns them into a graph.

Usage:
  ros2 run ninsar_farm geojson_to_dsg FILE.geojson [-o OUT]
      # -> data/dsg/<site>_dsg.json; exit 1 if the file is refused or the graph breaks a spec rule
  ros2 launch hydra_visualizer static_visualizer.launch.yaml \
    scene_graph:=$PWD/data/dsg/<site>_dsg.json \
    visualizer_config_path:=$(ros2 pkg prefix --share ninsar_bringup)/config/farm_viz.yaml
"""
import argparse
import math
import os
import sys

import numpy as np
import shapely

from ninsar_farm import farm_dsg as fd
from ninsar_farm import farm_geojson as fg
from ninsar_farm.paths import data_dir

GRAPH_LAYER = {"farm": fd.FARM, "parcel": fd.PARCELS, "row": fd.ROWS, "object": fd.OBJECTS}


class ImportRefused(Exception):
    def __init__(self, issues):
        self.issues = issues
        n = sum(i.level == "error" for i in issues)
        super().__init__(f"the file has {n} validation errors")


def round_coords(coords, nd=3):
    if isinstance(coords, (int, float)):
        return round(float(coords), nd)
    return [round_coords(c, nd) for c in coords]


def enu_geometry(geom):
    """Shapely geometry (ENU) -> GeoJSON geometry dict, coordinates rounded to 1 mm."""
    m = shapely.geometry.mapping(geom)
    return {"type": m["type"], "coordinates": round_coords(m["coordinates"])}


def oriented_box(geom, size):
    """(centre xy, (long, short), yaw) of the minimum rotated rectangle of a geometry.

    A Point gets the class default box, axis-aligned. A short side below the default's smaller
    horizontal size (a straight line, a thin polygon) is raised to it."""
    if geom.geom_type == "Point":
        return (geom.x, geom.y), (size[0], size[1]), 0.0
    rect = geom.minimum_rotated_rectangle
    if rect.geom_type == "Polygon":
        c = np.asarray(rect.exterior.coords)[:3]
        e1, e2 = c[1] - c[0], c[2] - c[1]
        if np.linalg.norm(e1) < np.linalg.norm(e2):
            e1, e2 = e2, e1
        long_, short = float(np.linalg.norm(e1)), float(np.linalg.norm(e2))
        centre = rect.centroid
    else:  # collinear geometry: the rectangle degenerates to a segment
        c = np.asarray(rect.coords)
        e1 = c[-1] - c[0]
        long_, short = float(np.linalg.norm(e1)), 0.0
        centre = rect.interpolate(0.5, normalized=True)
    yaw = math.atan2(e1[1], e1[0]) % math.pi
    return (centre.x, centre.y), (long_, max(short, min(size[0], size[1]))), yaw


def plants_of(idx, row_id):
    """Plants of a row, in order."""
    return sorted(idx.derived[row_id].get("children", []), key=lambda k: idx.derived[k]["row_index"])


def rows_of(idx, parcel_id):
    """Rows of a parcel, in order."""
    rows = [k for k in idx.derived[parcel_id].get("children", []) if idx.nodes[k].layer == "row"]
    return sorted(rows, key=lambda r: idx.derived[r]["row_index"])


def node_metadata(idx, n):
    d = idx.derived[n.id]
    m = {k: v for k, v in n.props.items() if k not in ("layer", "kind", "name")}
    m.update({k: d[k] for k in n.spec["derived"] if k in d})
    if n.geom.geom_type != "Point":
        m["geometry"] = enu_geometry(n.geom)
    if n.layer == "parcel" and "row_spacing_m" not in m and n.id in idx.spacing:
        m["row_spacing_m"] = round(idx.spacing[n.id], 3)
    if n.layer == "row" and "plant_spacing_m" not in m and d["n_plants"] > 1:
        along = [n.geom.project(idx.nodes[p].geom) for p in plants_of(idx, n.id)]
        m["plant_spacing_m"] = round(float(np.median(np.diff(along))), 3)
    if n.is_plant and "variety" not in m and idx.nodes[d["parent"]].props.get("variety"):
        m["variety"] = idx.nodes[d["parent"]].props["variety"]
    return m


def add_node(f, idx, n):
    flat = n.layer in ("farm", "parcel")
    size = (0.0, 0.0, idx.th["flat_height_m"]) if flat else idx.schema.default_size_m[n.kind]
    centre, dims, yaw = oriented_box(n.geom, size)
    if n.layer == "row":  # the axis joins plant centres; the box covers the plants
        dims = (dims[0] + size[0], max(dims[1], size[1]))
    z = size[2] / 2
    f.add(n.id, GRAPH_LAYER[n.layer], n.kind, n.props.get("name") or n.id, (*idx.derived[n.id]["position"], z),
          ((*dims, size[2]), yaw, (*centre, z)), node_metadata(idx, n))


def build(fc, schema=None, source=""):
    """(graph, issues). Raises ImportRefused when the file has validation errors."""
    schema = schema or fg.default_schema()
    issues, idx = fg.check(fc, schema)
    if any(i.level == "error" for i in issues):
        raise ImportRefused(issues)
    if not fc.get("origin"):
        issues.append(fg.Issue(None, "warning", "import", "no origin in the file; the farm centroid is used"))

    f = fd.FarmGraph(schema)
    order = sorted(idx.nodes, key=lambda fid: fg.sort_key({"id": fid, "properties": idx.nodes[fid].props}))
    for fid in order:
        add_node(f, idx, idx.nodes[fid])
    for fid in order:
        if idx.derived[fid].get("parent"):
            f.link(idx.derived[fid]["parent"], fid, "contains")
    for fid in order:
        layer = idx.nodes[fid].layer
        seq, rel = ((plants_of(idx, fid), "next_in_row") if layer == "row" else
                    (rows_of(idx, fid), "adjacent_row") if layer == "parcel" else ([], None))
        for a, b in zip(seq, seq[1:]):
            f.link(a, b, rel)
    f.link_near(idx.th["near_m"])
    f.G.metadata.add({"spec_version": fd.DSG_SPEC_VERSION, "site": fc.get("site", ""), "frame": "map", "units": "m",
                      "source": source, "origin": idx.frame.origin()})
    return f.G, issues


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", help="farm GeoJSON file")
    ap.add_argument("-o", "--output", help="graph file: .json (readable) or any other extension (binary); "
                                           "default data/dsg/<site>_dsg.json")
    ap.add_argument("-q", "--quiet", action="store_true", help="skip the report")
    args = ap.parse_args(argv)

    fc = fg.load(args.file)
    try:
        G, issues = build(fc, source=os.path.basename(args.file))
        refused = None
    except ImportRefused as e:
        issues, refused = e.issues, e
    for i in issues:
        print(f"{i.level:7s} {i.rule:6s} {i.id or '-':8s} {i.message}")
    if refused:
        print(f"refused: {refused}", file=sys.stderr)
        return 1
    stem = fc.get("site") or os.path.splitext(os.path.basename(args.file))[0]
    output = args.output or str(data_dir() / "dsg" / f"{stem}_dsg.json")
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    return fd.save_and_verify(G, output, args.quiet)


if __name__ == "__main__":
    sys.exit(main())
