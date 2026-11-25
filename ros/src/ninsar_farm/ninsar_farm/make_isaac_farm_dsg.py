#!/usr/bin/env python3
"""Build the farm scene graph (docs/specs/farm_dsg.md) from the assets of an Isaac Sim scene.

Input is the JSON written by sim/isaac/tools/scan_isaac_assets.py (labelled prims and their
world boxes). Node kinds are the Isaac class names; an asset without a class is an obstacle.
Rows are found from the plant positions, and each crop gets one parcel: its rows' extent plus
a headland. Rows and parcels follow the rows' heading; objects keep the scan's axis-aligned
boxes and their prim path.

Usage:
  ~/isaacsim/python.sh sim/isaac/tools/scan_isaac_assets.py   # from the repo root; writes config/isaac_assets.json
  ros2 run ninsar_farm make_isaac_farm_dsg   # -> data/dsg/isaac_farm_dsg.json
  ros2 launch hydra_visualizer static_visualizer.launch.yaml \
    scene_graph:=$PWD/data/dsg/isaac_farm_dsg.json \
    visualizer_config_path:=$(ros2 pkg prefix --share ninsar_bringup)/config/farm_viz.yaml
"""
import argparse
import json
import os
import sys
from collections import defaultdict
from itertools import count

import numpy as np
from ament_index_python.packages import get_package_share_directory

from ninsar_farm import farm_dsg as fd
from ninsar_farm.farm_geojson import default_schema
from ninsar_farm.paths import data_dir

ROW_GAP = 1.0      # plants further apart than this across the row heading are in different rows [m]
HEADLAND = 2.0     # parcel margin beyond the row ends [m]


def row_heading(xy):
    """Direction rows run in [rad, 0..pi): the mean nearest-neighbour direction, axial (mod pi)."""
    d = np.linalg.norm(xy[:, None] - xy[None], axis=2)
    np.fill_diagonal(d, np.inf)
    v = xy[d.argmin(axis=1)] - xy
    theta = np.arctan2(v[:, 1], v[:, 0])
    return float(np.angle(np.exp(2j * theta).mean()) / 2) % np.pi


class Frame:
    """Planar frame along heading h: a = along the rows, b = across them."""

    def __init__(self, h):
        self.h, self.u, self.v = h, np.array([np.cos(h), np.sin(h)]), np.array([-np.sin(h), np.cos(h)])

    def to(self, xy):
        return np.stack([xy @ self.u, xy @ self.v], axis=-1)

    def back(self, ab):
        return ab[0] * self.u + ab[1] * self.v

    def half_extent(self, size):
        """Half-size, along a and b, of an axis-aligned box of `size` seen in this frame."""
        c, s = abs(np.cos(self.h)), abs(np.sin(self.h))
        return np.array([size[0] * c + size[1] * s, size[0] * s + size[1] * c]) / 2

    def inside(self, xy, lo, hi):
        ab = self.to(np.asarray(xy, dtype=float)[:2])
        return bool(np.all(ab >= lo) and np.all(ab <= hi))


def find_rows(plants, frame):
    """Split plants into rows across the heading; each row sorted along it."""
    ab = frame.to(np.array([p["center"][:2] for p in plants]))
    order = np.argsort(ab[:, 1])
    rows, current = [], [order[0]]
    for i, j in zip(order, order[1:]):
        if ab[j, 1] - ab[i, 1] > ROW_GAP:
            rows.append(current)
            current = []
        current.append(j)
    rows.append(current)
    return [[plants[k] for k in sorted(row, key=lambda k: ab[k, 0])] for row in rows]


def extent(plants, frame):
    """(lo, hi) corners, in the frame, of the plants' boxes."""
    ab = frame.to(np.array([p["center"][:2] for p in plants]))
    half = np.array([frame.half_extent(p["size"]) for p in plants])
    return (ab - half).min(axis=0), (ab + half).max(axis=0)


def oriented(frame, lo, hi, z, height):
    """(position, box) of a box with frame corners lo/hi, at height z (box centre)."""
    centre = (*frame.back((lo + hi) / 2), z)
    return centre, ((*(hi - lo), height), frame.h)


def polygon(frame, lo, hi):
    """Frame corners lo/hi as a GeoJSON polygon."""
    ring = [[round(float(v), 3) for v in frame.back(np.array(c))]
            for c in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]), (lo[0], lo[1]))]
    return {"type": "Polygon", "coordinates": [ring]}


def build(doc, schema=None):
    schema = schema or default_schema()
    f = fd.FarmGraph(schema)
    by_class = defaultdict(list)
    for a in doc["assets"]:
        by_class[a["class"] or "obstacle"].append(a)
    skipped = sorted(set(by_class) - set(schema.object_classes))
    if skipped:
        print(f"warning: classes not in the catalog are skipped: {skipped}", file=sys.stderr)
    ids = defaultdict(count)

    def new_id(prefix):
        return f"{prefix}{next(ids[prefix])}"

    def add_object(kind, a, **meta):
        return f.add(new_id(schema.types[("object", kind)]["prefix"]), fd.OBJECTS, kind, a["name"], a["center"],
                     (a["size"], 0.0), {**meta, "prim_path": a["path"]})

    # --- parcels -> rows -> plants; the farm node comes last, once its extent is known
    parcels, farm_children = [], []
    for crop in schema.crops:
        plants = by_class[crop]
        if not plants:
            continue
        frame = Frame(row_heading(np.array([p["center"][:2] for p in plants])))
        heading = round(float(np.degrees(frame.h)), 1)
        rows = find_rows(plants, frame)
        row_bs = [float(np.mean(frame.to(np.array([p["center"][:2] for p in r]))[:, 1])) for r in rows]
        row_spacing = float(np.median(np.diff(row_bs))) if len(rows) > 1 else 2.0
        ground = min(p["center"][2] - p["size"][2] / 2 for p in plants)
        top = max(p["center"][2] + p["size"][2] / 2 for p in plants)

        lo, hi = extent(plants, frame)
        lo = np.array([lo[0] - HEADLAND, row_bs[0] - row_spacing / 2])
        hi = np.array([hi[0] + HEADLAND, row_bs[-1] + row_spacing / 2])
        parcel = f.add(new_id("P"), fd.PARCELS, "parcel", f"parcel_{crop}",
                       *oriented(frame, lo, hi, ground, schema.thresholds["flat_height_m"]),
                       {"crops": [crop], "n_rows": len(rows), "n_plants": len(plants),
                        "row_spacing_m": round(row_spacing, 2), "heading_deg": heading,
                        "area_m2": round(float(np.prod(hi - lo)), 1), "geometry": polygon(frame, lo, hi)})
        parcels.append((parcel, frame, lo, hi))
        farm_children.append(parcel)

        prev_row = None
        for i, row in enumerate(rows):
            along = frame.to(np.array([p["center"][:2] for p in row]))[:, 0]
            spacing = {"plant_spacing_m": round(float(np.median(np.diff(along))), 2)} if len(row) > 1 else {}
            rlo, rhi = extent(row, frame)
            r = f.add(new_id("R"), fd.ROWS, crop, f"{crop}_{i}",
                      *oriented(frame, rlo, rhi, (ground + top) / 2, top - ground),
                      {"row_index": i, "n_plants": len(row), "length_m": round(float(along[-1] - along[0]), 2),
                       **spacing, "heading_deg": heading})
            f.link(parcel, r, "contains")
            if prev_row is not None:
                f.link(prev_row, r, "adjacent_row")
            prev_row = r

            prev_plant = None
            for j, p in enumerate(row):
                c = add_object(crop, p, row_index=j)
                f.link(r, c, "contains")
                if prev_plant is not None:
                    f.link(prev_plant, c, "next_in_row")
                prev_plant = c

    # --- other objects belong to the parcel they stand in, otherwise to the farm
    buildings, in_parcel = [], []
    for kind in schema.object_classes:
        if kind in schema.crops:
            continue
        for a in by_class[kind]:
            o = add_object(kind, a)
            if kind == "building":
                buildings.append(o)
            inside = [p for p, frame, lo, hi in parcels if frame.inside(a["center"], lo, hi)]
            if inside:
                in_parcel.append((inside[0], o))
            else:
                farm_children.append(o)

    # --- farm: spans the parcels and the buildings (not the whole terrain, nor every tree)
    corners = [np.asarray(c)[:2] for n in [p[0] for p in parcels] + buildings
               for c in f.G.get_node(fd.symbol(n)).attributes.bounding_box.corners()]
    lo, hi = np.min(corners, axis=0), np.max(corners, axis=0)
    ground = min(f.G.get_node(fd.symbol(p[0])).attributes.position[2] for p in parcels)
    size = hi - lo
    farm = f.add(new_id("F"), fd.FARM, "farm", "farm", (*(lo + hi) / 2, ground),
                 ((*size, schema.thresholds["flat_height_m"]), 0.0), {"area_m2": round(float(np.prod(size)), 1)})
    for child in farm_children:
        f.link(farm, child, "contains")
    for parcel, o in in_parcel:
        f.link(parcel, o, "contains")

    f.link_near(schema.thresholds["near_m"])
    f.G.metadata.add({"spec_version": fd.DSG_SPEC_VERSION, "site": os.path.splitext(os.path.basename(doc["source"]))[0],
                      "frame": "world", "units": "m", "source": os.path.basename(doc["source"])})
    return f.G


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("assets", nargs="?",
                    default=os.path.join(get_package_share_directory("ninsar_farm"), "config", "isaac_assets.json"),
                    help="scan_isaac_assets.py output (default: ninsar_farm's config/isaac_assets.json)")
    ap.add_argument("-o", "--output", default=str(data_dir() / "dsg" / "isaac_farm_dsg.json"),
                    help=".json (readable) or any other extension (binary)")
    ap.add_argument("-q", "--quiet", action="store_true", help="skip the report")
    args = ap.parse_args(argv)

    with open(args.assets) as fh:
        G = build(json.load(fh))
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    return fd.save_and_verify(G, args.output, args.quiet)


if __name__ == "__main__":
    sys.exit(main())
