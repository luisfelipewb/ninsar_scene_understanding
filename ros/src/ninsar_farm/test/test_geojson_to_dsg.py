"""Tests for ninsar_farm/geojson_to_dsg.py and ninsar_farm/farm_dsg.py on test/data/mini_farm.geojson."""
import copy
import math
import os
from collections import Counter

import numpy as np
import pytest
import spark_dsg as dsg
from shapely.geometry import LineString, box, shape

from ninsar_farm import farm_dsg as fd
from ninsar_farm import farm_geojson as fg
from ninsar_farm import geojson_to_dsg as g2d

MINI_FARM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "mini_farm.geojson")


@pytest.fixture(scope="module")
def fc():
    return fg.load(MINI_FARM)


@pytest.fixture(scope="module")
def idx(fc):
    return fg.check(fc)[1]


@pytest.fixture(scope="module")
def G(fc):
    return g2d.build(fc, source="mini_farm.geojson")[0]


def relations(G):
    return Counter(fd.relation(e) for e in G.edges)


def attrs(G, u):
    return G.get_node(fd.symbol(u)).attributes


def add(fc, geom, **props):
    """Append a feature given in ENU metres; returns its id."""
    spec = fg.default_schema().type_of(props)
    fid = fg.new_id(fc, spec["prefix"] if spec else "x")
    fc["features"].append({"type": "Feature", "id": fid, "properties": props,
                           "geometry": fg.to_geojson(geom, fg.frame_of(fc))})
    return fid


def edge(rel):
    info = dsg.EdgeAttributes()
    info.metadata.set({"relation": rel})
    return info


def add_node(G, sym, kind, label, partition=0):
    a = dsg.ObjectNodeAttributes()
    a.semantic_label = label
    a.metadata.set({"kind": kind})
    assert G.add_node(fd.OBJECTS, fd.symbol(sym), a, partition)


def violated(G):
    return {(v.rule, v.uid) for v in fd.verify(G)}


# --- structure ---------------------------------------------------------------------------

def test_graph_meets_the_spec(G):
    assert fd.verify(G) == []


def test_node_and_edge_counts(G):
    counts = {name: (G.get_layer(l, p) if p else G.get_layer(l)).num_nodes() for (l, p), name in fd.LAYERS.items()}
    assert counts == {"FARM": 1, "PARCELS": 3, "ROWS": 24, "OBJECTS": 273, "DYNAMIC": 0}
    rel = relations(G)
    assert set(rel) == {"contains", "next_in_row", "adjacent_row", "near"}
    assert (rel["contains"], rel["next_in_row"], rel["adjacent_row"]) == (300, 244, 21)


def test_every_feature_is_a_node_with_its_id(G, idx):
    for fid, n in idx.nodes.items():
        node = G.get_node(dsg.NodeSymbol(*fg.parse_id(fid)))
        assert fd.layer_key(node) == (g2d.GRAPH_LAYER[n.layer], 0)
        assert fd.meta(node.attributes)["kind"] == n.kind


def test_tree_is_the_derived_tree_also_for_spark_dsg(G, idx):
    for fid in idx.nodes:
        expected = idx.derived[fid].get("parent")
        assert fd.parent(G, fid) == expected, fid
        node = G.get_node(fd.symbol(fid))
        assert node.has_parent() == (expected is not None)
        assert expected is None or fd.uid(node.get_parent()) == expected
    assert fd.lineage(G, "c0") == idx.lineage("c0") == ["R0", "P0", "F0"]
    assert len(fd.descendants(G, "P0")) == 8 + 8 * 17


def test_near_joins_plants_or_buildings_to_other_objects(G):
    assert len(fd.neighbours(G, "l0", "near")) == 2  # the plants on both sides of the lane
    kinds = [{fd.meta(attrs(G, n))["kind"] for n in (e.source, e.target)} for e in G.edges if fd.relation(e) == "near"]
    assert kinds and all(len(k) == 2 and k & {"cabbage", "grapevine", "lemon", "building"} for k in kinds)


# --- node attributes ---------------------------------------------------------------------

def test_row_and_parcel_metadata(G, idx):
    p2 = fd.meta(attrs(G, "P2"))
    assert p2["heading_deg"] == pytest.approx(30.0) and p2["crops"] == ["lemon"]
    assert (p2["n_rows"], p2["n_plants"], p2["row_spacing_m"]) == (6, 42, 5.0)
    for r in idx.derived["P2"]["children"]:
        R = attrs(G, r).bounding_box.world_R_center
        assert math.atan2(R[1, 0], R[0, 0]) % math.pi == pytest.approx(math.radians(30.0), abs=1e-3)
    r0 = fd.meta(attrs(G, "R0"))
    assert (r0["kind"], r0["row_index"], r0["n_plants"]) == ("grapevine", 0, 17)
    assert r0["plant_spacing_m"] == pytest.approx(2.0, abs=1e-3)
    assert all(fd.meta(attrs(G, c))["variety"] == "gamay" for c in fd.children(G, "R0"))
    assert "geometry" in r0 and "geometry" not in fd.meta(attrs(G, "c0"))


def test_boxes_and_labels(G, idx):
    schema = fg.default_schema()
    c0 = attrs(G, "c0")
    assert np.allclose(c0.bounding_box.dimensions, schema.default_size_m["grapevine"])
    assert c0.position[2] == pytest.approx(schema.default_size_m["grapevine"][2] / 2)
    assert G.get_labelspace(fd.OBJECTS, 0).labels_to_names[c0.semantic_label] == "grapevine"
    assert set(G.get_labelspace(fd.ROWS, 0).labels_to_names.values()) == set(schema.crops)
    assert G.get_labelspace(fd.OBJECTS, ord(fd.DYNAMIC)).labels_to_names == {0: "person"}
    b0 = attrs(G, "b0").bounding_box
    assert b0.dimensions[0] * b0.dimensions[1] == pytest.approx(idx.nodes["b0"].geom.minimum_rotated_rectangle.area,
                                                                rel=1e-3)
    assert b0.dimensions[2] == pytest.approx(schema.default_size_m["building"][2])


def test_footprint_from_geometry_or_box(G, idx):
    assert fd.footprint(attrs(G, "P1")).hausdorff_distance(idx.nodes["P1"].geom) < 1e-3  # rounded to 1 mm
    assert fd.footprint(attrs(G, "c0")).area == pytest.approx(0.6 * 0.6)
    assert shape(fd.meta(attrs(G, "f0"))["geometry"]).geom_type == "LineString"


# --- refusal, output, determinism --------------------------------------------------------

def test_file_with_errors_is_refused(tmp_path):
    fc = fg.load(MINI_FARM)
    fc["features"] = [f for f in fc["features"] if f["id"] != "F0"]  # G1
    with pytest.raises(g2d.ImportRefused):
        g2d.build(fc)
    path, out = tmp_path / "bad.geojson", tmp_path / "bad_dsg.json"
    fg.save(str(path), fc)
    assert g2d.main([str(path), "-o", str(out), "-q"]) == 1
    assert not out.exists()


def test_unknown_features_are_left_out_with_a_warning(G):
    fc = fg.load(MINI_FARM)
    add(fc, LineString([(0, 0), (5, 5)]), layer="navigation", kind="road")
    add(fc, box(-5, 20, 5, 30), layer="area", kind="yard")
    H, issues = g2d.build(fc)
    assert [(i.level, i.rule) for i in issues] == [("warning", "G3")] * 2
    assert (H.num_nodes(), H.num_edges()) == (G.num_nodes(), G.num_edges())


def test_cli_output_round_trip(tmp_path, G):
    out = tmp_path / "mini_dsg.json"
    assert g2d.main([MINI_FARM, "-o", str(out), "-q"]) == 0
    H = dsg.DynamicSceneGraph.load(str(out))
    meta = dict(H.metadata.get())
    assert meta["spec_version"] == fd.DSG_SPEC_VERSION and meta["frame"] == "map"
    assert meta["site"] == "mini_farm" and meta["source"] == "mini_farm.geojson"
    assert meta["origin"] == {"lat": 46.3374, "lon": 3.434, "alt": 250.0}
    assert (H.num_nodes(), H.num_edges()) == (G.num_nodes(), G.num_edges())
    assert relations(H) == relations(G)
    assert fd.main(["verify", str(out)]) == 0


def test_build_is_deterministic(tmp_path, fc):
    paths = []
    for k in range(2):
        paths.append(tmp_path / f"g{k}.json")
        g2d.build(copy.deepcopy(fc))[0].save(str(paths[-1]), include_mesh=False)
    assert paths[0].read_bytes() == paths[1].read_bytes()


# --- checker -----------------------------------------------------------------------------

def test_verify_catches_tree_violations(G):
    H = G.clone()
    H.remove_edge(fd.symbol("P0").value, fd.symbol("R0").value)
    H.insert_edge(fd.symbol("R1"), fd.symbol("t0"), edge("contains"))
    assert {("T", "R0"), ("T", "t0")} <= violated(H)


def test_verify_catches_a_node_outside_its_parcel(G):
    H = G.clone()
    H.remove_edge(fd.symbol("F0").value, fd.symbol("t0").value)
    H.insert_edge(fd.symbol("P0"), fd.symbol("t0"), edge("contains"))
    assert ("T", "t0") in violated(H)


def test_people_belong_in_the_dynamic_layer(G):
    H = G.clone()
    add_node(H, "h0", "person", 0, ord(fd.DYNAMIC))
    assert fd.verify(H) == [] and H.get_layer(fd.OBJECTS, fd.DYNAMIC).num_nodes() == 1
    assert fd.parent(H, "h0") is None
    H.insert_edge(fd.symbol("h0"), fd.symbol("c0"), edge("near"))
    assert ("E", "c0-h0") in violated(H) or ("E", "h0-c0") in violated(H)


def test_static_and_dynamic_classes_do_not_mix(G):
    H = G.clone()
    add_node(H, "h0", "person", 0)
    add_node(H, "t7", "tree", 3, ord(fd.DYNAMIC))
    assert {("M", "h0"), ("M", "t7"), ("L", "h0"), ("L", "t7")} <= violated(H)


def test_verify_catches_wrong_labels_and_edges(G):
    H = G.clone()
    attrs(H, "t0").semantic_label = 0
    H.insert_edge(fd.symbol("b0"), fd.symbol("t0"), edge("access"))
    found = violated(H)
    assert ("M", "t0") in found and any(r == "E" for r, _ in found)
