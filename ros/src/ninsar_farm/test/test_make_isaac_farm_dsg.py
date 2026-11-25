"""Builds the Isaac scene's graph from config/isaac_assets.json and checks it against the scan."""
import json
import os
from collections import Counter

import numpy as np
import pytest

from ninsar_farm import farm_dsg as fd
from ninsar_farm import make_isaac_farm_dsg as isaac

ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "isaac_assets.json")


@pytest.fixture(scope="module")
def doc():
    with open(ASSETS) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def G(doc):
    return isaac.build(doc)


def test_graph_meets_the_spec(G):
    assert fd.verify(G) == []


def test_counts(G, doc):
    kinds = Counter(fd.meta(n.attributes)["kind"] for n in G.get_layer(fd.OBJECTS).nodes)
    assert kinds == Counter(a["class"] or "obstacle" for a in doc["assets"])
    counts = [G.get_layer(layer).num_nodes() for layer in (fd.FARM, fd.PARCELS, fd.ROWS, fd.OBJECTS)]
    assert counts == [1, 3, 7, 227] and G.get_layer(fd.OBJECTS, fd.DYNAMIC).num_nodes() == 0
    assert Counter(fd.relation(e) for e in G.edges) == {"contains": 237, "next_in_row": 22, "adjacent_row": 4, "near": 29}


def test_objects_keep_the_scan_boxes(G, doc):
    by_path = {a["path"]: a for a in doc["assets"]}
    for n in G.get_layer(fd.OBJECTS).nodes:
        a = by_path[fd.meta(n.attributes)["prim_path"]]
        assert np.allclose(n.attributes.position, a["center"])
        assert np.allclose(n.attributes.bounding_box.dimensions, a["size"])


def test_unlabelled_assets_are_obstacles_and_unknown_classes_are_skipped(doc, capsys):
    extra = [{"path": "/x", "name": "x", "class": None, "center": [0, 0, 0], "size": [1, 1, 1]},
             {"path": "/y", "name": "y", "class": "ufo", "center": [0, 0, 0], "size": [1, 1, 1]}]
    H = isaac.build({**doc, "assets": doc["assets"] + extra})
    paths = {fd.meta(n.attributes)["prim_path"]: fd.meta(n.attributes)["kind"] for n in H.get_layer(fd.OBJECTS).nodes}
    assert paths["/x"] == "obstacle" and "/y" not in paths and "ufo" in capsys.readouterr().err
