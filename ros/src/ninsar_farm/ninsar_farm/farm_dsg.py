#!/usr/bin/env python3
"""Farm scene graph (docs/specs/farm_dsg.md) as code: layers, the graph builder, query helpers and
a checker for the spec rules.

Helpers take a node as an id string ("R13"), a NodeSymbol or a raw id, and return id strings.

Usage:
  ros2 run ninsar_farm farm_dsg verify GRAPH.json   # exit 1 on errors
  ros2 run ninsar_farm farm_dsg summary GRAPH.json
"""
import argparse
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass

import numpy as np
import shapely
import spark_dsg as dsg
from shapely.geometry import Point, Polygon, shape

from ninsar_farm.farm_geojson import default_schema

DSG_SPEC_VERSION = "0.2"

OBJECTS, ROWS, PARCELS, FARM = 1, 2, 3, 4
DYNAMIC = "d"  # partition of OBJECTS: things that move, kept apart from the static farm

# (layer, partition) -> name; a partition is its character, or 0
LAYERS = {(FARM, 0): "FARM", (PARCELS, 0): "PARCELS", (ROWS, 0): "ROWS", (OBJECTS, 0): "OBJECTS",
          (OBJECTS, DYNAMIC): "DYNAMIC"}

# relation -> layers it joins; `contains` is checked as a tree
SPATIAL = {"next_in_row": OBJECTS, "adjacent_row": ROWS, "near": OBJECTS}
GRAPH_METADATA = ("spec_version", "site", "frame", "units", "source")
CONTAIN_TOL_M = 0.10


# --- ids and attributes -----------------------------------------------------------------

def symbol(node):
    """Id string, NodeSymbol or raw id -> NodeSymbol."""
    if isinstance(node, dsg.NodeSymbol):
        return node
    if isinstance(node, str):
        return dsg.NodeSymbol(node[0], int(node[1:]))
    return dsg.NodeSymbol(int(node))


def uid(node):
    return symbol(node).str()


def layer_key(node):
    """(layer, partition) of a SceneGraphNode, with the partition as its character or 0."""
    k = node.layer
    return (k.layer, chr(k.partition) if k.partition else 0)


def all_nodes(G):
    for layer in list(G.layers) + list(G.layer_partitions):
        yield from layer.nodes


def meta(obj):
    """Metadata of node attributes or an edge as a plain dict."""
    info = obj.info if hasattr(obj, "info") else obj
    return dict(info.metadata.get())


def relation(edge):
    return edge.info.metadata.get().get("relation")


def planar_distance(G, a, b):
    pa, pb = G.get_node(symbol(a)).attributes.position, G.get_node(symbol(b)).attributes.position
    return float(np.hypot(pa[0] - pb[0], pa[1] - pb[1]))


def hex_rgb(color):
    c = color.lstrip("#")
    return tuple(int(c[i:i + 2], 16) for i in (0, 2, 4))


def footprint(attrs):
    """Planar footprint of a node: its `geometry` unless that is a point, else its box."""
    g = meta(attrs).get("geometry")
    if g:
        return shape(g)
    b = attrs.bounding_box
    half = np.diag(np.asarray(b.dimensions, dtype=float)[:2] / 2)
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) @ half
    R = np.asarray(b.world_R_center, dtype=float)[:2, :2]
    return Polygon(corners @ R.T + np.asarray(b.world_P_center, dtype=float)[:2])


# --- builder ----------------------------------------------------------------------------

class FarmGraph:
    """An empty graph with the spec layers and labelspaces, plus node/edge helpers."""

    def __init__(self, schema=None):
        self.schema = schema or default_schema()
        self.G = dsg.DynamicSceneGraph(empty=True)
        for (layer, partition), name in LAYERS.items():
            if partition:
                self.G.add_layer(layer, partition, name=name)
            else:
                self.G.add_layer(layer, name=name)
        self.labels = {c: i for i, c in enumerate(self.schema.object_classes)}
        self.G.set_labelspace(dsg.Labelspace({i: c for c, i in self.labels.items()}), OBJECTS, 0)
        self.G.set_labelspace(dsg.Labelspace({self.labels[c]: c for c in self.schema.crops}), ROWS, 0)
        self.G.set_labelspace(dsg.Labelspace(dict(enumerate(self.schema.dynamic))), OBJECTS, ord(DYNAMIC))

    def add(self, sym, layer, kind, name, position, box, metadata=None):
        """Add a node of the static farm; `box` is (dims xyz, yaw rad[, centre xyz]), centred on
        `position` by default."""
        attrs = dsg.ObjectNodeAttributes() if layer == OBJECTS else dsg.SemanticNodeAttributes()
        attrs.position = np.array(position, dtype=np.float64)
        attrs.name = name
        level = {OBJECTS: "object", ROWS: "row", PARCELS: "parcel", FARM: "farm"}[layer]
        attrs.color = np.array(hex_rgb(self.schema.color(level, kind)), dtype=np.uint8)
        if layer in (OBJECTS, ROWS):
            attrs.semantic_label = self.labels[kind]
        dims, yaw, centre = (*box, position) if len(box) == 2 else box
        attrs.bounding_box = dsg.BoundingBox(np.array(dims, dtype=np.float32),
                                             np.array(centre, dtype=np.float32), float(yaw))
        attrs.metadata.set({"kind": kind, **(metadata or {})})
        assert self.G.add_node(layer, symbol(sym), attrs), uid(sym)
        return uid(sym)

    def link(self, a, b, rel):
        """Edge a -> b tagged with `relation`; spatial relations get the planar distance."""
        info = dsg.EdgeAttributes()
        if rel in SPATIAL:
            info.weight = planar_distance(self.G, a, b)
            info.weighted = True
        info.metadata.set({"relation": rel})
        assert self.G.insert_edge(symbol(a), symbol(b), info), (uid(a), uid(b), rel)

    def link_near(self, near_m):
        """`near`: a plant or building and any other kind of object, closer than `near_m`."""
        targets, others = [], []
        for n in sorted(self.G.get_layer(OBJECTS).nodes, key=lambda n: n.id.value):
            kind = meta(n.attributes)["kind"]
            (targets if kind in self.schema.crops or kind == "building" else others).append(n)
        if not targets or not others:
            return
        tree = shapely.STRtree([footprint(n.attributes) for n in targets])
        i, j = tree.query([footprint(n.attributes) for n in others], predicate="dwithin", distance=near_m)
        for a, b in sorted(zip(i.tolist(), j.tolist())):
            self.link(others[a].id, targets[b].id, "near")


# --- queries ----------------------------------------------------------------------------

def neighbours(G, node, rel):
    """Nodes joined to `node` by an edge of relation `rel`."""
    sym = symbol(node)
    return [uid(o) for o in G.get_node(sym).connections() if relation(G.get_edge(sym.value, o)) == rel]


def parent(G, node):
    n = G.get_node(symbol(node))
    return uid(n.get_parent()) if n.has_parent() else None


def children(G, node):
    return [uid(c) for c in G.get_node(symbol(node)).children()]


def lineage(G, node):
    """Parents up to the farm."""
    out, n = [], parent(G, node)
    while n is not None:
        out.append(n)
        n = parent(G, n)
    return out


def descendants(G, node):
    out, todo = [], children(G, node)
    while todo:
        n = todo.pop()
        out.append(n)
        todo += children(G, n)
    return out


# --- checker ----------------------------------------------------------------------------

@dataclass
class Violation:
    rule: str
    uid: object  # node id, "a-b" for an edge, or None for the graph
    message: str


def verify(G, schema=None):
    """Check the rules of docs/specs/farm_dsg.md. Returns Violations."""
    schema = schema or default_schema()
    prefixes = {k: {schema.types[(layer, kind)]["prefix"]} for k, layer, kind in
                (((FARM, 0), "farm", "farm"), ((PARCELS, 0), "parcel", "parcel"))}
    prefixes[(ROWS, 0)] = {schema.entry("row")["prefix"]}
    prefix_of = {c: schema.types[("object", c)]["prefix"] for c in schema.object_classes}
    prefix_of.update({c: v["prefix"] for c, v in schema.dynamic.items()})
    prefixes[(OBJECTS, 0)] = {prefix_of[c] for c in schema.object_classes}
    prefixes[(OBJECTS, DYNAMIC)] = {prefix_of[c] for c in schema.dynamic}

    out = []
    err = lambda rule, who, msg: out.append(Violation(rule, who, msg))  # noqa: E731

    # graph metadata and layers
    gmeta = dict(G.metadata.get())
    for k in GRAPH_METADATA:
        if k not in gmeta:
            err("M", None, f"graph metadata has no '{k}'")
    if gmeta.get("spec_version") not in (None, DSG_SPEC_VERSION):
        err("M", None, f"spec_version {gmeta['spec_version']!r}, expected {DSG_SPEC_VERSION!r}")
    for (layer, partition), name in LAYERS.items():
        key = G.layer_names.get(name)
        if key is None or key.layer != layer or (chr(key.partition) if key.partition else 0) != partition:
            err("L", None, f"layer {name} missing or not at {layer}/{partition}")
    if any(v.rule == "L" for v in out):
        return out

    # nodes
    nodes, kinds = {}, {}
    for node in all_nodes(G):
        u, key, a = node.id.str(), layer_key(node), node.attributes
        nodes[u], kinds[u] = (key, node), meta(a).get("kind")
        if key not in LAYERS:
            err("L", u, f"in unknown layer {key}")
            continue
        if node.id.category not in prefixes[key]:
            err("L", u, f"prefix '{node.id.category}' not allowed in {LAYERS[key]}")
        cls = "ObjectNodeAttributes" if key[0] == OBJECTS else "SemanticNodeAttributes"
        if type(a).__name__ != cls:
            err("L", u, f"attributes are {type(a).__name__}, expected {cls}")
        allowed = {(FARM, 0): ["farm"], (PARCELS, 0): ["parcel"], (ROWS, 0): schema.crops,
                   (OBJECTS, 0): schema.object_classes, (OBJECTS, DYNAMIC): schema.dynamic}[key]
        if kinds[u] not in allowed:
            err("M", u, f"kind {kinds[u]!r} not allowed in {LAYERS[key]}")
            continue
        if key[0] == OBJECTS and node.id.category != prefix_of[kinds[u]]:
            err("L", u, f"prefix of a {kinds[u]} is '{prefix_of[kinds[u]]}'")
        if key[0] in (OBJECTS, ROWS):
            names = G.get_labelspace(key[0], ord(DYNAMIC) if key[1] else 0).labels_to_names
            if names.get(a.semantic_label) != kinds[u]:
                err("M", u, f"semantic_label {a.semantic_label} is {names.get(a.semantic_label)!r}, kind {kinds[u]!r}")
    farms = [u for u, (key, _) in nodes.items() if key == (FARM, 0)]
    if len(farms) != 1:
        err("T", None, f"expected one farm node, found {len(farms)}")

    # edges
    parents = defaultdict(list)
    for e in G.edges:
        a, b, rel = uid(e.source), uid(e.target), relation(e)
        (la, pa), (lb, pb) = nodes[a][0], nodes[b][0]
        who = f"{a}-{b}"
        if pa or pb:
            err("E", who, "edge to a DYNAMIC node")
        elif rel == "contains":
            if la == lb:
                err("T", who, "contains edge inside one layer")
            else:
                parents[a if la < lb else b].append(b if la < lb else a)
        elif rel not in SPATIAL:
            err("E", who, f"unknown relation {rel!r}")
        elif la != SPATIAL[rel] or lb != SPATIAL[rel]:
            err("E", who, f"{rel} joins layers {la} and {lb}")
        elif not e.info.weighted or abs(e.info.weight - planar_distance(G, a, b)) > 1e-3:
            err("E", who, f"{rel} weight {e.info.weight:.3f} is not the distance {planar_distance(G, a, b):.3f}")

    # tree
    for u, (key, node) in nodes.items():
        if key == (OBJECTS, DYNAMIC) or key not in LAYERS:
            continue
        ps = parents[u]
        if key == (FARM, 0):
            if ps:
                err("T", u, "the farm has a parent")
            continue
        if len(ps) != 1:
            err("T", u, f"{len(ps)} contains parents ({', '.join(ps) or 'none'})")
            continue
        layer = nodes[ps[0]][0][0]
        allowed = {PARCELS: {FARM}, ROWS: {PARCELS}}.get(
            key[0], {ROWS} if kinds[u] in schema.crops else {PARCELS, FARM})
        if layer not in allowed:
            err("T", u, f"a {kinds[u]} cannot be inside {ps[0]}")
        elif kinds[u] in schema.crops and layer == ROWS and kinds[ps[0]] != kinds[u]:
            err("T", u, f"{kinds[u]} in {kinds[ps[0]]} row {ps[0]}")
        g = meta(nodes[ps[0]][1].attributes).get("geometry") if layer == PARCELS else None
        if g:
            own = meta(node.attributes).get("geometry")
            own = shape(own) if own else Point(node.attributes.position[:2])
            if not shape(g).buffer(CONTAIN_TOL_M).covers(own):
                err("T", u, f"not inside its parcel {ps[0]}")
    return out


# --- report -----------------------------------------------------------------------------

def summary(G, out=sys.stdout):
    out.write("== layers\n")
    for (layer, partition), name in LAYERS.items():
        lyr = G.get_layer(layer, partition) if partition else G.get_layer(layer)
        out.write(f"  {name:10s} {layer}/{partition}  {lyr.num_nodes():6d} nodes\n")
    out.write("== objects\n")
    for kind, c in sorted(Counter(meta(n.attributes).get("kind") for n in G.get_layer(OBJECTS).nodes).items()):
        out.write(f"  {kind:14s} {c}\n")
    out.write("== edges by relation\n")
    for rel, c in sorted(Counter(relation(e) for e in G.edges).items(), key=str):
        out.write(f"  {rel:14s} {c}\n")
    out.write("== parcels\n")
    for p in sorted(G.get_layer(PARCELS).nodes, key=lambda n: n.id.value):
        m = meta(p.attributes)
        out.write(f"  {p.id.str()} {p.attributes.name}: {m.get('n_rows', 0)} rows, {m.get('n_plants', 0)} plants "
                  f"({', '.join(m.get('crops', []))}), {m.get('area_m2', 0):.0f} m²\n")


def print_violations(violations, out=sys.stdout):
    for v in violations:
        out.write(f"error {v.rule:2s} {v.uid or '-':12s} {v.message}\n")


def save_and_verify(G, path, quiet=False):
    """Save, then check and report on the saved file. Returns the process exit code."""
    G.save(path, include_mesh=False)
    G = dsg.DynamicSceneGraph.load(path)
    violations = verify(G)
    if not quiet:
        summary(G)
    print_violations(violations)
    print(f"{G.num_nodes()} nodes, {G.num_edges()} edges, {len(violations)} errors -> {path}")
    return 1 if violations else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["verify", "summary"])
    ap.add_argument("graph", help="spark_dsg graph file (.json or binary)")
    args = ap.parse_args(argv)
    G = dsg.DynamicSceneGraph.load(args.graph)
    if args.cmd == "summary":
        summary(G)
        return 0
    violations = verify(G)
    print_violations(violations)
    print(f"{G.num_nodes()} nodes, {G.num_edges()} edges, {len(violations)} errors")
    return 1 if violations else 0


if __name__ == "__main__":
    sys.exit(main())
