"""Checks that the dynamic classes in the Isaac configs agree with the farm catalog (farm_schema.yaml)."""

from pathlib import Path

import pytest
import yaml

from ninsar_farm.farm_geojson import Schema

CONFIG = Path(__file__).parents[1] / "config" / "isaac"


@pytest.fixture
def schema():
    return Schema()


def params(node):
    with open(CONFIG / f"{node}.yaml") as f:
        return yaml.safe_load(f)[node]["ros__parameters"]


def test_dynamic_classes_match_the_catalog(schema):
    assert sorted(params("dynamic_filter")["dynamic_classes"]) == sorted(schema.dynamic)


@pytest.mark.parametrize("node, key", [("semantic_cloud_adapter", "categories"),
                                       ("object_detector", "classes")])
def test_dynamic_classes_are_published_and_detected(schema, node, key):
    assert set(schema.dynamic) <= set(params(node)[key])


def test_topics_connect():
    adapter, dynamic_filter, detector = map(params, ("semantic_cloud_adapter", "dynamic_filter", "object_detector"))
    assert adapter["output_topic"] == dynamic_filter["input_topic"] == detector["input_topic"]
    assert dynamic_filter["output_topic"] == "cloud_in"  # fixed in voxeland_server.cpp
