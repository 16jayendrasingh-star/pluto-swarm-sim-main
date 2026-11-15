"""Every scenarios/*.json must be well formed, use only fault kinds the nodes implement, and load through the same
parser the launch file uses. Guards against the silent-ignore failure mode (a typo in a fault "kind")."""
import json
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import scenario  # noqa: E402
from swarm_v4.nodes.v4_common import parse_faults  # noqa: E402
from swarm_v4.nodes.v4_plant_node import PLANT_FAULTS  # noqa: E402

NAMES = scenario.names()


def test_there_are_scenarios():
    assert len(NAMES) >= 20


@pytest.mark.parametrize('name', NAMES)
def test_scenario_valid(name):
    sc = scenario.load(name)
    assert scenario.problems(sc, name) == []
    # same parser as the launch file / nodes
    parsed = parse_faults(json.dumps(sc['faults']))
    assert len(parsed) == len(sc['faults'])


def test_fault_kind_table_matches_nodes():
    """tools/scenario.py must know exactly the kinds the nodes implement."""
    camera = {'camera_blackout', 'marker_occlusion', 'depth_bias', 'identity_swap'}
    assert set(PLANT_FAULTS) | camera | {'outlier_packet', 'phase_offset'} == set(scenario.FAULT_KINDS)


def test_every_fault_kind_is_covered_by_a_scenario():
    used = {f['kind'] for n in NAMES for f in scenario.load(n)['faults']}
    assert used == set(scenario.FAULT_KINDS)


def test_unknown_kind_is_rejected():
    sc = scenario.load('00_nominal')
    sc['faults'] = [{'kind': 'rc_blackuot', 'drone': 'D2', 't0': 1, 't1': 2}]
    assert any('unknown kind' in p for p in scenario.problems(sc, '00_nominal'))


def test_bad_drone_id_is_rejected():
    sc = scenario.load('00_nominal')
    sc['faults'] = [{'kind': 'rc_blackout', 'drone': 'D9', 't0': 1, 't1': 2}]
    assert any('D9' in p for p in scenario.problems(sc, '00_nominal'))
