"""Landing permission regression, including stale/malformed/real inputs."""
import copy
import os
import sys

import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from vertiport_sim.judge_core import landing_gate

CFG = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', 'config', 'scenarios.yaml')))


def inputs(name='S0_clear'):
    return ({'frame': 'ENU', 't': 100, 'world_ready': True, 'scene_valid': True,
             'pad': {'x': 0, 'y': 0, 'size_m': 3}, 'objects': CFG['scenarios'][name]['objects']},
            {'t_sample': 100, 'connected': True, 'valid': True, 'source': 'sim'})


def decide(gt, tel, **kwargs):
    return landing_gate(gt, tel, **({'gt_age': 0, 'telemetry_age': 0, 'now': 100} | kwargs))


@pytest.mark.parametrize('name,expected', [('S0_clear', 'LAND_OK'), ('S1_person', 'NO_LAND'),
    ('S2_vehicle', 'NO_LAND'), ('S3_fod', 'NO_LAND'), ('S5_mixed', 'NO_LAND'), ('S6_person_far', 'LAND_OK')])
def test_scenarios(name, expected):
    assert decide(*inputs(name))['decision'] == expected


@pytest.mark.parametrize('change', ['no_gt', 'no_pad', 'no_objects', 'nan', 'unknown_class',
    'old_gt', 'old_sample', 'future_sample', 'transition', 'real', 'disconnected'])
def test_fail_closed(change):
    gt, tel = copy.deepcopy(inputs())
    if change == 'no_gt': gt = None
    if change == 'no_pad': gt.pop('pad')
    if change == 'no_objects': gt.pop('objects')
    if change == 'nan': gt['pad']['x'] = float('nan')
    if change == 'unknown_class': gt['objects'] = [{'type': 'unknown', 'x': 0, 'y': 0}]
    if change == 'old_gt': gt['t'] = 90
    if change == 'old_sample': tel['t_sample'] = 90
    if change == 'future_sample': tel['t_sample'] = 110
    if change == 'transition': gt['scene_valid'] = False
    if change == 'real': tel['source'] = 'real'
    if change == 'disconnected': tel['connected'] = False
    assert decide(gt, tel)['decision'] == 'HOLD'


def test_receipt_expiry():
    assert decide(*inputs(), gt_age=3)['decision'] == 'HOLD'
    assert decide(*inputs(), telemetry_age=2)['decision'] == 'HOLD'
