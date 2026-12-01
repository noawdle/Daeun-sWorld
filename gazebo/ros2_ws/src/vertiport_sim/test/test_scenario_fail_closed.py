"""Gazebo service failure must never silently clear a hazard."""
import os
import queue
import sys
import threading
from types import SimpleNamespace

sys.path[:0] = [os.path.join(os.path.dirname(__file__), 'fake_ros'),
                os.path.join(os.path.dirname(__file__), '..')]
from vertiport_sim.scenario_core import SceneObject
from vertiport_sim.scenario_node import ScenarioNode


def node_with(scene):
    node = ScenarioNode.__new__(ScenarioNode)
    node.scene = scene
    node.lock = threading.Lock()
    node.jobs = queue.Queue()
    node.scene_fault = False
    node.scene_valid = True
    node._publish_gt = lambda: None
    node._status = lambda *a, **kw: None
    node.get_logger = lambda: SimpleNamespace(info=lambda *a: None, error=lambda *a: None)
    node.gz = SimpleNamespace(remove=lambda *a: (False, 'timeout'),
                              create=lambda *a: (False, 'timeout'),
                              set_pose=lambda *a: (False, 'timeout'))
    return node


def test_failed_removal_preserves_object_and_blocks_later_empty_diff():
    hazard = SceneObject('fod_1', 'fod', 0, 0)
    node = node_with({'fod_1': hazard})
    assert not node._sync([], 'clear')
    assert node.scene['fod_1'] == hazard
    assert not node.scene_valid
    node._sync([hazard], 'same target')
    assert not node.scene_valid


def test_ambiguous_spawn_does_not_become_clear_on_retry():
    node = node_with({})
    assert not node._sync([SceneObject('person_1', 'person', 0, 0)], 'spawn')
    node._sync([], 'clear')
    assert not node.scene_valid
