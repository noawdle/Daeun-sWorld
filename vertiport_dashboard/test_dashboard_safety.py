"""Run with .venv311/bin/python -m unittest discover -s vertiport_dashboard -p test_dashboard_safety.py."""
import unittest
from unittest.mock import patch

from digital_twin import scene_view
from gazebo_bridge_client import BridgeError, CoordinateTransform, GazeboBridgeClient
from map_controller import local_target


class DashboardSafetyTests(unittest.TestCase):
    def test_objects_use_shared_transform_and_preserve_source(self):
        transform = CoordinateTransform(90, (10, -2, 1))
        obj = {'id': 'p', 'class': 'person', 'x': 8, 'y': 1, 'z': 1,
               'confidence': None, 'source': 'SIM_GROUND_TRUTH'}
        scene = {'frame': 'GAZEBO_WORLD_ENU', 'objects_valid': True, 'objects': [obj]}
        out = scene_view(scene, transform)
        self.assertAlmostEqual(out[0]['x'], 3)
        self.assertAlmostEqual(out[0]['y'], 2)
        self.assertEqual(out[0]['source'], 'SIM_GROUND_TRUTH')
        self.assertEqual(obj['x'], 8)
        scene['objects_valid'] = False
        self.assertEqual(scene_view(scene, transform), [])

    def test_click_keeps_altitude_without_sending(self):
        client = GazeboBridgeClient(mock=True, transform=CoordinateTransform(0, (0, 0, 0)))
        self.assertEqual(local_target(2.12, -3.43, 4), (2.12, -3.43, 4))
        self.assertEqual(client.commands, [])
        client.send_target(2.12, -3.43, 4)
        self.assertEqual(client.commands[0]['command'], 'set_target')
        self.assertEqual(client.commands[0]['parameters']['z'], 4)

    def test_land_requires_permission_and_backend_response(self):
        client = GazeboBridgeClient(enable_commands=True)
        for state in ('HOLD', 'NO_LAND', 'SAFE'):
            with self.assertRaises(BridgeError):
                client.request_landing(safety=state, telemetry_id='sample-1')
        def rejected(path, body):
            return {'request_id': body['request_id'], 'accepted': False,
                    'code': 'REJECTED_SAFETY', 'message': 'FOD detected inside landing zone'}
        with patch.object(client, '_request', side_effect=rejected):
            result = client.request_landing(safety='LAND_OK', telemetry_id='sample-1')
        self.assertFalse(result['accepted'])
        self.assertEqual(result['code'], 'REJECTED_SAFETY')

    def test_scenario_uses_existing_api(self):
        client = GazeboBridgeClient(enable_commands=True)
        with patch.object(client, '_request', return_value={'ok': True}) as request:
            client.apply_scenario('S3_fod')
            request.assert_called_once_with('/api/scenario', {'op': 'apply', 'name': 'S3_fod'})


if __name__ == '__main__':
    unittest.main()
