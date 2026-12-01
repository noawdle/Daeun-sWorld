"""Provider isolation and backend-only autonomous landing command contract."""
import unittest
from unittest.mock import patch
from datetime import datetime, timezone
from gazebo_bridge_client import GazeboBridgeClient, CoordinateTransform, BridgeError
from telemetry_provider import RealTelemetryProvider
from digital_twin import scene_view


class AutolandUITests(unittest.TestCase):
    def test_start_does_not_require_land_ok(self):
        c=GazeboBridgeClient(mock=True)
        c.start_autoland()
        self.assertEqual(c.commands[-1]['command'],'start_autoland')
        self.assertEqual(c.commands[-1]['parameters'],{})

    def test_real_requires_explicit_real_source(self):
        c=GazeboBridgeClient(enable_commands=True)
        p=RealTelemetryProvider(c)
        payload={'frame':'GAZEBO_WORLD_ENU','timestamp':datetime.now(timezone.utc).isoformat(),
                 'battery':78.3,'altitude_m':4.2,'ext':{'source':'real','connected':True,'valid':True}}
        self.assertEqual(p._parse(payload)['battery'],78.3)
        payload['ext']['source']='sim'
        with self.assertRaises(BridgeError):p._parse(payload)
        with patch.object(c,'health',side_effect=BridgeError('DISCONNECTED','offline')):
            state=p.read()
        self.assertEqual(state['connection'],'REAL TELEMETRY DISCONNECTED')
        self.assertIsNone(state['battery'])
        self.assertIsNone(state['altitude_m'])

    def test_ai_fod_positions_shared_and_invalid_omitted(self):
        obj={'id':'fod-ai-1','class':'FOD','source':'AI','position_valid':True,
             'confidence':.91,'x':1.2,'y':-.8,'z':0.}
        scene={'frame':'GAZEBO_WORLD_ENU','objects_valid':True,'objects':[obj]}
        t=CoordinateTransform(0,(0,0,0))
        self.assertEqual(scene_view(scene,t),[obj])
        obj['position_valid']=False
        self.assertEqual(scene_view(scene,t),[])
