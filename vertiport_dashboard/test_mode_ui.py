"""Streamlit UI contract. WebRTC transport is mocked; actual page rendering is tested."""
import os
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from gazebo_bridge_client import GazeboBridgeClient


class ModeUITests(unittest.TestCase):
    def test_modes_and_hazard_request_button(self):
        from streamlit.testing.v1 import AppTest
        ctx=SimpleNamespace(video_processor=None,state=SimpleNamespace(playing=False,signalling=False))
        telemetry=GazeboBridgeClient(mock=True).telemetry()
        telemetry.update(mavlink='CONNECTED',ext={'source':'sim','connected':True,'valid':True,'px4_mode':'OFFBOARD'})
        with patch.dict(os.environ, {'VERTIPORT_BRIDGE_ENABLE_COMMANDS':'1','VERTIPORT_REAL_BRIDGE_URL':''}), \
             patch('streamlit_webrtc.webrtc_streamer',return_value=ctx), \
             patch.object(GazeboBridgeClient,'health',return_value={'status':'ok','simulation_ready':True}), \
             patch.object(GazeboBridgeClient,'telemetry',return_value=telemetry), \
             patch.object(GazeboBridgeClient,'scene',return_value={'safety':{'decision':'NO_LAND','reason':'FOD'}}), \
             patch.object(GazeboBridgeClient,'autoland',return_value={'state':'IDLE','active':False,'start_ready':True,
                 'safety':{'decision':'NO_LAND','reason':'FOD'},'perception':{}}):
            app=AppTest.from_file(str(Path(__file__).with_name('app.py')),default_timeout=30).run()
            self.assertFalse(app.exception)
            self.assertIn('배터리 (%)',[w.label for w in app.slider])
            next(w for w in app.radio if w.label=='데이터 모드').set_value('GAZEBO').run()
            self.assertFalse(app.exception)
            self.assertFalse(app.slider)
            self.assertFalse(app.button(key='bridge_land').disabled)
            self.assertEqual(app.button(key='bridge_land').label,'자율착륙 시작')
            next(w for w in app.radio if w.label=='데이터 모드').set_value('REAL').run()
            self.assertFalse(app.exception)
            self.assertFalse(app.slider)
            self.assertNotIn('FOD 탐지 모드',[w.label for w in app.radio])
            self.assertTrue(any('REAL TELEMETRY DISCONNECTED' in w.value for w in app.info))
            next(w for w in app.radio if w.label=='데이터 모드').set_value('DEMO').run()
            next(w for w in app.radio if w.label=='FOD 탐지 모드').set_value('이미지 업로드').run()
            self.assertFalse(app.exception)
