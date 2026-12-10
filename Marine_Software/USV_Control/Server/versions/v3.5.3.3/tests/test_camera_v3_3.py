"""Offline camera integration checks for four-sensor Hanwha PNM-9085RQZ1."""
from dataclasses import replace
import time
import unittest
from unittest.mock import patch
from urllib.parse import unquote

from camera_stream import (CameraSettings, CameraManager, CameraWorker,
                           CAMERA_MODEL, MAX_SOURCE_FPS, LABELS,
                           build_stream_url)


class StreamSettingsTests(unittest.TestCase):
    def test_correct_camera_model_and_real_framerate(self):
        self.assertEqual(CAMERA_MODEL, 'PNM-9085RQZ1')
        self.assertEqual(MAX_SOURCE_FPS, 30)
        self.assertEqual(CameraSettings().target_fps, 30)
        with self.assertRaises(ValueError):
            replace(CameraSettings(), target_fps=60).validate()

    def test_sensor_order_and_rtsp_path(self):
        self.assertEqual(LABELS, ('정면', '좌현', '후면', '우현'))
        cfg = CameraSettings(username='operator', password='test')
        for index in range(4):
            self.assertTrue(build_stream_url(cfg,index).endswith(
                f'/{index}/profile2/media.smp'))
            self.assertIn('192.168.1.100:554', build_stream_url(cfg,index))

    def test_password_reserved_symbols_escaped(self):
        cfg=CameraSettings(username='user', password='sample@password:!')
        url=build_stream_url(cfg,0)
        self.assertIn('sample%40password%3A%21@',url)
        self.assertEqual(unquote(url.split('@')[0].split(':',2)[2]),'sample@password:!')

    def test_nvr_custom_mode_still_available(self):
        cfg=CameraSettings(mode='한화 NVR', username='operator',password='demo')
        self.assertTrue(build_stream_url(cfg,3).endswith('/LiveChannel/3/media.smp'))
        cfg=CameraSettings(mode='사용자 지정',username='',
                           custom_template='rtsp://{host}:{port}/stream/{channel1}')
        self.assertTrue(build_stream_url(cfg,0).endswith('/stream/1'))

    def test_invalid_settings_rejected(self):
        with self.assertRaises(ValueError):
            CameraSettings(port=65536).validate()
        with self.assertRaises(ValueError):
            build_stream_url(CameraSettings(),4)


class SimulatedStreamTests(unittest.TestCase):
    def test_worker_receives_frame_without_network_or_ui(self):
        import numpy as np
        class FakeCapture:
            def __init__(self,*args,**kwargs):
                self.n=0
            def isOpened(self): return True
            def set(self,*args): return True
            def get(self,*args): return 30.0
            def read(self):
                time.sleep(.022)
                self.n+=1
                frame=np.zeros((72,128,3),dtype=np.uint8)
                frame[:,:,2]=44
                return True,frame
            def release(self): pass
        cfg=CameraSettings(preview_width=320,preview_height=180,target_fps=30,backend='OpenCV')
        with patch('cv2.VideoCapture', FakeCapture):
            w=CameraWorker(0,cfg)
            w.start()
            deadline=time.monotonic()+2
            while w.snapshot(-1)[1] < 3 and time.monotonic()<deadline:
                time.sleep(.025)
            frame,seq,state,fps,source_fps=w.snapshot(-1)
            w.stop()
        self.assertGreaterEqual(seq,2)
        self.assertEqual(frame.shape,(180,320,3))
        self.assertEqual(int(source_fps),30)
        self.assertIn(state,('영상 수신 중','영상 중지'))

    def test_video_start_does_not_block_tcp_thread(self):
        # The worker-based architecture must return immediately even when
        # real FFmpeg VideoCapture can take seconds to time out.
        import threading
        gate=threading.Event()
        class SlowCameraWorker:
            def __init__(self,index,config): self.index=index
            def start(self):
                threading.Thread(target=lambda: gate.wait(.5),daemon=True).start()
            def stop(self): pass
        manager=CameraManager()
        with patch('camera_stream.CameraWorker',SlowCameraWorker):
            t=time.monotonic()
            manager.start(CameraSettings())
            elapsed=time.monotonic()-t
            self.assertEqual([w.index for w in manager.workers],[0,1,2,3])
            self.assertLess(elapsed,.2)
            manager.stop()
        gate.set()


if __name__=='__main__':
    unittest.main()
