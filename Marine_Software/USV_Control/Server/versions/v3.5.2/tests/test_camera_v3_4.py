"""No-hardware regression tests for quality/fps/codec/decoder + remote SUNAPI update."""
from dataclasses import replace
import unittest
from unittest.mock import patch
from camera_stream import CameraSettings, QUALITY_PRESETS, CameraWorker
from camera_api import profile_update_params, apply_camera_profile, CameraConfigError, _ok


class ConfigTests(unittest.TestCase):
    def test_three_tiers_with_monotonic_bit_rate(self):
        self.assertLess(QUALITY_PRESETS['낮음']['bitrate_kbps'],
                        QUALITY_PRESETS['중간']['bitrate_kbps'])
        self.assertLess(QUALITY_PRESETS['중간']['bitrate_kbps'],
                        QUALITY_PRESETS['높음']['bitrate_kbps'])
        for tier in QUALITY_PRESETS:
            self.assertEqual(QUALITY_PRESETS[tier]['preview'][0] % 2, 0)

    def test_30fps_max_and_bad_codec_rejected(self):
        for fps in (10,15,20,25,30):
            replace(CameraSettings(), target_fps=fps).validate()
        with self.assertRaises(ValueError):
            replace(CameraSettings(), target_fps=60).validate()
        with self.assertRaises(ValueError):
            replace(CameraSettings(), codec='MPEG2').validate()
        with self.assertRaises(ValueError):
            replace(CameraSettings(), backend='imaginary').validate()

    def test_sunapi_parameters_include_real_source_change(self):
        cfg = CameraSettings(quality='중간', codec='H.264', target_fps=30)
        p = profile_update_params(cfg, 0)
        self.assertEqual(p['Resolution'], '640x360')
        self.assertEqual(p['EncodingType'], 'H264')
        self.assertEqual(p['FrameRate'], 30)
        self.assertEqual(p['H264.PriorityType'], 'FrameRate')
        self.assertEqual(p['Channel'], 0)
        self.assertEqual(p['Profile'], 2)
        self.assertEqual(p['Bitrate'], 850)
        self.assertNotIn('password', str(p).lower())

    def test_h265_low_mode(self):
        p = profile_update_params(CameraSettings(codec='H.265', quality='낮음'), 3)
        self.assertEqual((p['EncodingType'],p['Resolution'],p['Channel']),('H265','320x240',3))
        self.assertEqual(p['H265.BitrateControlType'], 'CBR')


class FakeResponse:
    def __init__(self, status_code=200, text='OK'):
        self.status_code = status_code
        self.text = text


class FakeSession:
    def __init__(self, status_by_channel=None):
        self.calls=[]
        self.status_by_channel=status_by_channel or {}
    def get(self, url, params, timeout):
        self.calls.append((url, dict(params)))
        return self.status_by_channel.get(params['Channel'], FakeResponse())


class SunapiTests(unittest.TestCase):
    def test_explicit_apply_all_channels_and_never_leak_creds(self):
        fake = FakeSession()
        cfg = CameraSettings(username='admin', password='not-to-be-logged')
        ret = apply_camera_profile(cfg, session=fake)
        self.assertEqual(ret, (0,1,2,3))
        self.assertEqual([params['Channel'] for _,params in fake.calls],list(range(4)))
        self.assertFalse(any('not-to-be-logged' in str(x) for x in fake.calls))

    def test_partial_fail_reports_changed_channels(self):
        fake = FakeSession({1:FakeResponse(401,'Unauthorized')})
        with self.assertRaises(CameraConfigError) as context:
            apply_camera_profile(CameraSettings(), session=fake)
        self.assertIn('CH2',str(context.exception))
        self.assertIn('1',str(context.exception))
        self.assertEqual(len(fake.calls), 2)

    def test_does_not_hide_response_error(self):
        fake = FakeSession({0:FakeResponse(200, 'ERROR')})
        with self.assertRaises(CameraConfigError):
            apply_camera_profile(CameraSettings(), session=fake)

    def test_camera_status_computation_is_separate(self):
        cfg=CameraSettings()
        worker=CameraWorker(0,cfg)
        worker._metadata(codec='H264',size='640×360',nominal_fps=30.,backend='PyAV')
        worker._publish('frame',1.)
        snap=worker.snapshot(-1)
        self.assertEqual(snap[1],1)
        d=worker.diagnostics()
        self.assertEqual(d['source_size'],'640×360')
        self.assertEqual(d['codec'],'H264')
        self.assertEqual(d['nominal_fps'],30)


if __name__=='__main__': unittest.main()
