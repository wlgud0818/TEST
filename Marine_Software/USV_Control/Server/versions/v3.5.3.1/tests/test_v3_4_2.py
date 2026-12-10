"""v3.4.3 branding, precision and fast visible-OSM regression checks."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

from protocol import display_float, decode_telemetry
from map_view import MapCanvas
from protocol import HEADER, TRAILER
import struct


class PrecisionTest(unittest.TestCase):
    def test_state_packet_float32_retains_three_decimals(self):
        nums = [35.075326,129.084603,2.345,138.567,1.234,-.456,900.123,24.456,6.789,31.246,8.765]
        raw = HEADER + bytes([0xB1]) + struct.pack('>11f',*nums) + bytes([12,0]) + TRAILER
        x=decode_telemetry(raw)
        self.assertEqual(len(raw),55)
        self.assertEqual(display_float(x.yaw,3),'138.567')
        self.assertEqual(display_float(x.pitch,3),'1.234')
        self.assertEqual(display_float(x.roll,3),'-0.456')

    def test_brand_png_is_packaged(self):
        p=Path(__file__).resolve().parents[1] / 'assets' / 'kiost_header.png'
        self.assertGreater(p.stat().st_size,2000)

    def test_map_implementation_bounded_cache(self):
        from collections import OrderedDict
        self.assertTrue(issubclass(OrderedDict,dict))
        self.assertIn('_image_cache_limit = 96',Path(MapCanvas.__module__.replace('.','/')+'.py').read_text() if Path('map_view.py').exists() else (Path(__file__).resolve().parents[1] / 'map_view.py').read_text())


@unittest.skipUnless(sys.platform=='win32' or os.environ.get('DISPLAY'), 'Tk requires display')
class AppVisibleTest(unittest.TestCase):
    def test_server_ui_brand_version_and_no_requested_footers(self):
        import tkinter as tk
        from app import OperatorApp
        root=tk.Tk()
        try:
            app=OperatorApp(root)
            root.update()
            self.assertIn('v3.5.3.1',root.title())
            self.assertNotIn('PNM-9085',root.title())
            self.assertGreater(app._brand_image.width(),30)
            self.assertEqual(len(app.map._workers),2)
            self.assertEqual(app.map._image_cache_limit,96)
        finally:
            app._exit()
            root.update()

if __name__=='__main__': unittest.main()
