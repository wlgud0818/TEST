"""v3.3.2 visual precision/brand test; wire format remains unchanged."""
import os
from pathlib import Path
import sys
import unittest
from sensors import Navigation
from protocol import encode_status, STATE_LEN

class ProtocolUnchanged(unittest.TestCase):
    def test_original_float32_status_format(self):
        msg=encode_status(35.075326,129.084603,2.345,138.567,1.234,-.456)
        self.assertEqual(len(msg),STATE_LEN)
        self.assertEqual(len(msg),55)

    def test_brand_includes_ci(self):
        self.assertTrue((Path(__file__).resolve().parents[1] / 'assets' / 'kiost_header.png').is_file())

@unittest.skipUnless(sys.platform=='win32' or os.environ.get('DISPLAY'), 'Tk requires display')
class VisibleUI(unittest.TestCase):
    def test_three_decimal_attitude_and_labels(self):
        from app import Application
        app=Application(start_hardware=False)
        try:
            with app.receiver.lock:
                n=app.receiver.snapshot.nav
                n.yaw=138.567;n.pitch=1.234;n.roll=-.456;n.has_ins=True
            app.refresh()
            self.assertIn('v3.4.2.1',app.root.title())
            self.assertGreater(app._brand_photo.width(),80)
            self.assertEqual(app.status_values['yaw'].cget('text'),'138.567°')
            self.assertEqual(app.status_values['pitch'].cget('text'),'1.234°')
            self.assertEqual(app.status_values['roll'].cget('text'),'-0.456°')
            self.assertNotIn('추정',str(app.status_values['batt'].master.winfo_children()[0].cget('text')))
            self.assertNotIn('원시값',app.thrust_info.cget('text'))
        finally: app.close()

if __name__=='__main__': unittest.main()
