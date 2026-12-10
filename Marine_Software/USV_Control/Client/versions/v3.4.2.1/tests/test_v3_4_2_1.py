"""1,500kg receiver release: keep wire and motor allocation unchanged."""
import unittest
from hardware import mix,NEUTRAL

class ClientReleaseTests(unittest.TestCase):
    def test_four_thruster_neutral_and_wp_command_allocation(self):
        self.assertEqual(mix(0,0,0,2000),(NEUTRAL,)*4)
        f=mix(2000,0,0,2000)
        self.assertEqual(len(f),4)
        self.assertEqual(len(set(f)),1)
    def test_wp_release_title(self):
        import pathlib
        code=(pathlib.Path(__file__).resolve().parents[1]/'app.py').read_text(encoding='utf-8')
        self.assertIn('v3.4.2.1',code)

if __name__=='__main__':unittest.main()
