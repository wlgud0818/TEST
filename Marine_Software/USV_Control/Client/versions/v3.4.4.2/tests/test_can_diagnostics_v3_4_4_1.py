import csv
import tempfile
import time
import unittest
from unittest.mock import patch
from can_diagnostics import Meter, Stream, Diagnostics, frame_key
from hardware import SerialHub, thruster_frames, esc_frames, NEUTRAL

class Clock:
    def __init__(self): self.t=0.
    def __call__(self): return self.t

class DiagnosticsTests(unittest.TestCase):
    def test_fragmentation_all_ids_and_unknown(self):
        c=Clock(); m=Meter(c)
        frames=[f'e000{n}006{k}8'.encode()+b'00'*8+b'\r' for n in range(5,9) for k in (6,7)]
        wire=b''.join(frames)+b'BAD\r'+b't0121ff\r'
        m.rx(wire[:9]); m.rx(wire[9:43]); m.rx(wire[43:]); c.t=1
        row,ids=m.snapshot()
        self.assertEqual(row['rx_frames'],9); self.assertEqual(row['rx_bytes'],len(wire)); self.assertEqual(row['rx_unclassified_records'],1)
        self.assertEqual(len([i for i in ids if i['direction']=='RX' and i['count']==1]),9)
        self.assertEqual(len(ids),17)
        self.assertEqual(row['peak_100ms_frames_session'],9)
    def test_tx_success_partial_and_error(self):
        c=Clock();m=Meter(c); data=thruster_frames((NEUTRAL,)*4)
        m.tx(data,len(data)); m.tx(data,23,'partial'); m.tx(data,None,'timeout'); m.tx(esc_frames(False),len(esc_frames(False)))
        c.t=1;row,ids=m.snapshot()
        self.assertEqual(row['tx_frames'],8);self.assertEqual(row['tx_requested_frames'],16);self.assertEqual(row['tx_uncertain_frames'],8);self.assertEqual(row['tx_failed_writes'],2)
        self.assertEqual(row['tx_known_written_bytes'],92+23+len(esc_frames(False)))
    def test_idle_gaps_and_peak(self):
        c=Clock();m=Meter(c);f=b'e000500668'+b'00'*8+b'\r'
        for t in (0,1,2): c.t=t;m.rx(f)
        c.t=3;row,ids=m.snapshot(); s=next(i for i in ids if i['direction']=='RX' and i['can_id']=='0x00050066')
        self.assertEqual(s['mean_gap_ms'],1000);self.assertEqual(s['total'],3);self.assertEqual(row['rx_valid_age_s'],1)
        c.t=6;row,ids=m.snapshot();self.assertEqual(row['rx_frames'],0);self.assertEqual(row['rx_valid_age_s'],4)
        self.assertEqual(row['peak_1s_frames_session'],1)
    def test_bad_format_and_bounded_partial(self):
        s=Stream(); self.assertEqual(s.feed(b'x'*10000)[0],[]); self.assertEqual(len(s.pending),0)
        k,b=s.feed(b'\re000500668'+b'00'*8+b'\r');self.assertEqual(len(k),1);self.assertEqual(len(b),1)
        for invalid in (b'e200000000',b'e000500669',b'e00050066800',b't8000',b'e000500661zz'):
            self.assertIsNone(frame_key(invalid))
    def test_hub_instrumentation_frame_content_unchanged(self):
        class Port:
            is_open=True
            def __init__(self):self.writes=[]
            def write(self,b):self.writes.append(b);return len(b)
        c=Clock();m=Meter(c);h=SerialHub(gnss_mode='none');p=Port();h.ports['motor']=p
        h.can_diagnostics=type('D',(),{'meter':m})()
        data=thruster_frames((NEUTRAL,)*4);self.assertTrue(h.write('motor',data));self.assertEqual(p.writes,[f+b'\r' for f in data[:-1].split(b'\r')]);c.t=1
        self.assertEqual(m.snapshot()[0]['tx_frames'],4)
    def test_csv_flush_and_shutdown(self):
        with tempfile.TemporaryDirectory() as tmp,patch.dict('os.environ',{'USV_CAN_LOG_DIR':tmp}):
            d=Diagnostics(lambda x:None);d.start();d.meter.rx(b'e000500668'+b'00'*8+b'\r');time.sleep(.02);d.close()
            with (d.path/'can_load.csv').open(encoding='utf-8-sig') as f: rows=list(csv.DictReader(f))
            self.assertEqual(rows[-1]['rx_frames_total'],'1')
            with (d.path/'can_ids.csv').open(encoding='utf-8-sig') as f: rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),16)
    def test_60min_mock_duplex(self):
        c=Clock();m=Meter(c);tx=thruster_frames((NEUTRAL,)*4)
        rx=b''.join(f'e000{n}006{k}8'.encode()+b'00'*8+b'\r' for n in range(5,9) for k in (6,7))
        for i in range(36000):
            c.t=i/10
            if i%4==0:m.tx(tx,len(tx))
            if i%10==0:m.rx(rx)
        c.t=3600;row,ids=m.snapshot()
        self.assertEqual(row['tx_frames_total'],36000);self.assertEqual(row['rx_frames_total'],28800);self.assertEqual(row['combined_fps'],18)
        self.assertEqual(row['reference_20fps_pct'],90);self.assertEqual(row['peak_100ms_frames_session'],12)

if __name__=='__main__':unittest.main()
