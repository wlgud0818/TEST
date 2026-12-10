"""Passive host-side COM3 diagnostics. Never sends or changes serial data."""
from collections import Counter, deque
from datetime import datetime, timezone
from pathlib import Path
import csv
import os
import re
import threading
import time
import uuid

HEX = re.compile(rb'[0-9a-fA-F]+\Z')
EXPECTED_RX = tuple(f'e:{n:08X}' for m in range(5,9) for n in ((m<<16)+0x66,(m<<16)+0x67))
EXPECTED_TX = tuple(f'e:{n:08X}' for m in range(5,9) for n in ((m<<16)+0x64,(m<<16)+0x65))

def frame_key(line):
    # The installed wire format uses e (extended data); t = standard data
    # per SystemBase FAQ. Other configured type characters are not guessed.
    if not line: return None
    kind = line[:1]
    n = {b'e':8,b't':3}.get(kind)
    if n is None or len(line) < n+2: return None
    ident, dlc, payload = line[1:n+1], line[n+1:n+2], line[n+2:]
    if not HEX.fullmatch(ident) or dlc not in tuple(bytes([i]) for i in range(48,57)): return None
    ident = int(ident,16)
    if ident > (0x1fffffff if n==8 else 0x7ff): return None
    if len(payload)!=2*int(dlc) or (payload and not HEX.fullmatch(payload)): return None
    return f'{kind.decode()}:{ident:08X}'

class Stream:
    def __init__(self): self.pending=bytearray(); self.overflow=False
    def feed(self, data):
        keys=[]; bad=[]
        for b in data:
            if b==13:
                if self.overflow: bad.append('overlong record')
                else:
                    # Ignore optional LF after a CR, but not interior whitespace.
                    line=bytes(self.pending).lstrip(b'\n')
                    k=frame_key(line)
                    if k: keys.append(k)
                    else: bad.append(line[:48].hex())
                self.pending.clear(); self.overflow=False
            elif not self.overflow:
                if len(self.pending)<256: self.pending.append(b)
                else: self.overflow=True; self.pending.clear()
        return keys,bad

class Meter:
    def __init__(self, clock=time.monotonic):
        self.clock=clock; self.lock=threading.Lock(); self.start=self.previous=clock()
        self.count=Counter(); self.prev=Counter(); self.byid={}; self.stream=Stream()
        self.recent=deque(); self.peak100=0; self.peak1000=0; self.recent100=deque()
        self.last_rx=None; self.last_bytes=None; self.last_bad=''; self.last_error=''
        self.last_tx=None; self.min_tx_gap=None
        self.expected={('rx',k) for k in EXPECTED_RX}|{('tx',k) for k in EXPECTED_TX}
        self.max_ids=512
    def _frames(self,direction,keys,now):
        self.count[direction+'_frames']+=len(keys)
        for key in keys:
            k=(direction,key)
            if k not in self.byid and len(self.byid)>=self.max_ids and k not in self.expected:
                self.count['id_overflow_frames']+=1; continue
            # total, last, number of gaps, sum, min, max, previous count
            s=self.byid.setdefault(k,[0,None,0,0.,None,0.,0])
            if s[1] is not None:
                g=max(0.,now-s[1]); s[2]+=1; s[3]+=g; s[4]=g if s[4] is None else min(s[4],g); s[5]=max(s[5],g)
            s[0]+=1; s[1]=now
        if keys:
            for q,span in ((self.recent,.999999999),(self.recent100,.099999999)):
                while q and now-q[0][0]>span: q.popleft()
                q.append((now,len(keys)))
            self.peak100=max(self.peak100,sum(n for _,n in self.recent100))
            self.peak1000=max(self.peak1000,sum(n for _,n in self.recent))
    def rx(self,data):
        with self.lock:
            now=self.clock(); self.count['rx_bytes']+=len(data); self.last_bytes=now
            keys,bad=self.stream.feed(data); self.count['rx_unclassified_records']+=len(bad)
            if bad: self.last_bad=bad[-1]
            if keys: self.last_rx=now
            self._frames('rx',keys,now)
    def tx(self,data,written,error=None):
        # Only complete successful writes count as accepted frames. Partial or
        # exceptional writes have unknown wire delivery; count separately.
        keys,bad=Stream().feed(data)
        with self.lock:
            now=self.clock(); self.count['tx_attempts']+=1
            self.count['tx_requested_frames']+=len(keys); self.count['tx_requested_bytes']+=len(data)
            self.count['tx_unclassified_records']+=len(bad)
            if written is not None: self.count['tx_known_written_bytes']+=max(0,min(written,len(data)))
            if error is None and written==len(data):
                for _ in keys:
                    if self.last_tx is not None:
                        gap=max(0.,now-self.last_tx)
                        self.min_tx_gap=gap if self.min_tx_gap is None else min(self.min_tx_gap,gap)
                    self.last_tx=now
                self._frames('tx',keys,now)
            else:
                self.count['tx_failed_writes']+=1
                self.count['tx_uncertain_frames']+=len(keys)
                self.last_error=str(error or 'partial write')[:180]
    def guard_event(self, kind, error=None):
        with self.lock:
            self.count[kind] += 1
            if error is not None: self.last_error = str(error)[:180]
    def open_error(self,error):
        with self.lock:
            self.count['motor_open_errors']+=1; self.last_error=str(error)[:180]
    def read_error(self,error):
        with self.lock:
            self.count['rx_read_errors']+=1; self.last_error=str(error)[:180]
    def snapshot(self):
        with self.lock:
            now=self.clock(); dt=now-self.previous
            if dt<=0: return None
            c=self.count; delta=c-self.prev; self.prev=c.copy(); self.previous=now
            tx=delta['tx_frames']/dt; rx=delta['rx_frames']/dt
            row={'utc':datetime.now(timezone.utc).isoformat(timespec='milliseconds'),'elapsed_s':round(now-self.start,6),'window_s':round(dt,6)}
            for k in ('tx_frames','rx_frames','tx_requested_frames','tx_uncertain_frames','tx_attempts','tx_failed_writes','tx_requested_bytes','tx_known_written_bytes','rx_bytes','rx_unclassified_records','tx_unclassified_records','rx_read_errors','motor_open_errors','id_overflow_frames','tx_validation_rejects','tx_cancelled_groups','tx_boundary_faults','tx_busy_drops'):
                row[k]=delta[k]; row[k+'_total']=c[k]
            row.update(session_tx_fps=round(c['tx_frames']/(now-self.start),3),session_rx_fps=round(c['rx_frames']/(now-self.start),3),session_combined_fps=round((c['tx_frames']+c['rx_frames'])/(now-self.start),3),session_reference_20fps_pct=round((c['tx_frames']+c['rx_frames'])/(now-self.start)/20*100,2),tx_fps=round(tx,3),rx_fps=round(rx,3),combined_fps=round(tx+rx,3),reference_20fps_pct=round((tx+rx)/20*100,2),peak_100ms_frames_session=self.peak100,peak_1s_frames_session=self.peak1000,rx_valid_age_s='' if self.last_rx is None else round(now-self.last_rx,3),rx_byte_age_s='' if self.last_bytes is None else round(now-self.last_bytes,3),rx_pending_bytes=len(self.stream.pending),rx_overlong_pending=int(self.stream.overflow),last_unclassified_hex=self.last_bad,last_serial_error=self.last_error)
            row['tx_host_min_gap_ms']='' if self.min_tx_gap is None else round(self.min_tx_gap*1000,3)
            ids=[]
            for direction,key in sorted(self.expected|set(self.byid)):
                s=self.byid.get((direction,key),[0,None,0,0.,None,0.,0]); n=s[0]-s[6]; s[6]=s[0]
                # Lowercase internal direction matches expected rows below.
                ids.append(dict(utc=row['utc'],elapsed_s=row['elapsed_s'],window_s=row['window_s'],direction=direction.upper(),can_id='0x'+key[2:],frame_type=key[0],count=n,total=s[0],fps=round(n/dt,3),gap_samples=s[2],mean_gap_ms=round(s[3]/s[2]*1000,3) if s[2] else '',min_gap_ms=round(s[4]*1000,3) if s[4] is not None else '',max_gap_ms=round(s[5]*1000,3) if s[2] else '',last_seen_age_s=round(now-s[1],3) if s[1] is not None else ''))
            return row,ids

class Diagnostics:
    def __init__(self,log):
        self.meter=Meter(); self.log=log; self.stop=threading.Event(); self.thread=None
        base=Path(os.environ.get('USV_CAN_LOG_DIR') or Path(os.environ.get('LOCALAPPDATA') or Path.home())/'KIOST_USV'/'CAN_Diagnostics')
        self.path=base/(datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
    def start(self):
        self.thread=threading.Thread(target=self._run,name='CAN_Diagnostics',daemon=True); self.thread.start()
    def _run(self):
        try:
            self.path.mkdir(parents=True,exist_ok=False)
            with (self.path/'can_load.csv').open('w',newline='',encoding='utf-8-sig') as a, (self.path/'can_ids.csv').open('w',newline='',encoding='utf-8-sig') as b:
                aw=bw=None
                self.log(f'CAN diagnostics CSV: {self.path}')
                while True:
                    done=self.stop.wait(1.)
                    sample=self.meter.snapshot()
                    if sample:
                        row,ids=sample
                        if aw is None:
                            aw=csv.DictWriter(a,fieldnames=list(row)); aw.writeheader()
                            bw=csv.DictWriter(b,fieldnames=list(ids[0])); bw.writeheader()
                        aw.writerow(row); bw.writerows(ids); a.flush(); b.flush()
                    if done: break
        except Exception as exc:
            self.log(f'CAN diagnostics logging failed (control unchanged): {exc}')
    def close(self):
        self.stop.set()
        if self.thread: self.thread.join(timeout=1.5)
