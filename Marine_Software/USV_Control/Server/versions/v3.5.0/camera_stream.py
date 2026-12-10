"""Low-latency 4-channel PNM-9085RQZ1 video workers, independent of USV control.

Video decoding never occurs in Tk. PyAV is preferred (FFmpeg native downscale),
OpenCV remains a tested fallback. Only one latest RGB frame is retained / channel.
All setting changes to the physical camera require an explicit separate API action.
"""
from __future__ import annotations
from dataclasses import dataclass
from urllib.parse import quote
import os
import threading
import time
from typing import Optional

CAMERA_MODEL = 'PNM-9085RQZ1'
MAX_SOURCE_FPS = 30
LABELS = ('정면', '좌현', '후면', '우현')
RTSP_MODES = ('한화 멀티센서', '한화 NVR', '한화 DVR', '사용자 지정')
QUALITY_PRESETS = {
    # stream resolution and bitrate are applied to camera only via explicit SUNAPI button
    '높음': {'source': (800, 448), 'preview': (480, 270), 'bitrate_kbps': 1600},
    '중간': {'source': (640, 360), 'preview': (400, 225), 'bitrate_kbps': 850},
    '낮음': {'source': (320, 240), 'preview': (320, 180), 'bitrate_kbps': 384},
}
FPS_OPTIONS = (10, 15, 20, 25, 30)
CODEC_OPTIONS = ('H.264', 'H.265')
BACKENDS = ('자동', 'PyAV', 'OpenCV')


@dataclass(frozen=True)
class CameraSettings:
    host: str = '192.168.1.100'
    port: int = 554
    username: str = 'admin'
    password: str = ''
    mode: str = RTSP_MODES[0]
    profile: int = 2
    custom_template: str = 'rtsp://{host}:{port}/{channel}/profile{profile}/media.smp'
    preview_width: int = 400
    preview_height: int = 225
    target_fps: int = 30   # local conversion/render ceiling, not remote camera FPS setting
    quality: str = '중간'
    codec: str = 'H.264'
    backend: str = '자동'

    def validate(self) -> None:
        if not self.host or any(c in self.host for c in '\n\r /\\@'):
            raise ValueError('카메라 IP/호스트를 확인하세요.')
        if not (1 <= self.port <= 65535):
            raise ValueError('RTSP 포트는 1~65535입니다.')
        if self.mode not in RTSP_MODES:
            raise ValueError('지원하지 않는 RTSP 타입입니다.')
        if not (1 <= self.profile <= 30):
            raise ValueError('프로필 번호는 1~30입니다.')
        if not (160 <= self.preview_width <= 1280 and 90 <= self.preview_height <= 720):
            raise ValueError('미리보기 해상도를 확인하세요.')
        if not (1 <= self.target_fps <= MAX_SOURCE_FPS):
            raise ValueError('표시 목표 FPS는 1~30입니다.')
        if self.quality not in QUALITY_PRESETS or self.codec not in CODEC_OPTIONS:
            raise ValueError('화질 또는 코덱 선택이 올바르지 않습니다.')
        if self.backend not in BACKENDS:
            raise ValueError('지원하지 않는 디코더입니다.')
        if self.mode == '사용자 지정':
            if not self.custom_template.startswith(('rtsp://', 'http://')):
                raise ValueError('URL 템플릿은 rtsp:// 또는 http://로 시작해야 합니다.')
            try:
                self.custom_template.format(host=self.host, port=self.port,
                                            channel=0, channel1=1, profile=self.profile)
            except (KeyError, ValueError) as exc:
                raise ValueError('URL 템플릿의 자리표시자를 확인하세요.') from exc


def build_stream_url(config: CameraSettings, index: int) -> str:
    config.validate()
    if not 0 <= index < 4:
        raise ValueError('카메라 채널은 1~4입니다.')
    if config.mode == '한화 멀티센서':
        path = f'/{index}/profile{config.profile}/media.smp'
    elif config.mode == '한화 NVR':
        path = f'/LiveChannel/{index}/media.smp'
    elif config.mode == '한화 DVR':
        path = f'/{index}'
    else:
        path = None
    if path is not None:
        user = quote(config.username, safe='')
        password = quote(config.password, safe='')
        auth = f'{user}:{password}@' if config.username else ''
        return f'rtsp://{auth}{config.host}:{config.port}{path}'
    url = config.custom_template.format(host=config.host, port=config.port,
                                        channel=index, channel1=index + 1,
                                        profile=config.profile)
    if config.username and '://' in url and '@' not in url.split('://', 1)[1].split('/', 1)[0]:
        scheme, rest = url.split('://', 1)
        user = quote(config.username, safe='')
        password = quote(config.password, safe='')
        url = f'{scheme}://{user}:{password}@{rest}'
    return url


class CameraWorker:
    def __init__(self, index: int, config: CameraSettings):
        self.index = index
        self.config = config
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._frame = None
        self._sequence = 0
        self._state = '연결 대기'
        self._fps = 0.0          # transformed frames published for GUI, measured
        self._decoded_fps = 0.0  # actual frames returned by video decoder, measured
        self._source_fps = 0.0   # negotiated nominal FPS from camera
        self._last_frame = 0.0
        self._codec = '--'
        self._source_size = '--'
        self._backend = '--'
        self._bitrate_kbps = 0.0 # available with PyAV packet sizes, not OpenCV

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f'RTSP-{self.index+1}', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        # FFmpeg blocking operations may outlive the join; workers remain daemon.
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.05)

    def snapshot(self, last_sequence: int):
        with self._lock:
            new = self._frame if self._sequence != last_sequence else None
            return new, self._sequence, self._state, self._fps, self._source_fps

    def diagnostics(self) -> dict:
        with self._lock:
            return dict(state=self._state, converted_fps=self._fps,
                        decoded_fps=self._decoded_fps, nominal_fps=self._source_fps,
                        codec=self._codec, source_size=self._source_size,
                        backend=self._backend, bitrate_kbps=self._bitrate_kbps,
                        age_s=(time.monotonic()-self._last_frame if self._last_frame else None))

    def _status(self, status: str) -> None:
        with self._lock:
            self._state = status
            if status != '영상 수신 중':
                self._fps = 0.0
                self._decoded_fps = 0.0

    def _metadata(self, *, codec: str, size: str, nominal_fps: float, backend: str):
        with self._lock:
            self._codec = codec
            self._source_size = size
            self._source_fps = nominal_fps if 0 < nominal_fps < 61 else 0.0
            self._backend = backend

    def _publish(self, rgb, now: float) -> None:
        with self._lock:
            self._frame = rgb
            self._sequence += 1
            self._last_frame = now

    def _run(self) -> None:
        url = build_stream_url(self.config, self.index)
        use_pyav = self.config.backend in ('자동', 'PyAV')
        if use_pyav:
            try:
                import av
            except ImportError:
                if self.config.backend == 'PyAV':
                    self._status('PyAV 미설치')
                    return
            else:
                if self.config.backend == 'PyAV':
                    self._loop(lambda: self._read_pyav(av, url))
                else:
                    # Auto mode recovers with OpenCV if PyAV fails on a particular
                    # camera firmware/codec (RTSP may stall or reject low-delay flags).
                    try:
                        self._read_pyav(av, url)
                    except Exception:
                        self._status('PyAV 실패 · OpenCV 전환')
                    if not self._stop.is_set():
                        self._loop(lambda: self._read_opencv(url))
                return
        self._loop(lambda: self._read_opencv(url))

    def _loop(self, reader) -> None:
        delay = 1.5
        while not self._stop.is_set():
            self._status('RTSP 접속 중')
            try:
                reader()
                delay = 1.5
            except ImportError:
                self._status('영상 라이브러리 미설치')
                break
            except Exception:
                # URLs, credentials and user/password must never be exposed in logs.
                self._status('영상 오류 · 자동 재연결')
            if self._stop.wait(delay):
                break
            delay = min(10.0, delay * 1.4)
        self._status('영상 중지')

    def _read_pyav(self, av, url: str):
        """FFmpeg RTSP demux; use slice threads to minimize decode latency."""
        try:
            # timeout in seconds: (open timeout, read timeout)
            container = av.open(url, mode='r', options={
                'rtsp_transport': 'tcp',
                'max_delay': '150000',
                'reorder_queue_size': '0',
                'fflags': 'nobuffer',
                'analyzeduration': '250000',
                'probesize': '32768',
            }, timeout=(4.0, 3.0))
        except Exception:
            self._status('RTSP 연결 실패')
            raise
        try:
            stream = next((s for s in container.streams if s.type == 'video'), None)
            if stream is None:
                raise RuntimeError('No video stream')
            # FRAME/AUTO threading gives throughput but significantly increases latency.
            try:
                stream.thread_type = 'SLICE'
                stream.codec_context.thread_count = 2
            except Exception:
                pass
            ctx = stream.codec_context
            nominal = float(stream.average_rate) if stream.average_rate else 0.0
            self._metadata(codec=ctx.name.upper() if ctx.name else '--',
                           size=f'{ctx.width}×{ctx.height}', nominal_fps=nominal,
                           backend='PyAV')
            self._status('영상 수신 중')
            start = time.monotonic()
            decoded = converted = bytes_rx = 0
            last_publish = 0.0
            frame_gap = 1.0 / self.config.target_fps
            for packet in container.demux(stream):
                if self._stop.is_set():
                    break
                bytes_rx += max(0, getattr(packet, 'size', 0) or 0)
                for frame in packet.decode():
                    if self._stop.is_set():
                        break
                    now = time.monotonic()
                    decoded += 1
                    if now - last_publish >= frame_gap - 0.002:
                        # Scale and color convert in libswscale, not in Tk thread.
                        small = frame.reformat(width=self.config.preview_width,
                                               height=self.config.preview_height,
                                               format='rgb24')
                        try:
                            rgb = small.to_ndarray(threads=1)
                        except TypeError:
                            rgb = small.to_ndarray()
                        self._publish(rgb, now)
                        converted += 1
                        last_publish = now
                    if now - start >= 1.0:
                        elapsed = now-start
                        with self._lock:
                            self._decoded_fps = decoded/elapsed
                            self._fps = converted/elapsed
                            self._bitrate_kbps = bytes_rx*8/1000/elapsed
                        start, decoded, converted, bytes_rx = now, 0, 0, 0
        finally:
            container.close()

    def _read_opencv(self, url: str):
        import cv2
        os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS',
                              'rtsp_transport;tcp|fflags;nobuffer|max_delay;150000')
        opts = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 4000,
                cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3000]
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, opts)
        try:
            if not cap.isOpened():
                self._status('RTSP 연결 실패')
                raise ConnectionError('RTSP unavailable')
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            nominal = cap.get(cv2.CAP_PROP_FPS)
            w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            self._metadata(codec='카메라 코덱(미확인)', size=f'{w}×{h}',
                           nominal_fps=nominal, backend='OpenCV')
            self._status('영상 수신 중')
            begin = time.monotonic()
            decoded = converted = 0
            last_publish = 0.0
            bad = 0
            frame_gap = 1.0 / self.config.target_fps
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    bad += 1
                    if bad >= 3:
                        raise ConnectionError('RTSP interrupted')
                    continue
                bad = 0
                now = time.monotonic()
                decoded += 1
                if now-last_publish >= frame_gap-0.002:
                    if frame.shape[1] != self.config.preview_width or frame.shape[0] != self.config.preview_height:
                        frame = cv2.resize(frame, (self.config.preview_width, self.config.preview_height),
                                           interpolation=cv2.INTER_AREA if frame.shape[1] > self.config.preview_width else cv2.INTER_LINEAR)
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    self._publish(rgb, now)
                    converted += 1
                    last_publish = now
                if now-begin >= 1.0:
                    delta = now-begin
                    with self._lock:
                        self._decoded_fps = decoded/delta
                        self._fps = converted/delta
                    begin, decoded, converted = now, 0, 0
        finally:
            cap.release()


class CameraManager:
    def __init__(self) -> None:
        self.workers: list[CameraWorker] = []

    def start(self, config: CameraSettings) -> None:
        config.validate()
        self.stop()
        self.workers = [CameraWorker(idx, config) for idx in range(4)]
        for worker in self.workers:
            worker.start()

    def stop(self) -> None:
        old = self.workers
        self.workers = []
        for worker in old:
            worker.stop()
