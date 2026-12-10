"""Four isolated low-latency RTSP workers for Hanwha PNM-9085RQZ1.

This specific camera outputs up to 30 native frames per second per sensor.
The application display checks for new frames up to 60 times/second; it
does not synthesize or claim 60 distinct frames from a 30 fps source.

Never execute video decode in Tk loop.

Each worker keeps just the newest decoded frame (no growing queue) and connects
asynchronously. No credential strings are logged or persisted by this module.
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


@dataclass(frozen=True)
class CameraSettings:
    host: str = '192.168.1.100'
    port: int = 554
    username: str = 'admin'
    password: str = ''
    mode: str = RTSP_MODES[0]
    profile: int = 2
    custom_template: str = 'rtsp://{host}:{port}/{channel}/profile{profile}/media.smp'
    preview_width: int = 480
    preview_height: int = 270
    target_fps: int = MAX_SOURCE_FPS

    def validate(self) -> None:
        if not self.host or any(c in self.host for c in '\n\r /\\@'):
            raise ValueError('카메라 IP 주소를 확인하세요.')
        if not (1 <= self.port <= 65535):
            raise ValueError('RTSP 포트는 1~65535입니다.')
        if self.mode not in RTSP_MODES:
            raise ValueError('지원하지 않는 카메라 타입입니다.')
        if not (1 <= self.profile <= 30):
            raise ValueError('프로필은 1~30입니다.')
        if not (160 <= self.preview_width <= 1280 and 90 <= self.preview_height <= 720):
            raise ValueError('미리보기 해상도를 확인하세요.')
        if not (1 <= self.target_fps <= MAX_SOURCE_FPS):
            raise ValueError(f'PNM-9085RQZ1 영상 수신 목표는 최대 {MAX_SOURCE_FPS}fps입니다.')
        if self.mode == '사용자 지정':
            if not self.custom_template.startswith('rtsp://') and not self.custom_template.startswith('http://'):
                raise ValueError('사용자 지정 URL은 rtsp:// 또는 http://로 시작해야 합니다.')
            try:
                self.custom_template.format(host=self.host, port=self.port,
                                            channel=0, channel1=1, profile=self.profile)
            except (KeyError, ValueError) as exc:
                raise ValueError('URL 템플릿 자리표시자를 확인하세요.') from exc


def build_stream_url(config: CameraSettings, index: int) -> str:
    """Uses 0-based channels for Wisenet multi-sensor, NVR and DVR."""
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
    # Custom strings may be templates from the user's system. Never log URLs.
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
        self._fps = 0.0
        self._source_fps = 0.0
        self._last_frame = 0.0

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f'RTSP-{self.index+1}', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        # A blocking FFmpeg read may outlive this wait; daemon ensures clean app exit.
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.05)

    def snapshot(self, last_sequence: int):
        """(newest RGB array or None, sequence, public state, measured FPS, source FPS)."""
        with self._lock:
            new = self._frame if self._sequence != last_sequence else None
            return new, self._sequence, self._state, self._fps, self._source_fps

    def _status(self, status: str) -> None:
        with self._lock:
            self._state = status
            if status != '영상 수신 중':
                self._fps = 0.0  # Never show the previous stream's FPS after disconnect.

    def _run(self) -> None:
        try:
            import cv2
        except ImportError:
            self._status('OpenCV 설치 필요')
            return
        # Configure FFmpeg on worker start, before opening. OpenCV options are
        # process-level; all four workers share the same RTSP transport TCP.
        os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS', 'rtsp_transport;tcp')
        url = build_stream_url(self.config, self.index)
        retry_delay = 2.0
        while not self._stop.is_set():
            self._status('RTSP 접속 중')
            cap = None
            try:
                cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG,
                                       [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 4000,
                                        cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2500])
                if not cap.isOpened():
                    raise ConnectionError('RTSP connection unavailable')
                try:
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                except Exception:
                    pass
                raw_fps = cap.get(cv2.CAP_PROP_FPS)
                with self._lock:
                    self._source_fps = raw_fps if 0 < raw_fps < 301 else 0.0
                self._status('영상 수신 중')
                retry_delay = 2.0
                fps_sample_start = time.monotonic()
                fps_frames = 0
                next_emit = 0.0
                error_count = 0
                while not self._stop.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        error_count += 1
                        if error_count >= 3:
                            self._status('신호 끊김 · 재연결')
                            break
                        continue
                    error_count = 0
                    now = time.monotonic()
                    if now < next_emit:
                        continue  # consume without building an unbounded frame backlog
                    next_emit = now + 1.0 / self.config.target_fps
                    if (frame.shape[1], frame.shape[0]) != (self.config.preview_width, self.config.preview_height):
                        frame = cv2.resize(frame, (self.config.preview_width,
                                                   self.config.preview_height),
                                           interpolation=cv2.INTER_AREA if frame.shape[1] > self.config.preview_width else cv2.INTER_LINEAR)
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    with self._lock:
                        self._frame = rgb
                        self._sequence += 1
                        self._last_frame = now
                    fps_frames += 1
                    if now - fps_sample_start >= 1.0:
                        with self._lock:
                            self._fps = fps_frames / (now - fps_sample_start)
                        fps_frames = 0
                        fps_sample_start = now
            except ConnectionError:
                self._status('연결 실패 · 재시도')
            except Exception:
                # Never include the URL, exception, or authentication info in the GUI.
                self._status('디코딩 오류 · 재시도')
            finally:
                if cap is not None:
                    cap.release()
            if self._stop.wait(retry_delay):
                break
            retry_delay = min(retry_delay * 1.6, 12.0)
        self._status('영상 중지')


class CameraManager:
    def __init__(self) -> None:
        self.workers: list[CameraWorker] = []

    def start(self, config: CameraSettings) -> None:
        config.validate()
        # Never touch controller or TCP: camera failures are independent.
        self.stop()
        self.workers = [CameraWorker(idx, config) for idx in range(4)]
        for worker in self.workers:
            worker.start()

    def stop(self) -> None:
        old = self.workers
        self.workers = []
        for worker in old:
            worker.stop()
