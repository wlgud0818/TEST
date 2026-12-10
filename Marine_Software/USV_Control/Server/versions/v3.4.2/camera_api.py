"""Explicit opt-in SUNAPI update for Hanwha multi-sensor camera video profile.

Changes remote encoder state and can affect other RTSP clients/recorders. This is
NEVER invoked automatically by opening a preview or choosing a GUI dropdown.
"""
from __future__ import annotations
from urllib.parse import urlencode
from camera_stream import CameraSettings, QUALITY_PRESETS


class CameraConfigError(RuntimeError):
    pass


def profile_update_params(config: CameraSettings, channel: int) -> dict:
    """SUNAPI Video/Audio 2.8 videoprofile update, sensor channels 0...3."""
    config.validate()
    if config.mode != '한화 멀티센서':
        raise CameraConfigError('SUNAPI 직접 설정은 한화 멀티센서 카메라에서만 지원합니다.')
    if channel not in (0, 1, 2, 3):
        raise ValueError('channel must be 0..3')
    preset = QUALITY_PRESETS[config.quality]
    w, h = preset['source']
    codec = 'H264' if config.codec == 'H.264' else 'H265'
    return dict(msubmenu='videoprofile', action='update', Channel=channel,
                Profile=config.profile, EncodingType=codec,
                Resolution=f'{w}x{h}', FrameRate=config.target_fps,
                Bitrate=preset['bitrate_kbps'],
                **{f'{codec}.PriorityType': 'FrameRate',
                   f'{codec}.BitrateControlType': 'CBR',
                   f'{codec}.GOVLength': config.target_fps})


def sunapi_endpoint(host: str, script: str, scheme: str = 'http', port: int | None = None) -> str:
    # Host and scheme are never used without validation upstream.
    if scheme not in ('http', 'https'):
        raise ValueError('Unsupported web scheme')
    if script not in ('media.cgi', 'video.cgi'):
        raise ValueError('Unsupported CGI')
    return f'{scheme}://{host}{":"+str(port) if port else ""}/stw-cgi/{script}'


def _ok(response) -> bool:
    body = response.text.strip().lower()
    # Hanwha plain-text SUNAPI normally terminates success response with OK.
    return response.status_code == 200 and (body == 'ok' or body.endswith('\nok')
           or '"response"' in body and '"success"' in body)


def apply_camera_profile(config: CameraSettings, progress=None, *,
                         web_scheme: str = 'http', web_port: int | None = None,
                         session=None) -> tuple[int, ...]:
    """Apply a chosen bitrate/resolution/FPS/codec to all four remote sensors.

    Returns tuple of changed channel numbers. May raise CameraConfigError after
    partial success; caller must report changed channels and camera errors.
    """
    config.validate()
    if config.mode != '한화 멀티센서':
        raise CameraConfigError('카메라 설정은 한화 멀티센서 모드에서만 가능합니다.')
    if not config.username:
        raise CameraConfigError('카메라 관리자 계정을 입력하세요.')
    try:
        import requests
        from requests.auth import HTTPDigestAuth
    except ImportError as exc:
        raise CameraConfigError('requests 라이브러리가 설치되어 있지 않습니다.') from exc
    client = session if session is not None else requests.Session()
    client.auth = HTTPDigestAuth(config.username, config.password)
    client.trust_env = False
    success = []
    scripts = ('media.cgi', 'video.cgi')
    try:
        for channel in range(4):
            params = profile_update_params(config, channel)
            failure = ''
            for script in scripts:
                # Fallback only for unsupported CGI path, never on auth or validation failure.
                endpoint = sunapi_endpoint(config.host, script, web_scheme, web_port)
                try:
                    response = client.get(endpoint, params=params, timeout=(3, 5))
                except requests.RequestException:
                    failure = '장치 연결/응답 실패'
                    break
                if response.status_code == 404 and script == 'media.cgi':
                    continue
                if response.status_code == 401:
                    failure = '관리자 인증 실패(HTTP 401)'
                elif not _ok(response):
                    failure = f'카메라가 설정을 거절했습니다(HTTP {response.status_code})'
                else:
                    success.append(channel)
                    if progress:
                        progress(channel + 1, 4)
                    failure = ''
                break
            if failure:
                changed = ', '.join(str(x + 1) for x in success) or '없음'
                raise CameraConfigError(
                    f'CH{channel+1}: {failure}. 이미 변경된 채널: {changed}. '
                    '카메라 웹 설정에서 프로필 지원값과 상태를 확인하세요.')
    finally:
        if session is None:
            client.close()
    return tuple(success)
