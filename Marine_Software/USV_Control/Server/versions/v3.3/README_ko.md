# USV Manual Control v3.3 — 4채널 카메라 통합

## 기준 버전 및 적용 범위

- 기반: **USV Manual Control v3.2** (변경 없이 유지한 사항: 47바이트 Manual 명령 송신, 55바이트 텔레메트리 수신, W/S/A/D/Q/E 및 2키 복합 제어, 지도/해도, GPS 60분 궤적, 선택 경로, 10 Hz TXT 로그)
- 신규: **Hanwha Vision PNM-9085RQZ1** 영상 스트림 4개 동시 표시
- 화면: 1920×1080 모니터에서 기본 창 **1870×960** (Windows 화면 배율 100% 권장)
- 본 프로젝트는 카메라 및 USV 수신기에 직접 접속하는 **TCP 클라이언트형 운용 프로그램**입니다. 기존 Navigation Manual v3.2는 수정하지 않습니다.

## 카메라 모델 / 60fps 요구사항

제조사 공식 PNM-9085RQZ1 스펙: **H.264/H.265 최대 30fps/채널** (주파수 60Hz 기준). 실제 카메라가 60개의 서로 다른 영상을 송출할 수는 없습니다.

- 영상: 최대 **30fps/CH**를 수신/표시 (카메라 프로필 설정과 네트워크/PC 성능에 의존)
- 프로그램 GUI: 최대 **60Hz**로 새 프레임 유무를 점검 (16ms 간격)
- 표시용 영상: **480×270** 이미지로 축소 (각 화면 칸 실제 크기에 맞춰 축소)
- 원본 전송 부하를 낮추려면 **카메라 자체 웹 설정에서 `profile2`를 H.264, 640×360 또는 800×448, 최대 30fps, 비트레이트 낮음** 등으로 구성해야 합니다. 프로그램에서 480×270으로 축소만 해도 네트워크로 전송되는 원본 스트림 해상도는 자동으로 줄어들지 않습니다.
- 디코딩/연결: 채널별 작업 스레드 4개에서 FFmpeg/OpenCV를 사용합니다. 최신 프레임 1장만 보관하고 무한 큐를 만들지 않습니다. 메인 Tk 스레드에서는 **표시만** 합니다.

## RTSP 접속

카메라 IP `192.168.1.100`, RTSP 포트 `554`, 계정 `admin`이 기본 입력되어 있습니다. **비밀번호는 사용자가 화면의 비밀번호 입력란에 직접 넣어야 합니다.** 비밀번호를 프로젝트/EXE/로그에 하드코딩하지 않았습니다. 환경변수 `USV_CAMERA_PASSWORD`를 지정해 실행할 수도 있습니다. 개인정보가 포함된 화면 녹화/로그에 비밀번호를 노출하지 마세요.

RTSP 타입 기본값: `한화 멀티센서`, 프로필: `2`.

| 영상 카드 | 실제 카메라 | RTSP 경로 (인증정보 제외) |
|---|---|---|
| CH1 정면 | 센서 1 | `rtsp://192.168.1.100:554/0/profile2/media.smp` |
| CH2 좌현 | 센서 2 | `rtsp://192.168.1.100:554/1/profile2/media.smp` |
| CH3 후면 | 센서 3 | `rtsp://192.168.1.100:554/2/profile2/media.smp` |
| CH4 우현 | 센서 4 | `rtsp://192.168.1.100:554/3/profile2/media.smp` |

**실제 센서 번호와 방향은 현장 설치 기준이므로**, 최초 화면에서 정면/좌현/후면/우현이 맞는지 확인하세요. 한화는 카메라 채널 번호가 0부터 시작합니다.

연결은 **각 채널별로 자동 재시도**합니다. 비디오 스레드는 USV 통신/Manual 제어와 독립이며 RTSP 재접속 중에도 제어 TCP, GNSS 수신, 10Hz 로그는 유지됩니다.

카메라가 클라이언트 PC에 물리적으로 연결되어 있어도, **운용 PC에서 `192.168.1.100`으로 IP 접속이 가능해야** RTSP를 직접 볼 수 있습니다. 별도 격리된 NIC/서브넷에 있어 서버 PC가 해당 IP에 접근할 수 없으면 라우팅 설정 또는 별도 중계가 필요합니다.

### 접속 방법

1. 카메라가 `192.168.1.100`인지 확인. Windows PowerShell에서 `Test-NetConnection 192.168.1.100 -Port 554` 검사.
2. `run_windows.bat`으로 실행한 다음 화면에서 비밀번호 입력.
3. `4CH 영상 연결` 클릭. 각 카드 오른쪽에 프레임 수치 또는 재접속 상태 표시.
4. 연결이 안 되면 카메라 관리자 화면에서 각 센서 `profile2` 활성화 여부 / RTSP 포트 / 코덱을 확인. 먼저 VLC로 1개 채널 RTSP 접속을 시험해도 됩니다.
5. `중지` 버튼으로 영상 스트림만 중지 가능 (USV TCP 연결 유지).

## Windows Python 실행

Python 3.10 이상 설치 후 `run_windows.bat`을 실행. 첫 실행 시 OpenCV, Pillow, PyProj 등 필요한 라이브러리를 설치합니다.

또는 명령행에서:

```powershell
py -3 -m pip install -r requirements.txt
py -3 app.py
```

### Windows EXE 제작

- `build_windows.bat`: 단일 파일 `dist\USV_Manual_Control_v3_3.exe`
- `build_fast_windows.bat`: 폴더 배포 `dist\USV_Manual_Control_v3_3\USV_Manual_Control_v3_3.exe`
- `pyinstaller --collect-all cv2` 사용: 영상 디코더 DLL 누락을 줄이기 위함
- EXE 자체는 이 파일에 포함되어 있지 않습니다. Windows에서 직접 빌드해야 합니다.

## 테스트/검증 범위

- `python -m unittest discover -s tests -v`: **65개 테스트 통과**
- RTSP 주소/센서 매핑, 암호 URL 특수문자 인코딩, 카메라 최대 FPS 설정, 모의 영상 디코딩·축소·동시 비차단 시작 테스트
- 기존 58개 통신/Manual/GNSS/지도/해도/로그 테스트 통과
- 1920×1080 가상 모니터에서 **1870×960** GUI 실행 및 PNG 화면 캡처 확인
- `GUI_Preview_v3_3.png`는 실제 카메라 영상이 아닌 **카메라 4채널 시험 패턴**입니다.
- **실제 PNM-9085RQZ1 네트워크 접속/인증/30fps/Windows EXE 구동은 현장에서 확인 필요**. 기본 RTSP 경로가 장비 펌웨어/프로필 설정에 따라 다를 수 있으므로 다른 프로필로 변경하거나 사용자 지정 모드를 사용할 수 있습니다.

## 공식 참고 자료

- 카메라 사양: https://www.hanwhavision.com/en-ca/products/product-details/PNM-9085RQZ1
- 한화 RTSP URL 설명: https://support.hanwhavision.com/hc/en-001/articles/47782445700243-RTSP-URL-Information-for-Hanwha-Devices
