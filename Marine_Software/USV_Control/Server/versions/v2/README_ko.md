# USV Manual Control v2 — Python GUI + Navigation_V2 수신기 수정본

## 핵심 결론

**중요: 원본 C# `Manual Control`은 TCP 서버가 아니라 `192.168.1.1:1001`로 접속하는 조종용 TCP 클라이언트입니다. 실제 TCP 수신 서버는 `Navigation_V2`입니다.** 이번 파일은 조종 GUI를 Python으로 개정하고, `Navigation_V2`의 Manual 수신 로직을 수정한 소스 파일까지 동봉했습니다.

문제 원인: 이전 Python GUI는 원본 47바이트 명령 패킷의 **16~19번 바이트(float32)** 를 항상 0으로 채웠습니다. 그러나 기존 `Navigation_V2`의 `HandleStraightMovement()`는 이 필드를 현재 Yaw와 비교해 PD 선회 보정을 수행하므로, 실제 Yaw가 0°가 아니면 Th2 또는 Th3의 명령을 **중립값 32767까지 제한**할 수 있습니다. 기존 C# 조종기는 W/S 최초 입력 시 실측 Yaw를 이 영역에 넣었습니다.

v2 Python은 해당 필드에 **실측 Yaw를 전송**하여 원본 수신기에서 생기는 잘못된 0° 기준 보정을 줄입니다. 하지만 원본 수신기의 `if / else if` 분기 구조는 **W+Q에서 Heading 값을 완전히 무시**합니다. 아래 `Navigation_V2_receiver_patch/Form1.cs`의 Manual 로직을 적용해야 4개 추진기 복합 제어를 보장할 수 있는 구조가 됩니다. **실제 모터 구동을 검증한 것은 아닙니다.**

## 제공 파일

- `app.py` — 개정 운영 UI: GPS 지도, 위치·실측 Yaw, 이동 궤적, 키보드, 네트워크 상태, 통신값, 설정, 긴급정지, 로그
- `map_view.py` — Tkinter Canvas OSM 타일 지도; 위치 추종/팬/줌/선수 방향 화살표/이동 궤적. 오프라인 좌표·선수 방향 표시 가능
- `protocol.py` — C# 수신 서버와 호환하는 47바이트 Manual/Stop, 55바이트 B1 telemetry, BIG-ENDIAN 인코딩/파싱
- `control.py` — W/S/A/D/Q/E 키 동시 입력, 100 ms 단일 타이머, 3축 명령 합성, 현 Yaw 패킷 동기화
- `receiver_mixer.py` — 수정된 C# 수신기와 동일한 추진기 명령 합성 **모의 계산기** (실제 RPM 측정값이 아님)
- `transport.py` — TCP 명령 전송(단일 송신자)/상태 수신/STOP 종료
- `demo_server.py` — 로컬 가상 서버, 수신 패킷과 예상 Th1~Th4 명령을 콘솔에 표시
- `Navigation_V2_receiver_patch/Form1.cs` — 제공하신 **Navigation_V2의 전체 Form1.cs**를 수정한 교체용 파일
- `Navigation_V2_receiver_patch/Form1.cs.patch` — 동일 변경사항의 unified diff
- `GUI_Preview_Live.png` — 시뮬레이션 연결 화면 예시 (지도 배경 타일 없는 시험 환경)
- `tests/` — 하드웨어 미연결 자동 테스트
- `run_windows.bat`, `build_windows.bat`, `build_fast_windows.bat` — 실행/EXE 생성

## Windows: Python UI 실행

1. Python 3.10 이상 설치 (Tkinter 포함, PATH/py launcher 설정).
2. 압축을 풀고 `run_windows.bat` 더블클릭 (또는 `py -3 app.py`).
3. `Navigation_V2`가 기동되어 있는 실제 장비에 접속하려면 기본 IP `192.168.1.1`, Port `1001`을 사용합니다.
4. TCP 연결 후 실측 Yaw가 수신되면 `MANUAL ON` 클릭. 수신 오류로 Yaw가 없거나 3초 이상 끊긴 경우 Manual 동작을 막고 STOP을 요청합니다.
5. `Limit`, `Gain`, `회전 %` 설정 후 `적용`을 누르고 W/S/A/D/Q/E 복합 입력을 시험합니다.
6. ESC/Relay 제어는 Manual ON 중에만 가능하며, 긴급 정지·연결 종료·포커스 상실 시 STOP을 요청합니다.

원본 GUI와 달리 타겟 헤딩 지정 기능, WP/DP 설정 UI는 **없습니다**. 구형 수신기와의 호환을 위한 실측 Yaw 필드는 존재하지만 Python UI에서 목표 헤딩을 설정하거나 자동 조타하지 않습니다.

**주의:** `Gain=1`, `Limit=2000`, `100 ms`라면 명령이 최대치에 도달하는 데 약 **200초**가 걸립니다. 불필요한 명령 증가를 피하면서 장비별 유효 범위를 확인한 후 설정하세요.

## Windows EXE 생성

- `build_windows.bat`: 전체 테스트 → PyInstaller `--onefile --windowed`; `dist\USV_Manual_Control_v2.exe` 생성.
- `build_fast_windows.bat`: 디렉터리형 배포. `dist\USV_Manual_Control_v2\USV_Manual_Control_v2.exe` 생성. 시작 속도가 더 빠를 수 있습니다.
- Python 실행 환경이 없는 다른 Windows 컴퓨터에서도 생성된 EXE를 실행할 수 있습니다.

> Windows용 EXE는 Windows에서 빌드해야 합니다. 여기에서 검증한 것은 Python 실행, GUI 구동, 로컬 TCP 통합 시험이며 Windows EXE 자체는 포함되어 있지 않습니다.

## 반드시 읽기: Navigation_V2 실제 수신기 적용

**기존 `Navigation_V2` 프로젝트를 백업한 후**:

1. 제공하신 원본 `Navigation_V2.zip`을 풀고 아래 위치를 찾습니다.
   `Navigation_V2/MainOP(SwarmControl_Mk.1)/MainOP(SwarmControl_Mk.1)/MainOP(SwarmControl_Mk.1)/WindowsFormsApp1/Form1.cs`
2. 위 파일을 백업한 뒤, 이 패키지의 `Navigation_V2_receiver_patch/Form1.cs`로 교체합니다.
3. 기존 Visual Studio WinForms 프로젝트를 열어 다시 빌드합니다. C# 서버 EXE는 본 환경에서 컴파일하지 못했습니다.
4. 기존에 사용 중이던 실제 장비의 서버 EXE는 **새 수신기 빌드 및 시험이 끝나기 전까지 교체하지 마세요**.
5. 수정된 서버는 원래의 Manual 데이터 오프셋을 그대로 수신하고, 목표 헤딩 PD를 사용하지 않으며, Surge+Sway+Heading 명령을 **4개 추진기에서 동시에 합성**합니다. 또한 TCP에서 47바이트 프레임을 완전히 읽고, 연결 종료 시 다음 TCP 연결을 기다리도록 수정했습니다.
6. C# 서버의 기존 WP/DP 코드는 변경하지 않았으나 Python GUI는 해당 명령을 전송하지 않습니다. 이는 사용하지 않는 서버 기능을 건드려 추가 고장을 만들지 않으려는 범위 제한입니다.

### 수신기 추진기 명령 (중립 32767)

`limit = min(abs(SpeedLimit), 32767)`, `surge/sway/heading`는 각각 `[-limit, limit]`로 제한.

- `Th1 = clamp(32767 + surge - sway + heading)`
- `Th2 = clamp(32767 + surge + sway + heading)`
- `Th3 = clamp(32767 + surge - sway - heading)`
- `Th4 = clamp(32767 + surge + sway - heading)`

각 채널은 `[32767-limit, 32767+limit]`로 최종 제한됩니다.

| 입력 예시 | Surge | Sway | Heading | Th1 | Th2 | Th3 | Th4 |
|---|---:|---:|---:|---:|---:|---:|---:|
| STOP/중립 | 0 | 0 | 0 | 32767 | 32767 | 32767 | 32767 |
| W | +2000 | 0 | 0 | 34767 | 34767 | 34767 | 34767 |
| W+Q (선회 25%) | +1600 | 0 | −400 | 33967 | 33967 | 34767 | 34767 |
| W+E (선회 25%) | +1600 | 0 | +400 | 34767 | 34767 | 33967 | 33967 |
| S | −2000 | 0 | 0 | 30767 | 30767 | 30767 | 30767 |

**매우 중요:** 이 값들은 C# 코드의 추력 명령 워드이고 **실제 측정 RPM이 아닙니다.** 제공된 C# 원본의 주석에 추진기 번호별 물리 위치가 **서로 다르게 기록된 부분이 있습니다**. 실제 선수/선미 및 좌현/우현에 연결된 Th1~Th4, 모터 방향, CW/CCW 부호, 추력-명령 스케일을 **현장에서 먼저 식별**한 후 W+Q 선회 방향을 검증하세요. 패치만으로 물리적 좌/우 선회가 검증되었다고 간주할 수 없습니다.

## 지도 기능 (가벼운 구성)

- Python 표준 라이브러리 **Tkinter** 기반; 외부 GUI 라이브러리/브라우저 엔진 필요 없음.
- 지도의 배경 타일은 OpenStreetMap (`tile.openstreetmap.org`)에서 **현재 보이는 범위만** HTTPS로 요청합니다. 타일 이용 시 인터넷 연결이 필요하고, 이미 로드한 타일은 사용자의 `%LOCALAPPDATA%\USV_Manual_Control\osm_tiles`에 저장해 재사용합니다.
- 인터넷 접속이 안 되면 배경 타일을 가져올 수 없지만, **B1 패킷에 포함된 위도/경도/Yaw를 이용한 격자 지도·선수 방향 아이콘은 계속 표시**됩니다.
- 실제 해역에서 인터넷이 없는 경우, 미리 해당 지역을 GUI에서 열어 **허용된 범위 안에서** 타일을 캐시하거나 별도로 라이선스를 준수한 오프라인 지도 타일을 같은 경로에 준비해야 실지도 배경을 볼 수 있습니다. OSM 공개 타일 서버에 대규모 다운로드를 시도하지 마세요.
- 지도 마커는 수신 B1의 위도(float32), 경도(float32), Yaw(float32)를 사용합니다. 위도/경도 0,0이나 범위 밖 데이터는 무시합니다.

## 시험 절차

장비를 구동하지 않으려면 다음과 같이 로컬 가상 서버를 사용합니다.

1. 터미널: `py -3 demo_server.py`
2. GUI: `py -3 app.py` 실행 후 서버 IP를 `127.0.0.1`로 지정.
3. 연결→Manual ON→W, W+Q, W+E, S 입력.
4. 시뮬레이터 콘솔에서 `Surge`, `Sway`, `Yaw`, `YawWire`, `expected words T1~T4`를 비교.
5. 자동 테스트: `py -3 -m unittest discover -s tests -v`.

**검증:** Python 33개 자동 테스트 및 Tk GUI↔로컬 TCP 서버 통합 시험은 통과했습니다. C# 서버 바이너리 컴파일·실제 USB/시리얼 추진기·ESC 실물 시험은 수행하지 않았습니다.

## 실물 안전 확인

1. 추진기를 **프로펠러 분리 또는 제작사에서 허용하는 안전한 무부하 상태**에서 점검합니다(수중 전용 추진기의 공회전은 금지될 수 있음).
2. 서버에서 각 Th1~Th4가 실제 어느 모터에 연결되는지 확인하고, W만 눌렀을 때 4개 출력이 중립값을 벗어나는지 확인합니다.
3. 그다음 W+Q, W+E가 예상하는 방향으로 차등 추력을 만드는지 확인합니다.
4. 키 해제, 창 포커스 상실, TCP 단절, STOP, Relay/ESC 조작을 개별 검증합니다.
5. TCP가 끊기는 순간 GUI의 STOP 패킷이 도착한다는 보장은 없습니다. **장비측 명령 수신 타임아웃/워치독으로 추진기를 중립화**해야 합니다. 기존 `Navigation_V2`에는 별도 워치독이 확인되지 않았으므로 물리 시험 전 반드시 점검하세요.
