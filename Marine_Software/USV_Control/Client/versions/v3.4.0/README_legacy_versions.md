# Navigation Manual v3.3.2 (클라이언트 수신 GUI)

## 이번 버전 변경사항

1. 사용자 제공 **KIOST 국문상하조합 CI**를 헤더에 추가하고 프로젝트 이름 및 EXE 이름을 v3.3.2로 통일했습니다. `assets/kiost_header.png`가 실행파일에 포함됩니다.
2. GNSS Yaw/Pitch/Roll, 속력, RPM, 전압, 모터 전류·온도, 배터리 전류의 **화면 표시를 소수점 셋째 자리**로 변경했습니다. 위도/경도는 기존 7자리 유지. 원본 NMEA 파싱 및 55바이트 전송 구조(`float32`)는 변경하지 않았습니다.
3. 배터리 전류 레이블에서 **`(추정)`을 삭제**했습니다. 개별 추진기에서 기존처럼 `CMD 34767` 등의 실제 명령 원시값은 유지하되, 하단 안내 문구의 **`CMD 원시값`은 삭제**했습니다.
4. CI 추가로 헤더가 커진 만큼 GUI 높이를 790px로 조정하고 이벤트 로그 잘림을 방지했습니다.
5. COM3 SAC4 모터 데이터 수신, COM5 VN300 수신, COM10 GPS 대체, GNSS 미사용, HYPACK UDP 127.0.0.1:50000 공유, Manual 추력 배분, ESC/Relay/Winch 및 기존 47바이트 제어/55바이트 응답은 변경하지 않았습니다.

### 실행 및 EXE

- Python: `run_windows.bat` 또는 `python app.py`
- Windows EXE: `build_windows.bat` → `dist\Navigation_Manual_v3_3_2.exe`
- CI 이미지 `assets/kiost_header.png`는 PyInstaller `--add-data` 옵션으로 포함합니다.
- `GUI_Preview_v3_3_2.png`는 모의 상태값을 넣은 실제 Tk GUI 캡처이며, SAC4 실측값이 아닙니다.

### 장비 설정 및 데이터 해석

- 기존 SAC4 배터리 전류 변환 계수의 현장 교정 필요성은 유지됩니다. 화면에서 `(추정)`을 제거한 것은 레이블 변경일 뿐 측정 검증을 완료했다는 의미가 아닙니다.
- 소수점 3자리 표시는 분해능/정확도 향상을 뜻하지 않습니다. 원본 제조사 센서 출력 및 변환 계수에 따라 실효 정확도는 다릅니다.
- 실제 Windows EXE 및 해상 실장 시험은 별도 확인해야 합니다.

---

## 이전 v3.3.1 기능 및 운용 매뉴얼 (계승)

# Navigation Manual v3.3.1 — USV 서버 v3.4.1 전용 호환 추력 배분 패치

**현재 운용 중인 v3.3에 대해 `hardware.mix` 및 INS Yaw 유효성만 수정한 최소 동반 버전입니다.**
서버 `USV Manual Control v3.4.1`에서 W+A/W+D를 '서로 반대쪽 선수·선미 추진기 한 쌍'으로 배분하려면
해당 수신기 수정이 반드시 필요합니다. 서버만 변경하면 이 동작은 바뀌지 않습니다.

1. `hardware.py`는 W+A→T1/T2 감속, W+D→T3/T4 감속으로 변경; S+A/D는 후진 부호에 맞게 쌍을 바꿉니다.
2. 기존 W+Q/W+E 한쪽 선수 감속 및 단독 축 명령, COM3·COM4·COM8, Relay/ESC, SAC4 데이터 수신은 유지합니다.
3. `service.py`는 INS가 없거나 `$VNINS`가 2초 이상 수신되지 않으면 기존 55바이트 B1의 `yaw` float32에
   NaN을 넣어 보냅니다. 55바이트 크기와 필드 위치는 불변입니다. 이는 **실측 Yaw 0°와 미수신을 구분**하기 위함입니다.
4. VN300의 `$GPHDT`는 여전히 클라이언트 내부에서 파싱하지 않으며 COM5→127.0.0.1:50000 HYPACK UDP 원본 전달은 유지됩니다.
5. `hardware.py`의 `DIAGONAL_PAIR_INVERTED=False`를 실제 장비의 대각 방향 확인 후 필요 시 True로 조정합니다.
6. `build_windows.bat`으로 `dist\Navigation_Manual_v3_3_1.exe`를 빌드합니다. EXE 바이너리는 포함되지 않습니다.

**안전 순서:** 구버전 백업 → 서버 v3.4.1과 본 클라이언트 동시 배포 → 추진기 공회전 무부하 확인 →
헤딩 보정 OFF로 저속 W+A/W+D 방향 확인 → INS 실측 Yaw 확인 → 헤딩 보정 ON으로 저속 조종 시험.
한쪽으로 쏠림이 남으면 P 게인/모터 추력계수/추진기 방향을 현장에서 보정해야 합니다.
자동 테스트 74개 통과, 실제 하드웨어는 미검증입니다.

---

## 기존 v3.3 기능 설명


기준 프로젝트: **Navigation Manual v2** (이미 실장 정상 동작 확인된 Python 수신기)

본 v3.3은 v3의 **UI 재배치 및 GNSS 소스 선택**을 유지하고, SAC4 배터리 전류 A 단위 디코딩과 이벤트 로그 영역 확장을 추가합니다. 기존 `USV_Manual_Control_v3.2` 송신 프로그램과 동일한 **TCP 명령 47바이트, 상태 응답 55바이트**, 추진기 시리얼 명령 및 `hardware.mix()` 계산을 그대로 사용합니다. WP/DP, 타겟 헤딩 자동제어 기능은 추가하지 않았습니다.


## 0. 신규 기능: VN300 INS COM5 → HYPACK UDP 원본 NMEA 공유

**핵심:** INS(COM5, 115200bps)는 오직 이 프로그램만 열어 읽습니다. 이때
받은 **완전한 NMEA 문장 바이트**를 기존 RMC/VNINS 파싱으로 보내는 것과
동시에, 전송 원문 그대로 **127.0.0.1:50000/UDP**로 복제합니다.
체크섬, 쉼표, CR/LF를 바꾸거나 NMEA 문장을 다시 만들어 보내지 않습니다.

- `$GPRMC`/`$GNRMC` 등 RMC: 클라이언트의 위치·속도에 활용 + UDP 원문 전달
- `$VNINS`: 클라이언트의 기존 Yaw/Pitch/Roll 계산에 활용 + UDP 원문 전달
- **`$GPHDT`: 클라이언트에서는 해석·변환·Yaw 업데이트하지 않음. UDP로만 원문 전달**
- 추가로 COM5가 보내는 `$`/`!`로 시작하고 LF로 종료되는 NMEA 문장도 전달
- '일반 GPS(COM10)' 또는 '미사용' 선택 시 UDP 공유는 자동으로 중단됨
- HYPACK이 실행 중이지 않아도 UDP 송신은 비차단이며 조종 기능에 영향 없음
- 전송 버튼은 체크박스 'HYPACK UDP 공유'이며 기본 켜짐. 송신 건수로 전송 상태 확인
- **주의: '송신 N건'은 HYPACK 수신 성공을 증명하지 않습니다. UDP는 수신 확인 응답이 없습니다.**

HYPACK이 같은 PC에서 실행될 경우 다음과 같이 설정합니다.

| 설정 | 값 |
|---|---|
| HYPACK 장치 | GPS NMEA-0183 (GPS.dll) |
| 연결 방식 | Network Port / UDP / Server (수신 대기) |
| 수신 포트 | 50000 |
| 소스 컴퓨터 | 동일 PC, Python 목적지 `127.0.0.1` |
| 위치 | RMC 사용 (VN300 설정에서 RMC 출력 필요) |
| 방향 | HDT 사용 (VN300에서 GPHDT 직접 출력 필요) |

HYPACK 설정 화면의 'Server'는 HYPACK이 포트를 **수신 대기**하는 역할입니다.
HYPACK 장치 설정은 설치 버전에 따라 메뉴 명칭이 달라질 수 있습니다.
INS와 HYPACK에서 COM5를 동시에 열지 마십시오.

통신 대상 변경이 필요할 때만 Windows 실행 전 환경변수를 지정합니다.
`HYPACK_UDP_HOST=127.0.0.1` 및 `HYPACK_UDP_PORT=50000` (기본값).
기존 Windows EXE에서 사용하려면 실행 전 해당 환경변수를 설정하면 됩니다.

**실제 하드웨어 시험 범위:** COM5에서 오는 정상 NMEA 바이트를 UDP 소켓으로
복제하고 내부 RMC/VNINS를 파싱하는 소프트웨어 통합 시험을 수행했습니다.
실제 VN300 + HYPACK 실장 연결 시험은 별도로 확인해야 합니다.

## 1. 실행

- Windows + Python 3.11 이상: `run_windows.bat` (pyserial 설치 후 실행)
- Windows EXE 제작: `build_windows.bat` → `dist\Navigation_Manual_v3_3_1.exe`
- Python 직접 실행: `python -m pip install -r requirements.txt` → `python app.py`
- 자동 테스트: `python -m unittest discover -s tests -v`
- 실제 배포 ZIP에 **Windows EXE 바이너리는 포함되지 않습니다.** Windows에서 빌드하십시오.

## 2. GNSS / INS 선택

화면 왼쪽 상단 **GNSS / INS** 콤보박스에서 선택 즉시 적용됩니다. 포트 문제로 연결이 되지 않으면 `재연결`을 클릭할 수 있습니다. 이 선택으로 **COM3/COM4/COM8과 TCP 서버는 재시작하지 않습니다.**

| 화면 선택 | 포트/통신속도 | 처리하는 문장 | 표기되는 항목 |
|---|---|---|---|
| INS | **COM5, 115200bps** | RMC 및 `$VNINS` | RMC 위경도·속력, VNINS Yaw/Pitch/Roll |
| 일반 GPS | **COM10, 4800bps** | `$GPRMC` (추가로 GN/GA/GL/BD RMC 등 동일 구문 허용) | 위경도·속력. 자세각 없음 |
| 미사용 | **시리얼 포트 열지 않음** | 수신 없음 | 위경도·속력·자세각 `--` |

일반 GPS가 여러 종류의 NMEA 문장(GGA/GSA/GSV/VTG 등)을 보내도 **RMC만 이용**하고 나머지는 무시합니다. RMC의 속도 단위는 원본 프로그램과 동일하게 **노트(knots)** 입니다.

선택 변경 시 이전 INS/GPS의 위치와 자세값은 모두 초기화합니다. **COM5 또는 COM10을 찾을 수 없더라도 TCP 서버, 추진기 제어, ESC/Relay/Winch는 계속 동작**합니다. GPS가 연결되지 않은 상태에서 유효하지 않은 위치가 수신되었다고 표시하지 않습니다.

### 기존 송신 GUI(`USV_Manual_Control_v3.2`)와의 주의사항

- **55바이트 B1 상태 패킷의 형식은 기존 서버와의 호환성을 위해 변경하지 않았습니다.** GNSS 미사용 시 위도·경도·속도·Yaw·Pitch·Roll의 패킷 숫자는 0이며, 위치 유효성 바이트는 `0`입니다. INS가 없는 일반 GPS 모드에서도 Yaw/Pitch/Roll 숫자는 `0`입니다.
- **이 0°는 실측 선수각이 아닙니다.** 본 수신기 GUI에서는 `--`로 구분하지만, 기존 서버 GUI는 0°를 그대로 숫자로 표시할 수 있습니다. 지도에는 0,0 위치가 새 GPS 궤적으로 추가되지 않도록 기존 필터가 있습니다.
- 기존 서버는 텔레메트리의 Yaw 숫자가 유한한지만 검사해 수동 조작을 허용합니다. GNSS 미사용 중에도 수동 추력 명령은 동작할 수 있지만, GPS/INS 의존 기능이나 실측 선수각 기반 안전 판단에 이 값을 사용하지 마십시오.
- INS 포트 고장/단선 시 수동 추진기 제어가 자동 중단되는 설계는 아닙니다. 현장에서 수신 센서 상태를 확인하고 필요하면 물리적 비상정지를 사용하십시오.

## 3. 추진기 배치 — 실제 선체 방향 반영

화면 오른쪽의 `THRUSTER OUTPUT`은 네 개의 작은 명령 계기를 **실제 선체 배치**로 보여줍니다.

```
               ▲ 선수 / BOW
      ┌───────────────────────┐
      │ TH1          TH4      │
      │ 선수 좌현    선수 우현 │
      │                       │
      │ TH3          TH2      │
      │ 선미 좌현    선미 우현 │
      └───────────────────────┘
               ▼ 선미 / STERN
```

| 모터 | 실제 위치(기존 C# 매핑 기준) | 시리얼 주소 |
|---|---|---|
| Th1 | 선수 좌현 | 5 |
| Th4 | 선수 우현 | 8 |
| Th3 | 선미 좌현 | 7 |
| Th2 | 선미 우현 | 6 |

- 가운데 `0%` = 중립 명령 `32767`
- 오른쪽 `+100%` = 전진 속도 제한값 (`32767 + speed_limit`)
- 왼쪽 `-100%` = 후진 속도 제한값 (`32767 - speed_limit`)
- 화면의 `CMD`는 컨트롤러에 보내는 **실제 명령 코드**입니다.
- **이 막대는 측정된 RPM이나 실제 출력이 아닙니다.** 기존에 실장 확인된 v2 추진기 계산식은 바꾸지 않았습니다.

## 4. 기타 하드웨어 (기존과 동일)

| 장치 | 포트 | 전송속도 |
|---|---|---|
| Thruster / ESC | COM3 | 115200 |
| Winch | COM4 | 9600 |
| Relay | COM8 | 9600 |

TCP 수신 바인딩 기본값은 `192.168.1.1:1001`입니다. 변경이 필요하면 실행 환경변수 `USV_BIND_IP`, `USV_BIND_PORT`를 지정하십시오.

기존 기능 유지: Manual Surge·Sway·Yaw 합성, W+Q/W+E 등 복합 추력, ESC/Relay/Winch 시리얼 제어, 1초 명령 수신 중단 시 중립화 시도, 연결 해제 시 중립화 시도, 모터 텔레메트리, TCP 스트림 프레이밍 및 상태 응답.

**중립 명령 전송은 하드웨어 E-stop의 대체 수단이 아닙니다.** 연결 전 추진기 무부하 상태에서 각 포트 및 회전방향을 확인하십시오.

## 5. 파일

- `app.py` — 경량 Tkinter UI (서버와 동일한 네이비/화이트 계열)
- `hardware.py` — 기존 추진기·릴레이·Winch + GNSS 선택/핫스왑
- `sensors.py` — RMC 및 VectorNav VNINS 파싱
- `service.py` — TCP 서버 / GNSS 모드 전환 / 데이터 응답
- `protocol.py` — 기존 47/55B 바이트 호환 프로토콜 (변경 없음)
- `tests/` — 기존 및 신규 자동 테스트
- `GUI_Preview_v3_1.png` — SAC4 A 단위 배터리 전류 및 이벤트 로그 확장 GUI 미리보기
- `GUI_Preview_No_GNSS.png` — GNSS 미사용 모드 UI 미리보기
- `run_windows.bat`, `build_windows.bat` — Windows 실행/EXE 제작 스크립트

## 6. 검증 범위

v3의 48개 + v3.1 신규 9개 = **57개 테스트 통과**. GNSS 연결 선택, 전환·재연결, 센서 미사용, 복합 추진기 추력값 불변성, 47/55바이트 패킷, TCP 왕복, GUI 위치·표시·소스 전환을 소프트웨어로 검증했습니다.

실제 COM5/COM10 GNSS 수신기 연결, 4채널 추진기 실장 구동, Windows EXE의 대상 PC 설치·실행은 현재 환경에서 확인하지 못했습니다. 기존 v2를 백업하고 시험하십시오.

---

# Navigation Manual v3.1 변경사항 (Piktronik SAC4)

## 7. SAC4 배터리 전류 A 단위 디코딩

**문제:** 구 버전 C# `JSerial.cs`의 `case 0x37` 및 Python v3 `MotorParser`가 `battery_current`의 16비트 원시값을 그대로 표시했습니다. 이 값을 A 단위 전류라고 해석하면 안 됩니다.

**제조사 공식 문서:** Piktronik, *SAC User's Manual*, 2015-07-08, 2.14.2 CAN variable scaling(pp.30–32), 2.14.6 CAN messages(pp.33–34):
https://www.piktronik.com/download/MAN/SAC/Manual.pdf

- 모터 드라이버 CAN 상태 `BaseID+3 (OUTPUT)`의 **Byte 7 (HIGH), Byte 8 (LOW)**가 **Battery current (estimated)** 입니다.
- 원래 C# 프로그램의 COM3 중계 시리얼 프레임은 **27바이트 ASCII**로 `e000500078` + 8바이트 CAN payload를 **16자리 ASCII hex** + `\r` 형식으로 수신합니다. 이 프로토콜은 직접 CAN 버스가 아니라 기존 장비의 RS232/시리얼 중계 프레임입니다.
- 기존 Python parser의 `raw[0:2]` (리틀엔디언 역순화 후) 항목이 바로 이 두 바이트입니다. 변환 전 `u16(0)`으로 읽은 값입니다.
- SAC 제조사 정의: CAN 변수는 unsigned 16-bit로 전송되며, 일반적으로 65535(0xFFFF)는 **무효 데이터**입니다.
- 물리 전류의 일반식은 `I[A] = (Raw - B) / k`입니다. `B`와 `k`는 실제 SAC 컨트롤러의 **CAN CURRENT SCALING A/B (8.12, 8.13)** 설정에 의존합니다.

본 프로그램 기본값은 기존 실장 C# 모터 전류 디코더의 설정을 따라갑니다.

```
I_battery [A] = (Raw - 32767) * 0.01875
```

| 원시값 | 화면 표시 | 의미 |
|---:|---:|---|
| 수신 전 | `--` | 아직 미수신 |
| 32767 | `+0.00 A` | 전류 0A에 대응 |
| 33567 | `+15.00 A` | 양(+) 방향 추정 전류 |
| 32367 | `-7.50 A` | 음(-) 방향 추정 전류 |
| 65535 | `--` | 제조사 지정 무효값 |

**중요 – 보정값 확인:** 공식 SAC 매뉴얼의 예시 RMS 전류 계수는 `k=54.61496 counts/A`, 즉 약 `0.018310 A/count`입니다. 과거 C# 프로젝트는 모터 전류에 `0.01875 A/count`를 사용하였고 이번 기본값은 **그 장비 내 기존 설정을 존중**하여 적용했습니다. 실제 설치된 SAC4의 SACTERM에서 `CAN CURRENT SCALING A/B`와 전류 스케일을 확인하여 필요 시 수정하십시오. A 단위는 설정에 의한 계산값이며, 실측 계측기로 정확도를 검증하기 전까지 전류를 **추정값**으로 표시합니다.

보정 변경 방법(별도 파일 수정 없이 EXE에도 적용 가능): Windows 명령 프롬프트에서 다음 예시처럼 설정 후 실행하십시오. 아래 0.018310은 제조사 문서의 *예시*이며 설치 장비에 그대로 적용된다는 보장은 없습니다.

```bat
set SAC4_BATTERY_A_PER_COUNT=0.018310
set SAC4_BATTERY_ZERO_RAW=32767
Navigation_Manual_v3_3.exe
```

또는 Python 프로젝트의 `sac4_config.py` 기본값을 변경한 뒤 EXE를 다시 빌드하십시오.

`MotorState.battery_current`는 계산된 `float(A)` 혹은 `None`이며, `MotorState.battery_current_raw`에는 원시값을 보관합니다. GUI에서는 `+12.75 A`처럼 부호와 단위를 표시하며, 수신 전/무효 데이터는 `--`로 표시합니다. 기존 55바이트 TCP 상태 패킷의 배터리 전류 칸도 계산된 A값을 전송합니다. (미수신이면 패킷 호환성을 위해 숫자 0이 전송됨 — 별도의 유효 플래그는 없음.)

## 8. Auxiliary Control / 이벤트 로그 UI 변경

- 오른쪽의 `AUXILIARY CONTROL` 큰 카드 대신 **AUX  |  Relay / ESC / Winch** 1행으로 압축했습니다.
- 동일한 1050×735 화면에서 `EVENT LOG`의 실제 표시 영역을 확장했습니다.
- 추진기 출력의 2×2 공간적 배치, 47바이트 제어 패킷, 55바이트 상태 패킷, INS/GPS/미사용 GNSS 소스 전환, COM3/4/8 포트, Manual 추진기 배분 로직은 바꾸지 않았습니다.

## 9. v3.1 테스트 및 한계

- `xvfb-run -a python -m unittest discover -s tests -v`: **57개 통과** (기존 48 + 신규 9)
- 신규 검증: SAC4 BaseID+3의 High/Low 바이트, 부호(양/음), 0A, 65535 무효값, 수신 프레임 분할·결합, 보정 계수, 실제 55바이트 TCP 응답, UI A 단위 표시, 확장된 로그 영역.
- 실제 GUI 캡처: `GUI_Preview_v3_1.png` (가상 예시 값으로 만든 미리보기). 실제 SAC4 하드웨어·Windows EXE에 대한 검증은 아직 수행되지 않았습니다.
- **실해역 적용 전 확인:** 모터를 부하 없는 안전한 상태에서 구동하고, SAC4/SACTERM 화면의 Battery Current와 Python의 추정 전류 A값을 교차검증하여 보정 계수를 확정하십시오.


---

## v3.2 포함 수정: 모터 텔레메트리 0 표시 문제

사용자가 확인한 현상: v3에서는 COM3 SAC4의 RPM/전압/전류가 보였으나, v3.1에서는 모든 값이 0으로 남음.

**코드 비교 결과:** v3.1에서 기존 BaseID+2 (`e000500068...`)의 RPM/전압/전류 수학식과 COM3/115200 설정은 바뀌지 않았습니다. 단, 이전 배터리 스케일 검사 과정의 `MotorParser()` 초기화 예외는 모터 수신 스레드 시작 이전에 발생하여 로그 없이 스레드를 종료시킬 수 있었습니다. 실제 장비에서 이 예외가 발생했는지는 로그가 없어 확정되지 않습니다.

**변경:**
- v3 BaseID+2 RPM/전압/모터 전류 디코딩과 BaseID+3 온도/입력 계산은 유지하고, 배터리 전류 A 단위 보정만 별도로 예외 처리합니다.
- 잘못된 `SAC4_BATTERY_*` Windows 환경 설정은 자동으로 기본값으로 복귀합니다. 유효하지 않은 스케일로 모터 수신 전체가 중단되지 않습니다.
- COM3 reader는 받은 바이트 수, 정상 해석한 27바이트 패킷 수, 마지막 수신 시각을 추적합니다. 처음 정상 프레임 수신 시 로그 표시. 5초 이상 데이터가 없으면 로그 경고가 표시됩니다.
- 데이터가 아직 수신되지 않았다면 RPM/전압/전류/온도/상태를 **0이 아니라 `--`** 로 표시합니다. 실제 원시 데이터 0 수신과 구분하기 위함입니다.
- 기존 멀티 펑션, TCP 47/55바이트 프로토콜, 각 Serial COM 포트, INS/GPS/없음 선택, Relay/ESC/Winch 기능과 화면 구성은 변경하지 않았습니다.

**Event Log 진단 요령:**
1. `motor: COM3 (115200) connected`가 없고 `ERROR`가 보이면 COM3 사용/드라이버·케이블 문제입니다. 이전 EXE가 실행 중인지도 확인하십시오.
2. `SAC4 COM3: no response bytes yet`이면 포트는 열렸으나 실제 응답이 없습니다. 모터드라이버 전원 및 CAN→시리얼 중계를 확인하십시오.
3. `bytes arrived but 0 valid 27-byte feedback frames`는 원시 시리얼 데이터는 있지만 기존 27바이트 ASCII 프레임과 맞지 않는 상태입니다. `first bytes=...`로 시작 바이트를 확인하십시오.
4. `SAC4 COM3 feedback OK`가 나오면 27바이트 프레임 수신 및 파싱은 정상입니다. 이때 전압/RPM이 0이면 실제 원시 CAN값 및 중계 송신값을 추가 확인해야 합니다.

필요 시 **Event Log의 COM3 시작/경고 메시지**를 보내 주시면 실장 증상까지 추가로 분리할 수 있습니다. 자동 테스트는 실제 SAC4 연결을 대신하지 않습니다. EXE 빌드: `build_windows.bat` → `dist/Navigation_Manual_v3_3.exe`.


## 10. Navigation Manual v3.3 배포 정보

- v3.1.1에서 수정한 **SAC4 모터 데이터 수신 진단 및 배터리 전류 변환의 예외 격리**를 그대로 포함합니다.
- 이 버전은 프로젝트 명칭/GUI 창 제목/Windows EXE 출력명을 **Navigation Manual v3.3**로 정리한 배포본입니다. 추가 제어 기능 변경은 없습니다.
- 실제 SAC4 현장 구동은 별도 확인이 필요합니다.
- 배포본 빌드: `build_windows.bat` → `dist\Navigation_Manual_v3_3_1.exe`.
