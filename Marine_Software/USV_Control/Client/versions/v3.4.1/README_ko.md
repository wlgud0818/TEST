# Navigation Manual v3.4.1 — WP 명령 수신 지원

기준: 정상 동작 확인된 Navigation Manual v3.3.2.
기존 UI, Manual 추력 할당, SAC4 COM3, COM5 VN300, COM10 GPS, GNSS 없음, Relay/ESC/Winch, HYPACK UDP, 55B 텔레메트리 기능은 그대로 유지합니다.

## WP 추가 사항
- 기존 47B Manual 명령의 예약 영역 바이트 20을 사용해 **WP 활성 표식(2)**을 인식합니다. 일반 Manual 명령(0)은 과거와 동일합니다. 명령 프레임 크기와 응답 프레임 크기는 각각 47B/55B입니다.
- WP 추진기 출력을 `hardware.mix()` 그대로 계산해 4채널에 송신합니다. 실제 제어기는 서버 v3.5.1의 독립 `wp_guidance.py`에 있으며, 클라이언트는 추진기 배분/안전 인터록을 담당합니다.
- **WP 운항은 COM5 INS 모드 + 최근 1초 이내 유효 RMC GPS Fix + 최근 1초 이내 VNINS Yaw**가 모두 있어야 추진기가 움직입니다. 어느 하나가 없으면 WP 추진 명령을 중립화합니다.
- 수동 조종 모드는 센서 없이도 기존처럼 운용할 수 있습니다.
- 헤더에 `● WP COMMAND` 표시만 추가하여 운영자에게 자동운항 수신 상태를 알립니다.

## 실행 및 검증
- `run_windows.bat` — Python 실행
- `build_windows.bat` — PyInstaller EXE 생성 (`Navigation_Manual_v3_4_1.exe`)
- `python -m unittest discover -s tests -v` — 기존+WP 테스트
- `GUI_Preview_v3_4_1.png` — 장비 연결 없이 렌더링한 화면
- Windows EXE 및 실장 시험은 환경상 수행하지 못했습니다. 기존 정상 v3.3.2를 백업해 두세요.
- 이전 변경 이력: `README_legacy_versions.md`

## v3.4.1 호환성
WP 도달반경 2m·횡오차 목표 2m·2kn 운항 제한은 서버 v3.5.1에서 처리합니다. 클라이언트의 기존 4개 추진기 추력 분배는 변경하지 않았습니다.
