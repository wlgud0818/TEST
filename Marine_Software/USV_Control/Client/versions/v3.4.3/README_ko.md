# Navigation Manual v3.4.3 — 서버 v3.5.3 호환 클라이언트

기준 버전 v3.4.2.1. 기존 화면, Relay/ESC/Winch, 4추진기 배분식, INS(COM5), 일반 GPS(COM10), GNSS 미사용, SAC4 모터 텔레메트리, HYPACK UDP 원본 NMEA 전달은 유지합니다.

## 이번 변경 사항

- 창/배포 버전 **v3.4.3**.
- 서버의 3600 Limit에 대응. 실제 구동은 서버의 47바이트 패킷에 따라 출력됩니다. 속도 2kn은 사용자 현장 측정에 기초합니다.
- 기존 **55바이트 B1 데이터 송신**은 변경하지 않고, COM5 INS에서 최근 1초 내 유효 RMC가 들어오면 고정밀 위도·경도 float64가 포함된 **30바이트 B2 추가 응답**을 보냅니다.
- INS가 연결되지 않은 경우(B2 없음)에도 수동 명령·모터·TCP·Relay·ESC는 계속 작동하지만, 서버는 WP 자동 제어를 허용하지 않습니다.
- B2는 HYPACK UDP로 전달되지 않습니다. HYPACK은 기존대로 VN300 원본 RMC/HDT를 그대로 수신합니다. 클라이언트의 Yaw는 기존 VNINS 파싱 방식만 사용합니다.

## 호환성

서버 v3.5.3과 **함께 사용**하세요. 47B 조종 명령은 기존 구조를 유지합니다.

## 실행

`run_windows.bat` 또는 `build_windows.bat`(EXE 생성)을 사용합니다.
테스트: `python -m unittest discover -s tests -v`.

이 환경에서 물리 하드웨어 시험과 Windows EXE 생성은 수행하지 못했습니다. 기존 운영 버전 백업 후 무부하/저속 시험이 필요합니다.
