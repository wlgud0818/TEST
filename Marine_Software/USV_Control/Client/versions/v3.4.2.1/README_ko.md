# Navigation Manual v3.4.2.1 — 1,500kg 서버 호환

기준: v3.4.2. **실제 하드웨어 제어/추력 배분/TCP 47B 수신 및 상태 55B 송신/INS COM5/HYPACK UDP/모터 드라이버 SAC4/Relay/ESC/Winch 및 GUI 디자인 변경 없음**.

- 버전·창 제목·EXE 파일명만 `v3.4.2.1`로 갱신했습니다.
- 선체 질량 1,500kg 및 2m WP/CTE 목표, 2kn 제한, 50° 코너 정지·헤딩 정렬은 **서버 v3.5.2.1의 경로 제어기**에서 처리합니다. 클라이언트는 기존과 동일하게 제어 패킷을 추진기 명령으로 할당하고 GNSS/INS 안전 인터록을 검사합니다.
- `run_windows.bat` 실행; `build_windows.bat`으로 `Navigation_Manual_v3_4_2_1.exe` 생성.
- 자동 테스트: `python -m unittest discover -s tests -v`.
- GUI 참고 PNG는 기존 v3.4.2 레이아웃이며 UI 변경은 없습니다.
- 실제 추진기 출력/해상 시험 및 Windows EXE 빌드는 이 환경에서 미검증입니다.

검증 요약: 클라이언트 84개 자동 테스트 통과.
