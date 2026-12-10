# Release v3.5.3.5 — 2026-11-24

**범위: 서버만 수정, Navigation Manual v3.4.3 변경 없음**

1. `wp_guidance.WPGains.waypoint_radius_m`: 2.0 → 4.0m. 실측 현재 위치와 현재 목표 WP의 구면 로컬 거리 기준.
2. `cross_track_geometry(A,B,P)`: 직교 EN 좌표 기준 A→B 벡터와 A→P 벡터의 2D 외적/|AB|로 삼각형 높이를 계산. A는 WP(i−1) 중심(첫 구간은 시작 위치), 절대 재정렬 위치나 이전 WP 수용 위치로 바꾸지 않음.
3. `WPController._begin_turn`, `_turn_step`, `step`: CTE 기준선을 지도에 그린 WP–WP 구간과 일치. 현재 GNSS 좌표로 CTE 경로 시작점을 재설정하는 이전 동작 제거. 최종 도착에서도 실제 CTE를 기록하도록 수정.
4. `control.Settings`: 최초 Limit 3600, Gain 100, 복합 보정 50% 적용. 키보드 반응 및 복합 명령의 초기 증감 특성이 달라지므로 실제 첫 시험에는 저출력·안전 수역 사용.
5. `WPGains.kp/kd` 및 서버 WP P/D 입력: 최초 1.0/0.20 적용. 이전 버전에서 사실상 미사용되던 경로 P/D를 CTE 3m 초과 LOS 편향에 직접 연결. Yaw P/D는 1.25/0.32 유지.
6. GUI/빌드 스크립트/로그 헤더 버전 표기 업데이트. TCP 47B 제어 패킷, B1 55B/B2 30B, SAC4, HYPACK UDP, Manual, 카메라, 지도 등은 변경 없음.

### 제어 정책 유지

WP 시작 전 정지·헤딩 정렬 ±5°/3초, 각 WP마다 정렬, 2kn 속도 제한, 3m 초과 CTE 복귀, 2.3m 해제, 6m 이상 안전 정지, GNSS/INS 유효성 검사, 출력 중립 및 최종 WP 선택 대기 유지.

### 검증과 한계

기존 테스트와 새로운 기하학 검증을 재실행했으며 결과는 `TEST_RESULTS_v3_5_3_5.txt` 참조. 1,500kg은 실사용자가 제공한 질량이고 동역학의 추진기별 추력·저항계수는 미측정입니다. 시뮬레이션 완주는 현장 성능 보증이 아닙니다.
