# Navigation Manual v3.4.4.1 — CAN 수동 계측 시험본

기준: 최신 `Navigation_Manual_v3_4_4_CAN_Optimized.zip`. 구버전 COM3 복구 패치가 아닙니다.

## 실행
1. 기존 v3.4.4를 종료하고 백업합니다. 새 폴더에 이 ZIP을 압축 해제합니다.
2. `run_windows.bat`을 실행합니다. 기존 서버 그대로 연결 가능. Windows EXE가 필요하면 `build_windows.bat` 실행(동일한 테스트 및 빌드 절차). EXE 바이너리는 포함되지 않습니다.
3. 프로그램 실행 시 자동 계측 시작. 별도 버튼이나 COM3 연결, CAN 요청/설정 명령 없음. Event Log에 `CAN diagnostics CSV: ...` 출력. 기존 COM3 수신 정상 카운터는 5번 모터의 기존 파서 값 그대로 유지합니다.
4. 안전한 환경에서 정지/구동 시험을 실시하고 종료합니다. `OPEN_CAN_LOGS.bat` 또는 Win+R → `%LOCALAPPDATA%\KIOST_USV\CAN_Diagnostics` 로 폴더 열기. 실행별 날짜_시간_고유ID 폴더에 CSV 두 개 생성. `USV_CAN_LOG_DIR` 환경변수로 기본 저장 위치 변경 가능.
5. `can_load.csv`와 `can_ids.csv` 두 파일을 함께 전달하세요. 장애가 나면 기존 안전 절차를 우선 적용하고, 가능하면 발생 시각(KST), 배터리 전압, 당시 조작 상태를 따로 기록합니다. 장애 재현을 위해 무리하게 조작하지 마십시오.

## 권장 측정 절차
- 2분: 클라이언트만 실행, 서버 미연결, 추진기 안전 정지. RX 기본량 확인.
- 5분: 서버 연결, 추진기 정지. 중립 명령 TX+RX 확인.
- 안전한 조건에서 5분: 일정 저출력/정상적인 W+Q/E 조작. 정지/ESC 안전 기능 기존대로 확인.
- 30~60분 이상: 실제 정상 운용 중 연속 계측. 배터리 상태/장애 발생 시간 별도 메모.

## CSV 항목
`can_load.csv`: 약 1초 간격의 구간 데이터와 누적값. 각 행의 실제 window_s로 fps 계산. UTC ISO 시각, 경과 시간, TX 성공 write 프레임 및 요청/실패/불확실 프레임, RX 정상 ASCII 프레임, TX/RX 바이트, 미분류 CR 레코드 수와 마지막 예시(hex), 읽기/열기 오류, 마지막 오류 메시지, 수신 지연(age), 부분 프레임 바이트, 세션 평균 fps, 제조사 20fps 참고 대비 비율, 세션 최대 100ms/1초 관측 프레임 수. 정상 종료 시 마지막 부분 구간도 기록합니다. 파일 I/O는 독립 daemon 스레드에서 처리하고 각 행 flush합니다.

`can_ids.csv`: 매 구간 방향별 전체 관측 CAN ID의 count/total/fps, 해당 ID의 누적 수신/송신 간격 최소/평균/최대, 마지막 관측 후 경과 시간. 예상 SAC4 ID 0x000[5..8]0064/65(TX), 66/67(RX)는 0건이어도 출력하고, 실제 다른 ID도 별도로 집계합니다. 최대 512개 비예상 ID 제한을 초과하는 프레임은 총계에 포함하고 id_overflow_frames에 별도 기록합니다. ID는 수신 원문을 기준으로 분류하며 기존 GUI 파서의 주소 필터를 적용하지 않습니다.

## 측정의 의미와 한계
- PC의 COM3에서 읽은 e(Extended data), t(Standard data) ASCII 프레임만 정상 프레임으로 집계합니다. TYPE/ID/DLC/HEX/CR 검증 및 분할 수신 재조립. 다른 유형 또는 손상/제어 응답은 미분류 레코드로 별도 기록합니다. 실제 장비에서 TYPE 값이 변경된 경우 추가 검증이 필요합니다.
- TX는 Windows serial.write()가 전체 바이트를 수락한 프레임입니다. 일부만 기록되거나 예외가 발생하면 TX uncertain으로 별도 계상합니다. CAN 전송 성공/ACK 보장이 아닙니다.
- RX는 uCAN이 PC에 전달한 프레임만 측정합니다. uCAN에서 이미 유실/필터링된 프레임, 물리 CAN 오류 프레임, 내부 재전송, TEC/REC, Bus-Off 레지스터는 측정할 수 없습니다. RX가 없는 시점과 PC 오류는 기록되지만 원인을 확정하지는 않습니다.
- 간격 및 순간 피크는 PC read/write 관측 시각 기준이며 USB/OS에서 묶여 전달되는 프레임은 동일 시각으로 기록될 수 있습니다. 물리 버스 타임스탬프와 다릅니다.
- reference_20fps_pct는 제조사 FAQ의 20fps를 합산으로 가정한 참고 지표이며 실제 물리 CAN bus load나 uCAN MCU 점유율이 아닙니다. TX/RX 합산 기준인지 제조사 명시 없음.
- 수신 또는 로깅 실패가 제어에 영향을 주지 않도록 예외를 격리하였습니다. 계측은 메모리 내 집계와 짧은 lock을 사용하고 파일 기록은 별도 스레드입니다. 실장치의 오버헤드는 아직 검증하지 않았습니다.
- 제어 service.py, 기존 MotorParser, 프로토콜/센서/HYPACK/GUI 배치 유지. 400ms 일반 TX 제한, 중립/ESC 예외 및 기존 안전 동작 변경 없음. 자동 COM 재연결/파라미터 설정/추가 CAN 송신 없음.
- 제조사 형식 자료: https://www.en.sysbas.com/faq/?bmode=view&idx=171920090
- 제조사 처리량 참고: https://en.sysbas.com/faq/?bmode=view&idx=171920029

검증: Linux/Xvfb에서 기존 95개 + 신규 7개 = 102개 테스트 통과. 가상 60분 TX 36,000, RX 28,800, 합계 64,800 (18fps) 정확히 집계. 실제 Windows COM3/uCAN/SAC4 및 EXE는 미검증. 기존 v3.4.4 설명은 README_v3_4_4.md 참조.
