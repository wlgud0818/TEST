# USV Wave Motion Simulator v2.2

Python 3.10+ / Tkinter / NumPy / Matplotlib.

## 변경사항
- 해역 고정파(기본)와 USV 추종파(조우주파수)를 분리. 고정 해역의 파면은 선속과 무관하다.
- CSV에 wave_elevation_world_origin_m 추가.
- 표시 전환은 Roll/Pitch/Yaw 적분 결과에 영향을 미치지 않는다.
- 해역 고정파에서 선체 원점 중첩 및 파면 추종 상하 이동은 시각화 전용이다.

## 실행
```bash
python -m pip install -r requirements.txt
python usv_wave_simulator.py
python usv_wave_simulator.py --self-test
```

원본 배포 검증 기록: 34개 수치 assertion 및 252개 파라미터 조합 통과. Windows 실환경 GUI는 별도 검증 필요. 간이 회전 3DOF 모델이며 실제 Heave, 6DOF 및 검증된 RAO 예측기가 아니다.
