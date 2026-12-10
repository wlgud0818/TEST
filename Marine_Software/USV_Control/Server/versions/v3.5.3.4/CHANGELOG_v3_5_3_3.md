# 2026-11-24 / v3.5.3.3

- v3.5.3.2의 INS 헤딩 오프셋 보정 및 기존 전체 기능 유지
- field WP4 high-sway diagnostic and no-diagonal WP follow
- yaw-guided 3m CTE recovery with 2.3m hysteresis, ±12° LOS bound
- heading P 1.25, D .32 default; phase recovery re-alignment at 16°/0.65s or 30° immediate
- 6m off-track safety stop, 3s acceleration ramp after alignment
- active steering target logged in wp_control.tsv
- 125 server tests passed under a virtual display; 4WP simulations exhibit known failures in strong drift
- client Navigation Manual v3.4.3 unchanged
