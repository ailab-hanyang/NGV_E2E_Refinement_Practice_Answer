"""데이터 클리닝 MPC (4일차). M2M-Data 의 cleaning MPC 를 nuPlan 실습용으로 옮겨 왔다.

    speed_mpc.SpeedMPC          Stage 1 — 경로를 따라가는 1차원 속도 QP (제한속도·정지선)
    smoothing_mpc.SmoothingMPC  Stage 2 — kinematic bicycle 로 승차감 제약을 soft 로 건다
    mpc_utils.run_mpc_cleaning_pipeline   Stage 1 → 재샘플링 → Stage 2

솔버(.so)는 `bash script/build_cleaning_mpc.sh` 로 미리 빌드한다.
"""
