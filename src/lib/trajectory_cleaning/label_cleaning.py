"""4일차 데이터 클리닝 — nuPlan 시나리오의 ego 라벨을 검사하고 cleaning MPC 로 고친다.

로그 기반 학습 데이터는 시나리오 첫 프레임에서 ego 의 미래 8 s(0.1 s 간격, 80 점)를 그대로 라벨로 쓴다.
이 모듈은 그 라벨을

    check_label()       판정 기준(제한속도 + 승차감 6 항목)으로 검사하고
    red_light_check()   신호 인과성 문제(현재 빨간불인데 라벨은 그 lane connector 로 들어감)를 찾고
    LabelCleaner        M2M cleaning MPC(cleaningMPC/) 로 고쳐 EgoState 목록으로 돌려준다.

LabelCleaner 는 feature builder 의 `label_cleaner` 훅(`PlutoFeatureBuilder.label_cleaner`)에 그대로 꽂혀,
고친 라벨로 학습 샘플을 만든다.

배열 변환(to_mpc_input · to_ego_states)과 판정 규칙은 nuPlan 객체와 numpy 사이의 얇은 층이다.
MPC 쪽 계산은 전부 cleaningMPC/mpc_utils.py 에 있다.
"""

from __future__ import annotations

from typing import Dict, List, Optional

import numpy as np

#: 라벨 간격 [s]. nuPlan 시뮬레이션 간격·학습 라벨 간격과 같다.
DT = 0.1

#: 후보 라벨은 기록된 1.5 s 이력에 이어 붙여 검사한다(Savitzky–Golay 필터의 앞부분용).
HISTORY_S = 1.5

#: 판정 기준(Bound in ρ). 원본 검출과 cleaning 결과 검사에 똑같이 쓴다.
#: 경계값에 닿아도 위반이다(엄격 부등호). MPC 안의 기준(Stage 1·2)은 여유를 두고 더 좁다
#: → src/lib/trajectory_cleaning/cleaningMPC/*.yaml
SPEC: Dict[str, tuple] = {
    "lon_accel": (-3.5, 2.0),    # [m/s^2] ISO 15622
    "lon_jerk": (-2.5, 2.5),     # [m/s^3] ISO 15622
    "lat_accel": (-3.0, 3.0),    # [m/s^2] ISO 11270
    "jerk": (-8.37, 8.37),       # [m/s^3] nuPlan comfort (크기)
    "yaw_rate": (-0.95, 0.95),   # [rad/s] nuPlan comfort
    "yaw_accel": (-1.93, 1.93),  # [rad/s^2] nuPlan comfort
}

#: 회복 구간 계산에 쓰는 물리 한계(판정 기준의 종방향 값과 같다).
SPEC_DECEL = 3.5   # [m/s^2]
SPEC_JERK = 2.5    # [m/s^3]

#: 후진으로 보는 속도 [m/s]. 이보다 빠르게 뒤로 가는 라벨은 MPC(전진 모델)로 고칠 수 없다.
REVERSE_SPEED = 0.1

#: s_stop 앞에서 멈췄다고 볼 여유 [m]. mpc_utils.stop_line_reference 의 margin 과 같다.
STOP_MARGIN = 0.5


# ---------------------------------------------------------------------------
# 라벨 꺼내기 · 배열 변환
# ---------------------------------------------------------------------------


def get_label(scenario, future_horizon: float = 8.0):
    """시나리오 첫 프레임의 (이력 1.5 s, 현재, 미래 8 s) EgoState.

    미래는 PlutoFeatureBuilder.get_features_from_scenario 가 쓰는 것과 같은 호출이다.
    """
    history = list(scenario.get_ego_past_trajectory(
        iteration=0, time_horizon=HISTORY_S, num_samples=int(round(HISTORY_S / DT))))
    future = list(scenario.get_ego_future_trajectory(
        iteration=0, time_horizon=future_horizon, num_samples=int(round(future_horizon / DT))))
    return history, scenario.initial_ego_state, future


def to_mpc_input(anchor, future):
    """EgoState → MPC 입력. M2M 의 clean_frame 과 같은 형식이다.

    :return: current [x, y, heading, v, ax, delta], reference [N, 4] (x, y, heading, v) — 후륜축 기준
    """
    current = np.array([
        anchor.rear_axle.x, anchor.rear_axle.y, anchor.rear_axle.heading,
        anchor.dynamic_car_state.speed,
        anchor.dynamic_car_state.rear_axle_acceleration_2d.x,
        anchor.tire_steering_angle,
    ], dtype=np.float64)
    reference = np.array([[s.rear_axle.x, s.rear_axle.y, s.rear_axle.heading, s.dynamic_car_state.speed]
                          for s in future], dtype=np.float64)
    return current, reference


def to_ego_states(anchor, future, trajectory: np.ndarray, steering: np.ndarray) -> list:
    """MPC 결과 [N, 4] (x, y, heading, v) → EgoState 목록. 시각(time_point)은 원래 라벨 것을 쓴다.

    가속도는 속도·heading 으로 다시 만든다: ax = dv/dt, ay = v·dψ/dt.
    ay 를 0 으로 두면 고친 라벨의 횡가속도 위반이 "고쳐진 것처럼" 사라진다.
    """
    from nuplan.common.actor_state.ego_state import EgoState
    from nuplan.common.actor_state.state_representation import StateSE2, StateVector2D
    from trajectory_cleaning.cleaningMPC.mpc_utils import generate_vx_vy_from_mpc_result

    xyhv = np.vstack([[anchor.rear_axle.x, anchor.rear_axle.y, anchor.rear_axle.heading,
                       anchor.dynamic_car_state.speed], trajectory[:, :4]])
    _, _, ax, ay = generate_vx_vy_from_mpc_result(xyhv, DT)
    yaw_rate = np.gradient(np.unwrap(xyhv[:, 2]), DT)
    params = anchor.car_footprint.vehicle_parameters
    return [
        EgoState.build_from_rear_axle(
            rear_axle_pose=StateSE2(*xyhv[i, :3]),
            rear_axle_velocity_2d=StateVector2D(xyhv[i, 3], 0.0),
            rear_axle_acceleration_2d=StateVector2D(ax[i], ay[i]),
            tire_steering_angle=float(steering[i - 1]),
            time_point=old.time_point,
            vehicle_parameters=params,
            angular_vel=yaw_rate[i],
        )
        for i, old in enumerate(future, start=1)
    ]


def arc_length(states) -> np.ndarray:
    """후륜축이 지나온 거리 [m]. states[0] 에서 0."""
    xy = np.array([[s.rear_axle.x, s.rear_axle.y] for s in states])
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


# ---------------------------------------------------------------------------
# 검사 — 판정 기준
# ---------------------------------------------------------------------------


def comfort_series(ego_states) -> Dict[str, np.ndarray]:
    """nuPlan 공식 추출기로 승차감 6 항목을 계산한다(score_ego_is_comfortable 과 같은 호출)."""
    from nuplan.planning.metrics.utils.state_extractors import (
        extract_ego_acceleration,
        extract_ego_jerk,
        extract_ego_yaw_rate,
    )

    return {
        "lon_accel": extract_ego_acceleration(ego_states, acceleration_coordinate="x"),
        "lat_accel": extract_ego_acceleration(ego_states, acceleration_coordinate="y"),
        "jerk": extract_ego_jerk(ego_states, acceleration_coordinate="magnitude"),
        "lon_jerk": extract_ego_jerk(ego_states, acceleration_coordinate="x"),
        "yaw_rate": extract_ego_yaw_rate(ego_states),
        "yaw_accel": extract_ego_yaw_rate(ego_states, deriv_order=2, poly_order=3),
    }


def recovery_time(v0: float, a0: float, limit0: float) -> float:
    """초기 과속 라벨에 허용하는 회복 시간 [s]. 과속이 아니면 0.

    현재 이미 과속이거나 현재 가속도로는 과속하게 되는 라벨은, 제한속도까지 줄이는 데
    물리적으로 필요한 시간의 3 배(최소 1 s) 동안 속도 위반을 따지지 않는다.
    shortcut: 그 구간에서 "감속 envelope 안에서 줄어드는가" 는 보지 않는다 — 수락 게이트를 넣을 때 함께 넣는다.
    """
    if not np.isfinite(limit0):
        return 0.0
    a0 = max(a0, 0.0)
    v_peak = v0 + a0 ** 2 / (2 * SPEC_JERK)       # 가속도를 jerk 한계로 0 까지 내리는 동안 더 붙는 속도
    if v_peak <= limit0:
        return 0.0
    t_phys = a0 / SPEC_JERK + (v_peak - limit0) / SPEC_DECEL
    return max(1.0, 3.0 * t_phys)


def check_label(map_api, history, anchor, future, recovery: bool = False) -> dict:
    """라벨 하나를 판정 기준으로 검사한다. 검사 구간은 현재 + 미래(81 상태, 0.1 s 간격).

    :param recovery: True 면 초기 과속 라벨의 회복 구간(recovery_time)에서는 속도 위반을 세지 않는다.
        cleaning 결과를 볼 때 쓴다. 원본 검출은 False(어느 한 상태라도 넘으면 위반).
    :return: dict — t, speed, limit, 승차감 6 항목의 시계열(81), violations{항목: bool}, recovery_s
    """
    from src.planners.evaluator.evaluate_functions import get_speed_limits

    states = [anchor] + list(future)
    n = len(states)
    # 이력을 앞에 붙여 계산하고 현재 이후만 남긴다(필터 창이 라벨 앞부분에서 잘리지 않게).
    series = {k: np.asarray(v, dtype=np.float64)[-n:] for k, v in comfort_series(list(history) + states).items()}
    speed = np.array([s.dynamic_car_state.speed for s in states])
    limit = get_speed_limits(map_api, states)

    t = np.arange(n) * DT
    over = np.where(np.isnan(limit), False, speed > limit)   # 제한속도가 없는 곳은 위반이 아니다
    t_rec = 0.0
    if recovery:
        t_rec = recovery_time(speed[0], anchor.dynamic_car_state.rear_axle_acceleration_2d.x, limit[0])
        over &= t > t_rec

    violations = {k: bool(np.any((series[k] <= lo) | (series[k] >= hi))) for k, (lo, hi) in SPEC.items()}
    violations = {"speed": bool(over.any()), **violations}
    return {"t": t, "speed": speed, "limit": limit, **series, "violations": violations, "recovery_s": t_rec}


# ---------------------------------------------------------------------------
# 신호 인과성
# ---------------------------------------------------------------------------


def red_light_check(scenario, anchor, future) -> Optional[dict]:
    """현재 프레임에 ego 경로 앞을 막는 빨간불이 있으면 그 정보를, 없으면 None 을 돌려준다.

    빨간불을 찾는 규칙은 PlutoFeatureBuilder 의 causal 전처리와 같다: ScenarioManager 의 leading
    object 중 가장 가까운 RED_LIGHT(경로 위의 빨간불 lane connector 다각형).

    :return: dict
        token, polygon   빨간불 lane connector
        enters           라벨(미래)의 차량 중심이 그 다각형에 들어가는가 — feature builder 가
                         fixed_ego_future_valid_mask 로 라벨 뒷부분을 지우는 조건과 같다
        enter_idx        처음 들어가는 미래 인덱스(없으면 None)
        s_stop           차량 외곽이 다각형에 닿기 직전까지 후륜축이 간 거리 [m] — 정지선 위치.
                         현재 이미 닿아 있으면 0
        turn             left / right / straight (lane connector 의 진행 방향 변화)
    """
    from shapely.geometry import Point

    from nuplan.common.maps.abstract_map import SemanticMapLayer
    from src.scenario_manager.occupancy_map import OccupancyType
    from src.scenario_manager.scenario_manager import ScenarioManager

    # PlutoFeatureBuilder._build_feature 와 같은 순서로 준비한다.
    manager = ScenarioManager(scenario.map_api, anchor, scenario.get_route_roadblock_ids(), radius=50)
    manager.update_ego_state(anchor)
    manager.update_drivable_area_map()
    manager.get_route_roadblock_ids()
    manager.update_ego_path()
    manager.update_obstacle_map(scenario.initial_tracked_objects.tracked_objects,
                                list(scenario.get_traffic_light_status_at_iteration(0)))
    reds = [tok for tok, kind, _ in manager.get_leading_objects() if kind == OccupancyType.RED_LIGHT]
    if not reds:
        return None
    token = reds[0]
    polygon = manager.get_occupancy_object(token)

    enter_idx = next((i for i, s in enumerate(future) if polygon.contains(Point(*s.center.array))), None)

    states = [anchor] + list(future)
    touch = next((k for k, s in enumerate(states) if polygon.intersects(s.car_footprint.geometry)), None)
    s_along = arc_length(states)
    s_stop = float(s_along[-1]) if touch is None else (0.0 if touch == 0 else float(s_along[touch - 1]))

    connector = scenario.map_api.get_map_object(str(token), SemanticMapLayer.LANE_CONNECTOR)
    path = connector.baseline_path.discrete_path
    d_heading = np.arctan2(np.sin(path[-1].heading - path[0].heading), np.cos(path[-1].heading - path[0].heading))
    turn = "left" if d_heading > 0.5 else "right" if d_heading < -0.5 else "straight"

    return {"token": token, "polygon": polygon, "enters": enter_idx is not None, "enter_idx": enter_idx,
            "s_stop": s_stop, "turn": turn}


def braking_distance(v0: float, a0: float, a_min: float, j_max: float, dt: float = 0.01) -> float:
    """가속도를 jerk 한계(j_max)로 a_min 까지 내리며 멈출 때까지 가는 거리 [m]."""
    s, v, a = 0.0, max(v0, 0.0), a0
    while v > 0.0:
        a = max(a - j_max * dt, a_min)
        v += a * dt
        s += max(v, 0.0) * dt
    return s


# ---------------------------------------------------------------------------
# cleaning
# ---------------------------------------------------------------------------


class LabelCleaner:
    """ego 미래 라벨을 cleaning MPC 로 고친다. PlutoFeatureBuilder.label_cleaner 에 꽂아 쓴다.

    문제가 있는 라벨만 고친다: 판정 기준 위반이 있거나, 빨간불 인과성 문제가 있는 라벨.
    고치지 못하면(후진, 솔버 실패, 예외) 원래 라벨을 그대로 돌려준다 — M2M 과 같다.
    호출할 때마다 검사·MPC 결과를 self.last 에 남긴다.

        cleaner = LabelCleaner()
        builder.label_cleaner = cleaner
        feature = builder.get_features_from_scenario(scenario)
        cleaner.last["status"]   # compliant / cleaned / red_unreachable / reverse / short / solver_failed / exception
    """

    def __init__(self, speed_mpc=None, smoothing_mpc=None, traffic_light: bool = True,
                 future_samples: int = 80):
        if speed_mpc is None:
            from trajectory_cleaning.cleaningMPC.speed_mpc import SpeedMPC
            speed_mpc = SpeedMPC()
        if smoothing_mpc is None:
            from trajectory_cleaning.cleaningMPC.smoothing_mpc import SmoothingMPC
            smoothing_mpc = SmoothingMPC()
        self.speed_mpc = speed_mpc
        self.smoothing_mpc = smoothing_mpc
        self.traffic_light = traffic_light
        self.future_samples = future_samples
        self.last: Optional[dict] = None

    def __call__(self, scenario, anchor, future) -> list:
        return self.clean(scenario, anchor, future)["future"]

    def clean(self, scenario, anchor, future) -> dict:
        """:return: dict — future(고친 또는 원래 라벨), status, before, after, red, s_stop, result"""
        from trajectory_cleaning.cleaningMPC.mpc_utils import STOP_HOLD_SPEED, run_mpc_cleaning_pipeline
        from src.planners.evaluator.evaluate_functions import get_speed_limits

        history = list(scenario.get_ego_past_trajectory(
            iteration=0, time_horizon=HISTORY_S, num_samples=int(round(HISTORY_S / DT))))
        out = {"future": list(future), "status": "", "before": None, "after": None,
               "red": None, "s_stop": None, "result": None}
        self.last = out

        if len(future) < self.future_samples:
            out["status"] = "short"
            return out
        out["before"] = check_label(scenario.map_api, history, anchor, future)
        out["red"] = red_light_check(scenario, anchor, future) if self.traffic_light else None
        causal = out["red"] is not None and out["red"]["enters"]
        if not any(out["before"]["violations"].values()) and not causal:
            out["status"] = "compliant"
            out["after"] = out["before"]
            return out
        if any(s.dynamic_car_state.rear_axle_velocity_2d.x < -REVERSE_SPEED for s in [anchor] + list(future)):
            out["status"] = "reverse"
            return out

        current, reference = to_mpc_input(anchor, future)
        limits = get_speed_limits(scenario.map_api, future)
        limits = np.where(np.isnan(limits), np.inf, limits)   # M2M 규약: 제한속도 없음 = inf

        if causal:
            red = out["red"]
            stop_dist = braking_distance(current[3], current[4],
                                         self.speed_mpc.min_acceleration, self.speed_mpc.max_jerk)
            # 달리고 있으면 정지선 앞에서 멈출 수 있을 때만 정지 제약을 건다. 못 멈추면(이미 교차로 안,
            # 너무 가까움) 제약이 infeasible 해지므로 걸지 않고, 학습 마스크에 맡긴다.
            red["reachable"] = stop_dist <= red["s_stop"] - STOP_MARGIN
            if red["reachable"]:
                out["s_stop"] = red["s_stop"]
            elif current[3] < STOP_HOLD_SPEED:
                # 지금 서 있으면 멈출 거리가 필요 없다. 정지선에 이미 닿아 있어도 그 자리에 서 있게 한다
                # (mpc_utils.prepare_speed_reference). s 상한은 지금 제동 거리보다 짧으면 풀 수 없어 그만큼 둔다.
                out["s_stop"] = stop_dist + STOP_MARGIN
            elif not any(out["before"]["violations"].values()):
                out["status"] = "red_unreachable"
                return out

        try:
            result = run_mpc_cleaning_pipeline(current, reference, limits, self.speed_mpc,
                                               self.smoothing_mpc, dt=DT, s_stop=out["s_stop"])
        except Exception as exc:  # noqa: BLE001 — 샘플 하나 때문에 데이터 만들기 전체가 멈추면 안 된다
            out["status"] = f"exception: {exc}"
            return out
        out["result"] = result
        if not result.success:
            out["status"] = "solver_failed"
            return out

        out["future"] = to_ego_states(anchor, future, result.mpc_solved_absolute_traj, result.x_mpc_pred[:, 5])
        out["after"] = check_label(scenario.map_api, history, anchor, out["future"], recovery=True)
        if out["red"] is not None:
            from shapely.geometry import Point
            poly = out["red"]["polygon"]
            out["red"]["enters_after"] = any(poly.contains(Point(*s.center.array)) for s in out["future"])
        out["status"] = "cleaned"
        return out
