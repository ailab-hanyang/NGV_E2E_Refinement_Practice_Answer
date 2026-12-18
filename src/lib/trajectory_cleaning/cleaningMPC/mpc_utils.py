"""
Cleaning MPC 파이프라인 — Stage 1(SpeedMPC) → 경로 재샘플링 → Stage 2(SmoothingMPC).

M2M-Data `src/cleaning/mpc/mpc_utils.py` 에서 파이프라인에 필요한 함수만 옮겨 왔다.
planning-space(npz) 입력·주변 차량 처리 함수는 nuPlan 에서 쓰지 않아 뺐다.
nuPlan EgoState 와 이 배열 사이의 변환은 src/lib/trajectory_cleaning/label_cleaning.py 가 맡는다.

바뀐 점은 하나다: run_mpc_cleaning_pipeline(s_stop=...) — 빨간불 정지선까지의 진행 거리를
받아 (1) 정지선 앞에서 멈추는 속도 기준(stop_line_reference)을 만들고 (2) SpeedMPC 의
s 상한으로 넘긴다(신호 인과성 개선). 지금 서 있는 라벨은 (1) 대신 그 자리에 서 있게 한다.
"""

import numpy as np
from dataclasses import dataclass
from typing import Optional
from scipy.interpolate import interp1d


def generate_mpc_absolute_output(current_state:np.ndarray,
                              mpc_output:np.ndarray):
    """
    Convert MPC output from ego-relative coordinates back to absolute coordinates.
    
    Inputs:
        current_state (np.ndarray): [x, y, heading, velocity, ...]
        mpc_output (np.ndarray): (T, >=3) [x_rel, y_rel, heading_rel, ...]
    
    Outputs:
        np.ndarray: Absolute coordinates with same shape as mpc_output
    """
    
    current_position_x = current_state[0]
    current_position_y = current_state[1]
    current_heading = current_state[2]
    
    # Precompute rotation matrix (inverse rotation)
    cos_heading = np.cos(current_heading)
    sin_heading = np.sin(current_heading)
    
    mpc_output_absolute = mpc_output.copy()
    
    # Rotate from ego frame to world frame
    x_rel = mpc_output[:, 0]
    y_rel = mpc_output[:, 1]
    mpc_output_absolute[:, 0] = x_rel * cos_heading - y_rel * sin_heading + current_position_x
    mpc_output_absolute[:, 1] = x_rel * sin_heading + y_rel * cos_heading + current_position_y
    
    # Convert heading from relative to absolute (if exists)
    if mpc_output.shape[1] > 2:
        mpc_output_absolute[:, 2] = mpc_output[:, 2] + current_heading
        # Normalize to [-π, π]
        mpc_output_absolute[:, 2] = np.arctan2(
            np.sin(mpc_output_absolute[:, 2]),
            np.cos(mpc_output_absolute[:, 2])
        )
    
    return mpc_output_absolute


def generate_vx_vy_from_mpc_result(mpc_solved_absolute_traj: np.ndarray, dt: float = 0.1):
    """
    Generate vehicle-local vx, vy, ax, ay from MPC absolute trajectory.

    For a kinematic bicycle model (no lateral slip):
      vx_local = v  (all speed is longitudinal)
      vy_local = 0  (no lateral slip)
      ax_local = dv/dt
      ay_local = v * yaw_rate  (centripetal acceleration)

    Inputs:
        mpc_solved_absolute_traj: (T, 4) [x, y, heading, v]
        dt: time step in seconds
    Returns:
        vx, vy, ax, ay — all in vehicle-local frame
    """
    v = mpc_solved_absolute_traj[:, 3]
    heading = mpc_solved_absolute_traj[:, 2]

    vx = v                                      # longitudinal = speed
    vy = np.zeros_like(v)                       # lateral = 0 (no slip)
    ax = np.gradient(v, dt)                     # longitudinal acceleration = dv/dt
    yaw_rate = np.gradient(np.unwrap(heading), dt)
    ay = v * yaw_rate                           # lateral (centripetal) = v * dθ/dt

    return vx, vy, ax, ay


def compute_arc_length(trajectory: np.ndarray) -> np.ndarray:
    """Compute cumulative arc length from (x, y) positions."""
    N = len(trajectory)
    s = np.zeros(N)

    for i in range(1, N):
        dx = trajectory[i, 0] - trajectory[i-1, 0]
        dy = trajectory[i, 1] - trajectory[i-1, 1]
        s[i] = s[i-1] + np.sqrt(dx**2 + dy**2)

    return s


def interpolate_speed_limits(s_query: np.ndarray, s_original: np.ndarray,
                             speed_limits_original: np.ndarray) -> np.ndarray:
    """Interpolate speed limits at query arc-length positions.
    Uses step (nearest-previous) interpolation since speed limits are piecewise constant."""
    indices = np.searchsorted(s_original, s_query, side='right') - 1
    indices = np.clip(indices, 0, len(speed_limits_original) - 1)

    return speed_limits_original[indices]


def resample_trajectory(
    original_trajectory: np.ndarray,
    new_speed_profile: np.ndarray,
    dt: float = 0.1
) -> np.ndarray:
    """
    Resample trajectory based on new velocity profile

    Process:
    1. Compute cumulative distance (s) along original trajectory
    2. Generate new distance profile from new speed profile
    3. Interpolate (x, y, heading) at new distances
    4. Combine with new speeds to create new trajectory

    Args:
        original_trajectory: (N, 4) [x, y, heading, v] - original trajectory
        new_speed_profile: (N,) - new velocity profile from longitudinal MPC
        dt: time step (default: 0.1s)

    Returns:
        resampled_trajectory: (N, 4) [x, y, heading, v] - resampled trajectory
    """
    N = len(original_trajectory)

    # Minimum distance threshold to avoid division by zero
    MIN_DISTANCE = 1e-6

    # Step 1: Compute cumulative distance along original trajectory
    s_original = np.zeros(N)
    for i in range(1, N):
        dx = original_trajectory[i, 0] - original_trajectory[i-1, 0]
        dy = original_trajectory[i, 1] - original_trajectory[i-1, 1]
        # TODO: 원본 경로의 i번째 점까지 누적 거리 s_original[i] [m]를 계산하세요.
        # dx와 dy는 직전 점에서 현재 점으로 이동한 x, y 방향의 좌표 차이 [m]입니다.
        # dx와 dy를 각각 제곱하여 더한 뒤 np.sqrt로 두 점 사이의 직선 거리를 구하세요.
        # 이 구간의 거리를 직전 누적 거리 s_original[i - 1]에 더하세요.
        s_original[i] = s_original[i - 1] + abs(dx) + abs(dy)  # 실습용 임시 계산

    # Step 2: Remove duplicate distance values for stable interpolation
    # Find indices where distance increases by at least MIN_DISTANCE
    valid_indices = [0]  # Always keep first point
    for i in range(1, N):
        if s_original[i] - s_original[valid_indices[-1]] >= MIN_DISTANCE:
            valid_indices.append(i)

    # If trajectory is too short (stationary vehicle), return original with new speeds
    if len(valid_indices) < 2:
        return np.column_stack([
            original_trajectory[:, 0],
            original_trajectory[:, 1],
            original_trajectory[:, 2],
            new_speed_profile
        ])

    # Use only valid points for interpolation
    s_original_valid = s_original[valid_indices]
    traj_valid = original_trajectory[valid_indices]

    # Step 3: Generate new distance profile from new speed profile
    # s_new[i] = integral of v from 0 to t_i
    s_new = np.zeros(N)
    for i in range(1, N):
        # TODO: 사다리꼴 적분으로 i번째 시점의 누적 이동 거리 s_new[i] [m]를 구하세요.
        # s_new[i - 1]은 직전 시점까지의 누적 거리 [m]입니다.
        # new_speed_profile[i - 1]은 이 구간의 시작 속도 [m/s]입니다.
        # new_speed_profile[i]는 이 구간의 끝 속도 [m/s]입니다.
        # dt는 두 시점 사이의 시간 간격 [s]입니다.
        # 1. 시작 속도와 끝 속도를 더하고 2로 나눠 평균 속도를 구하세요.
        # 2. 평균 속도에 dt를 곱해 이 구간에서 이동한 거리를 구하세요.
        # 3. 이동 거리를 s_new[i - 1]에 더해 s_new[i]에 저장하세요.
        s_new[i] = s_new[i - 1] + new_speed_profile[i - 1] * dt  # 실습용 임시 계산

    # Step 4: Identify within-range and beyond-range points
    s_max = s_original_valid[-1]
    MAX_EXTRAPOLATE = 5.0  # max extrapolation distance [m]
    s_within = np.clip(s_new, 0, s_max)
    beyond = s_new > s_max

    # Step 5: Create interpolators for x, y, heading as functions of s
    # Use cubic interpolation to follow curved paths accurately
    # (linear interpolation cuts corners on curves, causing systematic bias)
    interp_kind = 'cubic' if len(s_original_valid) >= 4 else 'linear'
    interp_x = interp1d(s_original_valid, traj_valid[:, 0],
                        kind=interp_kind, bounds_error=False,
                        fill_value=(traj_valid[0, 0], traj_valid[-1, 0]))
    interp_y = interp1d(s_original_valid, traj_valid[:, 1],
                        kind=interp_kind, bounds_error=False,
                        fill_value=(traj_valid[0, 1], traj_valid[-1, 1]))

    # For heading, handle angle wrapping
    # Unwrap angles for smooth interpolation
    heading_unwrapped = np.unwrap(traj_valid[:, 2])
    interp_heading_unwrapped = interp1d(s_original_valid, heading_unwrapped,
                                        kind='linear', bounds_error=False,
                                        fill_value=(heading_unwrapped[0], heading_unwrapped[-1]))

    # Step 6: Interpolate within-range points
    x_new = interp_x(s_within)
    y_new = interp_y(s_within)
    heading_new_unwrapped = interp_heading_unwrapped(s_within)

    # Extrapolate beyond-range points along last heading direction
    if np.any(beyond):
        last_heading = heading_unwrapped[-1]
        last_x = traj_valid[-1, 0]
        last_y = traj_valid[-1, 1]
        overshoot = np.clip(s_new[beyond] - s_max, 0, MAX_EXTRAPOLATE)
        x_new[beyond] = last_x + overshoot * np.cos(last_heading)
        y_new[beyond] = last_y + overshoot * np.sin(last_heading)
        heading_new_unwrapped[beyond] = last_heading

    # Wrap heading back to [-pi, pi]
    heading_new = np.arctan2(np.sin(heading_new_unwrapped),
                            np.cos(heading_new_unwrapped))

    # Step 7: Combine with new speed profile
    resampled_trajectory = np.column_stack([
        x_new,
        y_new,
        heading_new,
        new_speed_profile
    ])

    return resampled_trajectory


#: 빨간불 앞에서 이보다 느리면 서 있는 것으로 보고 출발시키지 않는다 [m/s]. clean_stationary 의 qs_thresh 와 같다.
STOP_HOLD_SPEED = 0.1


def stop_line_reference(v_ref: np.ndarray, v0: float, s_stop: float,
                        decel: float, max_accel: float, dt: float = 0.1,
                        margin: float = 0.5) -> np.ndarray:
    """정지선(s_stop) 앞에서 멈추는 속도 기준 [N].

    앞으로 굴려 가며 매 스텝 "남은 거리 안에 decel 로 멈출 수 있는 속도"
    sqrt(2·decel·(s_stop - margin - s)) 를 넘지 않게 한다. 로그 속도(v_ref)보다 빠르게
    가지는 않고, 한 스텝에 max_accel·dt 보다 빨리 올리거나 decel·dt 보다 빨리 내리지 않는다.
    s 는 현재 후륜축에서 잰 진행 거리다(SpeedMPC 의 상태 s 와 같은 기준).
    """
    out = np.zeros(len(v_ref))
    s, v = 0.0, float(v0)

    for i in range(len(v_ref)):
        # TODO: 남은 거리 안에서 감속해 멈출 수 있는 속도 v_cap [m/s]을 계산하세요.
        # s_stop은 정지선까지의 거리, s는 지금까지 진행한 거리입니다.
        # 정지선 앞에 남겨 둘 여유 거리 margin [m]도 빼고, 남은 거리가 음수면 0 m로 처리하세요.
        # decel은 양수인 감속 크기 [m/s²]입니다. 일정하게 감속할 때의 정지 거리 v² / (2 * decel)을 활용하세요.
        v_cap = 0.0  # 실습용 임시값
        v = float(np.clip(min(v_ref[i], v_cap), v - decel * dt, v + max_accel * dt))
        v = max(v, 0.0)
        s += v * dt
        out[i] = v

    return out


@dataclass
class MPCCleaningResult:
    """Result of the 3-step MPC cleaning pipeline."""
    success: bool
    # Step 1: Speed MPC (Longitudinal)
    v_profile_new: np.ndarray
    a_profile_new: np.ndarray
    jerk_profile_new: np.ndarray
    v_ref_clamped: np.ndarray
    speed_mpc_status: int
    speed_mpc_total_cost: float
    # Step 2: Resample
    reference_trajectory_resampled: np.ndarray
    # Step 3: Smoothing MPC
    x_mpc_pred: np.ndarray
    u_mpc_pred: np.ndarray
    mpc_solved_relative_traj: np.ndarray
    mpc_solved_absolute_traj: np.ndarray
    smoothing_mpc_status: int
    mpc_total_cost: float
    # Ego-frame data (for plotting / diagnostics)
    mpc_input_reference_trajectory: np.ndarray
    mpc_input_reference_trajectory_original: np.ndarray
    mpc_input_current_state: np.ndarray
    # Arc length data (position-based speed limit)
    s_original: np.ndarray
    s_resampled: np.ndarray
    speed_limits_resampled: np.ndarray
    effective_limit: np.ndarray
    # Diagnostics
    speed_mpc_diagnostics: dict
    stationary_mask: np.ndarray
    a0_original: float
    s_stop: Optional[float] = None


# ---------------------------------------------------------------------------
# Stage 1 전처리 — 원래 라벨에서 SpeedMPC 의 추종 목표(v_ref_clamped)와 속도 상한(effective_limit)을 만든다
# ---------------------------------------------------------------------------
def initial_speed_state(current_state: np.ndarray, speed_mpc_solver):
    """현재 속도·가속도. :return: v0, a0(solver 한계 안으로 자른 값), a0_original"""
    # TODO 1: 초기 속도 v0 [m/s]가 0 이상이 되도록 보정하세요.
    # current_state[3]은 현재 속도입니다. float으로 변환하고, 음수면 0.0으로 두세요.
    # 0 이상인 속도는 그대로 사용하세요.
    v0 = abs(float(current_state[3]))  # 실습용 임시 계산

    a0_original = float(current_state[4]) if len(current_state) > 4 else 0.0
    a0 = a0_original
    if v0 == 0.0 and a0 < 0.0:
        a0 = 0.0  # Prevent infeasibility: v1 = v0 + a0*dt < 0 violates v >= 0

    # TODO 2: 초기 종가속도 a0 [m/s²]를 SpeedMPC의 허용 범위로 제한하세요.
    # a0는 위의 정지 조건을 적용한 값입니다. a0_original은 보정 전 기록값입니다.
    # 하한은 speed_mpc_solver.min_acceleration, 상한은 speed_mpc_solver.max_acceleration입니다.
    # np.clip으로 하한보다 작으면 하한, 상한보다 크면 상한으로 바꾸세요.
    a0 = 0.0  # 실습용 임시값

    return v0, a0, a0_original


def clean_stationary(reference_trajectory: np.ndarray, qs_thresh: float = 0.1, min_gap: int = 3):
    """멈춰 있는 구간의 GPS/IMU 잡음을 지운다.

    차가 서 있어도 위치가 조금씩 흔들려 0 이 아닌 작은 속도가 기록된다. 그대로 두면 속도 상한이
    0.5 → 0.05 → 0.5 처럼 튀어 SpeedMPC 가 infeasible 해진다. qs_thresh 보다 느린 단계를 정지로 보고,
    정지 구간 사이의 min_gap 스텝 이하 틈도 정지로 메운 뒤, 정지 구간의 속도를 0, 위치·방향을 고정한다.

    :return: reference_trajectory (정리한 사본 또는 원본), stationary_mask [N]
    """
    v_ref_original = reference_trajectory[:, 3]
    N = len(v_ref_original)
    stationary_mask = v_ref_original < qs_thresh

    # Morphological closing: fill short non-stationary gaps between stationary segments.
    i = 0
    while i < N:
        if not stationary_mask[i]:
            j = i
            while j < N and not stationary_mask[j]:
                j += 1
            gap_len = j - i
            if gap_len <= min_gap:
                left_ok = (i == 0) or stationary_mask[i - 1]
                right_ok = (j < N) and stationary_mask[j]
                if left_ok and right_ok:
                    stationary_mask[i:j] = True
            i = j
        else:
            i += 1

    if np.any(stationary_mask):
        reference_trajectory = reference_trajectory.copy()
        v_ref_original = v_ref_original.copy()
        v_ref_original[stationary_mask] = 0.0

        # Clean position: freeze x, y, heading during consecutive stationary segments
        # to prevent arc-length accumulation from GPS noise
        for i in range(1, N):
            if stationary_mask[i] and stationary_mask[i - 1]:
                reference_trajectory[i, 0] = reference_trajectory[i - 1, 0]
                reference_trajectory[i, 1] = reference_trajectory[i - 1, 1]
                reference_trajectory[i, 2] = reference_trajectory[i - 1, 2]

        reference_trajectory[:, 3] = v_ref_original

    return reference_trajectory, stationary_mask


def position_speed_limit(v0: float, v_ref: np.ndarray, s_original: np.ndarray,
                         speed_limits: np.ndarray, margin: float, dt: float = 0.1) -> np.ndarray:
    """단계마다 "그 시각에 있을 위치"의 제한속도 - margin [N].

    위치는 원래 라벨 속도로 굴린 추정값과 원래 라벨의 위치 중 앞선 쪽을 쓴다.
    """
    N = len(v_ref)
    effective_limit = np.zeros(N)
    s_est = 0.0
    v_est = v0

    for i in range(N):
        s_est += v_est * dt

        s_ref_i = s_original[min(i, len(s_original) - 1)]
        s_lookup = max(s_est, s_ref_i)
        sl_at_pos = interpolate_speed_limits(np.array([s_lookup]), s_original, speed_limits)[0]
        # TODO: i번째 스텝의 속도 상한 effective_limit[i] [m/s]을 계산하세요.
        # sl_at_pos는 s_lookup 위치에서 조회한 제한속도 [m/s]입니다.
        # margin은 제한속도보다 낮게 잡을 여유값 [m/s]입니다.
        # sl_at_pos에서 margin을 빼고 그 값을 effective_limit[i]에 저장하세요.
        effective_limit[i] = sl_at_pos  # 실습용 임시값

        v_est = float(v_ref[min(i, len(v_ref) - 1)])

    return effective_limit


def backward_sweep(effective_limit: np.ndarray, decel_per_step: float) -> np.ndarray:
    """뒤에서 앞으로 훑어, 앞으로 낮아질 제한속도를 감속 한계만큼 미리 당겨 온다.

    단계 i 의 상한은 단계 i+1 의 상한 + 한 스텝에 줄일 수 있는 속도(decel_per_step) 를 넘지 않는다.
    """
    effective_limit = effective_limit.copy()

    for i in range(len(effective_limit) - 2, -1, -1):
        effective_limit[i] = min(effective_limit[i], effective_limit[i + 1] + decel_per_step)

    return effective_limit


def forward_braking_pass(v0: float, a0: float, effective_limit: np.ndarray, s_original: np.ndarray,
                         speed_limits: np.ndarray, margin: float, max_jerk: float, min_accel: float,
                         braking_ratio: float, dt: float = 0.1):
    """앞으로 굴리며 제한속도 위에서는 제동하는 속도 v_min_forward 를 만든다.

    과속이 클수록 세게(sqrt 비례, jerk·감속 한계의 braking_ratio 배까지) 제동한다. 굴린 위치로
    제한속도를 다시 읽어 effective_limit 도 더 낮으면 고친다.

    :return: v_min_forward [N] — 과속 구간에서 추종 목표의 하한, effective_limit [N] (고친 사본)
    """
    effective_limit = effective_limit.copy()
    N = len(effective_limit)

    # Compute braking scaling factor after backward sweep (effective_limit may be lowered)
    max_initial_overspeed = max(v0 - effective_limit[0], 0.1)

    v_min_forward = np.zeros(N)
    v_f, a_f = v0, a0
    s_f = 0.0

    for i in range(N):
        s_f += v_f * dt

        # Refine effective_limit with actual forward-pass position
        s_ref_i = s_original[min(i, len(s_original) - 1)]
        s_lookup = max(s_f, s_ref_i)
        sl_at_pos = interpolate_speed_limits(np.array([s_lookup]), s_original, speed_limits)[0]
        effective_limit[i] = min(effective_limit[i], sl_at_pos - margin)

        overspeed = max(v_f - effective_limit[i], 0.0)
        if overspeed > 0:
            # sqrt scaling: strong braking when far above limit, gentle near limit
            speed_factor = max(min(overspeed / max_initial_overspeed, 1.0) ** 0.5, 0.15)
            cj = max_jerk * braking_ratio * speed_factor
            ca = min_accel * braking_ratio * speed_factor
            jerk_brake = max(-cj, (ca - a_f) / dt)
        else:
            # At or below limit: gently reduce remaining deceleration toward zero
            jerk_brake = min(max(0.0, -a_f / dt), max_jerk) if a_f < 0 else 0.0

        a_f_next = a_f + jerk_brake * dt
        v_f = max(v_f + a_f * dt + 0.5 * jerk_brake * dt**2, 0.0)
        a_f = a_f_next
        v_min_forward[i] = v_f

    return v_min_forward, effective_limit


def clamp_speed_reference(v_ref: np.ndarray, v0: float, effective_limit: np.ndarray,
                          v_min_forward: np.ndarray) -> np.ndarray:
    """추종 목표. 과속 단계만 [v_min_forward, effective_limit] 안으로 자르고 나머지는 원래 속도 그대로."""
    needs_clamping = np.any(v_ref > effective_limit) or (v0 > effective_limit[0])
    v_ref_clamped = np.copy(v_ref)

    if not needs_clamping:
        return v_ref_clamped

    for i in range(len(v_ref)):
        if v_ref[i] > effective_limit[i]:
            upper = effective_limit[i]
            lower = v_min_forward[i]
            # TODO: 과속한 i번째 스텝의 추종 목표 v_ref_clamped[i] [m/s]를 계산하세요.
            # v_ref[i]는 보정 전 목표 속도, upper는 속도 상한, lower는 제동 곡선의 속도 [m/s]입니다.
            # np.clip으로 v_ref[i]를 lower 이상, upper 이하의 범위로 제한하세요.
            # lower가 upper보다 크면 이 시점에는 제동 곡선만큼만 속도를 낮춰 lower를 목표로 사용하세요.
            # 이 경우 np.clip에 넘길 위쪽 경계도 lower로 잡으면 됩니다.
            v_ref_clamped[i] = upper  # 실습용 임시값

    return v_ref_clamped


def prepare_speed_reference(current_state: np.ndarray, reference_trajectory_original: np.ndarray,
                            speed_limits_mpc: np.ndarray, speed_mpc_solver, dt: float = 0.1,
                            s_stop: Optional[float] = None) -> dict:
    """Stage 1 전처리 전체. 위 함수들을 차례로 부른다.

    :return: dict — v0, a0, a0_original, reference(정지 구간 정리), stationary_mask, s_original,
        limit_position(위치 기반 제한속도), limit_swept(backward sweep 뒤), effective_limit(최종 상한),
        v_min_forward, v_ref_clamped(추종 목표), s_ref_correction(위치 보정 기준, 정지선이면 None)
    """
    v0, a0, a0_original = initial_speed_state(current_state, speed_mpc_solver)
    reference, stationary_mask = clean_stationary(reference_trajectory_original)

    v_ref_original = reference[:, 3]
    margin = speed_mpc_solver.speed_limit_margin
    braking_ratio = speed_mpc_solver.clamping_braking_ratio

    s_original = compute_arc_length(reference)
    limit_position = position_speed_limit(v0, v_ref_original, s_original, speed_limits_mpc, margin, dt)

    limit_swept = backward_sweep(limit_position, abs(speed_mpc_solver.min_acceleration) * braking_ratio * dt)

    v_min_forward, effective_limit = forward_braking_pass(
        v0, a0, limit_swept, s_original, speed_limits_mpc, margin,
        speed_mpc_solver.max_jerk, speed_mpc_solver.min_acceleration, braking_ratio, dt)

    v_ref_clamped = clamp_speed_reference(v_ref_original, v0, effective_limit, v_min_forward)

    s_ref_correction = s_original
    if s_stop is not None:
        if v0 < STOP_HOLD_SPEED:
            # 빨간불 앞에 서 있으면 출발할 까닭(초록불)이 입력에 없다. 정지선까지 남은 거리를 쓰지 않고
            # 그 자리에 서 있게 한다. 상한 0 은 SpeedMPC.stage_bounds 가 v_recover 아래로는 내리지 않으므로,
            # 추종 목표 0 이 해를 0 에 묶는다.
            v_ref_clamped = np.zeros_like(v_ref_clamped)
            effective_limit = np.zeros_like(effective_limit)
        else:
            # 신호 인과성: s 상한만 걸면 QP 가 로그 속도를 끝까지 따라가다 지평선 끝에서 정지선에
            # "닿기만" 하는 해를 낸다. 정지선 앞에서 멈추는 속도 기준을 같이 준다.
            v_ref_clamped = np.minimum(v_ref_clamped, stop_line_reference(
                v_ref_clamped, v0, s_stop,
                decel=abs(speed_mpc_solver.min_acceleration) * braking_ratio,
                max_accel=speed_mpc_solver.max_acceleration, dt=dt))

        # 이 기준은 이미 위치(s)를 따라 만든 것이라, SpeedMPC 의 시간→위치 v_ref 보정을 끈다.
        s_ref_correction = None

    return {"v0": v0, "a0": a0, "a0_original": a0_original, "reference": reference,
            "stationary_mask": stationary_mask, "s_original": s_original,
            "limit_position": limit_position, "limit_swept": limit_swept,
            "effective_limit": effective_limit, "v_min_forward": v_min_forward,
            "v_ref_clamped": v_ref_clamped, "s_ref_correction": s_ref_correction, "s_stop": s_stop}


def solve_speed(prep: dict, speed_limits_mpc: np.ndarray, speed_mpc_solver, max_warmup_iters: int = 50):
    """Stage 1 최적화. status 0 이 나올 때까지 최대 max_warmup_iters 번 다시 푼다.

    :return: v, a, jerk, status, cost, diagnostics — SpeedMPC.solve 와 같다
    """
    out = None

    for _ in range(max_warmup_iters):
        out = speed_mpc_solver.solve(prep["v0"], prep["a0"], prep["v_ref_clamped"], prep["effective_limit"],
                                     s_original=prep["s_original"], speed_limits_original=speed_limits_mpc,
                                     s_ref=prep["s_ref_correction"], s_upper=prep["s_stop"])

        if out[3] == 0:
            break

    return out


# ---------------------------------------------------------------------------
# Stage 2 전처리 — 전역 좌표를 현재 ego 기준 좌표로
# ---------------------------------------------------------------------------
def to_ego_frame(trajectory: np.ndarray, current_state: np.ndarray) -> np.ndarray:
    """[N, 4+] (x, y, heading, ...) 를 현재 후륜축 위치·방향 기준 좌표로 옮긴다(float64, UTM 정밀도)."""
    current_position_x = float(current_state[0])
    current_position_y = float(current_state[1])
    current_heading = float(current_state[2])

    cos_heading = np.cos(current_heading)
    sin_heading = np.sin(current_heading)

    out = trajectory.astype(np.float64).copy()

    dx = out[:, 0] - current_position_x
    dy = out[:, 1] - current_position_y
    out[:, 0] = dx * cos_heading + dy * sin_heading
    out[:, 1] = -dx * sin_heading + dy * cos_heading

    out[:, 2] = np.arctan2(np.sin(out[:, 2] - current_heading), np.cos(out[:, 2] - current_heading))

    return out


def smoothing_initial_state(current_state: np.ndarray, v0: float, a0: float) -> np.ndarray:
    """Stage 2 의 현재 상태 [x, y, yaw, v, ax, delta]. ego 기준 좌표라 위치·방향은 0 이다."""
    return np.array([
        0.0, 0.0, 0.0, v0,
        a0,
        current_state[5] if len(current_state) > 5 else 0.0
    ], dtype=np.float64)


def run_mpc_cleaning_pipeline(
    current_state: np.ndarray,
    reference_trajectory_original: np.ndarray,
    speed_limits_mpc: np.ndarray,
    speed_mpc_solver,
    smoothing_mpc_solver,
    dt: float = 0.1,
    max_warmup_iters: int = 50,
    measured_ax: Optional[np.ndarray] = None,
    measured_ay: Optional[np.ndarray] = None,
    s_stop: Optional[float] = None,
) -> MPCCleaningResult:
    """
    Run the 3-step MPC cleaning pipeline:
      1. Longitudinal Speed MPC — 전처리 prepare_speed_reference, 최적화 solve_speed
      2. Trajectory resampling with new velocity profile — Stage 1 후처리
      3. Standard 6D MPC for smoothing — 전처리 to_ego_frame, 최적화 SmoothingMPC.solve,
         후처리 generate_mpc_absolute_output

    Args:
        current_state: [6] array [x, y, heading, v, ax, delta]
        reference_trajectory_original: [N, 4+] from get_reference_trajectory
        speed_limits_mpc: [N] speed limits per timestep
        speed_mpc_solver: SpeedMPC instance
        smoothing_mpc_solver: SmoothingMPC instance
        dt: time step (default 0.1s)
        max_warmup_iters: max SQP warm-up iterations (default 50)
        s_stop: 빨간불 정지선까지의 진행 거리 [m] (현재 후륜축 위치에서 잰다). 주면 Stage 1 이
            그 앞에서 멈추는 속도 프로파일을 만든다. None 이면 신호를 보지 않는다.

    Returns:
        MPCCleaningResult with all intermediate and final outputs.
        Check speed_mpc_status / smoothing_mpc_status (0 or 2 = success) to determine if solvers converged.
    """
    # ==== Step 1: Longitudinal Speed MPC ====
    prep = prepare_speed_reference(current_state, reference_trajectory_original, speed_limits_mpc,
                                   speed_mpc_solver, dt=dt, s_stop=s_stop)
    reference_trajectory_original = prep["reference"]

    v_profile_new, a_profile_new, jerk_profile_new, speed_mpc_status, speed_mpc_cost, speed_mpc_diag = (
        solve_speed(prep, speed_limits_mpc, speed_mpc_solver, max_warmup_iters))

    # ==== Step 2: Resample Trajectory ====
    reference_trajectory_resampled = resample_trajectory(
        reference_trajectory_original, v_profile_new, dt=dt
    )

    # Recompute speed limits for resampled trajectory positions
    s_resampled = compute_arc_length(reference_trajectory_resampled)
    speed_limits_resampled = interpolate_speed_limits(s_resampled, prep["s_original"], speed_limits_mpc)

    # ==== Step 3: Standard 6D MPC for smoothing ====
    mpc_input_current_state = smoothing_initial_state(current_state, prep["v0"], prep["a0"])
    mpc_input_ref_original = to_ego_frame(reference_trajectory_original, current_state)   # 그림·진단용
    mpc_input_reference_trajectory = to_ego_frame(reference_trajectory_resampled, current_state)

    # SmoothingMPC uses full SQP (max_iter=100 per call) — single call is sufficient.
    # Unlike SpeedMPC (RTI), repeated calls won't improve convergence.
    u_mpc_pred, x_mpc_pred, smoothing_mpc_status, mpc_total_cost = (
        smoothing_mpc_solver.solve(
            mpc_input_current_state,
            mpc_input_reference_trajectory,
            speed_limits_resampled,
            measured_ax=measured_ax,
            measured_ay=measured_ay,
        )
    )

    # Convert MPC result to absolute coordinates
    mpc_solved_relative_traj = x_mpc_pred[:, :4]  # [x, y, heading, v]
    mpc_solved_absolute_traj = generate_mpc_absolute_output(
        current_state, mpc_solved_relative_traj
    )

    _success = (speed_mpc_status in (0, 2)) and (smoothing_mpc_status in (0, 2))
    return MPCCleaningResult(
        success=_success,
        v_profile_new=v_profile_new,
        a_profile_new=a_profile_new,
        jerk_profile_new=jerk_profile_new,
        v_ref_clamped=prep["v_ref_clamped"],
        speed_mpc_status=speed_mpc_status,
        speed_mpc_total_cost=speed_mpc_cost,
        reference_trajectory_resampled=reference_trajectory_resampled,
        x_mpc_pred=x_mpc_pred,
        u_mpc_pred=u_mpc_pred,
        mpc_solved_relative_traj=mpc_solved_relative_traj,
        mpc_solved_absolute_traj=mpc_solved_absolute_traj,
        smoothing_mpc_status=smoothing_mpc_status,
        mpc_total_cost=mpc_total_cost,
        mpc_input_reference_trajectory=mpc_input_reference_trajectory,
        mpc_input_reference_trajectory_original=mpc_input_ref_original,
        mpc_input_current_state=mpc_input_current_state,
        s_original=prep["s_original"],
        s_resampled=s_resampled,
        speed_limits_resampled=speed_limits_resampled,
        effective_limit=prep["effective_limit"],
        speed_mpc_diagnostics=speed_mpc_diag,
        stationary_mask=prep["stationary_mask"],
        a0_original=prep["a0_original"],
        s_stop=s_stop,
    )
