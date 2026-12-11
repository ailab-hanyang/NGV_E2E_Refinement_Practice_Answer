"""
Cleaning MPC 파이프라인 — Stage 1(SpeedMPC) → 경로 재샘플링 → Stage 2(SmoothingMPC).

M2M-Data `src/cleaning/mpc/mpc_utils.py` 에서 파이프라인에 필요한 함수만 옮겨 왔다.
planning-space(npz) 입력·주변 차량 처리 함수는 nuPlan 에서 쓰지 않아 뺐다.
nuPlan EgoState 와 이 배열 사이의 변환은 src/lib/trajectory_cleaning/label_cleaning.py 가 맡는다.

바뀐 점은 하나다: run_mpc_cleaning_pipeline(s_stop=...) — 빨간불 정지선까지의 진행 거리를
받아 (1) 정지선 앞에서 멈추는 속도 기준(stop_line_reference)을 만들고 (2) SpeedMPC 의
s 상한으로 넘긴다(신호 인과성 개선).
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
        s_original[i] = s_original[i-1] + np.sqrt(dx**2 + dy**2)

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
        # Trapezoidal integration
        s_new[i] = s_new[i-1] + 0.5 * (new_speed_profile[i-1] + new_speed_profile[i]) * dt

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
        v_cap = np.sqrt(2.0 * decel * max(s_stop - margin - s, 0.0))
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
      1. Longitudinal Speed MPC (with forward/backward feasibility pass)
      2. Trajectory resampling with new velocity profile
      3. Standard 6D MPC for smoothing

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
    v0 = max(float(current_state[3]), 0.0)  # Clamp to non-negative (sensor noise can cause tiny negatives)
    a0_original = float(current_state[4]) if len(current_state) > 4 else 0.0
    a0 = a0_original
    if v0 == 0.0 and a0 < 0.0:
        a0 = 0.0  # Prevent infeasibility: v1 = v0 + a0*dt < 0 violates v >= 0
    # Clamp a0 to solver bounds to prevent initial state constraint infeasibility
    a0 = np.clip(a0, speed_mpc_solver.min_acceleration, speed_mpc_solver.max_acceleration)
    v_ref_original = reference_trajectory_original[:, 3]
    N = len(v_ref_original)

    # === Quasi-stationary preprocessing ===
    # When a vehicle is stopped, GPS/IMU noise creates small position oscillations
    # that result in near-zero but nonzero v_ref values. These cause SpeedMPC
    # infeasibility when used as hard upper bounds. Detect and clean these segments.
    QS_THRESH = 0.1  # m/s — below this, vehicle is considered stationary
    stationary_mask = v_ref_original < QS_THRESH

    # Morphological closing: fill short non-stationary gaps between stationary segments.
    # GPS noise can produce isolated spikes (e.g. 0.0502, 0.0721) just above QS_THRESH
    # that create infeasible v_upper jumps (0.5 → 0.05 → 0.5 in one step).
    MIN_GAP = 3
    i = 0
    while i < N:
        if not stationary_mask[i]:
            j = i
            while j < N and not stationary_mask[j]:
                j += 1
            gap_len = j - i
            if gap_len <= MIN_GAP:
                left_ok = (i == 0) or stationary_mask[i - 1]
                right_ok = (j < N) and stationary_mask[j]
                if left_ok and right_ok:
                    stationary_mask[i:j] = True
            i = j
        else:
            i += 1

    if np.any(stationary_mask):
        reference_trajectory_original = reference_trajectory_original.copy()
        v_ref_original = v_ref_original.copy()

        # Clean speed: set to 0 in stationary segments
        v_ref_original[stationary_mask] = 0.0

        # Clean position: freeze x, y, heading during consecutive stationary segments
        # to prevent arc-length accumulation from GPS noise
        for i in range(1, N):
            if stationary_mask[i] and stationary_mask[i - 1]:
                reference_trajectory_original[i, 0] = reference_trajectory_original[i - 1, 0]
                reference_trajectory_original[i, 1] = reference_trajectory_original[i - 1, 1]
                reference_trajectory_original[i, 2] = reference_trajectory_original[i - 1, 2]

        reference_trajectory_original[:, 3] = v_ref_original

    # Feasibility-aware v_ref clamping
    # Only clamp when speed limit violations exist; otherwise use original as-is
    solver_max_jerk = speed_mpc_solver.max_jerk
    solver_min_accel = speed_mpc_solver.min_acceleration
    speed_limit_margin = speed_mpc_solver.speed_limit_margin
    braking_ratio = speed_mpc_solver.clamping_braking_ratio

    # Position-based speed limit: build (arc_length, speed_limit) lookup table
    s_original = compute_arc_length(reference_trajectory_original)


    # Step 1: Compute position-based effective speed limits at each timestep
    effective_limit = np.zeros(N)
    s_est = 0.0
    v_est = v0
    for i in range(N):
        s_est += v_est * dt
        s_ref_i = s_original[min(i, len(s_original) - 1)]
        s_lookup = max(s_est, s_ref_i)
        sl_at_pos = interpolate_speed_limits(np.array([s_lookup]), s_original, speed_limits_mpc)[0]
        effective_limit[i] = sl_at_pos - speed_limit_margin
        # Rough position estimate using original reference speed
        v_est = float(v_ref_original[min(i, len(v_ref_original) - 1)])

    # Step 2: Backward sweep — propagate lower future speed limits backward
    # so the forward pass detects overspeed earlier at speed limit transitions
    decel_per_step = abs(solver_min_accel) * braking_ratio * dt
    for i in range(N - 2, -1, -1):
        max_v_here = effective_limit[i + 1] + decel_per_step
        effective_limit[i] = min(effective_limit[i], max_v_here)

    # Compute braking scaling factor after backward sweep (effective_limit may be lowered)
    max_initial_overspeed = max(v0 - effective_limit[0], 0.1)

    # Step 3: Forward pass — smooth deceleration using swept effective limits
    v_min_forward = np.zeros(N)
    v_f, a_f = v0, a0
    s_f = 0.0
    for i in range(N):
        s_f += v_f * dt
        # Refine effective_limit with actual forward-pass position
        s_ref_i = s_original[min(i, len(s_original) - 1)]
        s_lookup = max(s_f, s_ref_i)
        sl_at_pos = interpolate_speed_limits(np.array([s_lookup]), s_original, speed_limits_mpc)[0]
        effective_limit[i] = min(effective_limit[i], sl_at_pos - speed_limit_margin)

        overspeed = max(v_f - effective_limit[i], 0.0)
        if overspeed > 0:
            # sqrt scaling: strong braking when far above limit, gentle near limit
            speed_factor = max(min(overspeed / max_initial_overspeed, 1.0) ** 0.5, 0.15)
            cj = solver_max_jerk * braking_ratio * speed_factor
            ca = solver_min_accel * braking_ratio * speed_factor
            jerk_brake = max(-cj, (ca - a_f) / dt)
        else:
            # At or below limit: gently reduce remaining deceleration toward zero
            jerk_brake = min(max(0.0, -a_f / dt), solver_max_jerk) if a_f < 0 else 0.0
        a_f_next = a_f + jerk_brake * dt
        v_f = max(v_f + a_f * dt + 0.5 * jerk_brake * dt**2, 0.0)
        a_f = a_f_next
        v_min_forward[i] = v_f

    needs_clamping = np.any(v_ref_original > effective_limit) or (v0 > effective_limit[0])

    if not needs_clamping:
        # No speed limit violation — use original reference directly
        v_ref_clamped = np.copy(v_ref_original)
    else:
        # Clamp only in overspeed region; use original where no violation
        v_ref_clamped = np.copy(v_ref_original)
        for i in range(N):
            if v_ref_original[i] <= effective_limit[i]:
                # No violation — use original directly
                v_ref_clamped[i] = v_ref_original[i]
            else:
                # Overspeed region — clip between v_min_forward and effective_limit
                upper = effective_limit[i]
                lower = v_min_forward[i]
                v_ref_clamped[i] = np.clip(v_ref_original[i], lower, max(upper, lower))

    s_ref_correction = s_original
    if s_stop is not None:
        # 신호 인과성: s 상한만 걸면 QP 가 로그 속도를 끝까지 따라가다 지평선 끝에서 정지선에
        # "닿기만" 하는 해를 낸다. 정지선 앞에서 멈추는 속도 기준을 같이 준다.
        v_ref_clamped = np.minimum(v_ref_clamped, stop_line_reference(
            v_ref_clamped, v0, s_stop,
            decel=abs(solver_min_accel) * braking_ratio,
            max_accel=speed_mpc_solver.max_acceleration, dt=dt))
        # 이 기준은 이미 위치(s)를 따라 만든 것이라, SpeedMPC 의 시간→위치 v_ref 보정을 끈다.
        s_ref_correction = None

    # Solve longitudinal speed MPC with warm-up
    speed_mpc_status = None
    speed_mpc_diag = {}
    for _ in range(max_warmup_iters):
        v_profile_new, a_profile_new, jerk_profile_new, speed_mpc_status, speed_mpc_cost, speed_mpc_diag = (
            speed_mpc_solver.solve(v0, a0, v_ref_clamped, effective_limit,
                                       s_original=s_original, speed_limits_original=speed_limits_mpc,
                                       s_ref=s_ref_correction, s_upper=s_stop)
        )
        if speed_mpc_status == 0:
            break
    # ==== Step 2: Resample Trajectory ====
    reference_trajectory_resampled = resample_trajectory(
        reference_trajectory_original, v_profile_new, dt=dt
    )

    # Recompute speed limits for resampled trajectory positions
    s_resampled = compute_arc_length(reference_trajectory_resampled)
    speed_limits_resampled = interpolate_speed_limits(s_resampled, s_original, speed_limits_mpc)

    # ==== Step 3: Standard 6D MPC for smoothing ====
    mpc_input_current_state = np.array([
        0.0, 0.0, 0.0, v0,
        a0,
        current_state[5] if len(current_state) > 5 else 0.0
    ], dtype=np.float64)

    # Ego-frame coordinate transform (float64 for UTM precision)
    current_position_x = float(current_state[0])
    current_position_y = float(current_state[1])
    current_heading = float(current_state[2])
    cos_heading = np.cos(current_heading)
    sin_heading = np.sin(current_heading)

    # Convert original reference to ego frame (for diagnostics/plotting)
    mpc_input_ref_original = reference_trajectory_original.astype(np.float64).copy()
    dx_orig = mpc_input_ref_original[:, 0] - current_position_x
    dy_orig = mpc_input_ref_original[:, 1] - current_position_y
    mpc_input_ref_original[:, 0] = dx_orig * cos_heading + dy_orig * sin_heading
    mpc_input_ref_original[:, 1] = -dx_orig * sin_heading + dy_orig * cos_heading
    mpc_input_ref_original[:, 2] = np.arctan2(
        np.sin(mpc_input_ref_original[:, 2] - current_heading),
        np.cos(mpc_input_ref_original[:, 2] - current_heading)
    )

    # Convert resampled reference to ego frame (MPC input)
    mpc_input_reference_trajectory = reference_trajectory_resampled.astype(np.float64)
    dx = mpc_input_reference_trajectory[:, 0] - current_position_x
    dy = mpc_input_reference_trajectory[:, 1] - current_position_y
    mpc_input_reference_trajectory[:, 0] = dx * cos_heading + dy * sin_heading
    mpc_input_reference_trajectory[:, 1] = -dx * sin_heading + dy * cos_heading
    mpc_input_reference_trajectory[:, 2] = np.arctan2(
        np.sin(mpc_input_reference_trajectory[:, 2] - current_heading),
        np.cos(mpc_input_reference_trajectory[:, 2] - current_heading)
    )

    # SmoothingMPC uses full SQP (max_iter=100 per call) — single call is sufficient.
    # Unlike SpeedMPC (RTI), repeated calls won't improve convergence.
    smoothing_mpc_status = None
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
        v_ref_clamped=v_ref_clamped,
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
        s_original=s_original,
        s_resampled=s_resampled,
        speed_limits_resampled=speed_limits_resampled,
        effective_limit=effective_limit,
        speed_mpc_diagnostics=speed_mpc_diag,
        stationary_mask=stationary_mask,
        a0_original=a0_original,
        s_stop=s_stop,
    )
