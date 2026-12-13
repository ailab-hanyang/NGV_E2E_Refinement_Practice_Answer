"""
Longitudinal Speed MPC (cleaning Stage 1)
Simple 1D MPC to generate speed profile that tracks a feasible reference.
No speed limit constraint — the reference itself already respects speed limits.

M2M-Data `src/cleaning/mpc/speed_mpc.py` 를 옮겨 왔다. 바뀐 점:
  - 신호 인과성: 상태 s(경로 진행 거리)에 상한을 건다(`solve(s_upper=...)`).
    빨간불 정지선 앞에서 라벨이 멈추게 하는 제약이다. 기본값은 사실상 무한대.
  - 모델/파일 이름을 cleaning_speed 로 바꿨다. 같은 커널에서 다른 acados 솔버와 섞이지 않게.
  - 코드 생성 뒤 작업 디렉터리를 되돌린다(노트북의 상대 경로가 깨지지 않게).
"""

import os
import sys
import numpy as np
import yaml
from casadi import SX, vertcat
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel

#: acados 의 무한대. 이 값 이상인 bound 는 acados 가 "제약 없음" 으로 본다.
#: np.inf 를 그대로 넘기면 HPIPM 이 NaN 을 내고, 아래 residual 검사가 그것을 성공(0)으로
#: 바꿔 Stage 1 이 warm start 를 그대로 돌려준다. 그래서 무한대는 항상 이 값으로 넘긴다.
ACADOS_INFTY = 1e10


class SpeedMPC:
    """
    1D MPC for longitudinal speed planning
    State: [s, v, a] - position along path, velocity, acceleration
    Input: [jerk] - longitudinal jerk
    Cost: Q_v*(v-v_ref)^2 + R_jerk*jerk^2 (pure tracking + smoothness)
    """

    def __init__(self, yaml_path=None):
        # Define the YAML file path relative to the current file's directory
        current_dir = os.path.dirname(os.path.abspath(__file__))
        if yaml_path is None:
            yaml_path = os.path.join(current_dir, 'longitudinal_mpc_params.yaml')

        if not os.path.isfile(yaml_path):
            raise FileNotFoundError(f"YAML config file not found: {yaml_path}")

        with open(yaml_path, 'r') as file_handle:
            params = yaml.safe_load(file_handle)

        # Time horizon
        self.T = params["T"]
        self.dt = params["dt"]
        self.horizon = self.T * self.dt

        # Constraints
        self.max_acceleration = params["max_acceleration"]
        self.min_acceleration = params["min_acceleration"]
        self.max_jerk = params["max_jerk"]
        self.speed_limit_margin = params.get("speed_limit_margin", 0.1)
        self.clamping_braking_ratio = params.get("clamping_braking_ratio", 1.0)

        # One-step recovery margin: min v_upper to keep v >= 0 under max deceleration
        self.v_recover = abs(self.min_acceleration) * self.dt + 0.5 * self.max_jerk * self.dt**2

        # Cost weights
        self.Q_v = params["Q_v"]
        self.R_jerk = params["R_jerk"]

        # Solver options
        self.nlp_solver_max_iter = params["nlp_solver_max_iter"]
        self.qp_solver_iter_max = params["qp_solver_iter_max"]
        self.tol = params["tol"]

        # Build model and solver
        self.model = self._create_model()
        self.ocp = self._setup_ocp()

        # Acados Solver Build or Just Use
        b_acados_generation = params["b_acados_generation"]

        original_dir = os.getcwd()
        os.chdir(current_dir)
        try:
            self.ocp.json_file = "cleaning_speed_ocp.json"
            json_path = os.path.abspath(self.ocp.json_file)

            if b_acados_generation:
                if os.path.exists(self.ocp.json_file):
                    os.remove(self.ocp.json_file)
                self.ocp.dump_to_json()
                self.solver = AcadosOcpSolver(self.ocp, json_file=json_path)
            else:
                self.solver = AcadosOcpSolver(self.ocp, json_file=json_path,
                                              build=False, generate=False)
        finally:
            os.chdir(original_dir)

    def _create_model(self):
        """Create CasADi model for longitudinal dynamics"""
        model = AcadosModel()
        model.name = 'cleaning_speed'

        # States
        s = SX.sym('s')  # Position along path
        v = SX.sym('v')  # Velocity
        a = SX.sym('a')  # Acceleration
        x = vertcat(s, v, a)

        # Input
        jerk = SX.sym('jerk')
        u = jerk

        # Dynamics
        s_dot = v
        v_dot = a
        a_dot = jerk
        f_expl = vertcat(s_dot, v_dot, a_dot)

        model.x = x
        model.u = u
        model.xdot = SX.sym('xdot', 3)
        model.f_expl_expr = f_expl

        return model

    def _setup_ocp(self):
        """Setup Optimal Control Problem — pure tracking + smoothness"""
        ocp = AcadosOcp()
        ocp.model = self.model

        # Dimensions
        ocp.dims.N = self.T
        ocp.solver_options.N_horizon = self.T
        ocp.solver_options.tf = self.horizon

        # Cost function: track v_ref and minimize jerk (LINEAR_LS formulation)
        # y = Vx @ x + Vu @ u = [v, jerk, s, a], y_ref = [v_ref, 0, 0, 0]
        # cost = Q_v*(v-v_ref)^2 + R_jerk*jerk^2 + eps*s^2 + eps*a^2
        # Small regularization on s and a ensures positive-definite QP Hessian,
        # preventing HPIPM MINSTEP at degenerate optimal points.
        eps_reg = 1e-6
        ny = 4
        ocp.cost.cost_type = 'LINEAR_LS'
        ocp.cost.Vx = np.array([[0.0, 1.0, 0.0],   # v from state
                                [0.0, 0.0, 0.0],   # (jerk comes from Vu)
                                [1.0, 0.0, 0.0],   # s from state (regularization)
                                [0.0, 0.0, 1.0]])  # a from state (regularization)
        ocp.cost.Vu = np.array([[0.0],               # (v comes from Vx)
                                [1.0],               # jerk from control
                                [0.0],               # (s comes from Vx)
                                [0.0]])              # (a comes from Vx)
        ocp.cost.W = np.diag([self.Q_v, self.R_jerk, eps_reg, eps_reg])
        ocp.cost.yref = np.zeros(ny)

        # Terminal cost: track v_ref with s/a regularization (no jerk at terminal)
        ny_e = 3
        ocp.cost.cost_type_e = 'LINEAR_LS'
        ocp.cost.Vx_e = np.array([[0.0, 1.0, 0.0],   # v from state
                                  [1.0, 0.0, 0.0],   # s (regularization)
                                  [0.0, 0.0, 1.0]])  # a (regularization)
        ocp.cost.W_e = np.diag([self.Q_v, eps_reg, eps_reg])
        ocp.cost.yref_e = np.zeros(ny_e)

        # State constraints: s (stop line), velocity (>=0) and acceleration bounds — stages 1..N-1
        # s 의 상한은 solve() 에서 단계마다 넣는다. 빨간불이 없으면 ACADOS_INFTY(제약 없음).
        ocp.constraints.idxbx = np.array([0, 1, 2])  # s, v, a
        ocp.constraints.lbx = np.array([-ACADOS_INFTY, 0.0, self.min_acceleration])
        ocp.constraints.ubx = np.array([ACADOS_INFTY, 1e10, self.max_acceleration])
        ocp.dims.nbx = 3

        # Terminal state constraints — stage N
        ocp.constraints.idxbx_e = np.array([0, 1, 2])  # s, v, a
        ocp.constraints.lbx_e = np.array([-ACADOS_INFTY, 0.0, self.min_acceleration])
        ocp.constraints.ubx_e = np.array([ACADOS_INFTY, 1e10, self.max_acceleration])
        ocp.dims.nbx_e = 3

        # Input constraints: jerk bounds
        ocp.constraints.lbu = np.array([-self.max_jerk])
        ocp.constraints.ubu = np.array([self.max_jerk])
        ocp.constraints.idxbu = np.array([0])
        ocp.dims.nbu = 1

        # No nonlinear constraints — v_ref already respects speed limits

        # Initial state constraint
        ocp.constraints.x0 = np.zeros(3)

        # Solver options
        ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
        ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
        ocp.solver_options.integrator_type = 'ERK'
        ocp.solver_options.nlp_solver_type = 'SQP_RTI'
        ocp.solver_options.qp_solver_iter_max = self.qp_solver_iter_max
        ocp.solver_options.nlp_solver_max_iter = self.nlp_solver_max_iter
        ocp.solver_options.tol = self.tol

        # No runtime parameters needed (v_ref passed via yref)

        return ocp

    @staticmethod
    def _interpolate_speed_limits(s_query, s_original, speed_limits_original):
        """Step interpolation: look up speed limit at nearest previous arc length."""
        indices = np.searchsorted(s_original, s_query, side='right') - 1
        indices = np.clip(indices, 0, len(speed_limits_original) - 1)
        return speed_limits_original[indices]

    # ------------------------------------------------------------------ #
    #   전처리 — solver 에 넣을 bound · 초기 추정값 · 추종 목표
    # ------------------------------------------------------------------ #
    def clamp_initial_acceleration(self, v0, a0):
        """최대 jerk 로 감속을 풀어도 속도가 0 아래로 내려가지 않게 a0 를 자른다.

        v_min = v0 - 0.5*a0^2/max_jerk >= 0  →  |a0| <= sqrt(2*v0*max_jerk)
        """
        a0_min_multi = -np.sqrt(max(2 * v0 * self.max_jerk, 0))
        return max(a0, a0_min_multi)

    def stage_bounds(self, v0, a0, cap_profile):
        """단계 1..T 의 속도 상한 [T].

        상한은 cap_profile(제한속도)이지만, 최대 제동으로 굴려도 내려갈 수 없는 속도 v_f 보다
        낮게 잡으면 문제가 infeasible 해지므로 v_f + 0.01 아래로는 내리지 않는다(v_recover 도 같은 이유).

        :return: v_upper [T], v_f_braking [T], a_f_braking [T] — 최대 제동으로 굴린 속도·가속도
        """
        v_upper = np.zeros(self.T)
        v_f_braking = np.zeros(self.T)
        a_f_braking = np.zeros(self.T)
        v_f, a_f = v0, a0
        for i in range(1, self.T + 1):
            jerk_brake = max(-self.max_jerk, (self.min_acceleration - a_f) / self.dt)
            a_next = a_f + jerk_brake * self.dt
            v_f = max(v_f + a_f * self.dt + 0.5 * jerk_brake * self.dt**2, 0.0)
            a_f = a_next
            cap_val = float(cap_profile[min(i - 1, len(cap_profile) - 1)])
            v_upper[i - 1] = min(max(cap_val, v_f + 1e-2, self.v_recover), ACADOS_INFTY)  # 제한속도 없음(inf) 처리
            v_f_braking[i - 1] = v_f
            a_f_braking[i - 1] = a_f
        return v_upper, v_f_braking, a_f_braking

    def set_bounds(self, v0, a0, v_upper, s_cap=ACADOS_INFTY):
        """단계 0 은 현재 상태로 고정하고, 단계 1..T 에 s · v · a 의 bound 를 넣는다."""
        x0 = np.array([0.0, v0, a0])
        self.solver.set(0, 'lbx', x0)
        self.solver.set(0, 'ubx', x0)
        for i in range(1, self.T + 1):
            self.solver.set(i, 'lbx', np.array([-ACADOS_INFTY, 0.0, self.min_acceleration]))
            self.solver.set(i, 'ubx', np.array([s_cap, v_upper[i - 1], self.max_acceleration]))

    def warm_start(self, v0, a0, v_ref, v_upper_target, v_upper_clip):
        """동역학을 만족하는 초기 추정값. jerk 를 한계 안에서 골라 v_ref 쪽으로 다가간다.

        :param v_upper_target: 다가갈 목표를 이 상한 아래로 낮춘다(None 이면 낮추지 않는다).
        :param v_upper_clip: 추정 속도가 이 상한을 넘으면 상한 바로 아래로 자른다.
        :return: X [T+1, 3] (s, v, a), U [T] (jerk)
        """
        X = np.zeros((self.T + 1, 3))
        U = np.zeros(self.T)
        X[0] = [0.0, v0, a0]
        s_guess = 0.0
        v_g, a_g = v0, a0
        for i in range(1, self.T + 1):
            v_target = v_ref[min(i - 1, len(v_ref) - 1)]
            v_ub = v_upper_target[i - 1] if v_upper_target is not None else float('inf')
            effective_target = min(v_target, v_ub - 1e-3) if v_ub < float('inf') else v_target
            # 다음 스텝에 effective_target 에 닿는 jerk 를 한계 안으로 자른다
            jerk_g = np.clip(
                (effective_target - v_g - a_g * self.dt) / (0.5 * self.dt**2),
                -self.max_jerk, self.max_jerk)
            v_g_unclamped = v_g + a_g * self.dt + 0.5 * jerk_g * self.dt**2
            v_g = max(v_g_unclamped, 0.0)
            a_g = np.clip(a_g + jerk_g * self.dt, self.min_acceleration, self.max_acceleration)
            # 속도가 0 에 닿으면 멈춘 상태로 둔다(v=0 인데 a<0 이면 동역학과 맞지 않는다)
            if v_g_unclamped <= 0.0:
                v_g = 0.0
                a_g = 0.0
                jerk_g = 0.0
            U[i - 1] = jerk_g
            s_guess += v_g * self.dt
            X[i] = [s_guess, v_g, a_g]

        # 상한을 넘는 추정 속도는 상한 바로 아래로 자른다(상한은 hard 제약이다)
        for i in range(1, self.T + 1):
            if X[i, 1] > v_upper_clip[i - 1] - 1e-3:
                X[i, 1] = v_upper_clip[i - 1] - 1e-3
        return X, U

    def set_warm_start(self, X, U):
        for i in range(self.T + 1):
            self.solver.set(i, 'x', X[i])
        for i in range(self.T):
            self.solver.set(i, 'u', np.array([U[i]]))

    def set_reference(self, v_ref):
        """cost 의 추종 목표. y = [v, jerk, s, a] 이고 y_ref = [v_ref, 0, 0, 0] 이다."""
        for i in range(self.T):
            self.solver.set(i, 'yref', np.array([v_ref[i], 0.0, 0.0, 0.0]))
        self.solver.set(self.T, 'yref', np.array([v_ref[-1], 0.0, 0.0]))

    # ------------------------------------------------------------------ #
    #   최적화
    # ------------------------------------------------------------------ #
    def solve_qp(self):
        """QP 한 번(SQP_RTI 1 회)을 푼다. :return: status, cost"""
        status = self.solver.solve()
        total_cost = self.solver.get_cost()

        # Residual-based convergence verification for QP failure (status=4).
        # acados SQP solves one more QP after convergence; at a degenerate optimal
        # point (active bounds, semi-definite Hessian) HPIPM returns MINSTEP even
        # though the NLP has already converged. Verify via KKT residuals.
        if status not in (0, 2):
            residuals = self.solver.get_residuals()
            if max(residuals) < self.tol:
                status = 0
        return status, total_cost

    # ------------------------------------------------------------------ #
    #   후처리
    # ------------------------------------------------------------------ #
    def extract(self):
        """해를 꺼낸다. 단계 1..T 의 상태와 단계 0..T-1 의 입력. :return: s, v, a, jerk 각 [T]"""
        s_positions = np.zeros(self.T)
        v_profile = np.zeros(self.T)
        a_profile = np.zeros(self.T)
        jerk_profile = np.zeros(self.T)
        for i in range(self.T):
            x_i = self.solver.get(i + 1, 'x')
            s_positions[i] = x_i[0]
            v_profile[i] = x_i[1]
            a_profile[i] = x_i[2]
            jerk_profile[i] = self.solver.get(i, 'u')[0]
        return s_positions, v_profile, a_profile, jerk_profile

    def position_correction(self, s_positions, v_ref_profile, s_ref,
                            s_original=None, speed_limits_original=None):
        """v_ref 를 원래 궤적의 위치(s_ref)에서 MPC 가 실제로 간 위치(s_positions)로 옮긴다.

        v_ref 는 원래 라벨의 시간표대로 만들어졌다. MPC 가 감속해 원래보다 뒤처지면, 같은 시각의
        v_ref 는 아직 도착하지 않은 위치의 값이다. 뒤처진 단계만 옮기고(앞선 단계는 그대로 두어
        과속을 막는다), 실제 위치의 제한속도가 더 낮으면 그 값으로 자른다.
        """
        # Linear interpolation: v_ref at MPC's actual arc length positions
        v_ref_at_mpc_pos = np.interp(s_positions, s_ref, v_ref_profile)

        # Only remap when MPC is behind expected position (deceleration delay).
        # When MPC is ahead (acceleration), keep original to prevent overshoot.
        for i in range(self.T):
            s_expected = s_ref[min(i, len(s_ref) - 1)]
            if s_positions[i] >= s_expected:
                v_ref_at_mpc_pos[i] = v_ref_profile[i]

        # Clip by speed limit where MPC position has a tighter limit
        if speed_limits_original is not None and s_original is not None:
            pos_sl = self._interpolate_speed_limits(
                s_positions, s_original, speed_limits_original)
            orig_sl = self._interpolate_speed_limits(
                s_ref[:len(v_ref_profile)], s_original, speed_limits_original)
            for i in range(self.T):
                if pos_sl[i] < orig_sl[i] - 1e-4:
                    pos_limit = pos_sl[i] - self.speed_limit_margin
                    v_ref_at_mpc_pos[i] = min(v_ref_at_mpc_pos[i], pos_limit)
        return v_ref_at_mpc_pos

    def solve(self, v0, a0, v_ref_profile, v_upper_profile=None,
              s_original=None, speed_limits_original=None,
              s_ref=None, max_correction_iters=3, s_upper=None):
        """
        Solve for optimal speed profile with position-based v_ref correction.

        전처리(stage_bounds → set_bounds → warm_start → set_reference) → 최적화(solve_qp)
        → 후처리(extract → position_correction) 를 v_ref 가 더 바뀌지 않을 때까지 최대
        max_correction_iters 번 되풀이한다.

        Args:
            v0: Initial velocity
            a0: Initial acceleration
            v_ref_profile: Velocity tracking reference [T] (input-trajectory-derived)
            v_upper_profile: Per-step hard upper bound on velocity [T], e.g. the
                route speed limit (feasibility-swept). When None, falls back to
                v_ref_profile as the upper bound (legacy behavior).
            s_original: Arc length array for speed limit lookup
            speed_limits_original: Speed limits at s_original positions
            s_ref: Arc length at each v_ref_profile point (for position remapping)
            max_correction_iters: Max iterations for position-based correction
            s_upper: 진행 거리 s 의 상한 [m] (현재 후륜축 위치에서 잰다). 빨간불 정지선
                앞에서 멈춰야 할 때 넘긴다. None 이면 제약 없음.

        Returns:
            v_profile, a_profile, jerk_profile, status, total_cost, diagnostics
        """
        v_ref_effective = np.copy(v_ref_profile)
        a0 = self.clamp_initial_acceleration(v0, a0)
        s_cap = ACADOS_INFTY if s_upper is None else float(s_upper)

        for correction_iter in range(max(1, max_correction_iters)):
            # 전처리
            v_upper, v_f_braking, a_f_braking = self.stage_bounds(
                v0, a0, v_upper_profile if v_upper_profile is not None else v_ref_effective)
            if correction_iter == 0:
                v_upper_array, v_f_braking_array, a_f_braking_array = v_upper, v_f_braking, a_f_braking
            self.set_bounds(v0, a0, v_upper, s_cap)
            X, U = self.warm_start(v0, a0, v_ref_effective,
                                   v_upper_array if correction_iter == 0 else None, v_upper_array)
            self.set_warm_start(X, U)
            self.set_reference(v_ref_effective)

            # 최적화
            status, total_cost = self.solve_qp()

            # Collect acados diagnostics on failure
            if status not in (0, 2):
                import io as _io
                _old_stdout = sys.stdout
                sys.stdout = _buf = _io.StringIO()
                self.solver.print_statistics()
                sys.stdout = _old_stdout
                acados_stats_str = _buf.getvalue()
                acados_bounds_info = []
                for _i in range(1, self.T + 1):
                    _x = self.solver.get(_i, 'x')
                    acados_bounds_info.append(
                        f"stage {_i}: v={_x[1]:.6f}, v_upper={v_upper_array[_i-1]:.6f}, "
                        f"margin={v_upper_array[_i-1]-_x[1]:.6f}, a={_x[2]:.6f}")
            else:
                acados_stats_str = None
                acados_bounds_info = None

            # 후처리
            s_positions, v_profile, a_profile, jerk_profile = self.extract()
            if s_ref is None or correction_iter >= max_correction_iters - 1:
                break
            v_ref_at_mpc_pos = self.position_correction(
                s_positions, v_ref_profile, s_ref, s_original, speed_limits_original)
            # Check convergence
            if np.max(np.abs(v_ref_effective - v_ref_at_mpc_pos)) < 1e-3:
                break
            v_ref_effective = v_ref_at_mpc_pos

        speed_mpc_diag = {
            'v_upper_bounds': v_upper_array,
            'v_f_braking': v_f_braking_array,
            'a_f_braking': a_f_braking_array,
            'warm_start_v': X[:, 1].copy(),
            'warm_start_a': X[:, 2].copy(),
            'v_ref_effective': v_ref_effective,
            'acados_stats': acados_stats_str,
            'acados_bounds_info': acados_bounds_info,
        }
        return v_profile, a_profile, jerk_profile, status, total_cost, speed_mpc_diag
