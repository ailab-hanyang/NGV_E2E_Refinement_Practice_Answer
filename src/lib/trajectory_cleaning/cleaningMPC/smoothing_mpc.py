"""
Smoothing MPC (cleaning Stage 2) — kinematic bicycle 로 재샘플된 경로를 따라가며 승차감 제약을 soft 로 건다.

M2M-Data `src/cleaning/mpc/smoothing_mpc.py` 를 옮겨 왔다. 바뀐 점:
  - 모델/파일 이름을 cleaning_smoothing 으로 바꿨다. 실습 3 의 RefinementMPC 도
    kinematic_model 이라는 이름을 써서, 같은 커널에서 둘을 올리면 심볼이 겹친다.
  - 코드 생성 뒤 작업 디렉터리를 되돌린다. 초기화 때 찍던 json 경로 출력은 뺐다.
"""

import numpy as np
import os
import time
import yaml

from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from casadi import SX, vertcat, cos, sin, tan


class MPCConstants:
    """MPC solver constants"""
    # Number of constraints (comfort and speed limit)
    COMFORT_CONSTRAINTS = 4      # ay, jerk_y, yawrate, yaw_accel
    SPEED_LIMIT_CONSTRAINTS = 1  # speed limit violation

    # Numerical constants
    LARGE_POSITIVE = 1e10

class SmoothingMPC:
    def __init__(self, yaml_path=None):
        """
        Initialize SmoothingMPC
        :param T: Number of prediction steps
        :param dt: Time interval between prediction steps [sec]
        :param wheelbase: Wheel base of vehicle [m]
        """
        self.initialized = False

        # Define the YAML file path relative to the current file's directory
        current_dir = os.path.dirname(os.path.abspath(__file__))
        if yaml_path == None:
            yaml_path   = os.path.join(current_dir, 'smoothing_mpc_params.yaml')

        # Defensive check: crash if YAML config is missing
        if not os.path.isfile(yaml_path):
            raise FileNotFoundError(f"YAML config file not found: {yaml_path}")

        # YAML Config File Load
        with open(yaml_path, 'r') as file_handle:
            params = yaml.safe_load(file_handle)

        # Vehicle Parameters
        self.wheel_base                  = params["wheel_base"]
        self.max_delta                   = params["max_delta"]
        self.max_ddelta                  = params["max_ddelta"]

        # Time horizon
        self.dt                          = params["dt"]
        self.T                           = params["T"]
        self.horizon                     = self.T * self.dt

        # Comfort Constraints
        self.max_abs_mag_jerk            = params["max_abs_mag_jerk"]
        self.max_abs_lat_accel           = params["max_abs_lat_accel"]
        self.max_lon_accel               = params["max_lon_accel"]
        self.min_lon_accel               = params["min_lon_accel"]
        self.max_abs_yaw_accel           = params["max_abs_yaw_accel"]
        self.max_abs_lon_jerk            = params["max_abs_lon_jerk"]
        self.max_abs_yaw_rate            = params["max_abs_yaw_rate"]

        # Normalize term
        self.N_x                         = params["N_x"]
        self.N_y                         = params["N_y"]
        self.N_yaw                       = params["N_yaw"]
        self.N_vel                       = params["N_vel"]

        self.N_jerk                      = params["N_jerk"]
        self.N_ddelta                    = params["N_ddelta"]

        # Tracking Cost Weights
        self.Q_x                         = params["Q_x"]
        self.Q_y                         = params["Q_y"]
        self.Q_yaw                       = params["Q_yaw"]
        self.Q_vel                       = params["Q_vel"]

        # Input Cost Weights
        self.R_jerk                      = params["R_jerk"]
        self.R_ddelta                    = params["R_ddelta"]

        # Tracking cost for the endpoint
        self.Qe_x                        = params["Qe_x"]
        self.Qe_y                        = params["Qe_y"]
        self.Qe_yaw                      = params["Qe_yaw"]
        self.Qe_vel                      = params["Qe_vel"]

        # Soft Constraints Weights
        self.s_lon_jerk                  = params["s_lon_jerk"]
        self.s_lon_accel                 = params["s_lon_accel"]
        self.s_comfort                   = params["s_comfort"]

        self.model = self._create_model()
        self.ocp   = self._setup_ocp(self.model)

        # Acados Solver Build or Just Use
        # true: save new changes to the Acados solver
        # false: build the Acados solver from the existing JSON file
        b_acados_generation = params["b_acados_generation"]

        original_dir = os.getcwd()
        os.chdir(current_dir)
        try:
            self.ocp.json_file = "cleaning_smoothing_ocp.json"
            if b_acados_generation:
                if os.path.exists(self.ocp.json_file):
                    os.remove(self.ocp.json_file)
                self.ocp.dump_to_json()
                self.solver = AcadosOcpSolver(self.ocp,
                                              json_file=os.path.abspath(self.ocp.json_file))
            else:
                self.solver = AcadosOcpSolver(self.ocp, json_file=os.path.abspath(self.ocp.json_file),
                                              build=False,
                                              generate=False)
        finally:
            os.chdir(original_dir)
        self.initialized = True

    # ------------------------------------------------------------------ #
    #                           Model definition                         #
    # ------------------------------------------------------------------ #
    def _create_model(self) -> AcadosModel:
        # Total States (Rear Axle)
        pos_x   = SX.sym('pos_x')
        pos_y   = SX.sym('pos_y')
        yaw     = SX.sym('yaw')
        v       = SX.sym('v')
        ax      = SX.sym('ax')
        delta   = SX.sym('delta')

        # Input States (Front Axle)
        jerk   = SX.sym('jerk')
        ddelta = SX.sym('ddelta')

        x   = vertcat(pos_x, pos_y, yaw, v, ax, delta)
        u   = vertcat(jerk, ddelta)

        yaw_dot = v * SX.tan(delta) / self.wheel_base

        f_expl = vertcat(
            v * cos(yaw),   # pos_x_dot
            v * sin(yaw),   # pos_y_dot
            yaw_dot,        # yaw_dot
            ax,             # v_dot
            jerk,           # ax_dot
            ddelta,         # delta_dot
        )

        xdot  = SX.sym('xdot', x.shape[0])

        z = vertcat([])

        x_ref      = SX.sym("x_ref")
        y_ref      = SX.sym("y_ref")
        yaw_ref    = SX.sym("yaw_ref")
        vel_ref    = SX.sym("vel_ref")
        speed_limit = SX.sym("speed_limit")

        # Remove all agent/pedestrian parameters - only keep reference trajectory and speed limit
        p = vertcat(x_ref, y_ref, yaw_ref, vel_ref, speed_limit)  # Total: 5 parameters

        # Additional States for Adapting Comfort Metric
        ay        = (v**2) * tan(delta) / self.wheel_base
        jerk_y    = jerk**2 + ((2 * v * ax * delta + (v**2) * ddelta) / self.wheel_base) ** 2
        yawrate   = v * tan(delta) / self.wheel_base
        yaw_accel = (ax * delta + v * ddelta) / self.wheel_base

        # Comfort constraints only — speed limit already handled by Stage 1
        con_h_expr = vertcat(ay, jerk_y, yawrate, yaw_accel)

        model = AcadosModel()
        model.p = p
        model.con_h_expr    = con_h_expr
        model.f_expl_expr   = f_expl
        model.xdot          = xdot
        model.x             = x
        model.u             = u
        model.z             = z
        model.name          = "cleaning_smoothing"
        return model

    # ------------------------------------------------------------------ #
    #                         OCP Setting                                #
    # ------------------------------------------------------------------ #
    def _setup_ocp(self, model):
        """
        Main OCP setup function - orchestrates all setup steps
        """
        ocp = self._initialize_ocp_base(model)

        # Setup cost expressions (includes risk calculations)
        self._setup_cost_expressions(ocp)

        # Setup cost function configuration
        self._setup_cost_function(ocp)

        # Setup constraints
        self._setup_constraints(ocp)

        # Setup solver options
        self._setup_solver_options(ocp)

        return ocp

    def _initialize_ocp_base(self, model):
        """
        Initialize basic OCP structure and parameters
        """
        ocp = AcadosOcp()
        ocp.model = model
        ocp.solver_options.N_horizon = self.T
        ocp.dims.N = self.T

        # Initialize parameter values
        np_param = ocp.model.p.rows()
        ocp.parameter_values = np.zeros(np_param)
        ocp.dims.np = np_param

        return ocp

    def _setup_cost_expressions(self, ocp):
        """
        Setup cost expressions including risk calculations and reference tracking
        """
        x = ocp.model.x  # [x, y, yaw, v, ax, delta]
        u = ocp.model.u  # [jerk, ddelta]
        p = ocp.model.p  # [x, y, yaw, v, agent_data, pedestrian_data, ...]

        # Parameter indices for new simplified format: [x_ref, y_ref, yaw_ref, vel_ref, speed_limit]
        x_ref_idx = 0
        y_ref_idx = 1
        yaw_ref_idx = 2
        vel_ref_idx = 3

        # Stage cost expression (tracking + input costs)
        cost_expr = (self.Q_x     * ((p[x_ref_idx]-x[0])**2)   / (self.N_x ** 2)    +
                     self.Q_y      * ((p[y_ref_idx]-x[1])**2)   / (self.N_y ** 2)    +
                     self.Q_yaw    * ((p[yaw_ref_idx]-x[2])**2) / (self.N_yaw ** 2)  +
                     self.Q_vel    * ((p[vel_ref_idx]-x[3])**2) / (self.N_vel ** 2)  +
                     self.R_jerk   * ((u[0]) ** 2)              / (self.N_jerk ** 2) +
                     self.R_ddelta * ((u[1]) ** 2)              / (self.N_ddelta ** 2))

        # Terminal cost expression (tracking costs)
        cost_expr_ext = (self.Qe_x   * ((p[x_ref_idx]-x[0])**2)   / (self.N_x ** 2)   +
                         self.Qe_y   * ((p[y_ref_idx]-x[1])**2)   / (self.N_y ** 2)   +
                         self.Qe_yaw * ((p[yaw_ref_idx]-x[2])**2) / (self.N_yaw ** 2) +
                         self.Qe_vel * ((p[vel_ref_idx]-x[3])**2) / (self.N_vel ** 2))

        # Store cost expressions in the OCP model
        ocp.model.cost_expr_ext_cost = cost_expr
        ocp.model.cost_expr_ext_cost_e = cost_expr_ext

    def _setup_cost_function(self, ocp):
        """
        Setup cost function configuration
        """
        ocp.cost.cost_type = "EXTERNAL"
        ocp.cost.cost_type_e = "EXTERNAL"

    def _setup_constraints(self, ocp):
        """
        Setup all constraint definitions and soft constraint weights
        """
        nx = self.model.x.rows()

        # ------------------------------------------------------------------ #
        #        Constraint Definition
        #        States:(x,y,yaw,v,ax,delta)
        #        Inputs: (jerk, ddelta)
        # ------------------------------------------------------------------ #

        # 1) State Constraints: velocity >= 0, acceleration, steering angle
        ocp.constraints.lbx = np.array([0.0, self.min_lon_accel, -np.deg2rad(self.max_delta)])
        ocp.constraints.ubx = np.array([1e10, self.max_lon_accel, np.deg2rad(self.max_delta)])
        ocp.constraints.idxbx = np.array([3, 4, 5])  # v, ax, delta
        ocp.dims.nbx = ocp.constraints.idxbx.shape[0]
        ocp.constraints.idxsbx = np.array([1])  # soft constraint on ax (index 1 in bounded states)

        # 2) Initial State Constraints
        ocp.constraints.idxbx_0 = np.arange(nx).astype(int)
        ocp.constraints.lbx_0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        ocp.constraints.ubx_0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        ocp.dims.nbx_0 = ocp.constraints.idxbx_0.shape[0]

        # 3) Terminal State Constraints: velocity >= 0, acceleration, steering angle
        ocp.constraints.lbx_e = np.array([0.0, self.min_lon_accel, -np.deg2rad(self.max_delta)])
        ocp.constraints.ubx_e = np.array([1e10, self.max_lon_accel, np.deg2rad(self.max_delta)])
        ocp.constraints.idxbx_e = np.array([3, 4, 5])  # v, ax, delta
        ocp.dims.nbx_e = ocp.constraints.idxbx_e.shape[0]
        ocp.constraints.idxsbx_e = np.array([1])  # soft constraint on ax

        # 4) Input Constraints
        ocp.constraints.lbu = np.array([-self.max_abs_lon_jerk, -np.deg2rad(self.max_ddelta)])
        ocp.constraints.ubu = np.array([self.max_abs_lon_jerk, np.deg2rad(self.max_ddelta)])
        ocp.constraints.idxbu = np.array([0, 1])
        ocp.dims.nbu = ocp.constraints.idxbu.shape[0]
        ocp.constraints.idxsbu = np.array([0])

        # 5) Nonlinear Constraints (Comfort + Collision)
        self._setup_nonlinear_constraints(ocp)

        # 6) Soft Constraint Weights
        self._setup_soft_constraint_weights(ocp)

    def _setup_nonlinear_constraints(self, ocp):
        """
        Setup nonlinear constraints (comfort and speed limit only - no collision)
        """
        # Comfort constraints only — no speed limit (handled by Stage 1)
        comfort_lh = np.array([-self.max_abs_lat_accel, 0.0, -self.max_abs_yaw_rate, -self.max_abs_yaw_accel])
        # NOTE: jerk_y in model is jerk_magnitude² (squared), so bound must also be squared
        comfort_uh = np.array([self.max_abs_lat_accel, self.max_abs_mag_jerk**2, self.max_abs_yaw_rate, self.max_abs_yaw_accel])

        ocp.constraints.lh = comfort_lh
        ocp.constraints.uh = comfort_uh
        ocp.dims.nh = ocp.constraints.lh.shape[0]
        ocp.constraints.idxsh = np.arange(ocp.constraints.lh.shape[0], dtype=int)

    def _setup_soft_constraint_weights(self, ocp):
        """
        Setup soft constraint weights (comfort and speed limit only - no collision)
        """
        # Soft constraint weights: input(1) + state(1) + nonlinear constraints
        comfort_weights = [self.s_comfort] * MPCConstants.COMFORT_CONSTRAINTS

        # Comfort weights only — no speed limit
        soft_weights = ([self.s_lon_jerk] + [self.s_lon_accel] + comfort_weights)

        # Stage constraints soft weights
        ocp.cost.Zl = np.array(soft_weights, dtype=float)
        ocp.cost.Zu = np.array(soft_weights, dtype=float)
        ocp.cost.zl = np.array(soft_weights, dtype=float)
        ocp.cost.zu = np.array(soft_weights, dtype=float)

        # Terminal state constraint soft weights
        ocp.cost.Zl_e = np.array([self.s_lon_accel], dtype=float)
        ocp.cost.Zu_e = np.array([self.s_lon_accel], dtype=float)
        ocp.cost.zl_e = np.array([self.s_lon_accel], dtype=float)
        ocp.cost.zu_e = np.array([self.s_lon_accel], dtype=float)

        # Initial input constraint soft weights
        ocp.cost.Zl_0 = self.s_lon_jerk * np.ones(1)
        ocp.cost.Zu_0 = self.s_lon_jerk * np.ones(1)
        ocp.cost.zl_0 = self.s_lon_jerk * np.ones(1)
        ocp.cost.zu_0 = self.s_lon_jerk * np.ones(1)

    def _setup_solver_options(self, ocp):
        """
        Setup solver options and parameters
        """
        ocp.solver_options.tf = self.horizon
        ocp.solver_options.tol = 1e-3
        ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
        ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
        ocp.solver_options.hpipm_mode = "SPEED"
        ocp.solver_options.integrator_type = 'ERK'
        ocp.solver_options.nlp_solver_type = 'SQP'
        ocp.solver_options.regularize_method = 'CONVEXIFY'
        ocp.solver_options.qp_solver_iter_max = 100         # 12
        ocp.solver_options.nlp_solver_max_iter = 100        # 10
        ocp.solver_options.sim_method_num_stages = 4
        ocp.solver_options.sim_method_num_steps = 3
        ocp.solver_options.levenberg_marquardt = 1e-3
        ocp.solver_options.line_search_use_sufficient_descent = 1
        ocp.solver_options.nlp_solver_step_length = 0.7
        ocp.solver_options.globalization = 'MERIT_BACKTRACKING'

    # ------------------------------------------------------------------ #
    #                           MPC Solve                                #
    # ------------------------------------------------------------------ #
    def solve(self,
              x0: np.ndarray, # (6,) [x, y, yaw, v, ax, delta]
              x_ref: np.ndarray, # (80, 4) [x, y, yaw, v]
              speed_limits: np.ndarray, # (80,) speed limits
              measured_ax: np.ndarray = None,  # (80,) measured longitudinal accel (warm-start seed)
              measured_ay: np.ndarray = None,  # (80,) measured lateral accel (warm-start seed)
              ):
        """
        Solve MPC and return first control + predicted trajectory (without obstacle consideration).

        Parameters
        ----------
        x0 : (6,) ndarray [x, y, yaw, v, ax, delta]
            Current state.
        x_ref : (80, 4) ndarray [x, y, yaw, v]
            Reference trajectory.
        speed_limits : (80,) ndarray
            Speed limits for each timestep.

        Returns
        -------
        u_pred : (N, 2) ndarray [jerk, ddelta]
        x_pred : (N, 6) ndarray [x, y, yaw, v, ax, delta]
        status : int
        total_cost : float
        """

        if not self.initialized:
            raise RuntimeError("SmoothingMPC is not initialized")

        # Prevent division by zero when velocity is near zero
        velocity = np.maximum(np.abs(x_ref[:, 3]), 1e-3)  # per-point minimum velocity

        ## Calculate acceleration (warm-start seed)
        # Use measured longitudinal accel when provided, else derive from ref velocity.
        if measured_ax is not None and len(measured_ax) == len(x_ref):
            acceleration = np.asarray(measured_ax, dtype=np.float64)
        else:
            acceleration = (x_ref[1:, 3] - x_ref[:-1, 3]) / self.dt
            acceleration = np.append(acceleration[0], acceleration)

        ## Calculate jerk
        jerk = (acceleration[1:] - acceleration[:-1]) / self.dt

        ## Calculate steering angle (warm-start seed)
        # Use measured lateral accel (delta = atan(ay*L/v^2)) when provided,
        # else derive steering from the reference yaw rate.
        if measured_ay is not None and len(measured_ay) == len(x_ref):
            steering_angle = np.arctan(np.asarray(measured_ay, dtype=np.float64) * self.wheel_base / (velocity ** 2))
        else:
            yaw_rate = (x_ref[1:, 2] - x_ref[:-1, 2]) / self.dt
            yaw_rate = np.append(yaw_rate[0], yaw_rate)
            steering_angle = yaw_rate * self.wheel_base / velocity
        steering_angle = np.clip(steering_angle, -np.deg2rad(self.max_delta), np.deg2rad(self.max_delta))

        ## Calculate delta steering angle
        delta_steering_angle = np.clip(steering_angle[1:] - steering_angle[:-1], -np.deg2rad(self.max_ddelta), np.deg2rad(self.max_ddelta))

        ## Calculate total state parameters
        total_state_parameters = np.column_stack([x_ref, acceleration, steering_angle])
        total_control_input_parameters = np.column_stack([jerk, delta_steering_angle])
        
        # Reference stages
        N_stage = x_ref.shape[0]
        if N_stage < 1:
            raise ValueError("x_ref must have at least two states.")

        # Set Initial State — pin the kinematic states (x, y, yaw, v) to x0, but
        # leave the two control-derived states free within their physical bounds:
        #   index 4 (longitudinal accel) -> [min_lon_accel, max_lon_accel]
        #   index 5 (steering angle)     -> [-max_delta, max_delta]
        # Hard-pinning a0/delta0 to possibly-inconsistent measured/estimated values
        # forces a large first-step longitudinal/lateral jerk to reconcile them with
        # the reference; freeing them lets the solver pick consistent initial
        # accel/steering and removes the first-step jerk spikes.
        lbx_0 = np.asarray(x0, dtype=np.float64).copy()
        ubx_0 = np.asarray(x0, dtype=np.float64).copy()
        lbx_0[4] = self.min_lon_accel
        ubx_0[4] = self.max_lon_accel
        lbx_0[5] = -np.deg2rad(self.max_delta)
        ubx_0[5] = np.deg2rad(self.max_delta)
        self.solver.constraints_set(0, "lbx", lbx_0)
        self.solver.constraints_set(0, "ubx", ubx_0)

        # Warm-start: Initialize solver states with reference trajectory
        # This ensures smooth transition from current state
        for i in range(0, self.T+1):
            if i == 0:
                # Initial state - use current state
                self.solver.set(i, "x", x0)
                self.solver.set(i, "p", np.hstack([x0[:4], speed_limits[0]]))
            else:
                # Initialize with reference trajectory + computed dynamics
                # This provides a good initial guess for the solver
                idx = min(i-1, N_stage-1)
                x_init = total_state_parameters[idx]  # [x, y, yaw, v, ax, delta]

                self.solver.set(i, "x", x_init)
                # Fix velocity to reference (Stage 2 speed) with tight band
                v_ref_k = x_ref[idx, 3]
                v_band = 0.05  # [m/s] allow minimal flexibility for kinematic feasibility
                self.solver.constraints_set(i, "lbx", np.array([max(v_ref_k - v_band, 0.0), self.min_lon_accel, -np.deg2rad(self.max_delta)]))
                self.solver.constraints_set(i, "ubx", np.array([v_ref_k + v_band, self.max_lon_accel,  np.deg2rad(self.max_delta)]))

                self.solver.set(i, "p", np.hstack([x_ref[idx], speed_limits[idx]]))

        # Warm-start control inputs with computed reference controls
        for i in range(0, self.T):
            idx = min(i, len(total_control_input_parameters)-1)
            u_init = total_control_input_parameters[idx]  # [jerk, ddelta]
            self.solver.set(i, "u", u_init)

        # SQP solve
        start_time = time.time()
        status = self.solver.solve()
        total_cost = self.solver.get_cost()
        # print("[Acados Pure Solving Time] ", time.time() - start_time, " [sec]")
        # print("[Acados Result] status: ", status)
        # print("[Acados Result] cost: ", total_cost)

        # Get Result
        u_pred = np.vstack([self.solver.get(k, "u") for k in range(N_stage)]) # [T, 2], [jerk, ddelta]
        x_pred = np.vstack([self.solver.get(k, "x") for k in range(1, N_stage + 1)]) # [T, 6], [x, y, yaw, v, ax, delta]

        return u_pred, x_pred, status, total_cost

