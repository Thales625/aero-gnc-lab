import numpy as np
import cvxpy as cp
from scipy.linalg import solve_discrete_are

class MPC:
    def __init__(self, weight:float, av_thrust:float, av_torque:np.ndarray, Ad:np.ndarray, Bd:np.ndarray, prediction_horizon:int=10, control_horizon:int=5, dt:float=1.0):
        self.target_state = np.zeros(12, dtype=float) # [x, y, z, x', y', z', r, p, y, r', p', y']

        self.u_eq = np.array([weight, 0., 0., 0.], dtype=float) # [thrust, torque_r, torque_p, torque_y]

        # model
        self.Ad = np.asarray(Ad, dtype=float)
        self.Bd = np.asarray(Bd, dtype=float)

        self.dt = float(dt)

        # MPC
        self.Np = int(prediction_horizon)
        self.Nc = int(control_horizon)

        pos_cost = 30.
        vel_cost = 15.

        ang_cost = 25.
        ang_vel_cost = 20.

        self.Q = np.diag([ # state cost matrix
            pos_cost, pos_cost, pos_cost*2., # position
            vel_cost, vel_cost, vel_cost, # velocity

            ang_cost, ang_cost, ang_cost, # angle
            ang_vel_cost, ang_vel_cost, ang_vel_cost # angular velocity
        ])

        self.R = np.eye(4, dtype=float) * 10.0 # control input cost matrix

        self.S = np.diag([1., 20., 20., 20.]) # control input variation cost matrix

        self.P = solve_discrete_are(Ad, Bd, self.Q, self.R)

        # CVXPY
        x_n = Ad.shape[0]
        u_n = Bd.shape[1]

        self.x = cp.Variable((x_n, self.Np+1))
        self.u = cp.Variable((u_n, self.Nc)) # control input expressed relative to the equilibrium input (u = u_eq + du)

        self.u_prev = cp.Parameter(u_n, value=np.zeros(u_n, dtype=float))

        self.x0 = cp.Parameter(x_n)

        # physical limits
        thrust_min = 0.0
        thrust_max = av_thrust
        torque_max = av_torque

        # convert physical limits to deviation limits (u_opt)
        self.u_min = np.array([thrust_min - weight, -torque_max[0], -torque_max[1], -torque_max[2]], dtype=float)
        self.u_max = np.array([thrust_max - weight,  torque_max[0],  torque_max[1],  torque_max[2]], dtype=float)

        cost = 0

        constraints = []

        # initial state
        constraints += [self.x[:, 0] == self.x0]

        for k in range(self.Np):
            if k < self.Nc:
                u_k = self.u[:, k]
            else:
                u_k = self.u[:, self.Nc-1]

            cost += cp.quad_form(self.x[:, k], self.Q) # state cost
            cost += cp.quad_form(u_k, self.R) # control input cost

            # control input variation cost
            if k == 0:
                du_k = (self.u[:, 0] - self.u_prev) / self.dt
                cost += cp.quad_form(du_k, self.S)
            elif k < self.Nc:
                du_k = (self.u[:, k] - self.u[:, k-1]) / self.dt
                cost += cp.quad_form(du_k, self.S)

            # system dynamics
            constraints += [self.x[:, k+1] == self.Ad @ self.x[:, k] + self.Bd @ u_k]

            # control input constraints
            constraints += [
                u_k >= self.u_min,
                u_k <= self.u_max
            ]

        cost += cp.quad_form(self.x[:, self.Np], self.P) # terminal state cost using the infinite-horizon LQR value function

        self.problem = cp.Problem(cp.Minimize(cost), constraints)

    def compute_control_input(self, current_state:np.ndarray) -> np.ndarray:
        # state = [x, y, z, x', y', z', r, p, y, r', p', y']^T
        self.x0.value = np.asarray(current_state, dtype=float) - self.target_state

        # self.problem.solve(solver=cp.OSQP, warm_start=True)
        self.problem.solve(solver=cp.OSQP, warm_start=True, polish=False)
        # self.problem.solve(solver=cp.OSQP, warm_start=True, polish=True)

        if self.problem.status not in ["optimal", "optimal_inaccurate"]:
            print(self.problem.status)
            return self.u_prev.value + self.u_eq

        du0 = np.asarray(self.u[:, 0].value, dtype=float)
        self.u_prev.value = du0

        return du0 + self.u_eq

    @property
    def simulated_state(self) -> np.ndarray|None:
        return self.x[:, :].value

    @property
    def target_position(self) -> np.ndarray:
        return self.target_state[0:3]
    @target_position.setter
    def target_position(self, value:np.ndarray):
        self.target_state[0:3] = value

    @property
    def target_velocity(self) -> np.ndarray:
        return self.target_state[3:6]
    @target_velocity.setter
    def target_velocity(self, value:np.ndarray):
        self.target_state[3:6] = value

    @property
    def target_attitude(self) -> np.ndarray:
        return self.target_state[6:9]
    @target_attitude.setter
    def target_attitude(self, value:np.ndarray):
        self.target_state[6:9] = value

    @property
    def target_attitude_rate(self) -> np.ndarray:
        return self.target_state[9:12]
    @target_attitude_rate.setter
    def target_attitude_rate(self, value:np.ndarray):
        self.target_state[9:12] = value