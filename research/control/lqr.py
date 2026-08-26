import numpy as np
from scipy.linalg import solve_discrete_are

class LQR:
    def __init__(self, weight:float, Ad:np.ndarray, Bd:np.ndarray):
        self.target_state = np.zeros(12)

        self.u_eq = np.array([weight, 0., 0., 0.])

        # LQR
        pos_cost = 0.001
        vel_cost = 10

        ang_cost = 100
        ang_vel_cost = 10

        self.Q = np.diag([
            pos_cost, pos_cost, pos_cost*5., # position
            vel_cost, vel_cost, vel_cost, # velocity

            ang_cost, ang_cost, ang_cost, # angle
            ang_vel_cost, ang_vel_cost, ang_vel_cost # angular velocity
        ])

        self.R = np.eye(4) * 100.

        self.P = solve_discrete_are(Ad, Bd, self.Q, self.R)
        self.K = np.linalg.inv(self.R + Bd.T @ self.P @ Bd) @ (Bd.T @ self.P @ Ad)

    def compute_control_input(self, current_state:np.ndarray) -> np.ndarray:
        # state = [x, y, z, x', y', z', r, p, y, r', p', y']^T
        error = self.target_state - current_state

        u_opt = self.K @ error

        return u_opt + self.u_eq