import numpy as np
from scipy.linalg import solve_discrete_are

class LQR:
    def __init__(self, weight:float, Ad:np.ndarray, Bd:np.ndarray):
        self.target_state = np.zeros(12)

        self.u_eq = np.array([weight, 0., 0., 0.])

        # LQR
        pos_cost = 40
        vel_cost = 10

        ang_cost = 10
        ang_vel_cost = 50

        self.Q = np.diag([
            pos_cost, pos_cost, pos_cost*5., # position
            vel_cost, vel_cost, vel_cost, # velocity

            ang_cost, ang_cost, ang_cost, # angle
            ang_vel_cost, ang_vel_cost, ang_vel_cost # angular velocity
        ])

        self.R = np.eye(4) * 10. # control input cost matrix

        self.P = solve_discrete_are(Ad, Bd, self.Q, self.R)
        self.K = np.linalg.inv(self.R + Bd.T @ self.P @ Bd) @ (Bd.T @ self.P @ Ad)

    def compute_control_input(self, current_state:np.ndarray) -> np.ndarray:
        # state = [x, y, z, x', y', z', r, p, y, r', p', y']^T
        error = self.target_state - current_state

        u_opt = self.K @ error

        return u_opt + self.u_eq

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