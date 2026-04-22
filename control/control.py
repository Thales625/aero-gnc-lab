import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

from simulation.earth import Earth

class Control:
    def __init__(self, dt, drone):
        self.drone = drone

        self.u_eq = np.array([self.drone.mass * np.linalg.norm(Earth.g), 0, 0, 0])

        self.Ixx, self.Iyy, self.Izz = self.drone.moi
        self.g = 9.81
        self.dt = dt
        
        # continuos time matrices
        self.Ac = np.zeros((12, 12))
        self.Bc = np.zeros((12, 4))

        self.Ac[0, 3] = 1.0 # d(x)/dt = x'
        self.Ac[1, 4] = 1.0 # d(y)/dt = y'
        self.Ac[2, 5] = 1.0 # d(z)/dt = z'
        
        self.Ac[3, 7] =  self.g # d(x')/dt =  g * pitch
        self.Ac[4, 6] = -self.g # d(y')/dt = -g * roll
        
        self.Ac[6, 9]  = 1.0 # d(roll)/dt = r'
        self.Ac[7, 10] = 1.0 # d(pitch)/dt = p'
        self.Ac[8, 11] = 1.0 # d(yaw)/dt = y'


        self.Bc[5, 0]  = 1.0 / self.drone.mass # d(z')/dt = F / m

        self.Bc[9, 1]  = 1.0 / self.Ixx # d(r)/dt = Tr / Ixx
        self.Bc[10, 2] = 1.0 / self.Iyy # d(p)/dt = Tp / Iyy
        self.Bc[11, 3] = 1.0 / self.Izz # d(y)/dt = Ty / Izz

        self.C = np.eye(12)
        self.D = np.zeros((12, 4))

        # discretize (Euler)
        # self.Ad = np.eye(12) + (self.Ac * self.dt)
        # self.Bd = self.Bc * self.dt
    
        self.Ad, self.Bd, Cd, Dd, _ = cont2discrete(
            (self.Ac, self.Bc, self.C, self.D),
            self.dt,
            method='zoh'
        )

        # controll
        self.target_state = np.zeros(12)
        self.target_state[0] = 10.0 # x = 10
        self.target_state[1] = 10.0 # y = 10
        self.target_state[2] = 10.0 # z = 10

        pos_cost = 10
        vel_cost = 100

        ang_cost = 10
        ang_vel_cost = 100

        # LQR
        self.Q = np.diag([
            pos_cost, pos_cost, pos_cost, # position
            vel_cost, vel_cost, vel_cost, # velocity

            ang_cost, ang_cost, ang_cost, # angle
            ang_vel_cost, ang_vel_cost, ang_vel_cost # angular velocity
        ])

        self.R = np.diag([1, 1, 1, 1])

        self.P = solve_discrete_are(self.Ad, self.Bd, self.Q, self.R)
        self.K = np.linalg.inv(self.R + self.Bd.T @ self.P @ self.Bd) @ (self.Bd.T @ self.P @ self.Ad)

        # format numpy print
        np.set_printoptions(formatter={"float": "{: 0.2f}".format})

    def update(self, dt, t):
        # [x, y, z, x', y', z', r, p, y, r', p', y']^T
        error = self.target_state - self.drone.model_state

        u_opt = self.K @ error

        print(f"ERROR: {error}\nU:     {u_opt}")

        thrust, roll_torque, pitch_torque, yaw_torque = u_opt + self.u_eq

        # command
        for i, force in enumerate(self.MMA(thrust, roll_torque, pitch_torque, yaw_torque)):
            self.drone.rotors[i].control = self.force_to_throttle(force, self.drone.rotors[i])

    # motor mixing algorithm (without priority)
    def MMA(self, thrust, roll_torque, pitch_torque, yaw_torque):
        # b_kt_ratio = self.drone.b / self.drone.kt
        b_kt_ratio = 2e-8 / 1e-6
        width = 0.1

        delta_roll = roll_torque / (4 * width)
        delta_pitch = pitch_torque / (4 * width)
        delta_yaw = yaw_torque / (4 * b_kt_ratio)
        
        thrust /= 4.0
        
        f_fr = thrust - delta_pitch + delta_yaw + delta_roll
        f_fl = thrust - delta_pitch - delta_yaw - delta_roll
        f_br = thrust + delta_pitch - delta_yaw + delta_roll
        f_bl = thrust + delta_pitch + delta_yaw - delta_roll
        
        return [f_fr, f_fl, f_br, f_bl]
    
    def force_to_throttle(self, force, rotor):
        max_thrust = rotor.kt * (rotor.max_ang_vel ** 2)

        f_clip = np.clip(force, 0.0, max_thrust)

        return np.sqrt(f_clip / max_thrust)
