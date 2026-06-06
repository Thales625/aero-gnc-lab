import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

"""
A MATRIX
            x y z   x' y' z'     r  p  y   r' p' y'
d(x)/dt :   0 0 0   1  0  0      0  0  0   0  0  0
d(y)/dt :   0 0 0   0  1  0      0  0  0   0  0  0
d(z)/dt :   0 0 0   0  0  1      0  0  0   0  0  0
d(vx)/dt:   0 0 0   0  0  0      0  g  0   0  0  0
d(vy)/dt:   0 0 0   0  0  0      g  0  0   0  0  0
d(vz)/dt:   0 0 0   0  0  0      0  0  0   0  0  0

d(r)/dt :   0 0 0   0  0  0      0  0  0   1  0  0
d(p)/dt :   0 0 0   0  0  0      0  0  0   0  1  0
d(y)/dt :   0 0 0   0  0  0      0  0  0   0  0  1
d(r')/dt:   0 0 0   0  0  0      0  0  0   0  0  0
d(p')/dt:   0 0 0   0  0  0      0  0  0   0  0  0
d(y')/dt:   0 0 0   0  0  0      0  0  0   0  0  0


u = [Fthurst, Troll, Tpitch, Tyaw]

B MATRIX
            Fth    Tr   Tp   Ty
d(x)/dt :   0      0    0    0
d(y)/dt :   0      0    0    0
d(z)/dt :   0      0    0    0
d(vx)/dt:   0      0    0    0
d(vy)/dt:   0      0    0    0
d(vz)/dt:   1/mass 0    0    0

d(r)/dt :   0      0    0    0
d(p)/dt :   0      0    0    0
d(y)/dt :   0      0    0    0
d(r')/dt:   0      1/Ix 0    0
d(p')/dt:   0      0    1/Iy 0
d(y')/dt:   0      0    0    1/Iz
"""

class LinearizedDrone:
    def __init__(self, mass, moi, dt):
        self.mass = mass
        self.Ixx, self.Iyy, self.Izz = moi
        self.g = 9.81
        self.dt = dt

        # [x, y, z, x', y', z', r, p, y, r', p', y']^T
        self.state = np.zeros(12)

        # [thrust, Troll, Tpitch, Tyaw]^T
        self.u_eq = np.array([self.mass * self.g, 0., 0., 0.])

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


        self.Bc[5, 0]  = 1.0 / self.mass # d(z')/dt = F / m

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


    def step(self, u_k):
        self.state = self.Ad @ self.state + self.Bd @ u_k

        y_k = self.C @ self.state + self.D @ u_k

        return self.state, y_k

    @property
    def position(self): return self.state[0:3]

    @property
    def velocity(self): return self.state[3:6]

    @property
    def euler_angles(self): return self.state[6:9]

    @property
    def angular_velocity(self): return self.state[9:12]


if __name__ == "__main__":
    import matplotlib.pyplot as plt

    mass = 1.0
    moi = [0.01, 0.01, 0.02] # Ixx, Iyy, Izz
    dt = 0.1

    drone = LinearizedDrone(mass, moi, dt)

    t_max = 10.0
    n_steps = int(t_max / dt)
    time = np.linspace(0, t_max, n_steps)

    history = np.zeros((n_steps, 12))

    # LQR controller
    target_state = np.zeros(12)
    target_state[0] = 10.0 # x = 10
    target_state[1] = 1.0  # y = 1
    target_state[2] = 10.0 # z = 10

    pos_cost = 40
    vel_cost = 10

    ang_cost = 100
    ang_vel_cost = 1000

    Q = np.diag([
        pos_cost, pos_cost, pos_cost, # position
        vel_cost, vel_cost, vel_cost, # velocity

        ang_cost, ang_cost, ang_cost, # angle
        ang_vel_cost, ang_vel_cost, ang_vel_cost # angular velocity
    ])

    R = np.diag([100, 100, 100, 100])

    P = solve_discrete_are(drone.Ad, drone.Bd, Q, R)
    K = np.linalg.inv(R + drone.Bd.T @ P @ drone.Bd) @ (drone.Bd.T @ P @ drone.Ad)

    # simulation loop
    for i in range(n_steps):
        error = target_state - drone.state

        u_opt = K @ error

        state, y = drone.step(u_opt)

        history[i, :] = state

    pos_x = history[:, 0]
    pos_y = history[:, 1]
    pos_z = history[:, 2]

    roll_angle  = np.degrees(history[:, 6])
    pitch_angle = np.degrees(history[:, 7])
    yaw_angle   = np.degrees(history[:, 8])

    roll_rate = np.degrees(history[:, 9])
    pitch_rate   = np.degrees(history[:, 10])
    yaw_rate  = np.degrees(history[:, 11])

    # plotting
    fig, axs = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    # plot orientation
    axs[0].plot(time, pitch_angle, 'r', label="Pitch [deg]")
    axs[0].plot(time, yaw_angle, 'g', label="Yaw [deg]")
    axs[0].plot(time, roll_angle, 'b', label="Roll [deg]")
    axs[0].set_ylabel("Orientation (deg)")
    axs[0].legend(loc="upper left")
    axs[0].grid(True)

    # plot position
    axs[1].plot(time, pos_x, 'r', label="X [m]")
    axs[1].plot(time, pos_y, 'g', label="Y [m]")
    axs[1].plot(time, pos_z, 'b', label="Z [m]")
    axs[1].set_ylabel("Position (m)")
    axs[1].set_xlabel("Time (s)")
    axs[1].legend(loc="upper left")
    axs[1].grid(True)

    plt.tight_layout()
    plt.show()
