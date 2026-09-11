import numpy as np
from scipy.signal import cont2discrete

"""
A MATRIX
            x y z   x' y' z'     r  p  y   r' p' y'
d(x)/dt :   0 0 0   1  0  0      0  0  0   0  0  0
d(y)/dt :   0 0 0   0  1  0      0  0  0   0  0  0
d(z)/dt :   0 0 0   0  0  1      0  0  0   0  0  0
d(x')/dt:   0 0 0   0  0  0      0  g  0   0  0  0
d(y')/dt:   0 0 0   0  0  0     -g  0  0   0  0  0
d(z')/dt:   0 0 0   0  0  0      0  0  0   0  0  0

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
d(x')/dt:   0      0    0    0
d(y')/dt:   0      0    0    0
d(z')/dt:   1/mass 0    0    0

d(r)/dt :   0      0    0    0
d(p)/dt :   0      0    0    0
d(y)/dt :   0      0    0    0
d(r')/dt:   0      1/Ix 0    0
d(p')/dt:   0      0    1/Iy 0
d(y')/dt:   0      0    0    1/Iz
"""

class LinearizedDrone:
    def __init__(self, mass:float, g:float, moi:np.ndarray, dt:float=1.0):
        Ixx, Iyy, Izz = moi

        # [x, y, z, x', y', z', r, p, y, r', p', y']
        self.state = np.zeros(12)

        self.x_eq = np.zeros_like(self.state)
        self.u_eq = np.array([mass*g, 0., 0., 0.]) # [thrust, Troll, Tpitch, Tyaw]

        # continuos time matrices
        self.Ac = np.zeros((12, 12))
        self.Bc = np.zeros((12, 4))

        self.Ac[0, 3] = 1.0 # d(x)/dt = x'
        self.Ac[1, 4] = 1.0 # d(y)/dt = y'
        self.Ac[2, 5] = 1.0 # d(z)/dt = z'

        self.Ac[3, 7] =  g # d(x')/dt =  g * pitch
        self.Ac[4, 6] = -g # d(y')/dt = -g * roll

        self.Ac[6, 9]  = 1.0 # d(roll)/dt = r'
        self.Ac[7, 10] = 1.0 # d(pitch)/dt = p'
        self.Ac[8, 11] = 1.0 # d(yaw)/dt = y'


        self.Bc[5, 0]  = 1.0 / mass # d(z')/dt = F / m

        self.Bc[9, 1]  = 1.0 / Ixx # d(r')/dt = Tr / Ixx
        self.Bc[10, 2] = 1.0 / Iyy # d(p')/dt = Tp / Iyy
        self.Bc[11, 3] = 1.0 / Izz # d(y')/dt = Ty / Izz

        self.C = np.eye(12)
        self.D = np.zeros((12, 4))

        # discretize (Euler)
        '''
        self.Ad = np.eye(12) + (self.Ac * dt)
        self.Bd = self.Bc * dt
        '''

        self.Ad, self.Bd, Cd, Dd, _ = cont2discrete( # type: ignore
            (self.Ac, self.Bc, self.C, self.D),
            dt,
            method='zoh'
        )

    def step(self, u_k:np.ndarray):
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
