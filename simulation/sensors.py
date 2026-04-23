import numpy as np
from time import monotonic

class Sensor:
    INTERVAL = 0.
    NOISE = 0.
    C = np.array([])

    def __init__(self, state:np.ndarray):
        self.state = state # [x, y, z, vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]

        self.output = self.C @ self.state

        self.last_ut = monotonic()

    def __call__(self):
        # update reading
        now = monotonic()
        if now - self.last_ut > self.INTERVAL:
            self.last_ut = now
            self.output = (self.C @ self.state) + np.random.normal(0, self.NOISE, len(self.output))

        return self.output


class Accelerometer(Sensor):
    INTERVAL = 10e-3 # 10 ms
    NOISE = 10e-3
    # TODO
    C = np.array([
       #[x,  y,  z,  vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # Ax
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # Ay
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # Az
    ])

    def __init__(self, state:np.ndarray):
        super().__init__(state)

class Gyroscope(Sensor):
    INTERVAL = 5e-3
    NOISE = 10e-3
    C = np.array([
       #[x,  y,  z,  vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1., 0., 0.], # Vr
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1., 0.], # Vp
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1.], # Vy
    ])

    def __init__(self, state:np.ndarray):
        super().__init__(state)

class GPS(Sensor):
    INTERVAL = 1.0
    NOISE = 0.5
    C = np.array([
       #[x,  y,  z,  vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
        [1., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # x
        [0., 1., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # y
        [0., 0., 1., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.], # z
    ])

    def __init__(self, state:np.ndarray):
        super().__init__(state)

class Barometer(Sensor):
    INTERVAL = 5e-3
    NOISE = 10e-3
    C = np.array([
       #[x,  y,  z,  vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
        [0., 0., 1., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.] # z
    ])

    def __init__(self, state:np.ndarray):
        super().__init__(state)

    
if __name__ == '__main__':
    from time import sleep

    state = np.array([0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.]) 

    gyro = Gyroscope(state)
    gps = GPS(state)
    baro = Barometer(state)

    for i in range(10):
        sleep(0.1)
        state[0:3] += np.array([1., 1., 1.])

        # print(f"State: {state} | GPS: {gps()}")
        # print(f"State: {state} | Gyro: {gyro()}")
        print(f"State: {state} | Baro: {baro()}")
