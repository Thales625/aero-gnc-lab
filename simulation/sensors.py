import numpy as np

class Sensor:
    INTERVAL = 0.
    NOISE = 0.
    C = np.array([])

    def __init__(self, state:np.ndarray):
        self.state = state

        self.output = self.C @ self.state

        self.last_ut = 0.

    def __call__(self, now:float) -> np.ndarray:
        # update reading
        if now - self.last_ut > self.INTERVAL:
            self.last_ut = now
            self.output = (self.C @ self.state) + np.random.normal(0, self.NOISE, len(self.output))

        return self.output



class Accelerometer(Sensor):
    INTERVAL = 10e-3
    NOISE = 10e-3
    C = np.array([
       #[ax, ay, az]
        [1., 0., 0.], # ax
        [0., 1., 0.], # ay
        [0., 0., 1.], # az
    ])

    def __init__(self, accel_state:np.ndarray):
        # [Ax, Ay, Az]
        super().__init__(accel_state)

class Gyroscope(Sensor):
    INTERVAL = 5e-3
    NOISE = 10e-3
    C = np.array([
       #[x,  y,  z,  vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1., 0., 0.], # vr
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1., 0.], # vp
        [0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 1.], # vy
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
    accel_state = np.array([0., 0., 0.])

    acc = Accelerometer(accel_state)
    gyro = Gyroscope(state)
    gps = GPS(state)
    baro = Barometer(state)

    t = 0.
    for i in range(10):
        sleep(0.1)
        t += 0.1

        accel_state += np.array([1., 1., 1.])

        state[0:3] += np.array([1., 1., 1.])

        print(f"State: {state} | Acc: {acc(t)}")
        # print(f"State: {state} | GPS: {gps(t)}")
        # print(f"State: {state} | Gyro: {gyro(t)}")
        # print(f"State: {state} | Baro: {baro(t)}")
