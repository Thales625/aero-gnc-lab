import numpy as np

from simulation.environment.sensors import Sensor
from simulation.environment.earth import Earth
from utils.quaternion import rotate_vector, quaternion_multiply, quaternion_to_euler

class Kalman:
    def __init__(self, initial_state:np.ndarray, barometer:Sensor, gps:Sensor):
        self.state_est = initial_state.copy() # [x, y, z, vx, vy, vz, qw, qx, qy, qz, br, bp, by]

        self.P = np.eye(13) # error covariance
        self.Q = np.eye(13) # model uncertainty

        # setting P
        for i in range(0, 3):   self.P[i][i] = 1.0  # initial position
        for i in range(3, 6):   self.P[i][i] = 1.0  # initial velocity
        for i in range(6, 10):  self.P[i][i] = 1e-3 # initial attitude
        for i in range(10, 13): self.P[i][i] = 1e-2 # initial gyro bias

        # setting Q
        for i in range(0, 3):   self.Q[i][i] = 1e-4 # position
        for i in range(3, 6):   self.Q[i][i] = 1e-3 # velocity (acc noise)
        for i in range(6, 10):  self.Q[i][i] = 1e-5 # quaternion (gyro noise)
        for i in range(10, 13): self.Q[i][i] = 1e-8 # bias random walk (very slow)

        self.R_baro = np.array([10. + barometer.noise**2]) # measurement noise (only z)
        self.H_baro = barometer.C

        self.R_gps = np.eye(3) * (1000. + gps.noise**2)
        self.H_gps = gps.C

        self._gyro_val = np.array([0., 0., 0.])

    @property
    def state(self) -> np.ndarray:
        return self.state_est.copy()

    @property
    def model_state(self) -> np.ndarray:
        # [x, y, z, x', y', z', r, p, y, r', p', y']
        roll, pitch, yaw = quaternion_to_euler(self.state_est[6:10])

        return np.array([
            *self.state_est[0:3], # pos
            *self.state_est[3:6], # vel
            roll, pitch, yaw, # attitude
            *(self._gyro_val - self.state_est[10:13]) # ang vel with bias correction
        ])

    def update(self, dt:float, acc:np.ndarray, gyro:np.ndarray, baro:np.ndarray|None, gps:np.ndarray|None):
        pos = self.state_est[0:3]
        vel = self.state_est[3:6]
        q = self.state_est[6:10]
        gyro_bias = self.state_est[10:13]

        self._gyro_val = gyro

        acc_world = rotate_vector(q, acc) # rotate acc_body to acc_world
        acc_world[2] -= 1.0
        acc_world *= Earth.g

        # euler integration
        new_pos = pos + vel * dt + 0.5 * acc_world * (dt**2)
        new_vel = vel + acc_world * dt

        # gyro quaternion
        gyro_quat = np.array([0., gyro[0]-gyro_bias[0], gyro[1]-gyro_bias[1], gyro[2]-gyro_bias[2]])
        q_dot = 0.5 * quaternion_multiply(q, gyro_quat)

        new_q = q + q_dot * dt # new rotation
        new_q /= np.linalg.norm(new_q) # normalize quat

        # new state
        predicted_state = np.concatenate([new_pos, new_vel, new_q, gyro_bias])
        self.state_est = predicted_state

        # covariance prediction
        F = np.eye(13)
        F[0, 3] = dt # x += vx*dt
        F[1, 4] = dt # y += vy*dt
        F[2, 5] = dt # z += vz*dt

        # Jacobian of the quaternion with respect to itself
        F[6, 6] = 1.0
        F[6, 7] = -0.5 * gyro_quat[1] * dt
        F[6, 8] = -0.5 * gyro_quat[2] * dt
        F[6, 9] = -0.5 * gyro_quat[3] * dt

        F[7, 6] =  0.5 * gyro_quat[1] * dt
        F[7, 7] =  1.0
        F[7, 8] =  0.5 * gyro_quat[3] * dt
        F[7, 9] = -0.5 * gyro_quat[2] * dt

        F[8, 6] =  0.5 * gyro_quat[2] * dt
        F[8, 7] = -0.5 * gyro_quat[3] * dt
        F[8, 8] =  1.0
        F[8, 9] =  0.5 * gyro_quat[1] * dt

        F[9, 6] =  0.5 * gyro_quat[3] * dt
        F[9, 7] =  0.5 * gyro_quat[2] * dt
        F[9, 8] = -0.5 * gyro_quat[1] * dt
        F[9, 9] =  1.0

        # Jacobian of quaternion gyroscope bias
        F[6, 10] = 0.5 * q[1] * dt
        F[6, 11] = 0.5 * q[2] * dt
        F[6, 12] = 0.5 * q[3] * dt

        F[7, 10] = -0.5 * q[0] * dt
        F[7, 11] =  0.5 * q[3] * dt
        F[7, 12] = -0.5 * q[2] * dt

        F[8, 10] = -0.5 * q[3] * dt
        F[8, 11] = -0.5 * q[0] * dt
        F[8, 12] =  0.5 * q[1] * dt

        F[9, 10] =  0.5 * q[2] * dt
        F[9, 11] = -0.5 * q[1] * dt
        F[9, 12] = -0.5 * q[0] * dt

        predicted_error_cov = F @ self.P @ F.T + self.Q

        self.P = predicted_error_cov

        # correction
        if baro is not None:
            S_baro = self.H_baro @ predicted_error_cov @ self.H_baro.T + self.R_baro
            kalman_gain_baro = predicted_error_cov @ self.H_baro.T @ np.linalg.inv(S_baro)

            self.state_est = predicted_state + kalman_gain_baro @ (baro - self.H_baro @ predicted_state)
            self.P = (np.eye(13) - kalman_gain_baro @ self.H_baro) @ predicted_error_cov

            self.state_est[6:10] /= np.linalg.norm(self.state_est[6:10]) # re-normalize quaternion

        if gps is not None:
            predicted_state = self.state_est
            predicted_error_cov = self.P

            S_gps = self.H_gps @ predicted_error_cov @ self.H_gps.T + self.R_gps
            kalman_gain_gps = predicted_error_cov @ self.H_gps.T @ np.linalg.inv(S_gps)

            self.state_est = predicted_state + kalman_gain_gps @ (gps - self.H_gps @ predicted_state)
            self.P = (np.eye(13) - kalman_gain_gps @ self.H_gps) @ predicted_error_cov

            self.state_est[6:10] /= np.linalg.norm(self.state_est[6:10]) # re-normalize quaternion

if __name__ == "__main__":
    from simulation.environment.sensors import Accelerometer, Gyroscope, GPS, Barometer

    from numpy import set_printoptions

    set_printoptions(precision=2, suppress=True, formatter={'float': lambda v: f"{v:.2f},"})

    state = np.array([
        0., 0., 0., # position | Vec3
        0., 0., 0., # velocity | Vec3

        1., 0., 0., 0., # rotation | Quat
        0., 0., 0.,     # ang vel | Vec3
    ])

    accel_body_state = np.array([0., 0., 0.])

    accelerometer = Accelerometer(accel_body_state)
    gyro = Gyroscope(state)
    gps = GPS(state, noise=0.2)
    baro = Barometer(state)

    kalman = Kalman(state, baro, gps)

    dt = 0.1
    for t in np.arange(0., 30., dt):
        state[2] += dt

        for sensor in [accelerometer, gyro, gps, baro]:
            sensor.update(t)

        # update sensors
        acc_val  = accelerometer()
        gyro_val = gyro()
        baro_val = baro() if baro.data_ready else None
        gps_val  = gps() if gps.data_ready else None

        # update kalman
        kalman.update(dt, acc_val, gyro_val, baro_val, gps_val)

        print("delta state:", kalman.state - state)