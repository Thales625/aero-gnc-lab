import numpy as np

from simulation.environment.sensors import Sensor
from simulation.environment.earth import Earth
from utils.quaternion import rotate_vector, quaternion_multiply, quaternion_to_euler

class Kalman:
    def __init__(self, initial_state:np.ndarray, barometer:Sensor, gps:Sensor):
        self.state_est = initial_state.copy() # [x, y, z, vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]

        self.error_cov = np.eye(13) # P
        self.Q = 1.0 * np.eye(13) # model uncertainty

        self.R_baro = np.array([50. + barometer.noise**2]) # measurement noise (only z)
        self.H_baro = barometer.C

        self.R_gps = np.eye(3) * (1000. + gps.noise**2)
        self.H_gps = gps.C

    @property
    def state(self) -> np.ndarray:
        return self.state_est.copy()

    @property
    def model_state(self) -> np.ndarray:
        # [x, y, z, x', y', z', r, p, y, r', p', y']
        x, y, z, vx, vy, vz, qw, qx, qy, qz, v_roll, v_pitch, v_yaw = self.state
        roll, pitch, yaw = quaternion_to_euler(np.array([qw, qx, qy, qz]))

        return np.array([
            x, y, z,
            vx, vy, vz,
            roll, pitch, yaw,
            v_roll, v_pitch, v_yaw
        ])

    def update(self, dt:float, acc:np.ndarray, gyro:np.ndarray, baro:np.ndarray|None, gps:np.ndarray|None):
        pos = self.state_est[0:3]
        vel = self.state_est[3:6]
        q = self.state_est[6:10]

        acc_world = rotate_vector(q, acc) # rotate acc_body to acc_world
        acc_world += Earth.gravity

        # euler integration
        new_pos = pos + vel * dt + 0.5 * acc_world * (dt**2)
        new_vel = vel + acc_world * dt

        # gyro quaternion
        gyro_quat = np.array([0., gyro[0], gyro[1], gyro[2]])
        q_dot = 0.5 * quaternion_multiply(q, gyro_quat)

        new_q = q + q_dot * dt # new rotation
        new_q /= np.linalg.norm(new_q) # normalize quat

        # new state
        predicted_state = np.concatenate([new_pos, new_vel, new_q, gyro])

        # covariance prediction
        F = np.eye(13)
        F[0, 3] = dt # x += vx*dt
        F[1, 4] = dt # y += vy*dt
        F[2, 5] = dt # z += vz*dt
        predicted_error_cov = F @ self.error_cov @ F.T + self.Q

        self.state_est = predicted_state
        self.error_cov = predicted_error_cov

        # correction
        if baro is not None:
            S_baro = self.H_baro @ predicted_error_cov @ self.H_baro.T + self.R_baro
            kalman_gain_baro = predicted_error_cov @ self.H_baro.T @ np.linalg.inv(S_baro)

            self.state_est = predicted_state + kalman_gain_baro @ (baro - self.H_baro @ predicted_state)
            self.error_cov = (np.eye(13) - kalman_gain_baro @ self.H_baro) @ predicted_error_cov

            self.state_est[6:10] /= np.linalg.norm(self.state_est[6:10]) # re-normalize quaternion

        if gps is not None:
            predicted_state = self.state_est
            predicted_error_cov = self.error_cov

            S_gps = self.H_gps @ predicted_error_cov @ self.H_gps.T + self.R_gps
            kalman_gain_gps = predicted_error_cov @ self.H_gps.T @ np.linalg.inv(S_gps)

            self.state_est = predicted_state + kalman_gain_gps @ (gps - self.H_gps @ predicted_state)
            self.error_cov = (np.eye(13) - kalman_gain_gps @ self.H_gps) @ predicted_error_cov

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