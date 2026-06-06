from simulation.environment.sensors import Accelerometer, Gyroscope, GPS, Barometer
from simulation.environment.drone import Drone
from simulation.environment.rotor import Rotor
from simulation.config import SimulationConfig, DroneConfig, RotorConfig, InitialState

from research.navigation.kalman import Kalman
from research.control.control import Control

import numpy as np

class ReferenceBackend():
    def __init__(self):
        self.drone = Drone(DroneConfig.mass)
        self.drone.position = InitialState.s0
        self.drone.velocity = InitialState.v0
        self.drone.rotation = InitialState.q0
        self.drone.angular_velocity = InitialState.w0

        rotor_fr = Rotor(
            np.array([DroneConfig.size, DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            True,
            time_constant=RotorConfig.tau
        )
        rotor_fl = Rotor(
            np.array([DroneConfig.size, -DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            False,
            time_constant=RotorConfig.tau
        )

        rotor_br = Rotor(
            np.array([-DroneConfig.size, DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            False,
            time_constant=RotorConfig.tau
        )
        rotor_bl = Rotor(
            np.array([-DroneConfig.size, -DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            True,
            time_constant=RotorConfig.tau
        )

        self.drone.add_rotor(rotor_fr)
        self.drone.add_rotor(rotor_fl)

        self.drone.add_rotor(rotor_br)
        self.drone.add_rotor(rotor_bl)

        # sensors
        self.accelerometer = self.drone.add_sensor("accelerometer", Accelerometer(self.drone.accel_body_state))
        self.gyro = self.drone.add_sensor("gyro", Gyroscope(self.drone.state))
        self.gps = self.drone.add_sensor("gps", GPS(self.drone.state, noise=0.2))
        self.baro = self.drone.add_sensor("baro", Barometer(self.drone.state))

        # navigation
        self.kalman = Kalman(self.drone.state, self.baro, self.gps)

        # control
        self.control = Control(SimulationConfig.dt, self.drone)
        self.control.target_state[0] = 2.0
        self.control.target_state[1] = 2.0
        self.control.target_state[2] = 2.0

    def sim_loop(self, t):
        # update simulation
        self.drone.update(SimulationConfig.dt, t)

        # guidance
        self.control.target_state[0] = 5. * np.sin(.25*t)
        self.control.target_state[1] = 5. * np.sin(.5*t)
        self.control.target_state[2] = 5. * np.cos(t)

        # navigation
        acc_val  = self.accelerometer()
        gyro_val = self.gyro()
        baro_val = self.baro() if self.baro.data_ready else None
        gps_val  = self.gps() if self.gps.data_ready else None

        self.kalman.update(SimulationConfig.dt, acc_val, gyro_val, baro_val, gps_val)

        # control
        # self.control.update(self.drone.model_state, SimulationConfig.dt, t)
        self.control.update(self.kalman.model_state, SimulationConfig.dt, t)

    @property
    def estimated_state(self):
        return self.kalman.state