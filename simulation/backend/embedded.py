from simulation.environment.sensors import Accelerometer, Gyroscope, Barometer
from simulation.environment.drone import Drone
from simulation.environment.rotor import Rotor
from simulation.config import SimulationConfig, DroneConfig, AvionicsConfig, RotorConfig, InitialState, SensorsConfig
from simulation.config import target_position

from bindings.avionics_wrapper import AvionicsSim

import numpy as np

class Control():
    def __init__(self):
        self.target_state = np.zeros(12)

        self.thrust = 0.0
        self.roll_torque = 0.0
        self.pitch_torque = 0.0
        self.yaw_torque = 0.0

class EmbeddedBackend():
    def __init__(self):
        self.drone = Drone(DroneConfig.mass, DroneConfig.moi, DroneConfig.size, DroneConfig.cd)
        self.drone.position = InitialState.s0
        self.drone.velocity = InitialState.v0
        self.drone.rotation = InitialState.q0
        self.drone.angular_velocity = InitialState.w0

        rotor_fr = Rotor(
            np.array([DroneConfig.size, DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            RotorConfig.noise,
            time_constant=RotorConfig.tau,
            clockwise=True,
        )
        rotor_fl = Rotor(
            np.array([DroneConfig.size, -DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            RotorConfig.noise,
            time_constant=RotorConfig.tau,
            clockwise=False,
        )

        rotor_br = Rotor(
            np.array([-DroneConfig.size, DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            RotorConfig.noise,
            time_constant=RotorConfig.tau,
            clockwise=False,
        )
        rotor_bl = Rotor(
            np.array([-DroneConfig.size, -DroneConfig.size, 0.]),
            RotorConfig.kt,
            RotorConfig.b,
            RotorConfig.rpm,
            RotorConfig.noise,
            time_constant=RotorConfig.tau,
            clockwise=True,
        )

        self.drone.add_rotor(rotor_fr)
        self.drone.add_rotor(rotor_fl)

        self.drone.add_rotor(rotor_br)
        self.drone.add_rotor(rotor_bl)

        # control
        self.control = Control()
        self.optimal_control = np.zeros(4)

        # sensors
        self.accelerometer = self.drone.add_sensor("accelerometer", Accelerometer(self.drone.accel_body_state, interval=SensorsConfig.acc_interval, noise=SensorsConfig.acc_noise))
        self.gyro = self.drone.add_sensor("gyro", Gyroscope(self.drone.state, interval=SensorsConfig.gyro_interval, noise=SensorsConfig.gyro_noise))
        self.baro = self.drone.add_sensor("baro", Barometer(self.drone.state, interval=SensorsConfig.baro_interval, noise=SensorsConfig.baro_noise))

        # avionics
        self.avionics = AvionicsSim(AvionicsConfig.interval)

        # init
        self.avionics.init()
        self.avionics.armed = 1

    def sim_loop(self, t):
        # update simulation
        self.drone.update(SimulationConfig.dt, t)

        # update target
        self.control.target_state[:3] = target_position(t)

        # send target to avionics
        for i, v in enumerate(self.control.target_state):
            self.avionics.state.controller.target_state[i] = v

        # update sensors
        acc_val  = self.accelerometer()
        gyro_val = self.gyro()
        baro_val = self.baro()

        # update avionics
        self.avionics.set_sensors(
            ut=t*1000, # ms
            accel_val=acc_val,
            gyro_val=gyro_val,
            baro_val=baro_val[0]
        )

        if SimulationConfig.ideal_navigation:
            for i, v in enumerate(self.drone.state):
                self.avionics.state.kalman.state[i] = v

        self.avionics.update(t)

        # capture control input
        self.optimal_control[0] = self.avionics.state.controller.thrust
        self.optimal_control[1] = self.avionics.state.controller.roll_torque
        self.optimal_control[2] = self.avionics.state.controller.pitch_torque
        self.optimal_control[3] = self.avionics.state.controller.yaw_torque

        # apply control
        for i, cmd in enumerate(self.avionics.state.rotor_cmd):
            self.drone.rotors[i].control = cmd

    @property
    def estimated_state(self):
        return self.avionics.state.kalman.state
