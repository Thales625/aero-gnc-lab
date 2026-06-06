from simulation.environment.sensors import Accelerometer, Gyroscope
from simulation.environment.drone import Drone
from simulation.environment.rotor import Rotor
from simulation.config import SimulationConfig, DroneConfig, RotorConfig, InitialState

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

        # control
        self.control = Control()
        self.control.target_state[0] = 2.0
        self.control.target_state[1] = 2.0
        self.control.target_state[2] = 2.0

        # sensors
        self.accelerometer = self.drone.add_sensor("accelerometer", Accelerometer(self.drone.accel_body_state))
        self.gyro = self.drone.add_sensor("gyro", Gyroscope(self.drone.state))

        # avionics
        self.avionics = AvionicsSim()
        self.avionics.init()

        # init
        self.avionics.phase = 1

    def sim_loop(self, t):
        # update simulation
        self.drone.update(SimulationConfig.dt, t)

        # update target
        self.control.target_state[0] = 5. * np.sin(.25*t)
        self.control.target_state[1] = 5. * np.sin(.5*t)
        self.control.target_state[2] = 5. * np.cos(t)

        # update sensors
        acc_val  = self.accelerometer()
        gyro_val = self.gyro()

        # update avionics
        self.avionics.set_sensors(
            ut=t*1000, # ms
            ax=acc_val[0], ay=acc_val[1], az=acc_val[2],
            rx=gyro_val[0], ry=gyro_val[1], rz=gyro_val[2]
        )
        self.avionics.update(t)

        self.avionics.state.rotor_cmd[0]

        # apply control
        self.drone.rotors
        for i, cmd in enumerate(self.avionics.rotor_cmd):
            self.drone.rotors[i].control = cmd

    @property
    def estimated_state(self):
        return self.control.target_state