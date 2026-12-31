from simulation.environment.sensors import Accelerometer, Gyroscope, GPS, Barometer
from simulation.environment.drone import Drone
from simulation.environment.rotor import Rotor
from simulation.environment.earth import Earth
from research.navigation.kalman import Kalman
from research.model import LinearizedDrone
from research.control import LQR, MPC
from simulation.config import SimulationConfig, DroneConfig, RotorConfig, InitialState, SensorsConfig, AvionicsConfig
from simulation.config import target_position

import numpy as np

class ReferenceBackend():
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

        # sensors
        self.accelerometer = self.drone.add_sensor("accelerometer", Accelerometer(self.drone.accel_body_state, interval=SensorsConfig.acc_interval, noise=SensorsConfig.acc_noise))
        self.gyro = self.drone.add_sensor("gyro", Gyroscope(self.drone.state, interval=SensorsConfig.gyro_interval, noise=SensorsConfig.gyro_noise))
        self.baro = self.drone.add_sensor("baro", Barometer(self.drone.state, interval=SensorsConfig.baro_interval, noise=SensorsConfig.baro_noise))
        self.gps = self.drone.add_sensor("gps", GPS(self.drone.state, noise=0.2))

        # navigation
        self.kalman = Kalman(self.drone.state, self.baro, self.gps)

        # model
        # model_dt = AvionicsConfig.interval / AvionicsConfig.control_sampling
        model_dt = 0.25
        model = LinearizedDrone(g=Earth.g, dt=model_dt)
        Ad, Bd = model.Ad, model.Bd
        # Ad, Bd = self.drone.linearize(x_eq=model.x_eq, u_eq=model.u_eq, dt=model_dt)

        # control
        self.optimal_control = np.zeros(4)

        use_mpc = True
        if use_mpc:
            self.control = MPC(
                g=Earth.g,
                av_accel=self.drone.available_thrust/self.drone.mass,
                av_ang_accel=self.drone.available_torque/self.drone.moi,
                Ad=Ad,
                Bd=Bd,
                prediction_horizon=10,
                control_horizon=5,
                dt=model_dt
            )
        else:
            self.control = LQR(
                g=Earth.g,
                Ad=Ad,
                Bd=Bd
            )

        # avionics
        self._avionics_timer = 0.0
        self._control_counter = AvionicsConfig.control_sampling

    def sim_loop(self, t):
        # update simulation
        self.drone.update(SimulationConfig.dt, t)

        # update target
        self.control.target_position = target_position(t)

        # avionics
        if t - self._avionics_timer >= AvionicsConfig.interval:
            self._avionics_timer = t

            # navigation
            acc_val  = self.accelerometer()
            gyro_val = self.gyro()
            # baro_val = self.baro() if self.baro.data_ready else None
            # gps_val  = self.gps() if self.gps.data_ready else None

            self.kalman.update(AvionicsConfig.interval, acc_val, gyro_val, None, None)
            # self.kalman.update(AvionicsConfig.interval, acc_val, gyro_val, baro_val, gps_val)

            # control
            self._control_counter += 1
            if self._control_counter >= AvionicsConfig.control_sampling:
                self._control_counter = 0

                if SimulationConfig.ideal_navigation:
                    self.optimal_control = self.control.compute_control_input(self.drone.model_state) # ideal navigation
                else:
                    self.optimal_control = self.control.compute_control_input(self.kalman.model_state) # kalman estimation

                self.drone.apply_control_input(self.optimal_control)

    @property
    def estimated_state(self):
        return self.kalman.state