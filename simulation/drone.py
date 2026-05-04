import numpy as np

from utils import quaternion_multiply, quaternion_conjugate, quaternion_to_euler, rotate_vector
from .rotor import Rotor
from .sensors import Sensor
from .earth import Earth
from .solver import RK4

class Drone:
    def __init__(self, mass) -> None:
        self.state = np.array([
            0., 0., 0., # position | Vec3
            0., 0., 0., # velocity | Vec3

            1., 0., 0., 0., # rotation | Quat
            0., 0., 0.,     # ang vel | Vec3
        ])

        self.accel_body_state = np.array([0., 0., 0.])

        self.mass = mass
        self.rotors = []
        self.sensors = dict()

        # moment of inertia
        width = 0.2
        ixx = 0.5 * mass * (width**2)
        iyy = 0.5 * mass * (width**2)
        izz = mass * (width**2)
        self.moi = np.array([ixx, iyy, izz])

        # drag
        self.k_linear_drag = 0.4 * (width**2)
        self.k_rot_drag = 0.01

        # aux variables
        self._thrust_body = np.array([0., 0., 0.])
        self._torque_body = np.array([0., 0., 0.])

        self.available_thrust = 0.
        self.available_torque = np.array([0., 0., 0.]) # r, p, y

        # solver
        def dSdt(S, t):
            pos = S[0:3]
            vel = S[3:6]
            rot = S[6:10]
            ang_vel = S[10:13]

            # linear
            thrust_world = rotate_vector(rot, self._thrust_body)
            drag_force = (-self.k_linear_drag*Earth.density(pos)*np.linalg.norm(vel))*vel

            accel = (thrust_world + drag_force) / mass

            self.accel_body_state[:] = rotate_vector(quaternion_conjugate(rot), accel)

            accel += Earth.gravity

            # angular
            omega_quat = np.array([0., ang_vel[0], ang_vel[1], ang_vel[2]])
            d_rot = 0.5 * quaternion_multiply(rot, omega_quat)

            # drag_torque = -self.k_rot_drag * ang_vel # linear drag
            drag_torque = (-self.k_rot_drag * np.linalg.norm(ang_vel)) * ang_vel # quadratic drag
            coriolis_torque = np.cross(ang_vel, self.moi * ang_vel)
            ang_accel = (self._torque_body + drag_torque - coriolis_torque) / self.moi

            return np.concatenate([
                vel,   # dPos
                accel, # dVel

                d_rot,     # dRot
                ang_accel, # dAngVel
            ])

        self.solver = RK4(self.state, dSdt)

    def update(self, dt, ut):
        self._thrust_body = np.array([0., 0., 0.])
        self._torque_body = np.array([0., 0., 0.])

        for rotor in self.rotors:
            rotor.update(dt)

            rotor_thrust_body = np.array([0., 0., rotor.thrust])

            torque_body = np.cross(rotor.pos, rotor_thrust_body)
            yaw_torque_body = np.array([0., 0., rotor.torque]) # reaction torque

            self._thrust_body += rotor_thrust_body
            self._torque_body += torque_body + yaw_torque_body

        # step solver
        self.state = self.solver.step(ut, dt)

        # normalize rotation quat
        norm = np.linalg.norm(self.rotation)
        if norm > 1e-6:
            self.rotation /= norm
        else:
            self.rotation = np.array([1.0, 0.0, 0.0, 0.0])

        # update sensors
        for sensor in self.sensors.values():
            sensor.update(ut)


    def add_rotor(self, rotor:Rotor):
        self.rotors.append(rotor)

        self.available_thrust = 0.
        self.available_torque = np.array([0., 0., 0.]) # r, p, y

        for _rotor in self.rotors:
            _max_thrust = _rotor.kt * (_rotor.max_ang_vel ** 2)
            _max_yaw_torque = _rotor.b * (_rotor.max_ang_vel ** 2)

            self.available_thrust += _max_thrust

            torque_body = np.cross(_rotor.pos, np.array([0., 0., _max_thrust]))

            yaw_torque_body = np.array([0., 0., _max_yaw_torque]) # reaction torque

            self.available_torque += np.abs(torque_body) + np.abs(yaw_torque_body)

    def add_sensor(self, name:str, sensor:Sensor):
        self.sensors[name] = sensor
        return sensor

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

    @property
    def position(self) -> np.ndarray:
        return self.state[0:3]
    @position.setter
    def position(self, value:np.ndarray):
        self.state[0:3] = value

    @property
    def velocity(self) -> np.ndarray:
        return self.state[3:6]
    @velocity.setter
    def velocity(self, value:np.ndarray):
        self.state[3:6] = value

    @property
    def rotation(self) -> np.ndarray:
        return self.state[6:10]
    @rotation.setter
    def rotation(self, value:np.ndarray):
        self.state[6:10] = value

    @property
    def angular_velocity(self) -> np.ndarray:
        return self.state[10:13]
    @angular_velocity.setter
    def angular_velocity(self, value:np.ndarray):
        self.state[10:13] = value

if __name__ == "__main__":
    from .rotor import Rotor
    from .sensors import Accelerometer, Gyroscope, GPS, Barometer

    S0 = np.array([0., 0., 0.])
    V0 = np.array([0., 0., 0.,])
    Q0 = np.array([1., 0., 0., 0.])
    W0 = np.array([0., 0., 0.])

    quadcopter = Drone(1.0)
    quadcopter.position = S0
    quadcopter.velocity = S0

    quadcopter.rotation = Q0
    quadcopter.angular_velocity = W0

    rotor_kt = 1.e-6
    rotor_b = 2.e-8
    rotor_rpm = 20_000
    rotor_tau = 100e-3

    rotor_1 = Rotor(
        np.array([0.2, 0., 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        True,
        time_constant=rotor_tau
    )

    rotor_2 = Rotor(
        np.array([-0.2, 0., 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        False,
        time_constant=rotor_tau
    )

    rotor_1.control = 1.0
    rotor_2.control = 1.0

    quadcopter.add_rotor(rotor_1)
    quadcopter.add_rotor(rotor_2)

    quadcopter.add_sensor("accelerometer", Accelerometer(quadcopter.accel_body_state))
    quadcopter.add_sensor("gyro", Gyroscope(quadcopter.state))
    quadcopter.add_sensor("gps", GPS(quadcopter.state))
    quadcopter.add_sensor("baro", Barometer(quadcopter.state))

    dt = 0.05
    for i in range(100):
        t = i*dt
        quadcopter.update(dt, t)

        # print(quadcopter.accel_body, quadcopter.sensors["accelerometer"](t))
        # print(quadcopter.angular_velocity, quadcopter.sensors["gyro"](t))
        # print(quadcopter.position, quadcopter.sensors["gps"](t))
        # print(quadcopter.position[2], quadcopter.sensors["baro"](t))
