import numpy as np
import matplotlib.pyplot as plt

class Rotor:
    def __init__(self, pos_body_ref, kt, b, max_rpm, clockwise=True, time_constant=0.05) -> None:
        self.pos = pos_body_ref
        self.clockwise = clockwise

        # params
        self.kt = kt
        self.b = b
        self.tau = time_constant

        self._control = 0.
        self.thrust = 0.
        self.torque = 0.

        self.ang_vel = 0.
        self.max_ang_vel = max_rpm * 0.10472 # rad/s

    def update(self, dt):
        target_vel = self._control * self.max_ang_vel

        d_omega = (target_vel - self.ang_vel) / max(self.tau, dt)

        self.ang_vel += d_omega * dt

        self.thrust = (self.kt + np.random.normal(0, 1e-8, 1)[0]) * self.ang_vel*abs(self.ang_vel)
        # self.thrust = self.kt * self.ang_vel*abs(self.ang_vel)
        self.torque = (1 if self.clockwise else -1) * self.b * self.ang_vel*abs(self.ang_vel)

    @property
    def control(self) -> float:
        return self._control
    @control.setter
    def control(self, value:float):
        if value > 1.:
            value = 1.
        elif value < 0.:
            value = 0.
        self._control = value

if __name__ == "__main__":
    rotor_kt = 1.e-6
    rotor_b = 2.e-8
    rotor_rpm = 20_000

    rotor = Rotor(np.array([0., 0., 0.]), rotor_kt, rotor_b, rotor_rpm)

    dt = 0.01

    time_arr = []
    thrust_arr = []
    control_arr = []
    rpm_arr = []

    for t in np.arange(0., 10., dt):
        control = 0.
        if t > 5 and t < 20:
            control = 1.

        rotor.control = control

        rotor.update(dt)

        time_arr.append(t)
        thrust_arr.append(rotor.thrust)
        control_arr.append(rotor.control)
        rpm_arr.append(rotor.ang_vel / 0.10472)

    plt.plot(time_arr, thrust_arr, label="Thrust (N)")
    plt.plot(time_arr, np.array(control_arr)*max(thrust_arr), label="Control")
    plt.legend()
    plt.grid()
    plt.show()

    plt.plot(rpm_arr, thrust_arr, label="Thrust (N)")
    plt.legend()
    plt.grid()
    plt.show()
