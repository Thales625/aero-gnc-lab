from typing import ClassVar
import numpy as np

from utils.quaternion import quaternion_from_euler

from simulation.environment.earth import Earth

def target_position(t: float) -> np.ndarray:
    return np.zeros(3, dtype=float)

class InitialState:
    s0: ClassVar[np.ndarray] = np.array([0.0, -30.0, -10.0])
    v0: ClassVar[np.ndarray] = np.zeros(3, dtype=float)
    q0: ClassVar[np.ndarray] = quaternion_from_euler(0., 0., 0., True)
    w0: ClassVar[np.ndarray] = np.array([0., 0., 0.])

class SimulationConfig:
    dt: ClassVar[float] = 0.01
    ideal_navigation: ClassVar[bool] = True

class StaticSimulationConfig:
    total_time: ClassVar[float] = 5.0
    plot_dt:    ClassVar[float] = 5e-3

class LiveSimulationConfig:
    steps_per_frame: ClassVar[int] = 10

class AvionicsConfig:
    interval: ClassVar[float] = 3e-3
    control_sampling: ClassVar[int] = 1

class SensorsConfig:
    acc_interval:  ClassVar[float] = 1e-3
    acc_noise:     ClassVar[float] = 1e-3

    gyro_interval: ClassVar[float] = 1e-3
    gyro_noise:    ClassVar[float] = 0.01

    baro_interval: ClassVar[float] = 0.02
    baro_noise:    ClassVar[float] = 0.2

class RotorConfig:
    kt:    ClassVar[float] = 1e-6
    b:     ClassVar[float] = 2e-8
    rpm:   ClassVar[float] = 20e3
    tau:   ClassVar[float] = 50e-3
    noise: ClassVar[float] = 1e-3

    b_kt_ratio = b / kt

class DroneConfig:
    mass: ClassVar[float] = 0.2
    size: ClassVar[float] = 0.2
    cd: ClassVar[float] = 0.02

    moi = (mass * size**2) * np.array([0.5, 0.5,  1.0], dtype=float)
    weight = mass * Earth.g