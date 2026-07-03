from typing import ClassVar
import numpy as np

from utils.quaternion import quaternion_from_euler

class SimulationConfig:
    dt: ClassVar[float] = 0.1e-3

class StaticSimulationConfig:
    total_time:    ClassVar[float] = 10.0
    graph_plot_dt: ClassVar[float] = 5e-3

class AvionicsConfig:
    interval: ClassVar[float] = 10e-3

class RotorConfig:
    kt:    ClassVar[float] = 1e-6
    b:     ClassVar[float] = 2e-8
    rpm:   ClassVar[float] = 20e3
    tau:   ClassVar[float] = 50e-3
    noise: ClassVar[float] = 1e-3

class DroneConfig:
    mass: ClassVar[float] = 0.2
    size: ClassVar[float] = 0.2

class InitialState:
    s0: ClassVar[np.ndarray] = np.zeros(3)
    v0: ClassVar[np.ndarray] = np.zeros(3)
    q0: ClassVar[np.ndarray] = quaternion_from_euler(0., 0., 0., True)
    w0: ClassVar[np.ndarray] = np.array([0., 0., 0.])
