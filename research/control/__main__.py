if __name__ == "__main__":
    from .lqr import LQR

    from simulation.config import DroneConfig, AvionicsConfig
    from simulation.environment.earth import Earth
    from simulation.environment.drone import Drone
    from research.model import LinearizedDrone

    model = LinearizedDrone(DroneConfig.mass, Earth.g, DroneConfig.moi, AvionicsConfig.interval*AvionicsConfig.control_sampling)

    # from Jacobian
    drone = Drone(DroneConfig.mass, DroneConfig.moi, DroneConfig.size)
    Ad, Bd = drone.linearize(model.x_eq, model.u_eq)
    control = LQR(DroneConfig.weight, Ad, Bd) # type: ignore

    # from model
    # control = LQR(DroneConfig.weight, model.Ad, model.Bd) # type: ignore

    print("---LQR K Matrix---")
    N = control.K.shape[0]
    M = control.K.shape[1]
    print(f"const float K[{N}][{M}] = " + "{")
    for i, row in enumerate(control.K):
        row_str = ", ".join([f"{val:.8e}f" for val in row])
        comma = "," if i < len(control.K) - 1 else ""
        print(f"    {{{row_str}}}{comma}")
    print("};")