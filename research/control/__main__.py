from .control import Control

if __name__ == "__main__":
    from simulation.environment.drone import Drone
    from simulation.config import DroneConfig, AvionicsConfig

    control = Control(AvionicsConfig.interval, Drone(DroneConfig.mass))

    print("---LQR K Matrix---")
    print("const float K[4][12] = {")
    for i, row in enumerate(control.K):
        row_str = ", ".join([f"{val:.8e}f" for val in row])
        comma = "," if i < len(control.K) - 1 else ""
        print(f"    {{{row_str}}}{comma}")
    print("};")