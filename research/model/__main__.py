if __name__ == "__main__":
    from .model import LinearizedDrone
    from simulation.config import DroneConfig
    from simulation.environment.earth import Earth
    from research.control import LQR

    import numpy as np
    import matplotlib.pyplot as plt

    dt = 0.1

    model = LinearizedDrone(DroneConfig.mass, Earth.g, DroneConfig.moi, dt)
    control = LQR(DroneConfig.weight, model.Ad, model.Bd) # type: ignore

    t_max = 10.0
    n_steps = int(t_max / dt)
    time = np.linspace(0, t_max, n_steps)

    history = np.zeros((n_steps, 12))

    # LQR controller
    control.target_state[0] = 10.0 # x = 10
    control.target_state[1] = 1.0  # y = 1
    control.target_state[2] = 10.0 # z = 10

    # simulation loop
    for i in range(n_steps):
        u = control.compute_control_input(model.state)

        state, y = model.step(u-control.u_eq)

        history[i, :] = state

    pos_x = history[:, 0]
    pos_y = history[:, 1]
    pos_z = history[:, 2]

    roll_angle  = np.degrees(history[:, 6])
    pitch_angle = np.degrees(history[:, 7])
    yaw_angle   = np.degrees(history[:, 8])

    roll_rate = np.degrees(history[:, 9])
    pitch_rate   = np.degrees(history[:, 10])
    yaw_rate  = np.degrees(history[:, 11])

    # plotting
    fig, axs = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    # plot orientation
    axs[0].plot(time, pitch_angle, 'r', label="Pitch")
    axs[0].plot(time, yaw_angle, 'g', label="Yaw")
    axs[0].plot(time, roll_angle, 'b', label="Roll")
    axs[0].set_ylabel("Orientation (deg)")
    axs[0].legend(loc="upper left")
    axs[0].grid(True)

    # plot position
    axs[1].plot(time, pos_x, 'r', label="X")
    axs[1].plot(time, pos_y, 'g', label="Y")
    axs[1].plot(time, pos_z, 'b', label="Z")
    axs[1].set_ylabel("Position (m)")
    axs[1].set_xlabel("Time (s)")
    axs[1].legend(loc="upper left")
    axs[1].grid(True)

    plt.tight_layout()
    plt.show()