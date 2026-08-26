if __name__ == "__main__":
    from .model import LinearizedDrone
    from simulation.config import DroneConfig
    from simulation.environment.earth import Earth

    import numpy as np
    import matplotlib.pyplot as plt

    model = LinearizedDrone(DroneConfig.mass, Earth.g, DroneConfig.moi)

    # H(s) = (sI - A)^-1 @ B
    H = lambda s: np.linalg.inv(s*np.eye(12) - model.Ac) @ model.Bc

    # Bode diagram
    w = np.logspace(0, 3, 100)

    # H(jw)
    Hw = np.array([H(1j * omega) for omega in w])

    mag = 20 * np.log10(np.abs(Hw))
    phase = np.angle(Hw, deg=True)

    state_names = ["x", "y", "z", "x'", "y'", "z'", "R", "P", "Y", "R'", "P'", "Y'"]
    input_names = ["Fthrust", "Troll", "Tpitch", "Tyaw"]

    # PLOT
    # plt.figure()
    for state_index in range(12):
        fig, axs = plt.subplots(2, 4, figsize=(16, 8))
        fig.suptitle(f"Response to state: {state_names[state_index]}", fontsize=16)

        for input_index in range(4):
            axs[0, input_index].semilogx(w, mag[:, state_index, input_index])
            axs[0, input_index].set_title(input_names[input_index])
            axs[0, input_index].set_ylabel("Magnitude (dB)")
            axs[0, input_index].grid(True, which="major", linestyle="-", alpha=0.6)
            axs[0, input_index].grid(True, which="minor", linestyle="--", alpha=0.3)

            axs[1, input_index].semilogx(w, phase[:, state_index, input_index])
            axs[1, input_index].set_ylabel("Phase (deg)")
            axs[1, input_index].set_xlabel("Frequency (rad/s)")
            axs[1, input_index].grid(True, which="major", linestyle="-", alpha=0.6)
            axs[1, input_index].grid(True, which="minor", linestyle="--", alpha=0.3)

        plt.tight_layout()
    plt.show()