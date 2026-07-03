from simulation.config import SimulationConfig, StaticSimulationConfig

import argparse
import numpy as np
import matplotlib.pyplot as plt

if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--backend",
        choices=["reference", "embedded"],
        default="reference",
    )

    args = parser.parse_args()

    if args.backend == "reference":
        from simulation.backend.reference import ReferenceBackend
        backend = ReferenceBackend()
    else:
        from simulation.backend.embedded import EmbeddedBackend
        backend = EmbeddedBackend()

    t_arr = []
    cmd_arr = [[], [], [], []]
    pos_arr = [[], [], []]
    est_arr = [[], [], []]
    tgt_arr = [[], [],[]]

    next_time_graph = 0.0

    # simulate
    print("[simulation] starting...")

    for t in np.arange(0, StaticSimulationConfig.total_time, SimulationConfig.dt):
        backend.sim_loop(t)

        if t > next_time_graph:
            print(f"[simulation] {t:.2f}/{StaticSimulationConfig.total_time:.2f}s ({t/StaticSimulationConfig.total_time*100:.1f}%)")

            next_time_graph += StaticSimulationConfig.graph_plot_dt

            # populate graph arrays
            for i in range(3):
                pos_arr[i].append(backend.drone.position[i])
                est_arr[i].append(backend.estimated_state[i])
                tgt_arr[i].append(backend.control.target_state[i])

            t_arr.append(t)

            cmd_arr[0].append(backend.drone.rotors[0].control)
            cmd_arr[1].append(backend.drone.rotors[1].control)
            cmd_arr[2].append(backend.drone.rotors[2].control)
            cmd_arr[3].append(backend.drone.rotors[3].control)

    print("[simulation] done!")

    # control graph
    fig = plt.figure(figsize=(17, 9))
    gs = fig.add_gridspec(2, 2)

    # position tracking graph
    ax_pos = fig.add_subplot(gs[0, :])
    ax_pos.set_title("Position Tracking")
    ax_pos.set_ylabel("Position (m)")

    # target
    ax_pos.plot(t_arr, tgt_arr[0], color="red", linestyle=":", alpha=0.6, label="Target X")
    ax_pos.plot(t_arr, tgt_arr[1], color="green", linestyle=":", alpha=0.6, label="Target Y")
    ax_pos.plot(t_arr, tgt_arr[2], color="blue", linestyle=":", alpha=0.6, label="Target Z")

    # true position
    ax_pos.plot(t_arr, pos_arr[0], color="red", linestyle="-", alpha=0.8, label="True X")
    ax_pos.plot(t_arr, pos_arr[1], color="green", linestyle="-", alpha=0.8, label="True Y")
    ax_pos.plot(t_arr, pos_arr[2], color="blue", linestyle="-", alpha=0.8, label="True Z")

    # estimation position
    ax_pos.plot(t_arr, est_arr[0], color="red", linestyle="-.", linewidth=2, marker="o", markevery=10, markersize=4, label="Est. X")
    ax_pos.plot(t_arr, est_arr[1], color="green", linestyle="-.", linewidth=2, marker="s", markevery=10, markersize=4, label="Est. Y")
    ax_pos.plot(t_arr, est_arr[2], color="blue", linestyle="-.", linewidth=2, marker="^", markevery=10, markersize=4, label="Est. Z")

    ax_pos.grid(True, linestyle='--', alpha=0.5)
    ax_pos.legend(loc="upper left", ncol=3, framealpha=0.9)

    # command graph
    ax_command = fig.add_subplot(gs[1, :], sharex=ax_pos)
    ax_command.set_title("Rotor Command")
    ax_command.set_xlabel("Time (s)")
    ax_command.set_ylabel("Control Signal")
    ax_command.set_ylim(0., 1.)
    ax_command.plot(t_arr, cmd_arr[0], 'r-', label="front-right")
    ax_command.plot(t_arr, cmd_arr[1], 'g-', label="front-left")
    ax_command.plot(t_arr, cmd_arr[2], 'b-', label="back-right")
    ax_command.plot(t_arr, cmd_arr[3], 'orange', label="back-left")
    ax_command.grid()
    ax_command.legend()

    plt.tight_layout()
    plt.show()