from simulation.config import SimulationConfig, StaticSimulationConfig
from utils.quaternion import quaternion_to_euler

import argparse
import numpy as np
import matplotlib.pyplot as plt
from collections import defaultdict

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
    cmd_arr = defaultdict(list)
    true_state_arr = defaultdict(list)
    est_state_arr = defaultdict(list)
    tgt_state_arr = defaultdict(list)

    next_time_plot = 0.0

    # simulate
    print("[simulation] starting...")

    for t in np.arange(0, StaticSimulationConfig.total_time, SimulationConfig.dt):
        backend.sim_loop(t)

        if t > next_time_plot:
            print(f"[simulation] {t:.2f}/{StaticSimulationConfig.total_time:.2f}s ({t/StaticSimulationConfig.total_time*100:.1f}%)")

            next_time_plot += StaticSimulationConfig.plot_dt

            # populate plot arrays
            for i, value in enumerate([r.control for r in backend.drone.rotors]):
                cmd_arr[i].append(value)

            for i, value in enumerate(backend.drone.state):
                true_state_arr[i].append(value)

            for i, value in enumerate(backend.estimated_state):
                est_state_arr[i].append(value)

            for i, value in enumerate(backend.control.target_state):
                tgt_state_arr[i].append(value)

            t_arr.append(t)

    print("[simulation] done!")

    # plot
    fig = plt.figure(figsize=(17, 10))
    gs = fig.add_gridspec(2, 2)

    # --- position plot ---
    ax_pos = fig.add_subplot(gs[0, 0])
    ax_pos.set_title("Position")
    ax_pos.set_ylabel("Position (m)")

    # target
    ax_pos.plot(t_arr, tgt_state_arr[0], color="red", linestyle=":", alpha=0.6, label="Target X")
    ax_pos.plot(t_arr, tgt_state_arr[1], color="green", linestyle=":", alpha=0.6, label="Target Y")
    ax_pos.plot(t_arr, tgt_state_arr[2], color="blue", linestyle=":", alpha=0.6, label="Target Z")

    # true
    ax_pos.plot(t_arr, true_state_arr[0], color="red", linestyle="-", alpha=0.8, label="True X")
    ax_pos.plot(t_arr, true_state_arr[1], color="green", linestyle="-", alpha=0.8, label="True Y")
    ax_pos.plot(t_arr, true_state_arr[2], color="blue", linestyle="-", alpha=0.8, label="True Z")

    # estimated
    ax_pos.plot(t_arr, est_state_arr[0], color="red", linestyle="-.", linewidth=2, marker="o", markevery=10, markersize=4, label="Est. X")
    ax_pos.plot(t_arr, est_state_arr[1], color="green", linestyle="-.", linewidth=2, marker="s", markevery=10, markersize=4, label="Est. Y")
    ax_pos.plot(t_arr, est_state_arr[2], color="blue", linestyle="-.", linewidth=2, marker="^", markevery=10, markersize=4, label="Est. Z")
    ax_pos.grid(True, linestyle='--', alpha=0.5)
    ax_pos.legend(loc="upper left", ncol=3, framealpha=0.9)

    # --- attitude plot ---
    ax_att = fig.add_subplot(gs[0, 1], sharex=ax_pos)
    ax_att.set_title("Attitude")
    ax_att.set_ylabel("Degrees (°)")

    # true
    pitch_arr, roll_arr, yaw_arr = [], [], []
    for i, _ in enumerate(t_arr):
        pitch, roll, yaw = quaternion_to_euler(np.array([true_state_arr[6][i], true_state_arr[7][i], true_state_arr[8][i], est_state_arr[9][i]]))
        pitch_arr.append(np.rad2deg(pitch))
        roll_arr.append(np.rad2deg(roll))
        yaw_arr.append(np.rad2deg(yaw))
    ax_att.plot(t_arr, pitch_arr, color="red", linestyle="-", alpha=0.8, label="True Pitch")
    ax_att.plot(t_arr, roll_arr, color="green", linestyle="-", alpha=0.8, label="True Roll")
    ax_att.plot(t_arr, yaw_arr, color="blue", linestyle="-", alpha=0.8, label="True Yaw")

    # estimated
    pitch_arr, roll_arr, yaw_arr = [], [], []
    for i, _ in enumerate(t_arr):
        pitch, roll, yaw = quaternion_to_euler(np.array([est_state_arr[6][i], est_state_arr[7][i], est_state_arr[8][i], est_state_arr[9][i]]))
        pitch_arr.append(np.rad2deg(pitch))
        roll_arr.append(np.rad2deg(roll))
        yaw_arr.append(np.rad2deg(yaw))
    ax_att.plot(t_arr, pitch_arr, color="red", linestyle="-.", linewidth=2, marker="o", markevery=10, markersize=4, label="Est. Pitch")
    ax_att.plot(t_arr, roll_arr, color="green", linestyle="-.", linewidth=2, marker="s", markevery=10, markersize=4, label="Est. Roll")
    ax_att.plot(t_arr, yaw_arr, color="blue", linestyle="-.", linewidth=2, marker="^", markevery=10, markersize=4, label="Est. Yaw")
    ax_att.grid(True, linestyle='--', alpha=0.5)
    ax_att.legend(loc="upper left", ncol=2, framealpha=0.9)

    # --- command plot ---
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