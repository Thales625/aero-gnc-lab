from simulation.backend.config import SimulationConfig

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

    total_time = 10.

    t_arr = np.arange(0, total_time, SimulationConfig.dt)
    ctrl_arr = [[], [], [], []]
    cmd_arr = [[], [], [], []]
    pos_arr = [[], [], []]
    tgt_arr = [[], [],[]]

    # simulate
    print("[simulation] starting...")
    for t in t_arr:
        print(f"[simulation] t: {t:.2f}/{total_time:.2f}s ({t/total_time*100:.1f}%)")

        backend.sim_loop(t)

        # populate graph arrays
        pos = backend.drone.position
        # rot = backend.drone.rotation

        for i in range(3):
            pos_arr[i].append(pos[i])
            tgt_arr[i].append(backend.control.target_state[i])

        ctrl_arr[0].append(backend.control.thrust)
        ctrl_arr[1].append(backend.control.roll_torque)
        ctrl_arr[2].append(backend.control.pitch_torque)
        ctrl_arr[3].append(backend.control.yaw_torque)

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

    ax_pos.plot(t_arr, pos_arr[0], 'r-', label="X")
    ax_pos.plot(t_arr, pos_arr[1], 'g-', label="Y")
    ax_pos.plot(t_arr, pos_arr[2], 'b-', label="Z")

    ax_pos.plot(t_arr, tgt_arr[0], 'r--', alpha=0.5, label="Target X")
    ax_pos.plot(t_arr, tgt_arr[1], 'g--', alpha=0.5, label="Target Y")
    ax_pos.plot(t_arr, tgt_arr[2], 'b--', alpha=0.5, label="Target Z")
    ax_pos.grid()
    ax_pos.legend()

    # control graph
    ax_control = fig.add_subplot(gs[1, 0], sharex=ax_pos)
    ax_control.set_title("Control")
    ax_control.set_xlabel("Time (s)")
    ax_control.set_ylabel("[N]")
    ax_control.plot(t_arr, ctrl_arr[0], 'r-', label="Thrust")
    ax_control.plot(t_arr, ctrl_arr[1], 'g-', label="Roll")
    ax_control.plot(t_arr, ctrl_arr[2], 'b-', label="Pitch")
    ax_control.plot(t_arr, ctrl_arr[3], 'orange', label="Yaw")
    ax_control.grid()
    ax_control.legend()

    ax_command = fig.add_subplot(gs[1, 1], sharex=ax_pos)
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