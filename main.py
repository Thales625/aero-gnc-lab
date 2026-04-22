from simulation.drone import Drone
from simulation.rotor import Rotor
from control.control import Control
from utils.quaternion import rotate_vector, quaternion_from_euler, quaternion_to_euler

import numpy as np

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D

if __name__ == "__main__":
    dt = 10. * 1e-3

    S0 = np.array([0., 0., 0.])
    V0 = np.array([0., 0., 0.,])
    Q0 = quaternion_from_euler(0., 0., 0., True)
    W0 = np.array([0., 0., 0.])

    drone = Drone(1.0)
    drone.position = S0
    drone.velocity = S0
    drone.rotation = Q0
    drone.angular_velocity = W0

    rotor_kt = 1.e-6
    rotor_b = 2.e-8
    rotor_rpm = 20_000
    width = 0.1
    
    rotor_fr = Rotor(
        np.array([width, width, 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        True
    )
    rotor_fl = Rotor(
        np.array([width, -width, 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        False
    )

    rotor_br = Rotor(
        np.array([-width, width, 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        False
    )
    rotor_bl = Rotor(
        np.array([-width, -width, 0.]),
        rotor_kt,
        rotor_b,
        rotor_rpm,
        True
    )

    drone.add_rotor(rotor_fr)
    drone.add_rotor(rotor_fl)

    drone.add_rotor(rotor_br)
    drone.add_rotor(rotor_bl)

    control = Control(dt, drone)

    # 3D graph
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection="3d")

    zoom = 1.
    axis_length = 0.1
    ax.set_xlim([-zoom, zoom])
    ax.set_ylim([-zoom, zoom])
    ax.set_zlim([-zoom, zoom])
    ax.set_xlabel('X')
    ax.set_zlabel('Z')
    ax.set_ylabel('Y')
    ax.set_box_aspect([1, 1, 1])

    axis_x, = ax.plot([], [], [], "r-", lw=2, label="forward (x)")
    axis_y, = ax.plot([], [], [], "g-", lw=2, label="right (y)")
    axis_z, = ax.plot([], [], [], "b-", lw=2, label="up (z)")

    rotor_vectors = []
    for rotor in drone.rotors:
        line, = ax.plot([], [], [], "r-" if rotor.clockwise else "g-", lw=3, alpha=0.8) 
        # line, = ax.plot([], [], [], "m-", lw=3, alpha=0.8) 
        rotor_vectors.append(line)

    # loop
    camera_follow = True
    t = 0.

    def on_key(event):
        global camera_follow

        if event.key == 'c':
            camera_follow = not camera_follow

    def on_scroll(event):
        global zoom

        if not camera_follow: return

        if event.button == "up":
            zoom *= 1.1
        elif event.button == "down":
            zoom /= 1.1

    def update(frame):
        global t

        # execute N updates
        for _ in range(5):
            control.update(dt, t)
            drone.update(dt, t)
            t += dt

        # log
        # roll, pitch, yaw = np.degrees(quaternion_to_euler(drone.rotation))
        # print(f"T: {t:.1f} | Pitch: {pitch:.2f} Yaw: {yaw:.2f} Roll: {roll:.2f}")
        # print(f"T: {t:.1f} | AngVel: {drone.angular_velocity}")

        pos = drone.position
        rot = drone.rotation

        # drone axis
        drone_x_axis = rotate_vector(rot, np.array([axis_length, 0., 0.]))
        drone_y_axis = rotate_vector(rot, np.array([0., axis_length, 0.]))
        drone_z_axis = rotate_vector(rot, np.array([0., 0., axis_length]))

        axis_x.set_data([pos[0], pos[0] + drone_x_axis[0]], [pos[1], pos[1] + drone_x_axis[1]])
        axis_x.set_3d_properties([pos[2], pos[2] + drone_x_axis[2]])

        axis_y.set_data([pos[0], pos[0] + drone_y_axis[0]], [pos[1], pos[1] + drone_y_axis[1]])
        axis_y.set_3d_properties([pos[2], pos[2] + drone_y_axis[2]])

        axis_z.set_data([pos[0], pos[0] + drone_z_axis[0]], [pos[1], pos[1] + drone_z_axis[1]])
        axis_z.set_3d_properties([pos[2], pos[2] + drone_z_axis[2]])

        for i, rotor in enumerate(drone.rotors):
            rotor_pos_world = pos + rotate_vector(rot, rotor.pos)
            
            rotor_thrust_body = np.array([0., 0., rotor.thrust * 0.1])
            rotor_thrust_world = rotate_vector(rot, rotor_thrust_body)
            
            rotor_vectors[i].set_data(
                [rotor_pos_world[0], rotor_pos_world[0] + rotor_thrust_world[0]],
                [rotor_pos_world[1], rotor_pos_world[1] + rotor_thrust_world[1]]
            )
            rotor_vectors[i].set_3d_properties(
                [rotor_pos_world[2], rotor_pos_world[2] + rotor_thrust_world[2]]
            )

        # follow drone
        if camera_follow:
            ax.set_xlim([pos[0] - zoom, pos[0] + zoom])
            ax.set_ylim([pos[1] - zoom, pos[1] + zoom])
            ax.set_zlim([pos[2] - zoom, pos[2] + zoom])

        # lock camera roll
        ax.view_init(elev=ax.elev, azim=ax.azim)

        return [axis_x, axis_y, axis_z] + rotor_vectors

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.canvas.mpl_connect("scroll_event", on_scroll)

    ani = FuncAnimation(fig, update, interval=dt*1000, blit=False, cache_frame_data=False)

    plt.tight_layout()
    plt.legend()
    plt.show()
