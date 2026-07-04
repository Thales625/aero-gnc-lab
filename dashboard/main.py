if __name__ == "__main__":
    import sys

    from PyQt6.QtCore import Qt
    from main_window import MainWindow, init

    from widgets.graph import GraphWidget
    from widgets.status import StatusWidget
    from widgets.controller import ControllerWidget
    from widgets.controller_debugger import ControllerDebuggerWidget

    STATUS_INTERVAL     = 200e-3
    CONTROLLER_INTERVAL = 100e-3
    GRAPH_INTERVAL      = 400e-3

    app = init()

    window = MainWindow("ESP32 Drone")

    # LEFT PANEL
    status_widget = window.register_widget(
        StatusWidget(
            "Flight status",
            window.telemetry_link,
            window.store,
            {
                "ut": lambda val: f"Time: {val:.1f} s",
                "phase": lambda val: f"Phase: {val}",
            },
            interval=STATUS_INTERVAL
        )
    )

    # CENTRAL PANEL
    controller_widget = window.register_widget(
        ControllerWidget(
            "Controller",
            window.telemetry_link,
            interval=CONTROLLER_INTERVAL
        )
    )
    controller_debugger_widget = window.register_widget(
        ControllerDebuggerWidget(
            "Controller Debugger",
            window.telemetry_link,
        )
    )

    # RIGHT PANEL
    accel_widget = window.register_widget(
        GraphWidget(
            "Acceleration",
            window.store,
            "ut", ["accel_x", "accel_y", "accel_z"],
            min_y=-5, max_y=5,
            interval=GRAPH_INTERVAL
        )
    )
    gyro_widget = window.register_widget(
        GraphWidget(
            "Gyro",
            window.store,
            "ut", ["ang_vel_x", "ang_vel_y", "ang_vel_z"],
            min_y=-90, max_y=90,
            interval=GRAPH_INTERVAL
        )
    )
    position_widget = window.register_widget(
        GraphWidget(
            "Position",
            window.store,
            "ut", ["position_x", "position_y", "position_z"],
            min_y=-10, max_y=10,
            interval=GRAPH_INTERVAL
        )
    )

    target_ang_vel_widget = window.register_widget(
        GraphWidget(
            "Target ang vel",
            window.store,
            "ut", ["target_ang_vel_x", "target_ang_vel_y", "target_ang_vel_z"],
            min_y=-1, max_y=1,
            interval=GRAPH_INTERVAL
        )
    )
    target_thrust_widget = window.register_widget(
        GraphWidget(
            "Target thrust",
            window.store,
            "ut", "target_thrust",
            min_y=0, max_y=1,
            interval=GRAPH_INTERVAL
        )
    )

    # create docks
    dock_status = window.add_dock(status_widget)

    dock_controller = window.add_dock(controller_widget)
    dock_controller_debugger = window.add_dock(controller_debugger_widget)

    dock_accel = window.add_dock(accel_widget)
    dock_gyro = window.add_dock(gyro_widget)
    dock_position = window.add_dock(position_widget)
    dock_target_ang_vel = window.add_dock(target_ang_vel_widget, visible=False, floating=True)
    dock_target_thrust = window.add_dock(target_thrust_widget, visible=False, floating=True)

    # organize docks
    window.splitDockWidget(dock_status, dock_accel, Qt.Orientation.Horizontal)
    window.splitDockWidget(dock_accel, dock_controller, Qt.Orientation.Horizontal)

    window.splitDockWidget(dock_accel, dock_gyro, Qt.Orientation.Vertical)
    window.splitDockWidget(dock_gyro, dock_position, Qt.Orientation.Vertical)
    window.splitDockWidget(dock_controller, dock_controller_debugger, Qt.Orientation.Vertical)

    window.resizeDocks(
        [dock_status, dock_accel, dock_controller],
        [100, 600, 400],
        Qt.Orientation.Horizontal
    )

    # display window
    window.show()
    sys.exit(app.exec())
