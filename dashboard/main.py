if __name__ == "__main__":
    import sys

    from PyQt6.QtCore import Qt
    from PyQt6.QtWidgets import QVBoxLayout, QHBoxLayout
    from main_window import MainWindow, init

    from widgets.base.widget import Widget

    from widgets.graph import GraphWidget
    from widgets.status import StatusWidget
    from widgets.controller import ControllerWidget
    from widgets.controller_debugger import ControllerDebuggerWidget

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
            },
            interval=0.2 # 200ms
        )
    )

    # CENTRAL PANEL
    controller_widget = window.register_widget(
        ControllerWidget(
            "Normal",
            window.telemetry_link,
            interval=0.2 # 200ms
        )
    )
    controller_debugger_widget = window.register_widget(
        ControllerDebuggerWidget(
            "Debugger",
            window.telemetry_link,
        )
    )

    # RIGHT PANEL
    accel_widget = window.register_widget(
        GraphWidget(
            "Acceleration",
            window.store,
            "ut", ["accel_x", "accel_y", "accel_z"]
        )
    )
    gyro_widget = window.register_widget(
        GraphWidget(
            "Gyro",
            window.store,
            "ut", ["ang_vel_x", "ang_vel_y", "ang_vel_z"]
        )
    )

    # create docks
    dock_status = window.add_dock(status_widget)

    dock_controller = window.add_dock(controller_widget)
    dock_controller_debugger = window.add_dock(controller_debugger_widget)

    dock_accel = window.add_dock(accel_widget)
    dock_gyro = window.add_dock(gyro_widget)

    # organize docks
    window.splitDockWidget(dock_status, dock_accel, Qt.Orientation.Horizontal)
    window.splitDockWidget(dock_accel, dock_controller, Qt.Orientation.Horizontal)

    window.splitDockWidget(dock_accel, dock_gyro, Qt.Orientation.Vertical)
    window.splitDockWidget(dock_controller, dock_controller_debugger, Qt.Orientation.Vertical)

    window.resizeDocks(
        [dock_status, dock_accel, dock_controller],
        [100, 600, 400],
        Qt.Orientation.Horizontal
    )

    # display window
    window.show()
    sys.exit(app.exec())
