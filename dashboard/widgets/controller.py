from PyQt6.QtWidgets import QVBoxLayout, QLabel, QCheckBox
from PyQt6.QtCore import Qt

from .base.widget import Widget

class ControllerWidget(Widget):
    def __init__(self, title, telemetry_link, **kwargs):
        super().__init__(title, **kwargs)

        self.link = telemetry_link

        layout = QVBoxLayout()
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)

        self.state_label = QLabel("State: DISARMED")
        self.state_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.state_label.setStyleSheet("font-size: 22px; font-weight: bold; color: gray;")
        layout.addWidget(self.state_label)

        layout.addSpacing(15)

        self.arm_switch = QCheckBox("ARM DRONE")
        self.arm_switch.setCursor(Qt.CursorShape.PointingHandCursor)
        self.arm_switch.setStyleSheet("""
            QCheckBox {
                font-size: 18px;
                font-weight: bold;
                color: white;
            }
            QCheckBox::indicator {
                width: 24px;
                height: 24px;
            }
        """)
        self.arm_switch.toggled.connect(self._on_arm_toggled)

        layout.addWidget(self.arm_switch, alignment=Qt.AlignmentFlag.AlignHCenter)

        layout.addStretch()

        self.setLayout(layout)

    def _on_arm_toggled(self, checked):
        if checked:
            self.state_label.setText("State: ARMED")
            self.state_label.setStyleSheet("font-size: 22px; font-weight: bold; color: #d32f2f;")

            # self.link.telecommand_queue.put({"command": "ARM"})
        else:
            self.state_label.setText("State: DISARMED")
            self.state_label.setStyleSheet("font-size: 22px; font-weight: bold; color: gray;")

    def tick(self):
        return
