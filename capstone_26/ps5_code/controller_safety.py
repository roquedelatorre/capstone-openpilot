import math
from enum import Enum


class State(Enum):
    DISARMED = "DISARMED"
    ARMED = "ARMED"
    FAULT = "FAULT"


class ControllerSafety:

    def __init__(self):
        self.state = State.DISARMED
        self.reason = "Initial startup"

    def arm(self, joystick, stop_pressed):
        if self.state != State.DISARMED:
            return False

        if not math.isfinite(joystick):
            return False

        if abs(joystick) > 0.05 or stop_pressed:
            return False

        self.state = State.ARMED
        self.reason = "Simulation armed"
        return True

    def fault(self, reason):
        self.state = State.FAULT
        self.reason = reason
        return None

    def update(self, joystick, connected, fresh,
               stop_pressed, manual_override):

        if self.state != State.ARMED:
            return None

        if not connected:
            return self.fault("Controller disconnected")

        if not fresh:
            return self.fault("Stale controller data")

        if stop_pressed:
            return self.fault("Stop button pressed")

        if manual_override:
            return self.fault("Manual override detected")

        if not math.isfinite(joystick):
            return self.fault("Invalid numeric input")

        if not -1.0 <= joystick <= 1.0:
            return self.fault("Input outside valid range")

        return 0.0 if abs(joystick) < 0.05 else joystick