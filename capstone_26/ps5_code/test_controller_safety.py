from controller_safety import ControllerSafety, State


def armed_controller():
    controller = ControllerSafety()
    assert controller.arm(0.0, False)
    return controller


# Startup and arming
controller = ControllerSafety()
assert controller.state == State.DISARMED
assert not controller.arm(0.8, False)
assert not controller.arm(0.0, True)
assert controller.arm(0.0, False)
print("PASS: Startup and arming")


# Valid input
controller = armed_controller()
assert controller.update(0.5, True, True, False, False) == 0.5
print("PASS: Valid input")


# Deadzone
assert controller.update(0.02, True, True, False, False) == 0.0
print("PASS: Deadzone")


# Simulated fault conditions
tests = [
    ("Controller disconnection", (0.5, False, True, False, False)),
    ("Stale data", (0.5, True, False, False, False)),
    ("Stop button", (0.5, True, True, True, False)),
    ("Manual override", (0.5, True, True, False, True)),
    ("Invalid numeric input", (float("nan"), True, True, False, False)),
    ("Out-of-range input", (1.5, True, True, False, False))
]

for name, inputs in tests:
    controller = armed_controller()

    assert controller.update(*inputs) is None
    assert controller.state == State.FAULT

    # Verify that valid input cannot clear the fault
    assert controller.update(0.0, True, True, False, False) is None
    assert not controller.arm(0.0, False)

    print(f"PASS: {name} and fault retention")


print("\nALL SIMULATED SAFETY TESTS PASSED")