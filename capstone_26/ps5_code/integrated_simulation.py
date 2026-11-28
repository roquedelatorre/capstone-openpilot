from controller_safety import ControllerSafety

safety = ControllerSafety()
safety.arm(0.0, False)


def simulate(label, joystick, connected=True, fresh=True,
             stop=False, override=False):

    result = safety.update(
        joystick, connected, fresh, stop, override
    )

    print(f"\nEvent: {label}")
    print(f"State: {safety.state.value}")

    if result is None:
        print("Simulated actuator: RELEASED")
        print(f"Reason: {safety.reason}")
    else:
        print(f"Simulated actuator input: {result:+.3f}")


simulate("Centered joystick", 0.0)
simulate("Left input", -0.5)
simulate("Right input", 0.5)
simulate("Manual override", 0.5, override=True)
simulate("Attempted operation after override", -1.0)

print("\nSimulation complete.")