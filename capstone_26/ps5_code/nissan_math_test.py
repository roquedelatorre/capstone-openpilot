# Standalone mathematical simulation
# No CAN, Panda, or vehicle communication

def stick_to_angle(stick, max_angle):
    return -stick * max_angle


def ramp(current, target, rate, dt):
    step = rate * dt
    if current < target:
        return min(target, current + step)
    if current > target:
        return max(target, current - step)
    return current


print("TEST 1: Direction and proportional response")

for stick in [-1.0, -0.5, 0.0, 0.5, 1.0]:
    angle = stick_to_angle(stick, 30)
    print(f"Stick: {stick:+.2f} | Angle: {angle:+.2f} deg")


print("\nTEST 2: Simulated rate limiting")

current = 0.0

for i in range(10):
    current = ramp(current, 30, 50, 0.1)
    print(f"Step {i+1}: {current:+.2f} deg")