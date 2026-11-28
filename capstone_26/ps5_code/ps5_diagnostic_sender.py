import socket
import time
import pygame

pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    raise SystemExit("No controller detected.")

controller = pygame.joystick.Joystick(0)
controller.init()

print("Controller:", controller.get_name())

try:
    with socket.create_connection(("127.0.0.1", 8766)) as connection:

        print("Connected to diagnostic receiver.")

        while True:
            pygame.event.pump()

            x = controller.get_axis(0)
            y = controller.get_axis(1)

            message = f"DIAGNOSTIC | X: {x:+.3f} | Y: {y:+.3f}\n"

            connection.sendall(message.encode())
            print(message.strip())

            time.sleep(0.1)

