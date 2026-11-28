import socket

HOST = "127.0.0.1"
PORT = 8766
TIMEOUT = 2.0

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:

    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen(1)

    print("Diagnostic receiver started.")
    print("Waiting for test connection...")

    connection, address = server.accept()

    with connection:
        connection.settimeout(TIMEOUT)

        print("Client connected:", address)

        while True:
            try:
                data = connection.recv(1024)

                if not data:
                    print("Client disconnected.")
                    break

                print("Received:", data.decode(errors="replace").strip())

            except socket.timeout:
                print("Diagnostic inactivity timeout detected.")
                print("No data received for 2 seconds.")
                break

            except OSError as error:
                print("Connection error:", error)
                break

print("Diagnostic receiver stopped.")
