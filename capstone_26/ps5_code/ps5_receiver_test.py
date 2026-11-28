import socket

HOST = "127.0.0.1"
PORT = 8766

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
    server.bind((HOST, PORT))
    server.listen(1)

    print("Diagnostic receiver started.")
    print("Waiting for test connection...")

    connection, address = server.accept()

    with connection:
        print("Client connected:", address)

        while True:
            data = connection.recv(1024)

            if not data:
                print("Client disconnected.")
                break

            print("Received:", data.decode(errors="replace").strip())

print("Diagnostic receiver stopped.")
