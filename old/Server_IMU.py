import socket
import json
import matplotlib as plt
import numpy as np


# Definiere die IP-Adresse und den Port, auf dem der Server lauschen soll
HOST = '0.0.0.0'
PORT = 12345

print("Der Port lautet: ", PORT)
IP = socket.gethostbyname(socket.gethostname())
print("Die IP lautet: ", IP)

# Erstellen eines Sockets
with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
    #Binde den SOcket an die IP-Adresse und den Port
    server_socket.bind((HOST, PORT))

    # Warte auf eingehende Verbindungen
    server_socket.listen()
    print("Server wartet auf Verbindung...")

    # Akezptiere die Verbindung
    client_socket, client_address = server_socket.accept()
    print(f"Verbunden mit {client_address}")

    # Empfange und verarbeite die Daten
    with client_socket:
        while True:
            #Empfange Daten vim CLient
            json_data = client_socket.recv(1024).decode('utf-8')

            # Überprüfe, ob die Verbindung geschlossen wurde
            if not json_data:
                break

            # Lade die empfangenene JSON-Daten
            try:
                imu_data = json.loads(json_data)

                # Gib die empfangenen IMU-Daten auf der Konsole aus
                print("Empfangene IMU-Daten:")

                for key, value in imu_data.items():
                    print(f"{key}: {value}")

            except json.JSONDecodeError:
                print("Fehler beim Dekodieren der JSON-Daten")

