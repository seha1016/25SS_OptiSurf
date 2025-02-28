import socket
import json
import serial
import time
import numpy as np
import threading
import matplotlib.pyplot as plt

# --------------------------- Server Setup ---------------------------
HOST = "0.0.0.0"
PORT = 12345

# --------------------------- Arduino Setup ---------------------------
USE_ARDUINO = False  # Falls du noch keinen Arduino hast, auf False setzen
SERIAL_PORT = "COM5"
BAUD_RATE = 115200

if USE_ARDUINO:
    try:
        arduino = serial.Serial(SERIAL_PORT, BAUD_RATE)
        print("✅ Verbindung zum Arduino erfolgreich!")
    except:
        print("⚠️ Keine Verbindung zum Arduino! Stelle sicher, dass es angeschlossen ist.")
        USE_ARDUINO = False

# --------------------------- Komplementärfilter ---------------------------
def complementary_filter(acc_angle, gyro_rate, dt, alpha=0.98):
    """Komplementärfilter zur Stabilisierung der Orientierung"""
    return alpha * (acc_angle + gyro_rate * dt) + (1 - alpha) * acc_angle

# --------------------------- IMU-Datenverarbeitung ---------------------------
def process_imu_data(json_data):
    """Verarbeitet empfangene IMU-Daten und berechnet die Orientierung."""
    try:
        imu_data = json.loads(json_data)

        # Sensorwerte aus JSON extrahieren
        acceleration = imu_data.get("lsm6dso lsm6dso accelerometer", [0, 0, 0])
        gyro = imu_data.get("lsm6dso lsm6dso gyroscope", [0, 0, 0])
        orientation = imu_data.get("orientation sensor", [0, 0, 0])

        # MATLAB erwartet die Reihenfolge: Roll, Pitch, Yaw
        roll = orientation[1]   # Pitch (MATLAB)
        pitch = orientation[2]  # Roll (MATLAB)
        yaw = orientation[0]    # Yaw (bleibt gleich)

        # Komplementärfilter anwenden (stabilisierte Werte)
        dt = 0.1  # Zeitintervall
        roll_filtered = complementary_filter(roll, gyro[0], dt)
        pitch_filtered = complementary_filter(pitch, gyro[1], dt)
        yaw_filtered = complementary_filter(yaw, gyro[2], dt)

        # Begrenzung der Werte auf ±13°
        angle_limit = np.deg2rad(13)
        roll_filtered = np.clip(roll_filtered, -angle_limit, angle_limit)
        pitch_filtered = np.clip(pitch_filtered, -angle_limit, angle_limit)

        # Ausgabe für Arduino vorbereiten
        angles_for_arduino = [int(roll_filtered * 1000), int(pitch_filtered * 1000), int(yaw_filtered * 1000)]
        send_to_arduino(angles_for_arduino)

        return roll_filtered, pitch_filtered, yaw_filtered

    except json.JSONDecodeError:
        print("❌ Fehler beim Dekodieren der JSON-Daten")
        return None

# --------------------------- Arduino Steuerung ---------------------------
def send_to_arduino(angles):
    """Sendet berechnete Winkelwerte an den Arduino"""
    if USE_ARDUINO:
        try:
            data_string = f"a,{angles[0]},{angles[1]},{angles[2]},z\n"
            arduino.write(data_string.encode())
            print(f"📡 Gesendet an Arduino: {data_string}")
        except:
            print("⚠️ Fehler beim Senden an Arduino")

# --------------------------- Datenvisualisierung ---------------------------
def visualize_orientation(roll, pitch, yaw):
    """Zeigt die Orientierung als Liniendiagramm"""
    plt.clf()
    plt.title("IMU Orientation")
    plt.xlabel("Time")
    plt.ylabel("Angle (degrees)")
    plt.plot(roll, label="Roll")
    plt.plot(pitch, label="Pitch")
    plt.plot(yaw, label="Yaw")
    plt.legend()
    plt.pause(0.1)

# --------------------------- Server-Funktion ---------------------------
def start_server():
    """Startet den IMU-Server"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
        server_socket.bind((HOST, PORT))
        server_socket.listen()
        print(f"🚀 Server läuft auf {HOST}:{PORT} und wartet auf Verbindungen...")

        client_socket, client_address = server_socket.accept()
        print(f"✅ Verbunden mit {client_address}")

        roll_data, pitch_data, yaw_data = [], [], []

        with client_socket:
            while True:
                json_data = client_socket.recv(1024).decode("utf-8")
                if not json_data:
                    break
                
                # Daten verarbeiten
                result = process_imu_data(json_data)
                if result:
                    roll, pitch, yaw = result
                    roll_data.append(np.rad2deg(roll))
                    pitch_data.append(np.rad2deg(pitch))
                    yaw_data.append(np.rad2deg(yaw))

                    # Echtzeit-Visualisierung
                    if len(roll_data) > 100:
                        roll_data.pop(0)
                        pitch_data.pop(0)
                        yaw_data.pop(0)
                    visualize_orientation(roll_data, pitch_data, yaw_data)

# --------------------------- Server-Thread starten ---------------------------
server_thread = threading.Thread(target=start_server, daemon=True)
server_thread.start()

# Matplotlib Echtzeit-Plot aktivieren
plt.ion()
plt.show()

# Warten, bis der Server beendet wird
while True:
    time.sleep(1)
