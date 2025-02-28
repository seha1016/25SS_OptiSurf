import socket
import json
import threading
import tkinter as tk
from tkinter import scrolledtext
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import serial

# --------------------------- Globale Variablen ---------------------------
HOST = "0.0.0.0"
PORT = 12345
server_running = False
server_socket = None
USE_ARDUINO = False  # Falls Arduino vorhanden: True setzen
SERIAL_PORT = "COM5"
BAUD_RATE = 115200

# Falls ein Arduino verbunden werden soll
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
    """Verarbeitet IMU-Daten und berechnet die Orientierung."""
    try:
        imu_data = json.loads(json_data)

        # Sensorwerte extrahieren
        acceleration = imu_data.get("lsm6dso lsm6dso accelerometer", [0, 0, 0])
        gyro = imu_data.get("lsm6dso lsm6dso gyroscope", [0, 0, 0])
        orientation = imu_data.get("orientation sensor", [0, 0, 0])

        # Reihenfolge an MATLAB anpassen: Roll, Pitch, Yaw
        roll = orientation[1]
        pitch = orientation[2]
        yaw = orientation[0]

        # Komplementärfilter anwenden
        dt = 0.1
        roll_filtered = complementary_filter(roll, gyro[0], dt)
        pitch_filtered = complementary_filter(pitch, gyro[1], dt)
        yaw_filtered = complementary_filter(yaw, gyro[2], dt)

        # Begrenzung der Werte auf ±13°
        angle_limit = np.deg2rad(13)
        roll_filtered = np.clip(roll_filtered, -angle_limit, angle_limit)
        pitch_filtered = np.clip(pitch_filtered, -angle_limit, angle_limit)

        # Ausgabe für GUI
        update_gui(roll_filtered, pitch_filtered, yaw_filtered)

        # Daten an Arduino senden
        if USE_ARDUINO:
            send_to_arduino([int(roll_filtered * 1000), int(pitch_filtered * 1000), int(yaw_filtered * 1000)])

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

# -------------------------- IP-Adresse ermitteln -------------------------
def get_local_ip():
    """Ermittelt die IP-Adresse des Hosts."""
    return socket.gethostbyname(socket.gethostname())

# --------------------------- GUI-Funktionen ---------------------------
def start_server():
    """Startet den IMU-Server"""
    global server_socket, server_running
    server_running = True

    server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_socket.bind((HOST, PORT))
    server_socket.listen()

    log_output.insert(tk.END, f"✅ Server gestartet auf {get_local_ip()}:{PORT}\n")

    def listen_for_clients():
        client_socket, client_address = server_socket.accept()
        log_output.insert(tk.END, f"✅ Verbunden mit {client_address}\n")

        with client_socket:
            while server_running:
                json_data = client_socket.recv(1024).decode("utf-8")
                if not json_data:
                    break
                process_imu_data(json_data)

    thread = threading.Thread(target=listen_for_clients, daemon=True)
    thread.start()

def stop_server():
    """Stoppt den Server"""
    global server_socket, server_running
    server_running = False
    if server_socket:
        server_socket.close()
        server_socket = None
    log_output.insert(tk.END, "🚫 Server gestoppt.\n")

def update_gui(roll, pitch, yaw):
    """Aktualisiert das GUI-Textfeld mit den aktuellen Werten"""
    imu_text.set(f"Roll: {np.rad2deg(roll):.2f}°\nPitch: {np.rad2deg(pitch):.2f}°\nYaw: {np.rad2deg(yaw):.2f}°")

def update_port():
    """Ändert den Port basierend auf der Nutzereingabe"""
    global PORT
    try:
        new_port = int(port_entry.get())
        PORT = new_port
        log_output.insert(tk.END, f"🔄 Port auf {PORT} geändert.\n")
    except ValueError:
        log_output.insert(tk.END, "⚠️ Ungültiger Port. Bitte eine Zahl eingeben.\n")

def clear_log():
    """Leert das Log-Fenster"""
    log_output.delete("1.0", tk.END)

# --------------------------- GUI-Setup ---------------------------
root = tk.Tk()
root.title("IMU Server")

# IP-Adresse anzeigen
tk.Label(root, text=f"Server-IP: {get_local_ip()}").pack()

# Port ändern
tk.Label(root, text="Port:").pack()
port_entry = tk.Entry(root)
port_entry.insert(0, str(PORT))
port_entry.pack()

update_button = tk.Button(root, text="Port aktualisieren", command=update_port)
update_button.pack()

# Start/Stopp Buttons
start_button = tk.Button(root, text="Server starten", command=start_server)
start_button.pack()

stop_button = tk.Button(root, text="Server stoppen", command=stop_server)
stop_button.pack()

clear_button = tk.Button(root, text="Log leeren", command=clear_log)
clear_button.pack()

# Textfeld für aktuelle IMU-Werte
imu_text = tk.StringVar()
imu_label = tk.Label(root, textvariable=imu_text, font=("Arial", 12))
imu_label.pack()

# Log-Fenster
log_output = scrolledtext.ScrolledText(root, height=10, width=50)
log_output.pack()

# GUI starten
root.mainloop()
