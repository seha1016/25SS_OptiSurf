import socket
import json
import threading
import tkinter as tk
from tkinter import scrolledtext
import tkinter.messagebox as messagebox
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np
import serial
from datetime import datetime, timezone

# --------------------------- Globale Variablen ---------------------------
HOST = "0.0.0.0"
PORT = 12345
server_running = False
server_socket = None
USE_ARDUINO = False  # Falls Arduino vorhanden: True setzen
SERIAL_PORT = "COM5"
BAUD_RATE = 115200

# Standard-Winkellimit (in Grad)
angle_limit_deg = 13

roll_data, pitch_data, yaw_data = [], [], []  # Daten für den Plot

# Falls ein Arduino verbunden werden soll
if USE_ARDUINO:
    try:
        arduino = serial.Serial(SERIAL_PORT, BAUD_RATE)
        print("✅ Verbindung zum Arduino erfolgreich!")
    except:
        print("⚠️ Keine Verbindung zum Arduino! Stelle sicher, dass es angeschlossen ist.")
        USE_ARDUINO = False

# --------------------------- Timestamp-Konvertierung ---------------------------
def convert_timestamp(timestamp):
    """Konvertiert Unix-Timestamp in ein lesbares Datum und Uhrzeit."""
    # Falls der Timestamp in Millisekunden ist, in Sekunden umwandeln
    if len(str(timestamp)) > 10:
        timestamp = timestamp / 1000  # Millisekunden in Sekunden konvertieren

     # Konvertiere in UTC-Zeit mit Zeitzonen-Unterstützung
    dt = datetime.fromtimestamp(timestamp, tz=timezone.utc)
    
    return dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]  # Millisekunden anzeigen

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

        timestamp = imu_data.get("Timestamp", "Keine Zeitangabe")
        log_output.insert(tk.END, f"Empfangene IMU-Daten um {convert_timestamp(timestamp)}: \n")
        log_output.insert(tk.END, f"Beschleunigung: {acceleration}\n")
        log_output.insert(tk.END, f"Gyroskop: {gyro}\n")
        log_output.insert(tk.END, f"Orientierung: {orientation}\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

        # Reihenfolge an MATLAB anpassen: Roll, Pitch, Yaw
        roll = orientation[1]
        pitch = orientation[2]
        yaw = orientation[0]

        # Komplementärfilter anwenden
        dt = 0.1
        roll_filtered = complementary_filter(np.deg2rad(roll), gyro[0], dt)
        pitch_filtered = complementary_filter(np.deg2rad(pitch), gyro[1], dt)
        yaw_filtered = complementary_filter(np.deg2rad(yaw), gyro[2], dt, alpha=0.5)

        # Winkellimit anwenden (dynamisch über GUI einstellbar)
        angle_limit = np.deg2rad(angle_limit_deg)
        roll_filtered = np.clip(roll_filtered, -angle_limit, angle_limit)
        pitch_filtered = np.clip(pitch_filtered, -angle_limit, angle_limit)

        # GUI aktualisieren
        update_gui(roll_filtered, pitch_filtered, yaw_filtered)

        # Daten an Arduino senden
        if USE_ARDUINO:
            send_to_arduino([int(roll_filtered * 1000), int(pitch_filtered * 1000), int(yaw_filtered * 1000)])

        return roll_filtered, pitch_filtered, yaw_filtered

    except json.JSONDecodeError:
        print("❌ Fehler beim Dekodieren der JSON-Daten")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
        return None

# --------------------------- Arduino Steuerung ---------------------------
def send_to_arduino(angles):
    """Sendet berechnete Winkelwerte an den Arduino"""
    if USE_ARDUINO:
        try:
            data_string = f"a,{angles[0]},{angles[1]},{angles[2]},z\n"
            arduino.write(data_string.encode())
            print(f"📡 Gesendet an Arduino: {data_string}")
            log_output.see(tk.END)  # Scrollt automatisch nach unten
        except:
            print("⚠️ Fehler beim Senden an Arduino")
            log_output.see(tk.END)  # Scrollt automatisch nach unten

# --------------------------- IP-Adresse ermitteln ---------------------------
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
    log_output.see(tk.END)  # Scrollt automatisch nach unten

    def listen_for_clients():
        """Akzeptiert mehrere Clients und verarbeitet ihre Daten."""
        while server_running:
            try:
                client_socket, client_address = server_socket.accept()
                log_output.insert(tk.END, f"✅ Verbunden mit {client_address}\n")
                log_output.see(tk.END)  # Scrollt automatisch nach unten

                thread = threading.Thread(target=handle_client, args=(client_socket,))
                thread.start()

            except OSError:
                break  # Falls der Server gestoppt wurde

    def handle_client(client_socket):
        """Verarbeitet die IMU-Daten eines Clients."""
        with client_socket:
            while server_running:
                try:
                    json_data = client_socket.recv(1024).decode("utf-8")
                    if not json_data:
                        break
                    process_imu_data(json_data)

                except ConnectionResetError:
                    break  # Falls der Client abrupt trennt

        log_output.insert(tk.END, "🔌 Verbindung zum Client getrennt.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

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
    log_output.see(tk.END)  # Scrollt automatisch nach unten

def update_gui(roll, pitch, yaw):
    """Aktualisiert das GUI-Textfeld mit den aktuellen Werten und den Plot"""
    imu_text.set(f"Roll: {np.rad2deg(roll):.2f}°\nPitch: {np.rad2deg(pitch):.2f}°\nYaw: {np.rad2deg(yaw):.2f}°")

    # Daten für den Plot aktualisieren
    if len(roll_data) > 100:
        roll_data.pop(0)
        pitch_data.pop(0)
        yaw_data.pop(0)

    roll_data.append(np.rad2deg(roll))
    pitch_data.append(np.rad2deg(pitch))
    yaw_data.append(np.rad2deg(yaw))

def update_plot(i):
    """Aktualisiert den Echtzeit-Plot"""
    ax.clear()
    ax.plot(roll_data, label="Roll", color="r")
    ax.plot(pitch_data, label="Pitch", color="g")
    ax.plot(yaw_data, label="Yaw", color="b")
    ax.set_ylim([-360, 360])
    ax.set_title("IMU Orientation")
    ax.set_xlabel("Time")
    ax.set_ylabel("Angle (°)")
    ax.legend()

def update_port():
    """Ändert den Port basierend auf der Nutzereingabe"""
    global PORT
    try:
        new_port = int(port_entry.get())
        PORT = new_port
        log_output.insert(tk.END, f"🔄 Port auf {PORT} geändert.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except ValueError:
        log_output.insert(tk.END, "⚠️ Ungültiger Port. Bitte eine Zahl eingeben.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
        
def update_angle_limit():
    """Aktualisiert das Winkellimit basierend auf der Nutzereingabe"""
    global angle_limit_deg
    try:
        new_limit = float(angle_limit_entry.get())
        angle_limit_deg = new_limit
        log_output.insert(tk.END, f"🔄 Winkellimit auf {angle_limit_deg}° geändert.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except ValueError:
        log_output.insert(tk.END, "⚠️ Ungültiges Winkellimit. Bitte eine Zahl eingeben.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

def clear_log():
    """Leert das Log-Fenster"""
    log_output.delete("1.0", tk.END)

def close_application():
    """Zeigt eine Bestätigungsabfrage an und beendet die Anwendung ordnungsgemäß."""
    if messagebox.askokcancel("Programm beenden", "Möchten Sie das Programm wirklich beenden?"):
        stop_server()  # Sicherstellen, dass der Server-Thread gestoppt wird
        root.quit()  # Beendet das Tkinter-Event-Loop
        root.destroy()  # Schließt das Fenster und entfernt es aus dem Task-Manager

# --------------------------- GUI-Setup ---------------------------
root = tk.Tk()
root.title("IMU Server")

# IP-Adresse anzeigen
tk.Label(root, text=f"Server-IP: {get_local_ip()}").pack()

# Winkellimit-Einstellung
tk.Label(root, text="Winkellimit (°):").pack()
angle_limit_entry = tk.Entry(root)
angle_limit_entry.insert(0, str(angle_limit_deg))
angle_limit_entry.pack()

update_angle_button = tk.Button(root, text="Winkellimit aktualisieren", command=update_angle_limit)
update_angle_button.pack()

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

close_button = tk.Button(root, text="Beenden", command=close_application, bg="red", fg="white")
close_button.pack()

# Textfeld für aktuelle IMU-Werte
imu_text = tk.StringVar()
imu_label = tk.Label(root, textvariable=imu_text, font=("Arial", 12))
imu_label.pack()

# Log-Fenster
log_output = scrolledtext.ScrolledText(root, height=10, width=150)
log_output.pack()

# --------------------------- Matplotlib in Tkinter integrieren ---------------------------
fig, ax = plt.subplots(figsize=(7, 4))  # Statt (5, 3)
canvas = FigureCanvasTkAgg(fig, master=root)
canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

# Matplotlib Echtzeit-Animation starten
ani = FuncAnimation(fig, update_plot, interval=500)

# GUI starten
root.mainloop()
